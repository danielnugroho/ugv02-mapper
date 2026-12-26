"""Map, camera, joystick and proximity instruments for the Qt console."""
from math import hypot
from random import Random
from PyQt6.QtCore import Qt
from PyQt6.QtGui import QPolygonF
from paint import (BG, CARD, RECESS, EDGE, DIV, MID, TEXT, SOFT, DIM, LIME, MINT,
                   BLUE, AMBER, RED, Pt, Rect, alpha, grad, pen, point)
from model import PROFILES, SEGMENTS, OUTLINE, FIXTURES, lidar_near
from video import WARN_AGE

# Stick sectors map to the SIX existing key profiles. No arbitrary wheel mixing.
DIRECTIONS = {'W': -90, 'A': -135, 'D': -45, 'Q': 180, 'E': 0, 'S': 90}


def wall_cloud():
    rng = Random(55)
    dots = [[] for _ in range(3)]
    for (ax, ay), (bx, by) in SEGMENTS:
        n = int(hypot(bx-ax, by-ay) * 62)
        for _ in range(n):
            t = rng.random()
            i = rng.choices((0, 1, 2), weights=(5, 3, 2))[0]
            scatter = (.022, .05, .11)[i]
            dots[i].append(Pt(ax + (bx-ax)*t + rng.gauss(0, scatter),
                              ay + (by-ay)*t + rng.gauss(0, scatter)))
    return [QPolygonF(d) for d in dots]


CLOUD = wall_cloud()


class Instruments:
    def camera_color(self):
        cam = self.a.camera
        if cam.state == 'connecting':
            return AMBER
        if cam.issue:
            return RED
        if cam.age >= WARN_AGE:
            return AMBER
        return MINT if cam.timed else BLUE

    def camera_panel(self, x, y, w, h):
        cam = self.a.camera
        cy = self.panel(x, y, w, h, 'camera', 'Front camera')
        self.expand(x+w-28, cy, 'camera')
        state = dict(sample='Sample', connecting='Linking', live='Live RTSP', failed='Offline')[cam.state]
        if self.a.live is not None:
            self.status(x+w-65, cy, cam.status, self.camera_color())
        else:
            self.button(x+w-166, cy-15, 108, 30, 'source', state, tail='down',
                        dot=AMBER if cam.state == 'sample' else self.camera_color(),
                        tip='Choose the sample still or the read-only rover stream')
        self.line(x+w-49, cy-10, x+w-49, cy+10, MID)
        self.clip(x+1, y+1, w-2, h-2, 11)
        x, y, w, h = x+1, y+54, w-2, h-55
        self.clip(x, y, w, h)
        self.rect(x, y, w, h, 0, '#090c0e')
        cx, cy = x+w/2, y+h/2
        if cam.state in ('sample', 'live'):
            frame = self.a.photo if cam.state == 'sample' else cam.frame
            if cam.state == 'live' and cam.issue:
                self.icon('camera', cx, cy-32, 36, RED)
                self.label(cx, cy+8, cam.issue, 19, RED, 600, 'center')
                origin = 'Sender' if cam.timed else 'Local'
                note = 'Check time sync and RTCP' if cam.fault else f'{origin} age {cam.age:.2f} s'
                self.label(cx, cy+38, note, 14, SOFT, 500, 'center')
            elif not frame.isNull():
                # Never crop a live feed. A sample can fill the panel at laptop aspect ratios.
                fit = max if cam.state == 'sample' and not self.a.full else min
                k = fit(w/frame.width(), h/frame.height())
                ww, hh = frame.width()*k, frame.height()*k
                self.p.drawImage(Rect(cx-ww/2, cy-hh/2, ww, hh), frame)
            if cam.state == 'sample':
                for u, v in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    self.line(cx+u*6, cy+v*6, cx+u*19, cy+v*19, alpha(BG, 90), 3)
                    self.line(cx+u*6, cy+v*6, cx+u*19, cy+v*19, '#ffffff', 1.5)
                self.circle(cx, cy, 1.7, '#ffffff')
            self.rect(x, y+h-76, w, 76, 0, grad(x, y+h-76, x, y+h,
                                                  alpha('#05080b', 0), alpha('#05080b', 185)))
            if cam.state == 'sample':
                info, caption = 'IMX296  ·  320 × 240', 'SAMPLE FRAME'
            else:
                info = f'{cam.transport.upper()}  ·  {cam.fps} fps  ·  {cam.skipped} skipped'
                caption = 'MANUAL' if self.a.controller else 'VIEW ONLY'
                if self.a.live is None:
                    self.status(x+w-18, y+h-51, cam.status, self.camera_color())
            self.label(x+18, y+h-23, info, 13, '#ffffff', 600, mono=True)
            self.label(x+w-18, y+h-23, caption, 12, '#ffffff', 700, 'right', True, .8)
        else:
            self.icon('camera', cx, cy-46, 37, DIM)
            self.label(cx, cy-6, f'Connecting via {cam.transport.upper()}…' if cam.state == 'connecting'
                       else 'Camera unavailable', 18, TEXT, 600, 'center')
            self.label(cx, cy+24, f'rtsp://{self.a.host}:8554/cam', 14, SOFT, 500, 'center', True, limit=int(w-40))
            if cam.state == 'failed':
                self.label(cx, cy+50, cam.detail.splitlines()[-1] if cam.detail else 'No frames',
                           13, AMBER, 500, 'center', limit=int(w-44))
                if self.a.live is not None:
                    self.button(cx-72, cy+78, 144, 34, 'cam_live', 'Retry camera', 'replay')
                else:
                    self.button(cx-110, cy+78, 90, 34, 'cam_live', 'Retry')
                    self.button(cx-10, cy+78, 120, 34, 'cam_sample', 'Use sample')
            elif self.a.live is None:
                self.button(cx-50, cy+58, 100, 34, 'cam_sample', 'Cancel')
        self.endclip()
        self.endclip()

    def map_panel(self, x, y, w, h, mission=False):
        r, a = self.r, self.a
        cy = self.panel(x, y, w, h, 'map', 'SLAM map' if r.slam else 'LiDAR scan')
        if not mission:
            self.expand(x+w-28, cy, 'map')
            self.line(x+w-49, cy-10, x+w-49, cy+10, MID)
        rx = x+w-(28 if mission else 76)
        if r.running and not r.observing:
            self.small('layers', rx, cy, 'layers', 'Map layers')
        if r.slam and not mission and r.running and not r.observing:
            self.button(rx-132, cy-15, 106, 30, 'goal', 'Set goal', icon='flag',
                        tip='Place a simulated Nav2 goal on the map')
        elif mission and r.slam and r.running and not r.observing:
            self.label(rx-28, cy, 'Click the map to place a goal', 13, SOFT, 500, 'right')
        mx, my, mw, mh = x+1, y+54, w-2, h-54-70
        self.map_view(mx, my, mw, mh, mission)
        base = my+mh
        self.line(x+1, base, x+w-1, base)
        ox, oy = r.odom
        if r.slam:
            for iy, label, ax, ay in ((base+21, 'MAP', r.x, r.y), (base+48, 'ODOM', ox, oy)):
                self.tag(x+19, iy, label, LIME if label == 'MAP' else SOFT)
                for px, key, v in ((x+85, 'X', ax), (x+198, 'Y', ay)):
                    self.label(px, iy, key, 13, DIM, 600)
                    self.label(px+19, iy, f'{v:+.2f} m', 14, TEXT, 500, mono=True)
            self.line(x+w-135, base+13, x+w-135, base+56)
            self.label(x+w-116, base+21, 'Yaw', 13, SOFT)
            self.label(x+w-18, base+21, f'{r.yaw_deg:.1f}°', 14, TEXT, 500, 'right', True)
            self.label(x+w-116, base+48, 'Drift', 13, SOFT)
            self.label(x+w-18, base+48, f'{hypot(ox-r.x, oy-r.y):.2f} m', 14, TEXT, 500, 'right', True)
        else:
            self.label(x+20, base+22, f'Wheel odometry    X {ox:+.2f} m    Y {oy:+.2f} m', 14, TEXT, 500, mono=True)
            self.label(x+20, base+48, 'Core mode  ·  No SLAM, EKF or Nav2', 14, SOFT)
        if not r.running or r.observing:
            self.rect(x+1, y+54, w-2, h-55, 10, alpha(RECESS, 226))
            self.label(x+w/2, y+h/2, 'Simulated map hidden' if r.observing else 'Session stopped', 17, TEXT, 600, 'center')

    def map_view(self, x, y, w, h, mission):
        a, r = self.a, self.r
        self.clip(x, y, w, h)
        self.rect(x, y, w, h, 0, '#10161b')
        scale = min((w-46)/11.6, (h-32)/8.3) * a.zoom
        tx = x+w/2 - a.center[0]*scale
        ty = y+h/2 + a.center[1]*scale
        a.map_transform = tx, ty, scale
        if r.running and not r.observing:
            self.hit('map_body', x, y, w, h, 'Click to set a goal' if mission else 'Drag to pan  ·  Scroll to zoom')
        if a.layers['Grid']:
            for i in range(-26, 27):
                c = '#232c33' if i % 2 == 0 else '#1b2329'
                self.line(tx+i*scale/2, y, tx+i*scale/2, y+h, c, .7)
                self.line(x, ty+i*scale/2, x+w, ty+i*scale/2, c, .7)
        self.p.save()
        self.p.translate(tx, ty)
        self.p.scale(scale, -scale)
        if r.slam:
            self.poly(OUTLINE, alpha('#697884', 121))
            for x0, y0, x1, y1 in FIXTURES:
                self.rect(x0, y0, x1-x0, y1-y0, 0, '#161d23')
            for start, end in SEGMENTS:
                self.line(*start, *end, '#939fa7', .062)
            for cloud, c, width in zip(CLOUD, ('#d6dfe1', '#a2b0bb', '#71828e'), (.038, .035, .026)):
                self.p.setPen(pen(c, width))
                self.p.drawPoints(cloud)
        if a.layers['Laser hits']:
            self.p.setPen(pen(MINT, max(.042, 2.2/scale)))
            self.p.drawPoints(QPolygonF([Pt(hx, hy) for hx, hy, _ in r.rays]))
        if a.layers['Track'] and len(r.trail) > 1:
            self.path(r.trail, alpha('#102328', 184), 5.3/scale)
            self.path(r.trail, BLUE, 2.5/scale)
            self.circle(*r.trail[0], 4.8/scale, '#1b282d', BLUE, 2.3/scale)
        if r.path and r.slam:
            route = [(r.x, r.y)] + list(r.path[r.step:])
            if len(route) > 1:
                dashed = pen(AMBER, 2.2/scale)
                dashed.setStyle(Qt.PenStyle.DashLine)
                self.p.setPen(dashed)
                self.p.drawPolyline(QPolygonF([Pt(*v) for v in route]))
        self.p.restore()
        if r.path and r.slam:
            for i, (xx, yy) in enumerate(r.path):
                px, py = tx+xx*scale, ty-yy*scale
                self.circle(px, py, 10 if mission else 5, AMBER if i >= r.step else DIM, BG, 1.7)
                if mission:
                    self.label(px, py, str(i+1), 12, BG, 700, 'center')
        rx, ry = tx+r.x*scale, ty-r.y*scale
        self.p.save()
        self.p.translate(rx, ry)
        self.p.rotate(90-r.yaw_deg)
        length = min(150, scale*2.3)
        beam = grad(0, 0, 0, -length, alpha(LIME, 108), alpha(LIME, 6))
        self.poly([(0, 0), (-length*.5, -length), (length*.5, -length)], beam)
        self.circle(0, 0, 20, alpha(LIME, 36), alpha(LIME, 130), 1)
        self.poly([(0, -15), (10, 10), (0, 6), (-10, 10)], LIME, '#182718', 1.8)
        self.p.restore()
        # Map controls are independent of the world transform.
        if r.running and not r.observing:
            self.rect(x+w-48, y+h-125, 34, 70, 7, '#191f24', '#3b454c')
            self.small('plus', x+w-31, y+h-107, 'zoom_in', 'Zoom in')
            self.line(x+w-41, y+h-90, x+w-21, y+h-90, MID)
            self.small('minus', x+w-31, y+h-73, 'zoom_out', 'Zoom out')
            self.rect(x+w-48, y+h-47, 34, 33, 7, '#191f24', '#3b454c')
            self.small('target', x+w-31, y+h-30, 'centre', 'Fit map')
        bar = 1 if scale <= 85 else .5
        self.rect(x+9, y+h-33, 53+scale*bar, 25, 5, alpha('#10161b', 227))
        self.line(x+18, y+h-17, x+18+scale*bar, y+h-17, '#ccd5da', 1.6)
        for xx in (x+18, x+18+scale*bar):
            self.line(xx, y+h-22, xx, y+h-17, '#ccd5da', 1.6)
        self.label(x+27+scale*bar, y+h-20, f'{bar} m', 12, TEXT, 600)
        self.endclip()

    def drive_panel(self, x, y, w, h):
        r = self.r
        cy = self.panel(x, y, w, h, 'stick', 'Control stick')
        self.small('keys', x+w-31, cy, 'keys', 'Driving keys and gestures')
        # Active direction and command readout
        cx, cy = x+w/2, y+54+(h-54-110)/2
        radius = min(136., (h-54-110)/2 - 11)
        self.stick(cx, cy, radius)
        status, color = ('Drag the stick or hold a key', SOFT)
        if r.key:
            status, color = (('Direction blocked', RED) if r.blocked else (PROFILES[r.key][0], LIME))
        if r.latched:
            status, color = 'Motion stopped', RED
        if not r.running:
            status, color = 'Session stopped', DIM
        if r.observing:
            status, color = 'Camera only  ·  Drive disabled', AMBER
        self.label(cx, y+h-97, status, 14, color, 500, 'center')
        self.line(x+20, y+h-72, x+w-20, y+h-72)
        self.line(cx, y+h-58, cx, y+h-15)
        for i, (label, v, unit) in enumerate(zip(('Linear', 'Angular'), r.command, ('m/s', 'rad/s'))):
            xx = x+22+i*(w/2)
            self.label(xx, y+h-50, label, 13, SOFT)
            n = self.label(xx-1, y+h-24, f'{v:.2f}', 23, LIME if v else TEXT, 600, mono=True, track=-.9)
            self.label(xx+n+7, y+h-23, unit, 13, SOFT)

    def stick(self, x, y, radius):
        r = self.r
        self.a.stick = (x, y, radius)
        if r.manual:
            self.hit('stick', x-radius-14, y-radius-8, radius*2+28, radius*2+16,
                 'Hold a key or drag. Release to centre.')
        self.p.save()
        self.p.translate(x, y)
        self.p.scale(radius/132, radius/132)
        if not r.manual:
            self.p.setOpacity(.42)
        self.circle(0, 2, 110, '#101417', '#343c43')
        self.circle(0, 0, 104, grad(0, -100, 0, 104, '#101418', '#1f262c'), '#384047')
        self.circle(0, 0, 82, '#11171a', '#252d32')
        for a in range(0, 360, 5):
            self.line(*point(0, 0, 90 if a%15 == 0 else 94, a), *point(0, 0, 98, a),
                      '#737f87' if a%15 == 0 else '#3e464b', 1.4 if a%15 == 0 else 1)
        for a in (0, 45, 90, 135):
            self.line(*point(0, 0, -78, a), *point(0, 0, 78, a), '#2e383e')
        for a in (45, 63):
            self.circle(0, 0, a, None, '#30383d')
        for key, deg in DIRECTIONS.items():
            active = key == r.key
            sx, sy = point(0, 0, 121, deg)
            if key in 'QE':
                sx *= 1.05
            if key in 'AD':
                sx *= 1.055
                sy *= 1.055
            # Raised key legends double as press-and-hold buttons.
            self.rect(sx-14, sy-12, 28, 25, 6, LIME if active else '#262d33',
                      LIME if active else '#414b53')
            self.label(sx, sy+.5, key, 15, BG if active else '#dde4e9', 600, 'center', True)
            self.p.save()
            self.p.rotate(deg+90)
            self.path([(-5, -70), (0, -75), (5, -70)], LIME if active else '#8d9aa2', 2)
            self.p.restore()
        hx, hy = (0, 0)
        if r.key:
            hx, hy = point(0, 0, 41, DIRECTIONS[r.key])
            self.line(0, 0, hx, hy, '#526841', 14)
        self.circle(hx, hy+4, 42, alpha('#030505', 144))
        self.circle(hx, hy, 41, grad(hx, hy-39, hx, hy+41, '#505b60', '#191d22'), '#070a0c', 2)
        self.circle(hx, hy, 35, '#14191a', '#272e31')
        c = RED if r.key and r.blocked else LIME
        self.circle(hx, hy, 31, grad(hx, hy-28, hx, hy+32, '#dbff9f' if c == LIME else '#ffb7ad', c,
                                     '#99d64a' if c == LIME else '#e34a42'), c, 1.6)
        self.circle(hx, hy, 26, None, alpha('#465e2c', 77), 1.2)
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                self.circle(hx+i*7, hy+j*7, 1.7, alpha('#1d3222', 160))
        self.p.restore()

    def proximity(self, x, y, w, h):
        r = self.r
        cy = self.panel(x, y, w, h, 'radar', 'Proximity')
        if self.a.live is not None:
            text, c = self.near_status()
        else:
            text, c = ('Front blocked', RED) if r.front_block else (('Rear blocked', RED) if r.rear_block else ('Clear', MINT))
        if self.a.live is not None or (r.running and not r.observing):
            self.status(x+w-45, cy, text, c)
            self.small('right', x+w-23, cy, 'details', 'Show telemetry, encoders and safety flags')
        else:
            self.label(x+w-20, cy, 'Simulation' if r.observing else 'Offline', 13, DIM, 500, 'right')
        cy = y+54+(h-54)/2
        self.line(x+283, y+74, x+283, y+h-20)
        cx = x+141
        self.p.save()
        self.p.translate(cx, cy)
        k = min(1.12, (h-65)/196)
        self.p.scale(k, k)
        for i, (deg, v) in enumerate(zip((-90, 180, 90, 0), r.ranges)):
            c = (RED if ((i == 0 and r.front_block) or (i == 2 and r.rear_block)) else MINT)
            if self.a.live is not None:
                unknown = v is None or (i in (0, 2) and r.stops is None)
                c = DIM if unknown else RED if lidar_near(r.stops, i, v) else MINT
            for radius, opacity in ((43, 225), (50, 116), (57, 55)):
                self.path([point(0, 0, radius, deg+j) for j in range(-31, 32, 2)], alpha(c, opacity), 2)
            tx, ty = point(0, 0, 86 if i%2 == 0 else 90, deg)
            self.label(tx, ty, f'{v:.2f} m' if v is not None else '—', 14, TEXT if c == MINT else c, 600, 'center', True)
        # Top-down six-wheel UGV with a sensor puck, side rails and front marker.
        for u in (-1, 1):
            for t in (-18, 0, 18):
                self.rect(u*17-4.5, t-7.8, 9, 15.6, 2.4, '#444e55', '#738189', 1)
                for j in (-5, -1.6, 1.6, 5):
                    self.line(u*17-2.6, t+j, u*17+2.6, t+j, '#222b2f', 1.3)
        self.rect(-12.5, -27, 25, 54, 4, '#818c92', '#b4bdc2')
        self.rect(-9, -22, 18, 44, 3, '#363f46')
        self.poly([(-5, -14), (0, -21), (5, -14)], LIME)
        self.circle(0, -1, 9.5, '#13191e', '#a1afb6', 1.6)
        self.circle(0, -1, 5.4, '#56636a', '#7e8e96')
        self.rect(-6, 13, 12, 5, 1.5, '#1d252a', '#7b868d')
        self.p.restore()
        sx = x+307
        self.tag(sx, cy-69, 'FRONT SONAR', SOFT)
        for i, (name, v) in enumerate(zip(('Left', 'Right'), r.sonar)):
            yy = cy-32+i*44
            self.label(sx, yy, name, 14, SOFT)
            if v is None:
                self.label(x+w-22, yy, '—', 15, DIM, 500, 'right', True)
                self.rect(sx, yy+15, 210, 5, 2.5, '#30393f')
                continue
            color = DIM if not r.stops else RED if r.stops.sonar_blocked(v) else MINT
            if r.protection and v >= r.protection.sonar_warning:
                color = AMBER
            self.label(x+w-22, yy, f'{v:.2f} m', 15, TEXT if color == MINT else color, 500, 'right', True)
            self.rect(sx, yy+15, 210, 5, 2.5, '#30393f')
            if r.protection:
                length = min(210, max(5., 210*v/r.protection.sonar_max_range))
                self.rect(sx, yy+15, length, 5, 2.5, color)
        self.label(sx, cy+66, 'LiDAR', 13, SOFT)
        self.label(x+w-22, cy+66, 'RPLIDAR C1', 13, SOFT, 500, 'right', True)
