"""The three console views and their shared navigation."""
from math import sin
from PyQt6.QtCore import QRectF
from instruments import Instruments
from model import controls, battery_pct, elapsed
from paint import (Ink, BG, TOP, CARD, RECESS, EDGE, DIV, MID, TEXT, SOFT, DIM,
                   LIME, MINT, BLUE, AMBER, RED, alpha, grad, font)

WIDTH = 1440


class View(Instruments, Ink):
    def __init__(self, p, a):
        super().__init__(p)
        self.a, self.r = a, a.rover
        self.H = a.vh
        self.hover = a.hover if not a.popup else ''
        self.t = int(self.r.seconds/2)*2
        self.cpu = lambda t: 37 + 5*sin(t*.13) + 4*sin(t*.74) + 3*sin(t*1.76) + 5*sin(t*1.24)
        self.temp = 52.6 + 1.2*sin(self.t*.1)
        self.rssi = round(-54 + 1.8*sin(self.t*.24))

    def hit(self, name, x, y, w, h, tip=''):
        self.a.zones[name] = (QRectF(x, y, w, h), tip)
        return name == self.hover

    def panel(self, x, y, w, h, icon, name):
        self.rect(x, y, w, h, 12, CARD, EDGE)
        self.line(x+1, y+54, x+w-1, y+54, DIV)
        self.icon(icon, x+29, y+27, 20, SOFT)
        self.label(x+50, y+27, name, 17, TEXT, 600, track=-.35)
        return y+27

    def small(self, icon, x, y, target, tip=''):
        active = self.hit(target, x-16, y-16, 32, 32, tip)
        if active:
            self.rect(x-16, y-16, 32, 32, 6, '#30393f')
        self.icon(icon, x, y, 18, TEXT if active else SOFT, 1.85)

    def expand(self, x, y, target):
        self.small('shrink' if self.a.full else 'expand', x, y, 'expand_'+target,
                   'Return to overview' if self.a.full else 'Expand '+target)

    def button(self, x, y, w, h, key, text, icon='', tail='', tone='', dot=None,
               tip='', enabled=True):
        over = enabled and self.hit(key, x, y, w, h, tip)
        face, edge, color = ('#30383f' if over else '#21272d', '#4b5961' if over else '#353e46', TEXT)
        if tone == 'primary':
            face, edge, color = ('#d1fc9c' if over else LIME, None, '#142012')
        elif tone == 'red':
            face, edge, color = ('#542e30' if over else '#372326', '#693638', RED)
        if not enabled:
            face, edge, color = '#1f2429', DIV, '#707b84'
        self.rect(x, y, w, h, 7, face, edge)
        advance = font(13, 600, False, 0)[1].horizontalAdvance(text)
        left = x+(w-advance-22*bool(icon)-16*bool(dot)-21*bool(tail))/2
        if icon:
            self.icon(icon, left+8, y+h/2, 16, color, 1.9)
            left += 22
        if dot:
            self.circle(left+4, y+h/2, 3.5, dot)
            left += 16
        self.label(left, y+h/2, text, 13, color, 600)
        if tail:
            self.icon(tail, left+advance+14, y+h/2, 14, SOFT, 2)

    def status(self, x, y, name, c):
        advance = self.label(x, y, name, 13, c, 600, 'right')
        self.dot(x-advance-12, y, c, 3.2)

    def draw(self):
        a = self.a
        a.zones = {}
        self.rect(0, 0, WIDTH, self.H, 0, BG)
        self.header()
        if a.full:
            panel = self.camera_panel if a.full == 'camera' else self.map_panel
            panel(20, 92, WIDTH-40, self.H-155)
        elif a.tab == 'Drive':
            self.dashboard()
        elif a.tab == 'Missions':
            self.missions()
        elif a.tab == 'Session':
            self.session()
        self.footer()
        if a.popup:
            self.popup()
        if a.focus_id in a.zones:
            r = a.zones[a.focus_id][0].adjusted(-2, -2, 2, 2)
            self.rect(r.x(), r.y(), r.width(), r.height(), 8, None, BLUE, 1.5)

    def preview_badge(self):
        self.icon('flask', 1235, 36, 18, AMBER, 2)
        self.label(1255, 36, 'Offline simulation', 15, AMBER, 600)

    def header(self):
        a, r = self.a, self.r
        self.rect(0, 0, WIDTH, 72, 0, TOP)
        self.line(0, 71.5, WIDTH, 71.5, EDGE)
        # Stacked contour mark
        self.poly([(22, 28), (41, 18), (60, 28), (41, 38)], LIME)
        self.poly([(34, 28), (41, 24), (48, 28), (41, 32)], TOP)
        for y in (36, 44):
            self.path([(24, y), (41, y+9), (58, y)], LIME, 3.4)
        self.label(72, 36, 'UGV02', 25, '#f6f8fa', 800, track=-1.05)
        self.line(193, 20, 193, 52, EDGE)
        for x, w, icon, title in ((220, 97, 'drive', 'Drive'), (335, 123, 'route', 'Missions'),
                                  (477, 110, 'terminal', 'Session'), (605, 132, 'cube', 'Hardware')):
            active = a.tab == title
            over = self.hit(title, x-5, 6, w+10, 65)
            c = LIME if active else (TEXT if over else SOFT)
            self.icon(icon, x+17, 36, 19, c, 1.95)
            self.label(x+36, 36, title, 15, c, 600, track=-.15)
            if active:
                self.rect(x, 69, w, 3, 1, LIME)
        if a.editing or a.hardware_open:
            self.preview_badge()
            return
        self.button(787, 18, 150, 36, 'connect_live', 'Live monitor', 'wifi',
                    tip='Connect to the rover in read-only mode')
        self.rect(954, 21, 121, 30, 15, '#322a1e', '#4a3a23')
        self.icon('flask', 973, 36, 16, AMBER, 2)
        self.label(988, 36, 'Simulation', 13, AMBER, 600)
        self.hit('sim_info', 954, 21, 121, 30, 'About the simulation')
        self.icon('watch', 1104, 36, 18, SOFT)
        self.label(1121, 36, elapsed(r.seconds), 15, TEXT, 500, mono=True)
        self.line(1217, 20, 1217, 52, EDGE)
        if r.latched:
            self.button(1239, 15, 181, 42, 'resume', 'Resume controls', 'play', tone='primary')
        else:
            over = self.hit('stop', 1239, 15, 181, 42, 'Stop simulated motion and lock controls')
            self.rect(1239, 15, 181, 42, 8, '#ff8883' if over else '#ff706d')
            self.rect(1254, 30, 12, 12, 2, '#341416')
            self.label(1275, 36, 'Stop motion', 14, '#281214', 700, track=-.25)
            self.rect(1364, 25, 45, 22, 4, '#e05d5a', '#bd4f4e')
            self.label(1386.5, 36, 'Space', 11, '#301416', 600, 'center')

    def dashboard(self):
        top = 459 + (self.H-900)*.5
        bottom = 92+top+16
        h = self.H - 63 - bottom
        self.camera_panel(20, 92, 540, top)
        self.map_panel(576, 92, 460, top)
        self.drive_panel(1052, 92, 368, top)
        self.proximity(20, bottom, 540, h)
        self.power(576, bottom, 460, h)
        self.health(1052, bottom, 368, h)
        if not self.r.running:
            for x, w in ((20, 540), (576, 460)):
                self.rect(x+1, bottom+55, w-2, h-56, 11, alpha(RECESS, 242))
                self.label(x+w/2, bottom+h/2+26, 'No simulated ROS data', 16, SOFT, 500, 'center')
        elif self.r.observing:
            for x, w in ((20, 540), (576, 460), (1052, 368)):
                self.rect(x+1, bottom+1, w-2, h-2, 11, alpha(BG, 150))
                self.rect(x+w/2-70, bottom+h/2-16, 140, 32, 6, TOP, MID)
                self.label(x+w/2, bottom+h/2, 'Simulated data', 14, AMBER, 600, 'center')

    def power(self, x, y, w, h):
        cy = self.panel(x, y, w, h, 'power', 'Power systems')
        self.label(x+w-20, cy, '3S Li-ion', 13, SOFT, 500, 'right')
        step = (h-54)/2
        brain_v = 10.48 if self.r.undervolt else 11.63
        for i, (name, device, v, c) in enumerate((('Chassis', 'ESP32', 11.95, LIME),
                                                  ('Brain', 'Pi 5', brain_v, BLUE))):
            b = y+54+step*(i+.5)
            pct = battery_pct(v)
            if i:
                self.line(x+20, b-step/2, x+w-20, b-step/2)
            self.icon('battery', x+30, b-23, 20, c)
            width = self.label(x+49, b-23, name, 15, TEXT, 600)
            self.label(x+58+width, b-23, device, 13, DIM, 500)
            self.label(x+w-20, b-23, f'{pct}%', 20, c, 600, 'right', True, -.7)
            # Use actual fractional fill for the last illuminated segment.
            n = 40
            for j in range(n):
                start = x+20+j*(w-38)/n
                width = (w-38)/n - 2.3
                self.rect(start, b-2, width, 9, 1.4, '#343c42')
                fill = min(1., max(0., n*pct/100-j))
                if fill:
                    self.rect(start, b-2, width*fill, 9, 1.4, c)
            self.label(x+20, b+25, f'{v:.2f} V', 14, SOFT, 500, mono=True)
            if i:
                amps = .842+.01*sin(self.t*.2)
                self.label(x+120, b+25, f'{amps:.3f} A', 14, SOFT, 500, mono=True)
                self.label(x+225, b+25, f'{v*amps:.2f} W', 14, SOFT, 500, mono=True)
                self.label(x+w-20, b+25, 'INA219', 12, DIM, 500, 'right')
            else:
                self.label(x+w-20, b+25, 'Drive motors', 13, DIM, 500, 'right')

    def health(self, x, y, w, h):
        cy = self.panel(x, y, w, h, 'pulse', 'Rover health')
        c = RED if self.r.undervolt else MINT
        self.status(x+w-45, cy, 'Low voltage' if self.r.undervolt else 'Nominal', c)
        self.small('right', x+w-23, cy, 'health_detail', 'View Pi health and launch details')
        self.line(x+20, y+54+(h-54)*.34, x+w-20, y+54+(h-54)*.34)
        cy = y+54+(h-54)*.17
        self.label(x+20, cy-12, 'CPU', 13, SOFT, 500)
        self.label(x+20, cy+11, f'{self.cpu(self.t):.0f}%', 20, TEXT, 600, mono=True, track=-.7)
        self.label(x+w-20, cy-12, 'Temperature', 13, SOFT, 500, 'right')
        self.label(x+w-20, cy+11, f'{self.temp:.1f} °C', 18, TEXT, 600, 'right', True, -.5)
        curve = [(x+93+i*3.5, cy+16-(self.cpu(self.t-84+2*i)-22)) for i in range(43)]
        self.poly([*curve, (curve[-1][0], cy+22), (curve[0][0], cy+22)],
                  grad(0, cy-19, 0, cy+22, alpha(MINT, 70), alpha(MINT, 0)))
        self.path(curve, MINT, 1.6)
        rows = (('5 V input', '4.68 V' if self.r.undervolt else '5.08 V'),
                ('Wi-Fi', f'{self.rssi} dBm'), ('RAM', '3.1 / 8 GB'), ('Disk', '21 / 58 GB'))
        for i, (title, val) in enumerate(rows):
            b = y+54+(h-54)*(.34+.66*(i+.5)/4)
            self.label(x+20, b, title, 14, SOFT)
            self.label(x+w-20, b, val, 14, RED if i == 0 and self.r.undervolt else TEXT, 500, 'right', True)
            if i == 1:
                for j in range(4):
                    self.rect(x+w-115+j*5, b+6-3*(j+1), 3.3, 3*(j+1), 1, MINT if j < 3 else MID)
            if i > 1:
                self.rect(x+105, b-2.5, 92, 5, 2.5, '#30393f')
                self.rect(x+105, b-2.5, 36 if i == 2 else 33, 5, 2.5, '#8399ac')

    def footer(self):
        a, r = self.a, self.r
        cy = self.H-21.5
        self.rect(0, self.H-43, WIDTH, 43, 0, TOP)
        self.line(0, self.H-43, WIDTH, self.H-43, EDGE)
        self.icon('wifi', 30, cy, 17, SOFT)
        self.label(47, cy, a.host, 13, SOFT, mono=True, limit=132)
        self.line(186, cy-8, 186, cy+8, MID)
        self.icon('cube', 214, cy, 16, SOFT)
        self.label(231, cy, 'ugv_brain', 13, SOFT, 500, mono=True)
        self.line(332, cy-8, 332, cy+8, MID)
        self.dot(358, cy, MINT if r.running else DIM, 3)
        self.label(371, cy, ('SLAM + Nav2' if r.slam else 'Core + LiDAR') if r.running else 'Stopped', 13, SOFT)
        self.line(478, cy-8, 478, cy+8, MID)
        self.label(500, cy, 'ROS 2 Jazzy', 13, SOFT)
        if r.observing:
            text, c = 'View only   /   All telemetry simulated', AMBER
        elif r.latched:
            text, c = 'Simulation stopped   /   Controls locked', RED
        elif not r.running:
            text, c = 'Start a demo in Session', AMBER
        elif r.undervolt:
            text, c = 'Simulated Pi under-voltage', RED
        elif r.front_block or r.rear_block:
            text, c = ('Front' if r.front_block else 'Rear') + ' obstacle detected', RED
        elif r.playing:
            text, c = 'Route preview   /   Manual controls locked', AMBER
        else:
            text, c = 'Manual control', SOFT
        self.label(1414, cy, text, 13, c, 500, 'right')
        self.icon('shield', 1400-font(13, 500, False, 0)[1].horizontalAdvance(text), cy, 16,
                  MINT if c == SOFT else c)

    def missions(self):
        a, r = self.a, self.r
        y, h = 92, self.H-155
        self.map_panel(20, y, 878, h, True)
        x, w = 914, 506
        cy = self.panel(x, y, w, h, 'route', 'Goals & missions')
        self.status(x+w-22, cy, 'Nav2 ready' if r.slam and r.running else 'Nav2 offline',
                    MINT if r.slam and r.running else DIM)
        x += 22
        w -= 44
        self.button(x, y+76, 220, 38, 'pick_goal', 'Map goal', 'flag',
                    tone='primary' if a.plan == 'goal' else '', enabled=r.running and r.slam and not (r.playing or r.observing))
        self.button(x+232, y+76, 230, 38, 'test_route', 'nav2_test.txt', 'route',
                    tone='primary' if a.plan == 'route' else '', enabled=r.running and r.slam and not (r.playing or r.observing))
        if not (r.slam and r.running) or r.observing:
            self.icon('map', x+w/2, y+h*.43, 42, DIM)
            self.label(x+w/2, y+h*.43+52, 'Camera is in view-only mode' if r.observing
                       else 'A SLAM session is required', 18, TEXT, 600, 'center')
            if r.observing:
                self.button(x+146, y+h*.43+84, 170, 38, 'cam_sample', 'Use sample', 'camera')
            else:
                self.button(x+146, y+h*.43+84, 170, 38, 'go_session', 'Open Session', 'terminal')
        elif not r.path:
            self.icon('target', x+w/2, y+h*.42, 42, LIME)
            self.label(x+w/2, y+h*.42+54, 'Place a goal on the map', 19, TEXT, 600, 'center')
            self.label(x+w/2, y+h*.42+86, 'Choose an open spot, or load nav2_test.txt above.', 14, SOFT, 500, 'center')
        else:
            self.tag(x, y+154, 'WAYPOINTS' if len(r.path) > 1 else 'GOAL')
            self.label(x+w, y+154, 'Map frame   /   metres', 13, SOFT, 500, 'right')
            for i, (gx, gy) in enumerate(r.path):
                sy = y+195+min(57, (h-379)/6)*i
                done, active = i < r.step, i == r.step and r.playing
                self.circle(x+13, sy, 12, MINT if done else (LIME if active else AMBER))
                self.label(x+13, sy, str(i+1), 13, BG, 700, 'center')
                self.label(x+57, sy, f'X  {gx:+.2f}', 15, TEXT, 500, mono=True)
                self.label(x+188, sy, f'Y  {gy:+.2f}', 15, TEXT, 500, mono=True)
                self.label(x+w, sy, 'Reached' if done else ('In progress' if active else 'Pending'),
                           13, MINT if done else (LIME if active else SOFT), 500, 'right')
                self.line(x, sy+21, x+w, sy+21)
        sy = y+h
        hint = (a.notice or ('View only. Return to the sample camera to preview.' if r.observing else
                'Select Resume controls to continue.' if r.latched else
                r.log[-1][2] if r.log[-1][1] == 'Missions' else ''))
        self.label(x, sy-148, hint, 14, AMBER, 500, limit=w)
        self.line(x, sy-121, x+w, sy-121)
        self.label(x, sy-96, 'Straight-line simulation only. No goals are sent to Nav2.', 13, SOFT)
        if r.playing:
            self.button(x, sy-67, w, 44, 'abort', 'Cancel preview', 'cross', tone='red')
        else:
            self.button(x, sy-67, 124, 44, 'clear_path', 'Clear', enabled=bool(r.path))
            self.button(x+136, sy-67, w-136, 44, 'preview', 'Preview route', 'play', tone='primary',
                        enabled=r.manual and bool(r.path) and r.slam)

    def session(self):
        a, r = self.a, self.r
        x, y = 20, 92
        self.panel(x, y, 441, 383, 'cube', 'Session controls')
        self.status(x+421, y+27, 'Running' if r.running else 'Stopped', MINT if r.running else DIM)
        self.tag(x+20, y+86, 'LAUNCH MODE')
        self.button(x+20, y+107, 195, 39, 'slam', 'SLAM + Nav2', 'map',
                    tone='primary' if r.slam else '')
        self.button(x+226, y+107, 195, 39, 'core', 'Core + LiDAR', 'radar',
                    tone='primary' if not r.slam else '')
        launch = 'ugv_slam_launch.py' if r.slam else 'ugv_core_lidar.launch.py'
        self.label(x+20, y+175, launch, 14, TEXT, 500, mono=True)
        self.label(x+20, y+203, 'ugv_brain   /   ROS 2 Jazzy   /   domain 0', 14, SOFT)
        self.line(x+20, y+232, x+421, y+232)
        self.button(x+20, y+255, 195, 40, 'preflight', 'Pre-flight check', 'shield')
        self.button(x+226, y+255, 195, 40, 'run', 'Stop session' if r.running else 'Start session',
                    'cross' if r.running else 'play', tone='red' if r.running else 'primary')
        self.label(x+20, y+328, 'Simulated launch and checks only.', 14, SOFT)
        self.label(x+20, y+351, 'No SSH, Docker or ROS commands run.', 14, SOFT)
        x = 477
        self.panel(x, y, 520, 383, 'chip', 'Raspberry Pi 5')
        self.status(x+498, y+27, 'Under-voltage' if r.undervolt else 'Nominal',
                    RED if r.undervolt else MINT)
        details = (('Power flags', '0x50005  /  active' if r.undervolt else '0x0  /  clear'),
                   ('5 V input', '4.68 V' if r.undervolt else '5.08 V'),
                   ('CPU & clock', f'{self.temp:.1f} °C   /   {1500 if r.undervolt else 2400} MHz'),
                   ('Load average', '1.46   1.27   1.09'),
                   ('Wi-Fi · wlan1', f'{self.rssi} dBm   /   72.2 Mb/s'),
                   ('IPv4', '192.0.2.16'),
                   ('Clock sync', '+0.3 ms   /   chrony'),
                   ('Disk & RAM used', '21 / 58 GB   ·   3.1 / 8 GB'),
                   ('Host uptime', elapsed(r.seconds+1326)))
        for i, (label, val) in enumerate(details):
            cy = y+78+i*35
            self.label(x+20, cy, label, 14, SOFT)
            self.label(x+500, cy, val, 14, RED if i < 2 and r.undervolt else TEXT, 500, 'right', True)
        x = 1013
        self.panel(x, y, 407, 383, 'flask', 'Simulation')
        self.label(x+20, y+86, 'Try a change in the Drive dashboard.', 14, SOFT)
        for i, (key, label, state) in enumerate((('obstacle', 'Front sonar obstruction', r.obstacle),
                                                ('low_power', 'Pi under-voltage', r.undervolt))):
            cy = y+137+i*60
            if self.hit(key, x+10, cy-25, 387, 50):
                self.rect(x+10, cy-25, 387, 50, 7, '#262e35')
            self.label(x+20, cy, label, 15, TEXT)
            self.rect(x+343, cy-12, 43, 24, 12, LIME if state else MID)
            self.circle(x+(374 if state else 355), cy, 9, BG if state else TEXT)
        self.line(x+20, y+232, x+387, y+232)
        self.button(x+20, y+255, 367, 40, 'reset', 'Reset demo', 'replay')
        self.label(x+20, y+328, 'Reset restores the sample pose, power,', 14, SOFT)
        self.label(x+20, y+351, 'camera and session log.', 14, SOFT)
        x, y, w, h = 20, 491, 1400, self.H-554
        cy = self.panel(x, y, w, h, 'terminal', 'Session log')
        visible = int((h-68)//31)
        a.max_scroll = max(0, len(r.log)-visible)
        a.log_offset = min(a.log_offset, a.max_scroll)
        self.hit('logs', x+1, y+54, w-2, h-55, 'Scroll for earlier entries')
        self.label(x+w-138, cy, 'Latest first', 13, SOFT, 500, 'right')
        self.small('arrow', x+w-100, cy, 'logs_up', 'Newer entries')
        self.small('down', x+w-62, cy, 'logs_down', 'Older entries')
        self.small('replay', x+w-25, cy, 'logs_now', 'Show latest')
        for i, (timestamp, source, msg) in enumerate(r.log[::-1][a.log_offset: a.log_offset+visible]):
            ly = y+78+i*31
            self.label(x+22, ly, timestamp, 14, DIM, mono=True)
            self.label(x+143, ly, source, 14, AMBER if source == 'Warning' else BLUE, 600)
            self.label(x+298, ly, msg, 14, TEXT, mono=True, limit=1040)

    def popup(self):
        a = self.a
        name = a.popup
        prev = a.zones
        self.hover = a.hover
        a.zones = {'dismiss': (QRectF(0, 0, WIDTH, self.H), ''), 'stop': prev.get('stop', (QRectF(), ''))}
        if name in ('source', 'layers') and name in prev:
            p = prev[name][0]
            x, y = p.right()-247, p.bottom()+9
            items = ([('cam_sample', 'Sample frame', a.camera.state == 'sample'),
                      ('cam_live', 'Live RTSP · View only', a.camera.state == 'live')] if name == 'source'
                     else [('layer_'+k, k, v) for k, v in a.layers.items()])
            self.rect(x-3, y-1, 253, 44*len(items)+20, 12, alpha(BG, 92))
            self.rect(x, y, 247, 44*len(items)+14, 9, '#20272e', '#444d55')
            for i, (key, txt, yes) in enumerate(items):
                cy = y+29+44*i
                if self.hit(key, x+6, cy-20, 235, 40):
                    self.rect(x+6, cy-20, 235, 40, 7, '#333d44')
                self.label(x+17, cy, txt, 14, TEXT, 500)
                if yes:
                    self.icon('check', x+220, cy, 17, LIME, 2.1)
        else:
            self.rect(0, 72, WIDTH, self.H-72, 0, alpha('#05070a', 175))
            h = 468 if name in ('keys', 'details') else 295
            x, y = (WIDTH-530)/2, (self.H-h)/2
            icon, title = {'keys': ('keys', 'Manual controls'), 'details': ('radar', 'Sensor details'),
                           'sim_info': ('flask', 'About this simulation')}[name]
            self.panel(x, y, 530, h, icon, title)
            self.hit('modal', x, y, 530, h)
            self.small('cross', x+500, y+27, 'dismiss_x', 'Close')
            if name == 'details':
                r = self.r
                scale = r.hardware.dist_scale
                rows = (('Magnetic heading', f'{(r.yaw_deg + 5.2) % 360:.1f}°', TEXT),
                        ('Map yaw', f'{r.yaw_deg:.1f}°' if r.slam else 'Unavailable', TEXT),
                        ('Map Z', '+0.00 m' if r.slam else 'Unavailable', TEXT),
                        ('Wheel counts · left / right', f'{r.left_m/scale:.0f}   /   {r.right_m/scale:.0f}', TEXT),
                        ('LiDAR · front / rear', f'{r.ranges[0]:.2f} m   /   {r.ranges[2]:.2f} m', TEXT),
                        ('LiDAR · left / right', f'{r.ranges[1]:.2f} m   /   {r.ranges[3]:.2f} m', TEXT),
                        ('Sonar · left / right', f'{r.sonar[0]:.2f} m   /   {r.sonar[1]:.2f} m', TEXT),
                        ('Front motion', 'Blocked' if r.front_block else 'Clear', RED if r.front_block else MINT),
                        ('Rear motion', 'Blocked' if r.rear_block else 'Clear', RED if r.rear_block else MINT))
                for i, (label, value, c) in enumerate(rows):
                    cy = y+84+i*35
                    self.label(x+22, cy, label, 14, SOFT)
                    self.label(x+508, cy, value, 15, c, 500, 'right', True)
                self.line(x+22, y+389, x+508, y+389)
                self.label(x+22, y+413, 'Simulated thresholds', 13, SOFT)
                self.label(x+22, y+439, f'LiDAR F/R {r.stops.lidar_front:g} / {r.stops.lidar_rear:g} m'
                           f'    Sonar {r.stops.sonar:g} m', 15, TEXT, 500, mono=True)
            elif name == 'keys':
                self.label(x+22, y+83, 'Hold a key or drag the stick. Release to centre.', 15, SOFT)
                for i, (key, (text, lin, ang)) in enumerate(controls(self.r.hardware).items()):
                    cy = y+126+i*41
                    self.rect(x+22, cy-14, 30, 28, 6, '#303941', MID)
                    self.label(x+37, cy, key, 15, LIME, 600, 'center', True)
                    self.label(x+70, cy, text, 14, TEXT)
                    self.label(x+195, cy, f'{lin:+.2f} m/s', 14, SOFT, mono=True)
                    self.label(x+342, cy, f'{ang:+.2f} rad/s', 14, SOFT, mono=True)
                self.line(x+22, y+361, x+508, y+361)
                self.label(x+22, y+389, 'Q and E request a pivot with the inner wheel stopped.', 14, SOFT)
                self.label(x+22, y+418, 'Space stops and locks the demo. Esc cancels the current', 14, SOFT)
                self.label(x+22, y+441, 'action. The console cannot move the real rover.', 14, SOFT)
            else:
                for i, line in enumerate(('Controls, maps, launch state and telemetry are simulated.',
                                          'The front camera starts with a generated still image.',
                                          'Choosing Live RTSP opens a read-only connection to',
                                          f'{a.host}:8554/cam and disables simulated driving.',
                                          'No commands are sent to the rover.')):
                    self.label(x+22, y+88+i*29, line, 15, SOFT, limit=485)
                self.button(x+22, y+232, 185, 40, 'go_session', 'Session controls', 'terminal')
