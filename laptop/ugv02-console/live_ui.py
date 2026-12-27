"""Live data, with optional manual controls only in a guarded drive session."""
from math import ceil, cos, degrees, hypot, sin
from types import SimpleNamespace
from PyQt6.QtGui import QColor, QImage, QPainter, QPolygonF

from ui import View, WIDTH
from gui_config import GUI
from model import battery_pct, elapsed, lidar_near, reported_stops, reported_protection
from paint import (Ink, BG, TOP, CARD, RECESS, EDGE, DIV, MID, TEXT, SOFT, DIM, LIME, MINT,
                   BLUE, AMBER, RED, alpha, grad, point, pen, Pt, Rect)

DASH = '—'
SLOW_POSE_MS = GUI.pose_warning_ms  # Advisory display only, independent of drive timeouts.
SUGGESTION = '#d5b6ff'


def fmt(v, unit='', spec='.2f'):
    return format(v, spec)+unit if v is not None else DASH


def yaw_label(p):
    return f'{degrees(p[2])%360:.1f}°' if p else DASH


def storage(pair):
    return f'{pair[0]:.1f} / {pair[1]:.1f} GiB' if pair else DASH


class LiveView(View):
    def __init__(self, painter, a):
        Ink.__init__(self, painter)
        self.a, self.f, self.H, self.hover = a, a.live, a.vh, a.hover
        get = self.f.get
        self.host = get('host', {})
        self.pack = get('telemetry', {})
        self.pose, self.ekf, self.wheel = get('pose'), get('ekf'), get('wheel')
        self.slam = get('slam', {})
        self.odom = self.ekf or self.wheel
        self.net = next((i for i in self.host.get('net', []) if i[2] < 0),
                        next(iter(self.host.get('net', [])), None))
        self.signal = f'{self.net[2]} dBm' if self.net and self.net[2] < 0 else DASH
        self.r = SimpleNamespace(ranges=[get(n) for n in ('front','left','rear','right')],
                                 sonar=[get('sonar_left'),get('sonar_right')],
                                 stops=reported_stops(get('drive_state')),
                                 protection=reported_protection(get('drive_state')),
                                 front_block=False, rear_block=False)
        self.grid, self.scan = get('grid'), get('scan')
        self.online = bool(self.pack and self.host and self.scan and not a.camera.issue)
        self.graph = get('graph', [])

    def cached(self, name, box, state, draw):
        """Keep one rendered panel and its matching click targets per instrument."""
        a = self.a
        scale = a.scale * a.devicePixelRatioF()
        key = (scale, box, state)
        old, hover, image, zones = a.panels.get(name, (None, None, None, {}))
        x, y, w, h = box
        if old != key or (hover != self.hover and (hover in zones or self.hover in zones)):
            # Include the antialiased border. Draw in the usual dashboard coordinates.
            image = QImage(ceil((w+4)*scale), ceil((h+4)*scale), QImage.Format.Format_RGB32)
            image.setDevicePixelRatio(scale)
            image.fill(QColor(BG))
            parent, targets = self.p, a.zones
            self.p, a.zones = QPainter(image), {}
            try:
                self.p.setRenderHints(parent.renderHints())
                self.p.translate(2-x, 2-y)
                draw(*box)
                zones = a.zones
            finally:
                self.p.end()
                self.p, a.zones = parent, targets
            a.panels[name] = (key, self.hover, image, zones)
        self.p.drawImage(Pt(x-2, y-2), image)
        a.zones.update(zones)

    def draw_camera(self):
        a = self.a
        box = (20, 92, WIDTH-40, self.H-155) if a.full else (20, 92, 540, 459+(self.H-900)*.5)
        bounds = self.p.worldTransform().mapRect(Rect(*box)).toAlignedRect()
        a.camera_rect = bounds.adjusted(-2, -2, 2, 2)
        # A partial repaint keeps every other panel's controls intact.
        a.zones.pop('cam_live', None)
        self.camera_panel(*box)

    def draw(self):
        a = self.a
        a.zones = {}
        self.rect(0, 0, WIDTH, self.H, 0, BG)
        self.header()
        if a.full == 'camera':
            self.draw_camera()
        elif a.full == 'map':
            self.draw_map((20, 92, WIDTH-40, self.H-155))
        elif a.live_view == 'Monitor':
            top = 459 + (self.H-900)*.5
            bottom = 108+top
            h = self.H-63-bottom
            self.draw_camera()
            self.draw_map((576, 92, 460, top))
            if a.controller:
                c = a.controller
                self.stick_reason = c.inhibit()
                state = (c.armed, c.pending, c.key, c.problem, self.stick_reason, c.state.get('forward'))
                self.cached('stick', (1052, 92, 368, top), state, self.control_stick)
                self.measured_motion(1052, 92, 368, top)
            else:
                self.cached('motion', (1052, 92, 368, top), (self.pose, self.ekf, self.wheel), self.motion)
            r = self.r
            near = (r.ranges, r.sonar, r.stops, r.protection, self.near_status())
            self.cached('near', (20, bottom, 540, h), near, self.proximity)
            power = (self.pack.get('v'), self.host.get('brain'), r.protection)
            self.cached('power', (576, bottom, 460, h), power, self.power)
            self.cached('health', (1052, bottom, 368, h),
                        (self.host, tuple(self.f.history)), self.health)
        elif a.live_view == 'Sensors':
            self.sensors()
        else:
            self.session()
        self.footer()
        self.draw_focus()

    def draw_focus(self):
        a = self.a
        if a.focus_id in a.zones:
            b = a.zones[a.focus_id][0].adjusted(-2, -2, 2, 2)
            self.rect(b.x(), b.y(), b.width(), b.height(), 8, None, BLUE, 1.5)

    def header(self):
        self.rect(0, 0, WIDTH, 72, 0, TOP)
        self.line(0, 71.5, WIDTH, 71.5, EDGE)
        self.poly([(22,28),(41,18),(60,28),(41,38)], LIME)
        self.poly([(34,28),(41,24),(48,28),(41,32)], TOP)
        for y in (36,44):
            self.path([(24,y),(41,y+9),(58,y)], LIME, 3.4)
        self.label(72, 36, 'UGV02', 25, '#f6f8fa', 800, track=-1.05)
        self.line(193, 20, 193, 52, EDGE)
        tabs = ((220,118,'camera','Monitor'), (358,115,'radar','Sensors'), (493,110,'terminal','Session'),
                (624,128,'cube','Hardware'))
        if self.a.controller or self.a.mission_link:
            tabs = ((200,104,'camera','Monitor'), (315,108,'route','Missions'),
                    (434,101,'radar','Sensors'), (546,100,'terminal','Session'),
                    (658,127,'cube','Hardware'))
        for x, w, icon, name in tabs:
            active = self.a.live_view == name
            over = self.hit(name,x-5,6,w+10,65)
            c = LIME if active else (TEXT if over else SOFT)
            self.icon(icon,x+17,36,19,c)
            self.label(x+36,36,name,15,c,600)
            if active:
                self.rect(x,69,w,3,1,LIME)
        ctrl = self.a.controller
        if ctrl:
            self.button(802,18,133,36,'disconnect','Disconnect','cross',
                        tip='Return to the offline demo. The rover session stays on.')
            state, color = ('Drive armed', LIME) if ctrl.armed else ('Drive locked', SOFT)
            if ctrl.armed and ctrl.inhibit():
                state, color = 'Armed · paused', AMBER
            self.icon('shield', 952, 36, 18, color)
            self.label(968,36,state,14,color,600)
        elif self.a.mission_link:
            self.button(802,18,133,36,'disconnect','Disconnect','cross')
            self.icon('route',960,36,18,MINT)
            status = self.a.mission_link.status
            label = 'Switching' if status.get('switching') else 'Mission' if status else 'Connecting'
            self.label(976,36,label,14,MINT,600)
        else:
            self.icon('shield',856,36,18,SOFT)
            self.label(873,36,'Read only',14,SOFT,600)
        if self.a.hardware_open:
            self.label(1415,36, 'Hardware profiles' if self.a.mission_link else 'View profiles',14,SOFT,600,'right')
            return
        if self.a.editing:
            if self.a.mission_link:
                caption = ('Live mission' if self.a.mission_link.active else
                           'Local preview   /   Live controls below')
                self.label(1415,36,caption,14,AMBER,600,'right')
            else:
                self.preview_badge()
            return
        up = self.online
        text = 'Live' if up else 'Linking' if self.f.seconds < 9 else 'Partial' if self.host or self.pack or self.a.camera.state=='live' else 'Offline'
        col = MINT if up else AMBER
        if self.a.mission_link or ctrl:
            self.label(1104,36,text,13,col,600,'center')
            self.label(1140,36,elapsed(self.f.seconds),14,TEXT,500,mono=True)
        else:
            self.rect(974, 21, 99, 30, 15, alpha(col, 18), alpha(col, 66))
            self.dot(995,36,col,3)
            self.label(1030,36,text,13,col,600,'center')
            self.icon('watch',1109,36,18,SOFT)
            self.label(1121,36,elapsed(self.f.seconds),15,TEXT,500,mono=True)
        if self.a.mission_link and not ctrl:
            return
        self.line(1217,20,1217,52,EDGE)
        if ctrl:
            over = self.hit('drive_stop',1239,15,181,42,'Stop without disarming. Space or Esc disarms.')
            self.rect(1239,15,181,42,8,'#ff8984' if over else '#ff706d')
            self.rect(1253,30,12,12,2,'#341416')
            self.label(1335,36,'Stop motion',15,'#281214',700,'center',track=-.25)
        else:
            self.button(1239,15,181,42,'disconnect','Disconnect','cross',
                        tip='Close the viewers and return to the demo. The rover launch continues.')

    def near_status(self):
        r, get = self.r, self.f.get
        front, rear = get('front_flags'), get('rear_flags')
        if (front and not front[1]) or (r.stops and any(
                v is not None and r.stops.sonar_blocked(v) for v in r.sonar)):
            return 'Front alert', RED
        if rear and not rear[1]:
            return 'Rear alert', RED
        names = ['Front', 'Left', 'Rear', 'Right']
        near = [(v, i) for i, v in enumerate(r.ranges) if lidar_near(r.stops, i, v)]
        if near:
            val, idx = min(near)
            return f'{names[idx]}  ·  {val:.2f} m', AMBER
        if not all(r.ranges+r.sonar) or not front or not rear:
            return 'Incomplete', AMBER
        if r.protection and max(r.sonar) >= r.protection.sonar_warning:
            return 'Sonar at limit', AMBER
        return 'Ranges received', MINT

    def power_state(self):
        flags = self.host.get('flags')
        if flags is None:
            return 'Unknown', DIM
        if flags & 0x8:
            return 'Thermal limit', RED
        if flags & 1:
            return 'Low voltage', RED
        if flags & 0x6:
            return 'Throttled', RED
        if flags:
            return 'Past flags', AMBER
        return 'Power OK', MINT

    def power(self, x, y, w, h):
        cy = self.panel(x, y, w, h, 'power', 'Power systems')
        self.label(x+w-20, cy, '3S estimate', 13, SOFT, 500, 'right')
        brain = self.host.get('brain')
        rows = [('Chassis', 'ESP32', self.pack.get('v'), LIME),
                ('Brain','Pi 5',brain[0] if brain else None, BLUE)]
        step = (h-54)/2
        for i, (name, source, v, c) in enumerate(rows):
            b = y+54+step*(i+.5)
            if i:
                self.line(x+20,b-step/2,x+w-20,b-step/2)
            pct = battery_pct(v, self.r.protection) if v is not None and self.r.protection else None
            if pct is None or pct < GUI.battery_warning_pct:
                c = DIM if pct is None else RED
            self.icon('battery',x+30,b-23,20,c)
            width = self.label(x+49,b-23,name,15,TEXT,600)
            self.label(x+58+width,b-23,source,13,DIM)
            self.label(x+w-20,b-23,DASH if pct is None else f'{pct}%',20,c,600,'right',True,-.7)
            for j in range(40):
                sx = x+20+j*(w-38)/40
                width = (w-38)/40-2.3
                self.rect(sx,b-2,width,9,1.4,'#343c42')
                fill = min(1., max(0., .4*(pct or 0)-j))
                if fill:
                    self.rect(sx,b-2,width*fill,9,1.4,c)
            self.label(x+20,b+25,fmt(v,' V'),14,SOFT,500,mono=True)
            if i and brain:
                self.label(x+112,b+25,fmt(brain[1],' A','+.3f'),14,SOFT,500,mono=True)
                self.label(x+222,b+25,fmt(brain[2],' W','+.2f'),14,SOFT,500,mono=True)
                self.label(x+w-20,b+25,'INA219',12,DIM,500,'right')
            else:
                self.label(x+w-20,b+25,'Drive motors' if v is not None else 'Unavailable',13,DIM,500,'right')

    def health(self,x,y,w,h):
        cy = self.panel(x,y,w,h,'pulse','Rover health')
        self.status(x+w-45,cy,*self.power_state())
        self.small('right',x+w-23,cy,'health_detail','Raspberry Pi status')
        dev = self.host
        self.line(x+20,y+54+(h-54)*.34,x+w-20,y+54+(h-54)*.34)
        cy = y+54+(h-54)*.17
        self.label(x+20,cy-12,'CPU',13,SOFT)
        self.label(x+20,cy+11,fmt(dev.get('cpu'),'%','.0f'),20,TEXT,600,mono=True)
        self.label(x+w-20,cy-12,'Temperature',13,SOFT,500,'right')
        self.label(x+w-20,cy+11,fmt(dev.get('temp'),' °C','.1f'),18,TEXT,600,'right',True,-.5)
        history = list(self.f.history)
        if len(history)>1 and dev:
            curve = [(x+88+146*i/(len(history)-1), cy+14-36*min(1.,max(0.,v/100)))
                     for i,v in enumerate(history)]
            self.poly([*curve,(curve[-1][0],cy+19),(curve[0][0],cy+19)],
                      grad(0,cy-17,0,cy+19,alpha(MINT,70),alpha(MINT,0)))
            self.path(curve,MINT,1.6)
        rows = [('5 V input',fmt(dev.get('rail'),' V')),('Wi-Fi',self.signal),
                ('RAM',storage(dev.get('ram'))),('Disk',storage(dev.get('disk')))]
        for i,(name,val) in enumerate(rows):
            b = y+54+(h-54)*(.34+.66*(i+.5)/4)
            self.label(x+20,b,name,14,SOFT)
            self.label(x+w-20,b,val,14,RED if i==0 and (dev.get('flags') or 0)&1 else TEXT,500,'right',True)
            if i==1 and self.net and self.net[2]<0:
                for j in range(4):
                    self.rect(x+w-116+j*5,b+3-3*j,3.3,3*(j+1),1,MINT if self.net[2] >= -88+10*j else MID)
            if i>1 and dev.get(name.lower()):
                used, total = dev[name.lower()]
                self.rect(x+95,b-2.5,83,5,2.5,'#30393f')
                self.rect(x+95,b-2.5,max(2,83*used/total),5,2.5,'#8399ac')

    def control_stick(self,x,y,w,h):
        ctrl = self.a.controller
        cy = self.panel(x,y,w,h,'stick','Control stick')
        why = self.stick_reason
        if ctrl.armed:
            self.label(x+w-20,cy,'Space to disarm',13,SOFT,500,'right')
        else:
            self.button(x+w-127,cy-16,109,32,'arm_drive','Arming…' if ctrl.pending else 'Arm drive',
                        tone='primary', enabled=not why and not ctrl.pending,
                        tip='Enable hold-to-drive on the real rover')
        self.r.manual = ctrl.armed and not why
        self.r.key = ctrl.key
        self.r.blocked = False
        cx, cy = x+w/2, y+54+(h-54-110)/2
        radius = min(136.,(h-54-110)/2-11)
        self.stick(cx,cy,radius)
        if ctrl.armed and why:
            info, color = 'Paused · '+why, AMBER
        elif ctrl.armed:
            info = {'W':'Forward','S':'Reverse','A':'Arc left','D':'Arc right',
                    'Q':'Pivot left','E':'Pivot right'}.get(ctrl.key,'Hold a key or drag the stick')
            color = LIME
        else:
            speed = ctrl.state.get('forward')
            ready = (f'Arm to drive   ·   {speed:.2f} m/s straight'
                     if isinstance(speed, (int, float)) else 'Arm to drive')
            info = ctrl.problem or why or ready
            color = AMBER if why or ctrl.problem else SOFT
        self.label(cx,y+h-97,info,14,color,500,'center',limit=332)
        self.line(x+20,y+h-72,x+w-20,y+h-72)
        self.line(cx,y+h-58,cx,y+h-15)

    def measured_motion(self,x,y,w,h):
        for i,(label,unit) in enumerate((('Measured linear','m/s'),('Measured turn','rad/s'))):
            xx = x+22+i*w/2
            v = self.odom[3+i] if self.odom else None
            if v is not None and abs(v)<.005:
                v = 0.
            self.label(xx,y+h-50,label,13,SOFT)
            n = self.label(xx-1,y+h-24,fmt(v),22,TEXT,600,mono=True,track=-.9)
            self.label(xx+n+7,y+h-23,unit,13,SOFT)

    def motion(self,x,y,w,h):
        cy = self.panel(x,y,w,h,'pulse','Rover motion')
        self.status(x+w-20,cy,'Measured' if self.odom else 'Waiting',MINT if self.odom else DIM)
        cx, cy = x+w/2, y+54+(h-54-110)/2
        radius = min(124., (h-54-110)/2-12)
        p = self.pose or self.odom
        self.circle(cx,cy,radius,RECESS,MID)
        self.circle(cx,cy,radius*.74,'#171e21',DIV)
        for angle in range(0,360,5):
            outer, inner = radius-6, radius-(17 if angle%30==0 else 11)
            self.line(*point(cx,cy,inner,angle),*point(cx,cy,outer,angle),
                      SOFT if angle%30==0 else MID,1.4)
        if p:
            angle = -degrees(p[2])
            self.poly([point(cx,cy,radius-3,angle),point(cx,cy,radius-21,angle-5),
                       point(cx,cy,radius-21,angle+5)],LIME)
            self.circle(*point(cx,cy,radius-3,angle),3.5,LIME)
        self.tag(cx,cy-26,'MAP YAW' if self.pose else 'ODOM YAW',SOFT,'center')
        self.label(cx,cy+5,yaw_label(p),27,LIME if p else DIM,600,'center',True,-.9)
        self.label(cx,cy+38,'+X  =  0°',12,DIM,500,'center',True)
        src = 'EKF odometry' if self.ekf else 'Wheel odometry' if self.wheel else 'Waiting for odometry'
        self.label(cx,y+h-94,src,14,SOFT,500,'center')
        self.line(x+20,y+h-72,x+w-20,y+h-72)
        self.line(cx,y+h-58,cx,y+h-15)
        for i,(label,unit) in enumerate((('Linear','m/s'),('Angular','rad/s'))):
            xx = x+22+i*w/2
            val = self.odom[3+i] if self.odom else None
            if val is not None and abs(val)<.005:
                val = 0.
            self.label(xx,y+h-50,label,13,SOFT)
            n = self.label(xx-1,y+h-24,fmt(val),23,TEXT,600,mono=True,track=-.9)
            self.label(xx+n+7,y+h-23,unit,13,SOFT)

    def draw_map(self, box):
        a = self.a
        self.mapping, self.preview, self.explore_goal = self.f.overlay()
        frame = 'map' if self.grid or self.pose else 'odom' if self.odom else 'base_link'
        if a.live_frame != frame:
            a.live_center, a.live_frame = None, frame
            a.zoom = 1.
        if a.live_center is None:
            if self.grid:
                _, gw, gh, ox, oy, rot = self.grid
                a.live_center = (ox+(gw*cos(rot)-gh*sin(rot))/2, oy+(gw*sin(rot)+gh*cos(rot))/2)
            else:
                pos = self.pose or self.odom
                a.live_center = (pos[0], pos[1]) if pos else (0., 0.)
        state = (self.grid, self.scan, self.pose, self.odom and self.odom[:3],
                 self.mapping, self.f.show_frontiers, self.preview, self.explore_goal,
                 tuple(self.f.track), self.slam.get('queue_max'),
                 self.slam.get('pose_ms'), a.zoom, a.live_center, a.full)
        self.cached('map', box, state, self.live_map)

    def frontier_key(self, x, y):
        enabled, preview = self.f.show_frontiers, self.preview
        over = self.hit('frontiers', x, y, 122, 30,
                        'Hide mapping hints' if enabled else 'Show frontiers and suggested viewpoints')
        self.rect(x, y, 122, 30, 7, alpha(BG, 235), SOFT if over else MID)
        self.icon('layers', x+17, y+15, 16, AMBER if enabled else DIM)
        self.label(x+32, y+15, 'Frontiers' if enabled else 'Frontiers off', 13,
                   AMBER if enabled else SOFT, 600)
        if not enabled:
            return
        if self.explore_goal:
            gx, gy = self.explore_goal
            self.icon('target', x+145, y+15, 18, LIME)
            self.label(x+163, y+15, f'Active goal   {gx:+.2f}, {gy:+.2f} m', 13, TEXT, 500, limit=240)
        elif preview and preview.goals:
            gx, gy = preview.goals[0]
            detail = f'Suggested   {gx:+.2f}, {gy:+.2f} m'
            self.rect(x+128, y, 226, 30, 7, alpha(BG, 225))
            self.circle(x+145, y+15, 9, SUGGESTION)
            self.label(x+145, y+15, '1', 12, BG, 700, 'center')
            self.label(x+162, y+15, detail, 13, TEXT, 500, limit=185)
        else:
            detail = ('Waiting for pose' if not self.pose else 'Checking map…' if not preview else
                      preview.message or ('No suggestion' if preview.edges else 'No frontiers'))
            self.rect(x+128, y, 145, 30, 7, alpha(BG, 225))
            self.label(x+200, y+15, detail, 13, SOFT, 500, 'center')

    def live_map(self,x,y,w,h):
        a, f = self.a, self.f
        grid, scan = self.grid, self.scan
        frame = a.live_frame
        pos = self.pose if frame == 'map' else self.odom
        cy = self.panel(x,y,w,h,'map','SLAM map' if grid else 'LiDAR scan')
        self.expand(x+w-28,cy,'map')
        self.line(x+w-49,cy-10,x+w-49,cy+10,MID)
        visible = scan and scan[0]==frame
        detail = f'{len(scan[1])//2} hits' if visible else 'Waiting for scan'
        color = MINT if visible else DIM
        if frame == 'map' and self.slam.get('queue_max'):
            detail, color = f"Queue alert · {self.slam['queue_max']} scans", AMBER
        elif frame == 'map' and visible and self.slam.get('pose_ms') is not None:
            detail = f"Pose {self.slam['pose_ms']:.0f} ms  ·  {detail}"
            if self.slam['pose_ms'] >= SLOW_POSE_MS:
                color = AMBER
        self.status(x+w-66,cy,detail,color)
        mx,my,mw,mh = x+1,y+54,w-2,h-124
        if self.mapping:
            self.frontier_key(mx+10, my+6)
            my, mh = my+42, mh-42
        self.clip(mx,my,mw,mh)
        self.rect(mx,my,mw,mh,0,'#10161b')
        if grid:
            img, gw, gh, ox, oy, rot = grid
            bw, bh = abs(gw*cos(rot))+abs(gh*sin(rot)), abs(gh*cos(rot))+abs(gw*sin(rot))
        else:
            bw, bh = 9.,8.
        # Keep the default fit clear of the zoom buttons and the hint legend.
        usable = mw-42 if self.mapping else mw
        scale = min((usable-40)/max(bw,.1),(mh-24)/max(bh,.1))*a.zoom
        tx,ty = mx+usable/2-scale*a.live_center[0],my+mh/2+scale*a.live_center[1]
        a.map_transform = tx,ty,scale
        self.hit('map_body',mx,my,mw,mh,'Drag to pan  ·  Scroll to zoom')
        step = next((n for n in (.1,.2,.5,1,2,5,10,20,50,100,200,500) if n*scale >= 32), 1000)
        gap = max(20,step*scale)
        for i in range(int(mw/gap)+1):
            sx = mx+(tx-mx)%gap+i*gap
            self.line(sx,my,sx,my+mh,'#222d34',.7)
        for i in range(int(mh/gap)+1):
            sy = my+(ty-my)%gap+i*gap
            self.line(mx,sy,mx+mw,sy,'#222d34',.7)
        if grid:
            self.p.save()
            self.p.translate(tx,ty)
            self.p.scale(scale,-scale)
            self.p.translate(ox,oy)
            self.p.rotate(degrees(rot))
            self.p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform,False)
            self.p.drawImage(Rect(0,0,gw,gh),img)
            self.p.restore()
        if self.preview and self.preview.edges:
            self.p.save()
            self.p.translate(tx,ty)
            self.p.scale(scale,-scale)
            self.p.setPen(pen(AMBER, 3.6/scale))
            self.p.drawPoints(self.preview.edges)
            self.p.restore()
        if visible:
            points = scan[1]
            self.p.setPen(pen(MINT,2.4))
            self.p.drawPoints(QPolygonF([Pt(tx+points[i]*scale,ty-points[i+1]*scale) for i in range(0,len(points),2)]))
        if self.pose and len(f.track)>1:
            self.path([(tx+vx*scale,ty-vy*scale) for vx,vy in f.track],BLUE,2.2)
        if self.preview:
            for rank, (u, v) in reversed(list(enumerate(self.preview.goals, 1))):
                gx, gy = tx+u*scale, ty-v*scale
                self.circle(gx, gy, 11, SUGGESTION if rank == 1 else BG, BG if rank == 1 else SUGGESTION, 2)
                self.label(gx, gy, str(rank), 13, BG if rank == 1 else SUGGESTION, 700, 'center')
        if self.explore_goal:
            u, v = self.explore_goal
            gx, gy = tx+u*scale, ty-v*scale
            self.circle(gx, gy, 13, BG, LIME, 2)
            self.icon('target', gx, gy, 20, LIME)
        if pos:
            self.p.save()
            self.p.translate(tx+pos[0]*scale,ty-pos[1]*scale)
            self.p.rotate(90-degrees(pos[2]))
            self.circle(0,0,19,alpha(LIME,36),alpha(LIME,145))
            self.poly([(0,-15),(10,10),(0,6),(-10,10)],LIME,'#182718',1.8)
            self.p.restore()
        if not grid and not visible:
            self.label(mx+mw/2,my+mh*.27,'Waiting for scan or map',15,SOFT,500,'center')
        self.rect(mx+mw-48,my+mh-125,34,70,7,'#191f24',MID)
        self.small('plus',mx+mw-31,my+mh-107,'zoom_in','Zoom in')
        self.line(mx+mw-41,my+mh-90,mx+mw-21,my+mh-90,MID)
        self.small('minus',mx+mw-31,my+mh-73,'zoom_out','Zoom out')
        self.rect(mx+mw-48,my+mh-47,34,33,7,'#191f24',MID)
        self.small('target',mx+mw-31,my+mh-30,'centre','Fit map')
        if step*scale < mw-160:
            self.rect(mx+10,my+mh-35,74+step*scale,26,6,alpha(BG,214))
            self.path([(mx+20,my+mh-25),(mx+20,my+mh-19),(mx+20+step*scale,my+mh-19),
                       (mx+20+step*scale,my+mh-25)],TEXT,1.5)
            self.label(mx+28+step*scale,my+mh-22,f'{step} m',12,TEXT,600)
        self.endclip()
        base = my+mh
        self.line(x+1,base,x+w-1,base)
        for b,title,p in ((base+21,'MAP',self.pose),(base+48,'ODOM',self.odom)):
            self.tag(x+19,b,title,LIME if title=='MAP' else SOFT)
            for j,xx in enumerate((x+85,x+198)):
                self.label(xx,b,'XY'[j],13,DIM,600)
                self.label(xx+19,b,fmt(p[j],' m','+.2f') if p else DASH,14,TEXT,500,mono=True)
        self.line(x+w-135,base+13,x+w-135,base+56)
        delta = hypot(self.pose[0]-self.odom[0],self.pose[1]-self.odom[1]) if self.pose and self.odom else None
        for b,title,val in ((base+21,'Yaw',yaw_label(pos)),(base+48,'Offset',fmt(delta,' m'))):
            self.label(x+w-116,b,title,13,SOFT)
            self.label(x+w-18,b,val,14,TEXT,500,'right',True)

    def rows(self,x,y,w,h,title,icon,rows):
        self.panel(x,y,w,h,icon,title)
        step = (h-72)/len(rows)
        for i,(k,v,*color) in enumerate(rows):
            cy = y+62+step*(i+.5)
            self.label(x+21,cy,k,14,SOFT,500)
            self.label(x+w-21,cy,str(v),14,color[0] if color else TEXT,500,'right',True,limit=int(w*.55))
            if i<len(rows)-1 and step>41:
                self.line(x+21,cy+step/2,x+w-21,cy+step/2,DIV)

    def sensors(self):
        get = self.f.get
        imu, cmd = get('imu'), get('cmd')
        h = self.H-155
        stops = self.r.stops
        ranges = [(k,fmt(v,' m'),RED if lidar_near(stops, i, v) else TEXT)
                  for i,(k,v) in enumerate(zip(('Front','Left','Rear','Right'),self.r.ranges))]
        for side in ('left','right'):
            v = get('sonar_'+side)
            near = stops and v is not None and stops.sonar_blocked(v)
            ranges.append(('Sonar '+side,fmt(v,' m'),RED if near else TEXT))
        for d in ('front','rear'):
            fl = get(d+'_flags')
            ranges.append((d.title()+' flag',DASH if fl is None else 'Clear reported' if fl[1] else 'Block reported',
                           DIM if fl is None else SOFT if fl[1] else RED))
        self.rows(20,92,456,h-145,'Proximity & flags','radar',ranges)
        self.rect(20,92+h-129,456,129,12,CARD,EDGE)
        self.icon('warn',49,92+h-99,18,AMBER)
        state = get('drive_state') or {}
        self.label(68,92+h-99,'Rover drive controller',15,TEXT,600)
        lines = ('Source: ' + (state.get('source') or state.get('mode') or DASH),
                 'Status: ' + (state.get('reason') or ('Paused' if state.get('paused') else
                              'Active' if state.get('armed') else 'Idle' if state else DASH)),
                 'Pivots require front and rear clearance.')
        for i,txt in enumerate(lines):
            self.label(40,92+h-70+i*22,txt,13,SOFT)
        grid = get('grid')
        scan = get('scan')
        data = [('Map yaw',yaw_label(self.pose)),('Map Z',fmt(self.pose[3],' m') if self.pose else DASH),
                ('Magnetic heading',fmt(self.pack.get('heading'),'°','.1f')),
                ('Left encoder',self.pack.get('odl',DASH)),('Right encoder',self.pack.get('odr',DASH)),
                ('Left drive',self.pack.get('L',DASH)),('Right drive',self.pack.get('R',DASH)),
                ('IMU status',{True:'Healthy',False:'Fault',None:DASH}[get('imu_ok')]),
                ('Gyro Z',fmt(imu[0],' rad/s','.3f') if imu else DASH),
                ('Accel Z',fmt(imu[1],' m/s²') if imu else DASH),
                ('Scan points',len(scan[1])//2 if scan else DASH),
                ('Map size',f'{grid[1]:.1f} × {grid[2]:.1f} m' if grid else DASH)]
        self.rows(492,92,456,h,'Rover telemetry','pulse',data)
        self.freshness(964,92,456,h-192)
        self.rows(964,92+h-176,456,176,'Observed ROS request','drive',[
            ('Linear request',fmt(cmd[0],' m/s') if cmd else DASH),('Angular request',fmt(cmd[1],' rad/s') if cmd else DASH)])

    def freshness(self,x,y,w,h):
        keys = [('Host & batteries','host'),('Chassis','telemetry'),('LiDAR scan','scan'),
                ('Front sonar L','sonar_left'),('Front sonar R','sonar_right'),('IMU','imu'),
                ('Wheel odometry','wheel'),('EKF odometry','ekf'),('Map transform','pose'),('Occupancy grid','grid')]
        rows = [(k,self.f.age(v),MINT if self.f.get(v) is not None else AMBER) for k,v in keys]
        self.rows(x,y,w,h,'Age of latest reading','clock',rows)

    def slam_performance(self, x, y, w, h):
        s = self.slam.get
        warn = AMBER if s('queue_max') else TEXT
        delay_color = AMBER if (s('pose_peak_ms') or 0) >= SLOW_POSE_MS else warn
        self.rows(x,y,w,h,'SLAM performance','pulse',[
            ('LiDAR / pose rate', fmt(s('scan_hz'), '', '.1f')+' / '+fmt(s('pose_hz'), ' Hz', '.1f')),
            ('LiDAR delay', fmt(s('scan_ms'), ' ms', '.0f')),
            ('Pose delay / peak', fmt(s('pose_ms'), '', '.0f')+' / '+fmt(s('pose_peak_ms'), ' ms', '.0f'), delay_color),
            ('Since last pose', fmt(s('pose_gap_s'), ' s', '.1f')),
            ('Map interval', fmt(s('map_interval_s'), ' s')),
            ('Poses observed', fmt(s('poses'), '', ',.0f')),
            ('TF fallbacks / mapped', fmt(s('tf_fallbacks'), '', ',.0f')+' / '+fmt(s('map_projections'), '', ',.0f')),
            ('Queue warnings / peak', fmt(s('queue_warnings'), '', ',.0f')+' / '+fmt(s('queue_peak'), ' scans', '.0f'), warn)])
        log = self.f.slam_log
        if log.error or log.dropped:
            label, color = ('CSV error' if log.error else 'CSV gaps'), AMBER
        elif log.path and self.slam:
            label, color = 'CSV recording', MINT
        else:
            label, color = ('Waiting' if log.enabled else 'CSV off'), DIM
        self.status(x+w-21,y+27,label,color)

    def session(self):
        a,f,dev = self.a,self.f,self.host
        net = self.net
        self.panel(20,92,441,395,'wifi','Live connection')
        self.label(41,181,f.host,19,TEXT,600,mono=True,limit=382)
        self.label(41,215,'Manual session over SSH and RTSP' if a.controller else
                   'Mission session over SSH and RTSP' if a.mission_link else 'Read-only monitoring over SSH and RTSP',14,SOFT)
        for i,(label,key) in enumerate((('ROS 2 Jazzy','telemetry'),('Pi health','host'),('Camera','video'))):
            b = 260+34*i
            if key == 'video':
                cam = a.camera
                self.label(41,b,f'Camera · {cam.backend} {cam.transport.upper()}',14,SOFT)
                self.status(438,b,cam.status,self.camera_color())
                continue
            ok = f.get(key) is not None
            self.label(41,b,label,14,SOFT)
            self.status(438,b,'Receiving' if ok else 'Waiting',MINT if ok else AMBER)
        self.line(41,355,439,355)
        if a.mission_link:
            from map_ui import MODES, can_save
            slam = (f.get('drive_state') or {}).get('slam') or {}
            mode = MODES.get(slam.get('mode'), 'Waiting for map status')
            self.button(41,376,193,40,'reconnect','Reconnect feeds','replay')
            self.button(244,376,194,40,'save_map','Save map…','map',enabled=can_save(a))
            self.label(41,441,'  ·  '.join(filter(None, (mode, slam.get('name')))),14,TEXT,600,limit=395)
            hint = ('Fixed map. Disconnecting leaves the launch running.' if slam.get('mode') == 'localize'
                    else 'Park, disarm and pause any mission to save.')
            self.label(41,465,hint,14,SOFT)
        else:
            self.button(41,376,397,40,'reconnect','Reconnect feeds','replay')
            self.label(41,441,'Disconnecting leaves the rover launch running.',14,SOFT)
            self.label(41,465,'No velocity or goal commands are sent.',14,SOFT)
        flag = dev.get('flags')
        sync = dev.get('sync') or ''
        if ' seconds ' in sync:
            try:
                sync = f'{float(sync.split()[0])*1000:.2f} ms '+sync.split()[2]
            except (ValueError,IndexError):
                pass
        self.rows(477,92,520,395,'Raspberry Pi 5','chip',[
            ('Power flags',hex(flag) if flag is not None else DASH,self.power_state()[1]),
            ('5 V input',fmt(dev.get('rail'),' V')),('CPU clock',fmt(dev.get('clock'),' MHz','.0f')),
            ('Load average','  '.join(f'{v:.2f}' for v in dev['load']) if 'load' in dev else DASH),
            ('Interface',net[0] if net else DASH),('Signal',f'{self.signal}  /  {net[3]}' if net else DASH),
            ('IPv4',net[1] if net else DASH),('Clock sync',sync or DASH),
            ('Host uptime',elapsed(dev['uptime']) if 'uptime' in dev else DASH)])
        self.rows(1013,92,407,395,'ROS graph','cube',
                  [('ugv_brain',dev.get('docker',DASH)),('Launch',dev.get('launch',DASH))]+[
                  (k,'Detected' if k in self.graph else DASH, MINT if k in self.graph else DIM)
                  for k in ('ugv_serial_bridge','sllidar_node','virtual_bumper','laser_safety','ekf_filter_node',
                            'slam_toolbox','bt_navigator')])
        h = self.H-566
        self.slam_performance(1013,503,407,h)
        cy = self.panel(20,503,977,h,'terminal','Connection log')
        visible = int((h-68)//31)
        a.max_scroll = max(0,len(f.events)-visible)
        a.log_offset = min(a.log_offset,a.max_scroll)
        self.hit('logs',21,557,975,h-55,'Scroll for earlier entries')
        self.small('arrow',897,cy,'logs_up','Newer entries')
        self.small('down',935,cy,'logs_down','Older entries')
        self.small('replay',972,cy,'logs_now','Show latest')
        for i,(ts,group,text) in enumerate(list(f.events)[a.log_offset:a.log_offset+visible]):
            yy = 582+i*31
            self.label(42,yy,ts,14,DIM,mono=True)
            self.label(151,yy,group,14,BLUE,600)
            self.label(252,yy,text,14,TEXT,mono=True,limit=720)

    def footer(self):
        b = self.H-21.5
        self.rect(0,self.H-43,WIDTH,43,0,TOP)
        self.line(0,self.H-43,WIDTH,self.H-43,EDGE)
        self.icon('wifi',30,b,17,SOFT)
        self.label(47,b,self.a.host,13,SOFT,mono=True,limit=150)
        for x in (207,398,587):
            self.line(x,b-8,x,b+8,MID)
        for x, text, ok in ((230,'Chassis',bool(self.pack)),(421,'Pi host',bool(self.host)),
                           (610,'SLAM',bool(self.pose and self.f.get('grid')))):
            self.dot(x,b,MINT if ok else AMBER,3)
            self.label(x+13,b,text,13,SOFT)
            self.label(x+91,b,'Online' if ok else 'Waiting',13,MINT if ok else AMBER)
        if self.a.controller:
            self.label(1415,b,'Hold to move   /   Space or Esc to disarm',13,SOFT,500,'right')
        elif self.a.mission_link:
            self.label(1415,b,'Space or Esc to pause the mission',13,SOFT,500,'right')
        else:
            self.label(1415,b,'View only    /    No drive commands',13,SOFT,500,'right')
