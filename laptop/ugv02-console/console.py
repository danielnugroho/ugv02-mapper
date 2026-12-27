#!/usr/bin/env python3
"""UGV02 console. Simulation by default, --live to monitor, --drive for manual mode."""
import os
import sys
import math
import time
from pathlib import Path

from PyQt6.QtCore import QPointF, Qt, QEvent, QTimer
from PyQt6.QtGui import QImage, QPainter, QColor
from PyQt6.QtWidgets import QApplication, QWidget, QToolTip

from gui_config import GUI
from rover_config import PROTECTION
from model import Rover, PROFILES, NAV2_TEST, walkable
from hardware_profile import Library, ORIGINAL
from paint import BG
from video import Camera
from ui import View, WIDTH
from live import Feed
from live_ui import LiveView

CONTROL_MS = max(1, round(1000 / PROTECTION.control_rate_hz))
DASHBOARD_S = .16


class Console(QWidget):
    def __init__(self, host='ugv02.local'):
        super().__init__()
        self.setWindowTitle('UGV02   ·   Operator console   /   Simulation')
        self.setMinimumSize(960, 570)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.host = host
        self.slam_choice = None
        self.live = None
        self.live_view = 'Monitor'
        self.camera_retry = 0.
        self.live_center = None
        self.live_frame = None
        # Load from either a checkout or the self-contained .pyz archive.
        asset = Path(__file__).with_name('workshop.png')
        data = asset.read_bytes() if asset.is_file() else __loader__.get_data(str(asset))
        self.photo = QImage.fromData(data)
        self.panels = {}
        self.camera_rect = None
        self.camera = Camera(host, self)
        self.camera.changed.connect(self.camera_changed)
        self.controller = self.editor = self.mission_link = self.dock = None
        self.hardware = None
        self.live_profile = None
        config = Path(os.environ.get('XDG_CONFIG_HOME') or Path.home()/'.config')
        self.library = Library(config/'ugv02'/'hardware')
        try:
            offline = self.library.selected()
        except (ValueError, OSError):
            offline = ORIGINAL
        self.rover = Rover(hardware=offline)
        self.hits_reset()
        self.tab = 'Drive'
        self.plan, self.notice = 'goal', ''
        self.log_offset = self.max_scroll = 0
        self.full = self.popup = self.last_popup = ''
        self.layers = {'Grid': True, 'Laser hits': True, 'Track': True}
        self.zoom, self.center = 1., (1.15, 1.185)
        self.map_transform = self.stick = None
        self.last_tick = time.monotonic()
        self.last_refresh = 0
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.timer.start(CONTROL_MS)
        self.resize(1440, 900)

    def hits_reset(self):
        self.zones = {}
        self.hover = self.pressed = self.focus_id = self.input = ''
        self.pan = None

    def tick(self):
        now = time.monotonic()
        if self.live is not None:
            # Check and renew manual intent before viewer upkeep or scheduling a paint.
            gap = now - self.last_tick
            self.last_tick = now
            if self.controller:
                if self.controller.key and self.input == 'mouse' and not QApplication.mouseButtons() & Qt.MouseButton.LeftButton:
                    self.release_drive()
                    self.pressed = ''
                if self.controller.armed:
                    self.live.timing.control(gap)
                    if gap >= self.controller.link_timeout:
                        self.controller.hold('GUI delayed')
                self.controller.tick(now)
            if self.mission_link:
                self.mission_link.tick(now)
            self.live.tick(self.camera)
            if self.camera.state == 'failed':
                if not self.camera_retry:
                    self.camera_retry = now + 8
                    self.live.log('Camera', 'Stream unavailable. Retrying in 8 seconds.')
                elif now >= self.camera_retry:
                    self.camera_retry = 0.
                    self.camera.open()
            else:
                self.camera_retry = 0.
            # After a missed tick let queued input and I/O run first. Bound the
            # deferral even under sustained load. State transitions update directly.
            late = self.controller and self.controller.armed and gap*1000 >= 2*CONTROL_MS
            if now - self.last_refresh >= (2*DASHBOARD_S if late else DASHBOARD_S):
                self.last_refresh = now
                if self.dock:
                    self.dock.refresh()
                if self.hardware_open:
                    self.hardware.sync()
                self.update()
            return
        r = self.rover
        moving = bool(r.key or r.playing)
        r.advance(now - self.last_tick)
        self.last_tick = now
        if moving or int(r.seconds) != self.last_refresh:
            self.last_refresh = int(r.seconds)
            self.update()

    @property
    def editing(self):
        return self.editor is not None and not self.editor.isHidden()

    @property
    def profile(self):
        return self.rover.hardware if self.live is None else self.live_profile or ORIGINAL

    def set_profile(self, profile):
        previous = self.profile
        if self.live is None:
            self.rover.halt()
            self.rover.hardware = profile
        else:
            self.live_profile = profile
        if self.editor and self.profile != previous:
            self.editor.rebuild()
            if self.editor.run:
                self.editor.run.revision = None

    @property
    def hardware_open(self):
        return self.hardware is not None and not self.hardware.isHidden()

    def show_hardware(self, enabled):
        if enabled:
            if not self.hardware:
                from hardware_ui import HardwarePanel
                self.hardware = HardwarePanel(self)
            self.layout_editor(self.hardware)
            self.hardware.show()
            self.hardware.raise_()
            self.hardware.sync()
        elif self.hardware_open:
            self.hardware.hide()
            self.setFocus()
        self.zones = {}

    def drop_hardware(self):
        if self.hardware:
            self.hardware.hide()
            self.hardware.deleteLater()
            self.hardware = None

    def edit_mission(self, enabled):
        if enabled:
            if self.editor is None:
                from mission_ui import MissionEditor
                self.editor = MissionEditor(self)
            self.layout_editor()
            self.editor.show()
        elif self.editing:
            self.editor.pause()
            self.editor.hide()
            self.setFocus()
        self.zones = {}

    def layout_editor(self, panel=None):
        h = self.content_height()
        scale = min(self.width()/WIDTH, h/820)
        top = round(max(0., (h-990*scale)/2) + 72*scale)
        (panel or self.editor).setGeometry(0, top, self.width(), h-top)

    def content_height(self):
        return self.height() - (self.dock.HEIGHT if self.dock else 0)

    def layout_dock(self):
        if self.dock:
            self.dock.setGeometry(0, self.content_height(), self.width(), self.dock.HEIGHT)

    def resizeEvent(self, event):
        self.camera_rect = None
        self.layout_dock()
        if self.editing:
            self.layout_editor()
        if self.hardware_open:
            self.layout_editor(self.hardware)
        super().resizeEvent(event)

    def camera_changed(self):
        # Qt coalesces update regions. Hidden video still runs its freshness checks.
        if self.live is None:
            self.update()
        elif self.live_view == 'Monitor' and self.full != 'map':
            if self.camera_rect is None:
                self.update()
            else:
                self.update(self.camera_rect)

    def paintEvent(self, event):
        started = time.monotonic()
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(BG))
        h = self.content_height()
        self.scale = min(self.width()/WIDTH, h/820)
        self.vh = min(990., h/self.scale)
        self.offset = QPointF((self.width()-WIDTH*self.scale)/2,
                              (h-self.vh*self.scale)/2)
        p.translate(self.offset)
        p.scale(self.scale, self.scale)
        p.setRenderHints(QPainter.RenderHint.Antialiasing | QPainter.RenderHint.TextAntialiasing |
                         QPainter.RenderHint.SmoothPixmapTransform)
        view = LiveView(p, self) if self.live is not None else View(p, self)
        if self.editing or self.hardware_open:
            self.zones = {}
            view.header()
        elif (self.live is not None and self.live_view == 'Monitor' and self.full != 'map'
              and self.camera_rect is not None and self.camera_rect.contains(event.rect())):
            view.draw_camera()
            view.draw_focus()
        else:
            view.draw()
        p.end()
        if self.live is not None:
            self.live.timing.paint(time.monotonic() - started)

    def local(self, event):
        return (event.position() - self.offset)/self.scale

    def target(self, pos):
        for name, (box, _) in reversed(tuple(self.zones.items())):
            if box.contains(pos):
                return name
        return ''

    def release_drive(self):
        active = self.controller.key if self.controller else self.rover.key
        if self.controller:
            self.controller.release()
        self.input = ''
        self.rover.release()
        if active:
            self.update()

    def drive(self, key, source):
        r = self.rover
        if self.controller and self.controller.armed and self.live_view=='Monitor' and not self.full:
            self.input = source
            previous = self.controller.key
            self.controller.move(key)
            if self.controller.key != previous:
                self.update()
            return
        if (self.live is None and r.manual and self.tab == 'Drive' and not self.popup and not self.full
                and key in PROFILES):
            self.input, r.key = source, key
            self.update()

    def steer(self, pos):
        cx, cy, radius = self.stick
        dx, dy = pos.x()-cx, pos.y()-cy
        if self.controller and math.hypot(dx,dy) > radius*1.28:
            self.release_drive()
            self.pressed = ''
            return
        if math.hypot(dx, dy) < radius*GUI.stick_dead_zone:
            self.release_drive()
        else:
            # Measure from straight ahead. Positive angles are to the right.
            degree = math.degrees(math.atan2(dx, -dy))
            a = abs(degree)
            if a <= 22.5:
                key = 'W'
            elif a <= 67.5:
                key = 'D' if degree > 0 else 'A'
            elif a <= 115:
                key = 'E' if degree > 0 else 'Q'
            else:
                key = 'S'
            self.drive(key, 'mouse')

    def mousePressEvent(self, event):
        if event.button() != Qt.MouseButton.LeftButton:
            return
        pos = self.local(event)
        self.focus_id = ''
        self.pressed = self.target(pos)
        self.release_drive()
        if self.controller and self.pressed=='drive_stop':
            self.controller.hold('Stop motion')
            self.pressed = ''
        elif self.pressed == 'stick':
            self.steer(pos)
        elif self.pressed == 'map_body':
            center = self.live_center if self.live is not None else self.center
            self.pan = (pos, center, self.map_transform[2])
        self.update()

    def mouseMoveEvent(self, event):
        pos = self.local(event)
        if self.pressed == 'stick' and event.buttons() & Qt.MouseButton.LeftButton:
            self.steer(pos)
            return
        if self.pan and event.buttons() & Qt.MouseButton.LeftButton:
            p, c, k = self.pan
            center = (c[0]-(pos.x()-p.x())/k, c[1]+(pos.y()-p.y())/k)
            if self.live is not None:
                self.live_center = center
            else:
                self.center = center
            self.update()
            return
        hover = self.target(pos)
        if hover != self.hover:
            self.hover = hover
            QToolTip.hideText()
            shape = Qt.CursorShape
            kind = shape.PointingHandCursor if hover else shape.ArrowCursor
            if hover == 'map_body':
                kind = shape.CrossCursor if self.tab == 'Missions' else shape.OpenHandCursor
            elif hover in ('modal', 'logs', 'dismiss'):
                kind = shape.ArrowCursor
            self.setCursor(kind)
            self.update()

    def mouseReleaseEvent(self, event):
        if event.button() != Qt.MouseButton.LeftButton:
            return
        pos = self.local(event)
        item, self.pressed = self.pressed, ''
        if item == 'stick':
            self.release_drive()
        elif item == 'map_body' and self.pan:
            if (pos - self.pan[0]).manhattanLength() < 5 and self.tab == 'Missions':
                self.place_goal(pos)
        elif item and item == self.target(pos):
            self.action(item)
        self.pan = None
        self.update()

    def place_goal(self, pos):
        r = self.rover
        if self.live is not None or not r.slam or not r.running or r.playing or r.observing:
            return
        tx, ty, k = self.map_transform
        x, y = round((pos.x()-tx)/k, 2), round((ty-pos.y())/k, 2)
        if not walkable(x, y, GUI.goal_clearance):
            self.notice = f'Choose open floor at least {GUI.goal_clearance:g} m from a wall.'
            return
        self.plan, self.notice = 'goal', ''
        r.path, r.step = ((x, y),), 0
        r.event('Missions', f'Goal staged at X {x:+.2f} m, Y {y:+.2f} m.')

    def wheelEvent(self, event):
        item = self.target(self.local(event))
        step = event.angleDelta().y()
        if not step:
            return
        if item == 'map_body':
            self.action('zoom_in' if step > 0 else 'zoom_out')
        elif item == 'logs':
            self.action('logs_up' if step > 0 else 'logs_down')

    def keyPressEvent(self, event):
        if self.editing or self.hardware_open or event.isAutoRepeat():
            return
        code = event.key()
        K = Qt.Key
        if code == K.Key_Space:
            if self.controller:
                self.controller.stop('Space pressed')
                self.pressed = self.focus_id = ''
            elif self.live is None:
                self.action('stop')
        elif code == K.Key_Escape:
            if self.controller:
                self.controller.stop('Esc pressed')
            self.release_drive()
            self.pressed = self.focus_id = ''
            self.pan = None
            if self.popup:
                self.popup = ''
            elif self.full:
                self.full = ''
            elif self.rover.playing:
                self.action('abort')
            self.update()
        elif code in (K.Key_Tab, K.Key_Backtab):
            choices = [key for key in self.zones if key not in
                       ('logs', 'map_body', 'modal', 'stick', 'dismiss')]
            if choices:
                direction = 1 if code == K.Key_Tab else -1
                j = choices.index(self.focus_id) + direction if self.focus_id in choices else 0
                self.focus_id = choices[j % len(choices)]
                self.update()
        elif code in (K.Key_Enter, K.Key_Return) and self.focus_id in self.zones:
            self.action(self.focus_id)
        elif not (event.modifiers() & (Qt.KeyboardModifier.ControlModifier |
                                      Qt.KeyboardModifier.AltModifier |
                                      Qt.KeyboardModifier.MetaModifier)):
            if 65 <= code <= 90 and chr(code) in PROFILES and not self.pressed:
                self.drive(chr(code), 'keyboard')

    def keyReleaseEvent(self, event):
        active = self.controller.key if self.controller else self.rover.key
        if (not event.isAutoRepeat() and self.input == 'keyboard' and active
                and event.key() == ord(active)):
            self.release_drive()

    def event(self, event):
        if hasattr(self, 'rover'):
            if (event.type() in (QEvent.Type.WindowDeactivate, QEvent.Type.Hide,
                                 QEvent.Type.ApplicationDeactivate)
                    or (event.type() == QEvent.Type.FocusOut and not self.isActiveWindow())):
                if self.controller and (self.controller.armed or self.controller.pending):
                    self.controller.stop('Window lost focus')
                self.release_drive()
                self.pressed, self.pan = '', None
                if self.rover.playing:
                    self.action('abort')
                self.update()
            if event.type() == QEvent.Type.ToolTip:
                item = self.target((QPointF(event.pos())-self.offset)/self.scale)
                if item and self.zones[item][1] and not self.pressed:
                    QToolTip.showText(event.globalPos(), self.zones[item][1], self)
                else:
                    QToolTip.hideText()
                return True
        return super().event(event)

    def action(self, key):
        r = self.rover
        self.release_drive()
        self.pressed, self.pan = '', None
        self.focus_id = self.popup = self.notice = ''
        if self.live is not None:
            self.live_action(key)
            self.hover = ''
            self.setCursor(Qt.CursorShape.ArrowCursor)
            self.update()
            return
        if key == 'connect_live':
            self.connect_live()
        elif key in ('Drive', 'Missions', 'Hardware', 'Session', 'health_detail', 'go_session', 'goal'):
            self.tab = {'health_detail': 'Session', 'go_session': 'Session', 'goal': 'Missions'}.get(key, key)
            self.full = ''
            if key in ('Missions', 'Hardware'):
                r.halt()
            self.show_hardware(key == 'Hardware')
            self.edit_mission(key == 'Missions')
            if key == 'goal' and not r.playing:
                self.plan, r.path, r.step = 'goal', (), 0
        elif key in ('source', 'layers', 'keys', 'sim_info', 'details', 'modal'):
            self.popup = self.last_popup if key == 'modal' else key
            self.last_popup = self.popup
        elif key == 'stop':
            r.lock()
        elif key == 'resume':
            r.latched = False
            r.event('Drive', 'Controls unlocked. Hold a key or drag to move.')
        elif key == 'obstacle':
            r.obstacle = not r.obstacle
            r.scan()
            r.event('Warning' if r.obstacle else 'Sonar', f'Front obstacle at {r.sonar[0]:.2f} m.' if r.obstacle
                    else 'Simulated front obstruction removed.')
        elif key == 'low_power':
            r.undervolt = not r.undervolt
            r.event('Warning' if r.undervolt else 'Power', 'Pi under-voltage. Input at 4.68 V.'
                    if r.undervolt else '5 V input restored. Flags cleared in demo.')
        elif key.startswith('expand_'):
            self.full = '' if self.full else key[7:]
        elif key.startswith('layer_'):
            self.layers[key[6:]] = not self.layers[key[6:]]
        elif key == 'cam_live':
            r.halt()
            r.observing = True
            r.event('Camera', 'View-only mode. Simulation controls disabled.')
            self.camera.open()
        elif key == 'cam_sample':
            self.camera.close()
            r.observing = False
            r.event('Camera', 'Sample frame selected.')
        elif key in ('zoom_in', 'zoom_out'):
            self.zoom = max(.55, min(6., self.zoom * (1.25 if key == 'zoom_in' else .8)))
        elif key == 'centre':
            self.zoom, self.center = 1., (1.15, 1.185)
        elif key in ('pick_goal', 'clear_path', 'test_route') and not r.playing:
            self.plan = 'route' if key == 'test_route' and r.slam and r.running else 'goal'
            r.path, r.step = NAV2_TEST if self.plan == 'route' else (), 0
            if r.path:
                self.zoom, self.center = 1., (1.15, 1.185)
                r.event('Missions', 'Loaded six waypoints from nav2_test.txt.')
            else:
                r.event('Missions', 'Choose a point on the map.')
        elif key == 'preview' and r.path and r.manual and r.slam:
            if r.step == len(r.path):
                r.step = 0
            r.playing = True
            r.event('Missions', 'Simulating waypoints. Manual control locked.')
        elif key == 'abort':
            r.halt()
            r.step = 0
            r.event('Missions', 'Route preview cancelled.')
        elif key == 'reset':
            self.camera.close()
            self.rover = Rover(hardware=r.hardware)
            self.plan = 'goal'
            self.layers = dict.fromkeys(self.layers, True)
            self.zoom, self.center = 1., (1.15, 1.185)
            self.rover.event('Session', 'Demo reset to sample data.')
        elif key in ('core', 'slam') and r.slam != (key == 'slam'):
            r.mode(key == 'slam')
            self.plan = 'goal'
        elif key == 'run':
            r.halt()
            r.running = not r.running
            r.event('Session', 'Simulated launch started.' if r.running else 'Simulated launch stopped.')
        elif key == 'preflight':
            r.event('Pre-flight', 'Demo host reachable. SSH, ugv_brain and ugv-dev available.')
            r.event('Pre-flight', 'Sample devices present    /dev/rplidar    /dev/gpiochip4')
            r.event('Warning' if r.undervolt else 'Pre-flight', 'Power check failed. Pi input at 4.68 V.'
                    if r.undervolt else 'All simulated checks passed.')
        if key.startswith('logs_'):
            self.log_offset = min(self.max_scroll, max(0, self.log_offset +
                                  {'logs_up': -1, 'logs_down': 1, 'logs_now': -self.log_offset}[key]))
        else:
            self.log_offset = 0
        self.hover = ''
        self.setCursor(Qt.CursorShape.ArrowCursor)
        self.update()

    def connect_live(self, manual=False, start=False):
        if manual:
            return self.connect_missions(start=start, manual=True)
        if self.hardware and not self.hardware.confirm():
            return
        self.drop_hardware()
        self.edit_mission(False)
        self.rover.halt()
        self.rover.observing = True
        self.hits_reset()
        self.full = self.popup = ''
        self.tab, self.live_view = 'Drive', 'Monitor'
        self.live_center = self.live_frame = None
        self.zoom = 1.
        self.log_offset = 0
        self.last_refresh = 0.
        self.camera_retry = 0.
        self.panels.clear()
        self.camera_rect = None
        self.live = Feed(self.host, self)
        self.set_profile(None)
        if self.editor:
            self.editor.rebuild()
        self.live.tick(self.camera)
        self.camera.open()
        self.setWindowTitle('UGV02   ·   Live monitor   /   Read only')
        self.update()

    def connect_missions(self, start=False, manual=False):
        from mission_client import MissionLink
        from mission_dock import MissionDock
        self.connect_live()
        if self.live is None:
            return
        self.mission_link = MissionLink(self, manual)
        self.live_action('Missions')
        if manual:
            self.live_action('Monitor')
        self.dock = MissionDock(self, self.mission_link)
        self.setMinimumSize(960, 570+self.dock.HEIGHT)
        self.layout_editor()
        self.layout_dock()
        self.dock.show()
        self.setWindowTitle('UGV02   ·   Live drive and missions')
        self.mission_link.open(start=start)

    def close_missions(self):
        if self.dock:
            self.mission_link.close()
            self.mission_link.status = {}
            self.editor.observe(self.mission_link)
            self.dock.hide()
            self.dock.deleteLater()
            self.mission_link.deleteLater()
            self.dock = self.mission_link = None
            self.setMinimumSize(960, 570)

    def live_action(self, key):
        if key == 'save_map':
            from map_ui import MapDialog, can_save
            if can_save(self):
                dialog = MapDialog(self, saving=True)
                dialog.exec()
                dialog.deleteLater()
            return
        if self.dock and key == 'reconnect':
            self.live.close()
            self.camera.close()
            self.panels.clear()
            self.live = Feed(self.host, self)
            self.live.tick(self.camera)
            self.camera.open()
            return
        if key == 'disconnect' and self.hardware:
            if self.controller and (self.controller.armed or self.controller.pending):
                self.controller.stop('Disconnecting')
            if not self.hardware.confirm():
                return
        if self.dock and key == 'disconnect':
            if not self.dock.confirm_exit():
                return
            self.close_missions()
        if self.controller:
            if key=='arm_drive':
                self.controller.arm()
                return
            if key=='drive_stop':
                self.controller.hold('Stop motion')
                return
            if (self.controller.armed or self.controller.pending) and key in (
                    'Missions', 'Sensors', 'Hardware', 'Session', 'details', 'health_detail'):
                tab = {'details':'Sensors', 'health_detail':'Session'}.get(key, key)
                self.controller.stop('Switched to '+tab)
        if key == 'Missions' and not (self.controller or self.mission_link):
            return
        if key == 'disconnect':
            self.edit_mission(False)
            self.live.close()
            self.live = None
            self.panels.clear()
            self.camera_rect = None
            self.drop_hardware()
            if self.editor:
                self.editor.rebuild()
            self.camera.close()
            self.rover.observing = False
            self.rover.halt()
            self.zoom = 1.
            self.center = (1.15, 1.185)
            self.hits_reset()
            self.full = ''
            self.setWindowTitle('UGV02   ·   Operator console   /   Simulation')
        elif key in ('Monitor', 'Missions', 'Sensors', 'Hardware', 'Session', 'details', 'health_detail'):
            self.show_hardware(key == 'Hardware')
            self.edit_mission(key == 'Missions')
            self.live_view = {'details':'Sensors', 'health_detail':'Session'}.get(key, key)
            self.log_offset = 0
            self.full = ''
        elif key in ('expand_map', 'expand_camera'):
            self.full = '' if self.full else key[7:]
        elif key == 'frontiers':
            self.live.show_frontiers = not self.live.show_frontiers
        elif key in ('zoom_in', 'zoom_out'):
            self.zoom = max(.35, min(12., self.zoom * (1.25 if key == 'zoom_in' else .8)))
        elif key == 'centre':
            self.zoom, self.live_center = 1., None
        elif key == 'cam_live':
            self.camera_retry = 0.
            self.camera.open()
        elif key == 'reconnect':
            self.live.close()
            self.camera.close()
            self.connect_live()
        elif key in ('logs_up','logs_down','logs_now'):
            self.log_offset = min(self.max_scroll, max(0, self.log_offset +
                                  {'logs_up': -1, 'logs_down': 1, 'logs_now': -self.log_offset}[key]))

    def closeEvent(self, event):
        if self.hardware and self.controller and (self.controller.armed or self.controller.pending):
            self.controller.stop('Closing console')
        if self.hardware and not self.hardware.confirm():
            event.ignore()
            return
        if self.editor and self.editor.dirty:
            if self.controller and (self.controller.armed or self.controller.pending):
                self.controller.stop('Closing console')
            if not self.editor.confirm():
                event.ignore()
                return
        if self.dock and not self.dock.confirm_exit():
            event.ignore()
            return
        self.close_missions()
        self.edit_mission(False)
        self.timer.stop()
        if self.live is not None:
            self.live.close()
            self.live = None
        self.rover.halt()
        self.camera.close()
        super().closeEvent(event)


def main():
    app = QApplication(sys.argv)
    app.setApplicationName('UGV02 console')
    console = Console(os.environ.get('UGV_HOST') or 'ugv02.local')
    if '--drive' in sys.argv or ('--missions' in sys.argv and '--live' in sys.argv):
        from map_ui import MapDialog
        chooser = MapDialog(console)
        if not chooser.exec():
            return 0
        console.slam_choice = chooser.selection
        chooser.deleteLater()
        console.connect_missions(start=console.slam_choice is not None, manual='--drive' in sys.argv)
    elif '--live' in sys.argv:
        console.connect_live()
    elif '--missions' in sys.argv:
        console.action('Missions')
    bounds = app.primaryScreen().availableGeometry()
    scale = min(1., (bounds.width()-36)/1440, (bounds.height()-66)/900)
    console.resize(round(1440*scale), round(900*scale))
    if bounds.width() < 1480 or bounds.height() < 945:
        console.showMaximized()
    else:
        console.show()
    return app.exec()


if __name__ == '__main__':
    sys.exit(main())
