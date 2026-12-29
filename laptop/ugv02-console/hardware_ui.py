"""Hardware profile editor. A profile write cannot arm the rover or restart ROS."""
import json
from pathlib import Path
import shlex

from PyQt6.QtCore import Qt, QProcess, QTimer, QRectF, QPointF
from PyQt6.QtGui import QPainter, QColor, QPen, QFont
from PyQt6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QScrollArea,
                             QLineEdit, QListWidget, QListWidgetItem, QMessageBox, QFileDialog,
                             QStackedWidget, QSizePolicy, QButtonGroup)

from hardware_profile import (FIELDS, GROUPS, MAX_CUSTOM, ORIGINAL, atomic,
                              read, unique, validate)
from live import ssh_options
from gui_config import GUI
from model import reported_stops, reported_protection
from mission_ui import STYLE, button, label, panel, row
from paint import families, font

CSS = """
QLabel#page {font-size:22px; font-weight:700;}
QLabel#sub {color:#9cacb9; font-size:13px;}
QLabel#kind {color:#bdf979; font-weight:600; font-size:12px;}
QLabel#units {color:#a9b8c6; font-size:12px;}
QLabel#field {color:#d9e2e9; font-size:13px;}
QLineEdit#number {background:#101519; padding:8px 6px; font: 14px "MONO";}
QLineEdit#number:read-only {color:#b3c8d8; background:#161c21; border-color:#2d373f;}
QLineEdit#name {font-weight:600; font-size:16px; padding:7px;}
QLineEdit#name:read-only {background:transparent; padding-left:0; border:none;}
QListWidget::item {padding:10px 8px; border-radius:6px; margin:2px;}
QListWidget::item:selected {background:#273926; color:#c0fa72;}
QScrollArea {border:none; background:transparent;}
QWidget#body {background:#181d22;}
QPushButton#group {padding:7px 12px; background:transparent; color:#b8c6d3; border-color:transparent;}
QPushButton#group:checked {background:#29382a; color:#c0fa72; border-color:#455941;}
QPushButton#group:hover {border-color:#58714d;}
QPushButton#group:focus {border-color:#7ecbff;}
"""


class Chassis(QWidget):
    """Top view, with both drive sides and the active wheel separation."""
    def __init__(self):
        super().__init__()
        self.profile = ORIGINAL
        self.setMinimumHeight(132)
        self.setMaximumHeight(218)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setAccessibleName('Chassis and wheel separation')

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.translate(self.width()/2, self.height()/2)
        p.scale(*[min(self.width()/232, self.height()/184)]*2)
        def box(x, y, w, h, r, bg, edge):
            p.setPen(QPen(QColor(edge), 1.3))
            p.setBrush(QColor(bg))
            p.drawRoundedRect(QRectF(x,y,w,h),r,r)
        def line(x,y,xx,yy,c):
            p.setPen(QPen(QColor(c),1.6))
            p.drawLine(QPointF(x,y),QPointF(xx,yy))
        lime, steel = '#bdf979', '#5a758b'
        box(-46,-58,92,98,9,'#25323c','#4b6273')
        box(-31,-51,62,84,6,'#1a232a','#516779')
        box(-15,-61,30,7,2,'#bdf979',lime)
        box(-14,-17,28,29,5,'#253630','#628971')
        line(0,5,0,-10,lime)
        for sign in (-1,1):
            line(0,-10,6*sign,-4,lime)
            x=sign*49
            for y in (-53,-17,19):
                box(x-10,y,20,29,4,'#1b252c','#8ba2b1')
                for i in range(4):
                    line(x-6,y+5+6*i,x+6,y+5+6*i,steel)
            line(x,52,x,67,steel)
            line(x,61,x-sign*6,57,steel)
            line(x,61,x-sign*6,65,steel)
            for i in range(3):
                line(sign*25,-8+i*7,sign*20,-8+i*7,steel)
        line(-49,61,49,61,steel)
        p.setFont(QFont(families()[1],10))
        p.setPen(QColor('#bcd4e6'))
        p.drawText(QRectF(-110,68,220,22),Qt.AlignmentFlag.AlignCenter,
                   f'{self.profile.wheel_base*1000:g} mm')
        p.end()


class RampPreview(QWidget):
    """Commanded speeds from rest, before rounding and motor response."""
    def __init__(self):
        super().__init__()
        self.setFixedHeight(197)
        self.setAccessibleName('Forward and arc command ramps')
        self.profile = None

    def paintEvent(self, event):
        p = self.profile
        if p is None:
            return
        qp = QPainter(self)
        qp.setRenderHint(QPainter.RenderHint.Antialiasing)
        w = self.width()
        qp.setPen(QPen(QColor('#303b44'), 1))
        qp.setBrush(QColor('#101519'))
        qp.drawRoundedRect(QRectF(1,1,w-2,195), 9,9)
        def text(x,y,s,color='#a7b8c6',bold=False):
            qp.setPen(QColor(color))
            qp.setFont(font(12, 600 if bold else 400, False, 0)[0])
            qp.drawText(x,y,s)
        def line(x,y,a,b,c='#2b3740',width=1):
            qp.setPen(QPen(QColor(c),width))
            qp.drawLine(QPointF(x,y),QPointF(a,b))
        text(17,25,'Command ramps from rest', '#e0e8ee',True)
        text(w-121,25,'Ideal rates  ·  m/s')
        t1 = p.speed_forward / p.accel_limit_linear
        t2 = p.arc_angular / p.accel_limit_angular
        end = max(t1, t2)*1.25
        peak = max(p.speed_forward, p.arc_angular)
        for i in range(5):
            x = 58 + (w-88)*i/4
            line(x,72,x,167)
            text(round(x)-15,185,f'{end*i/4:.2f} s')
        for i in range(3):
            y = 167 - i*47
            line(58,y,w-30,y)
            text(15,y+4,f'{peak*i/2:.2f}')
        for x,title,t,v,color in (
            (18,'Forward',t1,p.speed_forward,'#bcfa73'),
            (w//2,'Arc offset',t2,p.arc_angular,'#7dcaff')):
            text(x,51,f'{title}    {v:.3f} m/s in {t:.2f} s',color,True)
            a,b = 58+(w-88)*t/end,167-94*v/peak
            line(58,167,a,b,color,2)
            line(a,b,w-30,b,color,2)
            qp.setBrush(QColor(color))
            qp.drawEllipse(QPointF(a,b),3,3)
        qp.end()


class HardwarePanel(QWidget):
    def __init__(self, ui):
        super().__init__(ui)
        self.ui = ui
        self.remote = ui.live is not None
        self.viewer = self.remote and not ui.mission_link
        self.busy = self.dirty = self.loading = False
        self.ready = not self.remote
        self.current = self.selected = self.saved = ORIGINAL
        self.running = None if self.remote else ui.rover.hardware
        self.profiles = [ORIGINAL]
        self.message = ''
        self.proc = None
        self.setObjectName('editor')
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground)
        self.setCursor(Qt.CursorShape.ArrowCursor)
        self.setStyleSheet((STYLE+CSS).replace('MONO',families()[1]))
        root = QVBoxLayout(self)
        root.setContentsMargins(20,14,20,14)
        root.setSpacing(12)
        self.scope = label(ui.host if self.remote else 'Local simulator', 'sub')
        self.refresh = button('Refresh', self.reload)
        row(root, label('Hardware profiles','page'), self.scope, None, self.refresh)
        middle = QHBoxLayout()
        middle.setSpacing(15)
        root.addLayout(middle,1)
        side = panel(middle,0)
        side.parentWidget().setFixedWidth(270)
        row(side, label('Profiles','title'), None)
        self.list = QListWidget()
        self.list.setMinimumHeight(64)
        self.list.setAccessibleName('Hardware profiles')
        self.list.currentRowChanged.connect(self.choose)
        side.addWidget(self.list,1)
        self.new = button('New',lambda:self.create(ORIGINAL))
        self.copy = button('Duplicate',lambda:self.create(self.current))
        self.load_file = button('Import…',self.import_file)
        self.export = button('Export…',self.export_file)
        row(side,self.new,self.copy)
        row(side,self.load_file,self.export)
        self.diagram = Chassis()
        side.addWidget(self.diagram,2)
        self.summary = label('', 'sub')
        self.summary.setAlignment(Qt.AlignmentFlag.AlignCenter)
        side.addWidget(self.summary)

        work = panel(middle,1)
        self.name = QLineEdit()
        self.name.setObjectName('name')
        self.name.setMaxLength(40)
        self.name.setAccessibleName('Profile name')
        self.name.setPlaceholderText('Profile name')
        self.name.textChanged.connect(self.changed)
        self.badge = label('Protected','kind')
        self.revert = button('Revert', self.revert_edits)
        self.save = button('Save profile', self.save_edits)
        top = row(work,self.name,self.badge,self.revert,self.save)
        top.setStretch(0,1)
        self.sections = QButtonGroup(self)
        self.stack = QStackedWidget()
        self.inputs = {}
        tabs = row(work)
        for i,(group,fields) in enumerate([*GROUPS.items(),('Protection',())]):
            tab = button(group,style='group')
            tab.setCheckable(True)
            self.sections.addButton(tab,i)
            tabs.addWidget(tab)
            tab.setChecked(i==0)
            self.stack.addWidget(self.section(group,fields))
        tabs.addStretch()
        self.sections.idClicked.connect(self.stack.setCurrentIndex)
        work.addWidget(self.stack,1)
        self.info = label('', 'sub')
        self.info.setWordWrap(True)
        self.info.setMinimumHeight(34)
        work.addWidget(self.info)
        self.reset = button('Restore original values',self.defaults)
        self.apply = button('Set for next launch' if self.remote else 'Use in simulation',self.activate,'primary')
        self.status = label('','sub')
        self.status.setMinimumWidth(100)
        self.status.setWordWrap(True)
        self.status.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Preferred)
        foot = row(root,self.status,self.reset,self.apply)
        foot.setStretch(0,1)
        self.render(ORIGINAL)
        self.request(dict(op='list'))

    def section(self, group, fields):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        body = QWidget()
        body.setObjectName('body')
        scroll.setWidget(body)
        box = QVBoxLayout(body)
        box.setContentsMargins(2,9,10,5)
        box.setSpacing(14)
        help_text = {
            'Drive':'Manual inputs and shared motor ramps. An arc slows the inner wheel and speeds up the outer wheel.',
            'Missions':'D and T use these slowdown and stopping settings. The settling time applies between steps.',
            'Chassis':'Measure the distance between the left and right drive wheels. The navigation radius must cover the entire body.',
            'Nav2':'For G goals, the steering gain adjusts the wheel speed difference. Both costmaps use the chassis radius.',
            'Protection':('Read-only limits from the running Pi. A dash means no current report.'
                          if self.remote else 'Read-only defaults from the local rover settings.'),
        }
        hint = label(help_text[group],'sub')
        hint.setWordWrap(True)
        box.addWidget(hint)
        grid = QGridLayout()
        grid.setHorizontalSpacing(24)
        grid.setVerticalSpacing(12)
        box.addLayout(grid)
        for i,(key,title,unit,low,high) in enumerate(fields):
            line = QHBoxLayout()
            line.setSpacing(7)
            desc = label(title,'field')
            desc.setWordWrap(True)
            line.addWidget(desc,1)
            edit = self.inputs[key] = QLineEdit()
            edit.setAccessibleName(title)
            edit.setObjectName('number')
            edit.setFixedWidth(91)
            edit.setAlignment(Qt.AlignmentFlag.AlignRight)
            edit.setMaxLength(18)
            edit.setToolTip(f'{low:g} – {high:g} {unit}   ·   Original {getattr(ORIGINAL,key):g}')
            edit.textChanged.connect(self.changed)
            line.addWidget(edit)
            units = label(unit,'units')
            units.setFixedWidth(55)
            line.addWidget(units)
            grid.addLayout(line,i//2,i%2)
        for col in range(2):
            grid.setColumnStretch(col,1)
        if group=='Protection':
            self.limits = {}
            for i,(key,title) in enumerate((
                ('command', 'Command expiry'), ('sensor', 'Sensor freshness'),
                ('lidar', 'LiDAR stop · front / rear'), ('sonar', 'Front sonar stop'),
                ('cutoff', 'Chassis cutoff'), ('rate', 'Controller'),
                ('pivot', 'Pivot protection'), ('health', 'Pi health expiry'),
                ('radio', 'Supervised radio loss'), ('nav', 'Nav2 goal timeout'),
                ('standstill', 'Standstill threshold'), ('motor', 'Motor command limit'),
                ('pivot_input', 'Pivot input limit'), ('battery', 'Battery empty / full'),
                ('ratio', 'Minimum inner / outer'), ('ramp', 'Track accel / brake'),
                ('dwell', 'Reversal dwell'), ('threshold', 'Stall command threshold'),
                ('window', 'Stall grace / window'), ('progress', 'Minimum progress'),
                ('video', 'Laptop video warning / stop'), ('voltage', 'Pi voltage'))):
                h = QHBoxLayout()
                h.addWidget(label(title,'sub'),1)
                self.limits[key] = label('—','field')
                h.addWidget(self.limits[key])
                grid.addLayout(h,i//2,i%2)
        if group=='Drive':
            self.arc = label('','kind')
            self.arc.setWordWrap(True)
            box.addWidget(self.arc)
            self.ramps = RampPreview()
            box.addWidget(self.ramps)
        if group=='Nav2':
            self.gain = label('','kind')
            self.gain.setWordWrap(True)
            box.addWidget(self.gain)
        box.addStretch()
        return scroll

    def confirm(self):
        if self.busy:
            self.info.setText('Waiting for the rover. Try again after the request finishes.')
            return False
        return (not self.dirty or QMessageBox.question(
            self, 'Discard hardware edits?', 'Discard the unsaved changes to this hardware profile?',
            QMessageBox.StandardButton.Discard | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel) == QMessageBox.StandardButton.Discard)

    def choose(self, index):
        if self.loading or index < 0:
            return
        if not self.confirm():
            self.highlight()
            return
        self.render(self.profiles[index])

    def highlight(self):
        self.list.blockSignals(True)
        self.list.setCurrentRow(self.profiles.index(self.saved) if self.saved in self.profiles else -1)
        self.list.blockSignals(False)

    def render(self, p, draft=False):
        self.loading = True
        self.saved = None if draft else p
        self.name.setText(p.name)
        for key, edit in self.inputs.items():
            edit.setText(str(getattr(p,key)))
        self.highlight()
        self.loading = False
        self.changed()

    def changed(self):
        if self.loading:
            return
        self.message = ''
        self.current = None
        try:
            data = dict(version=1, name=self.name.text())
            for key, edit in self.inputs.items():
                try:
                    data[key] = float(edit.text())
                except ValueError:
                    raise ValueError(f'Enter a number for {FIELDS[key][0].lower()}.')
            p = validate(data)
            if self.saved is None and any(q.name.casefold()==p.name.casefold() for q in self.profiles):
                raise ValueError('This name is already saved. Choose a different name.')
            self.current = self.diagram.profile = p
            self.diagram.update()
            self.summary.setText(f'Body radius   {p.robot_radius*1000:g} mm')
            self.arc.setText(f'Left arc     Inner  {p.arc_linear-p.arc_angular:.3f} m/s      /      '
                             f'Outer  {p.arc_linear+p.arc_angular:.3f} m/s')
            self.gain.setText(f'At 0.10 rad/s, each wheel changes by {p.wheel_base*p.nav2_steering_gain*.05:.5f} m/s.')
        except ValueError as exc:
            self.message = str(exc)
            self.arc.clear()
            self.gain.clear()
        self.ramps.profile = self.current
        self.ramps.update()
        self.dirty = self.saved is None or self.saved != self.current
        self.sync()

    def writable(self):
        if self.viewer or not self.ready or self.busy:
            return False
        if not self.remote:
            return True
        link = self.ui.mission_link
        ctrl = self.ui.controller
        return bool(link and link.online and not link.active and not link.status.get('switching')
                    and not (ctrl and (ctrl.armed or ctrl.pending or ctrl.state.get('armed')))
                    and self.ui.live_profile is not None and self.ui.live_profile == self.running)

    def show_protection(self):
        state = self.ui.live.get('drive_state') if self.remote and self.ui.live else None
        stops = reported_stops(state) if self.remote else self.ui.rover.stops
        limits = reported_protection(state) if self.remote else self.ui.rover.protection
        values = dict(video=f'{GUI.video_warning_ms} / {GUI.video_stale_ms} ms')
        if stops:
            values.update(lidar=f'{stops.lidar_front:g} / {stops.lidar_rear:g} m', sonar=f'{stops.sonar:g} m')
        if limits:
            values.update(command=f'{limits.command_timeout_s*1000:g} ms',
                          sensor=f'{limits.sensor_timeout_s*1000:g} ms',
                          cutoff=f'{limits.chassis_cutoff_v:g} V', rate=f'{limits.control_rate_hz:g} Hz',
                          health=f'{limits.pi_health_timeout_s:g} s', radio=f'{limits.radio_timeout_s:g} s',
                          nav=f'{limits.nav2_goal_timeout_s:g} s', standstill=f'{limits.standstill_speed:g} m/s',
                          motor=f'±{limits.max_motor_command:g} m/s', pivot_input=f'{limits.max_pivot_input:g} m/s',
                          ratio=f'{limits.min_track_ratio:.0%}',
                          ramp=f'{limits.track_accel:g} / {limits.track_decel:g} m/s²',
                          dwell=f'{limits.reversal_dwell_s:g} s', threshold=f'{limits.stall_min_speed:g} m/s',
                          window=f'{limits.stall_grace_s:g} / {limits.stall_window_s:g} s',
                          progress=f'{limits.stall_min_progress:.0%}',
                          battery=f'{limits.battery_empty_v:g} / {limits.battery_full_v:g} V')
            if not self.remote or state.get('one_sided_pivot') is True:
                values['pivot'] = 'One side only'
            if not self.remote or state.get('pi_voltage_advisory') is True:
                values['voltage'] = 'Warning only'
        for key, widget in self.limits.items():
            widget.setText(values.get(key, '—'))

    def sync(self):
        self.show_protection()
        can = self.writable()
        protected = self.saved == ORIGINAL
        self.badge.setText('Protected' if protected else 'Unsaved' if self.dirty else 'Saved')
        self.name.setReadOnly(self.saved is not None or not can)
        for edit in self.inputs.values():
            edit.setReadOnly(protected or not can)
        self.list.setEnabled(not self.busy)
        self.new.setEnabled(can)
        self.copy.setEnabled(can and bool(self.current))
        self.load_file.setEnabled(can)
        self.export.setEnabled(bool(self.current) and not self.busy)
        self.refresh.setEnabled(not self.busy)
        self.revert.setEnabled(self.dirty and not self.busy)
        self.reset.setEnabled(can and not protected)
        self.save.setEnabled(bool(can and self.dirty and self.current))
        self.apply.setEnabled(bool(can and self.current and not self.dirty and self.selected != self.current))
        if self.remote:
            active = self.running.name if self.running else 'Unavailable'
            selected = self.selected.name if self.ready else 'Unavailable'
            if self.running and self.running.name == selected and self.running != self.selected:
                selected += ' (updated)'
            self.status.setText(f'Running   {active}      /      Next launch   {selected}')
        else:
            self.status.setText('Simulating   ' + self.ui.rover.hardware.name)
        if self.current and self.current.name == self.selected.name and self.current != self.selected:
            self.status.setText(self.status.text() + '    /    Different values shown')
        if self.busy:
            hint = 'Waiting for the hardware library on the Pi…'
        elif self.message:
            hint = self.message
        elif self.viewer:
            hint = 'Read only. Use ugvsession drive to manage profiles on this rover.'
        elif not can:
            hint = 'Editing is locked. Connect to the updated rover, park and finish the mission, then refresh.'
        elif self.dirty:
            hint = 'Save this profile before selecting it. Your current settings stay in use.'
        elif self.remote and self.selected != self.running:
            hint = 'Save your map before restarting. Run ugvsession stop, then ugvsession drive to load the selection.'
        elif protected:
            hint = 'Original settings are protected. Duplicate this profile to tune another chassis.'
        else:
            hint = ('Saving does not change this session. Select a saved profile for the next launch.'
                    if self.remote else 'This library is local. Export a profile to transfer it to a rover.')
        self.info.setText(hint)
        self.info.setStyleSheet('color:#ffb269' if self.message and not self.current else '')

    def reload(self):
        if self.confirm():
            self.request(dict(op='list'))

    def create(self, source):
        if self.writable() and source and self.confirm():
            name = 'New chassis' if source == ORIGINAL else source.name[:32] + ' copy'
            i, candidate = 2, name
            while any(q.name.casefold()==candidate.casefold() for q in self.profiles):
                candidate = f'{name} {i}'
                i += 1
            self.render(source._replace(name=candidate),True)
            self.name.setFocus()
            self.name.selectAll()

    def revert_edits(self):
        self.render(self.saved or ORIGINAL)

    def defaults(self):
        if self.writable() and self.saved != ORIGINAL:
            self.loading = True
            for key, edit in self.inputs.items():
                edit.setText(str(getattr(ORIGINAL, key)))
            self.loading = False
            self.changed()

    def save_edits(self):
        if self.writable() and self.current and self.dirty:
            self.request(dict(op='save',profile=self.current._asdict(),
                              previous=self.saved._asdict() if self.saved else None))

    def activate(self):
        if not self.writable() or self.dirty or not self.current or self.current == self.selected:
            return
        if self.remote:
            answer = QMessageBox.question(self, 'Select hardware profile',
                f'Use “{self.current.name}” on {self.ui.host} at the next ROS launch?\n\n'
                'The current session will keep its settings. Check the chassis before driving.',
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
                QMessageBox.StandardButton.Cancel)
            if answer != QMessageBox.StandardButton.Yes or not self.writable():
                return
        self.request(dict(op='select',profile=self.current._asdict(),previous=self.selected._asdict()))

    def import_file(self):
        if not self.writable() or not self.confirm():
            return
        name,_ = QFileDialog.getOpenFileName(self,'Import hardware profile','','Hardware profiles (*.yaml)')
        if name:
            try:
                p = read(Path(name))
                self.render(p,True)
                self.name.setFocus()
                self.name.selectAll()
            except (OSError,ValueError) as exc:
                self.message = str(exc)
                self.sync()

    def export_file(self):
        if not self.current:
            return
        name,_ = QFileDialog.getSaveFileName(self,'Export hardware profile',
            self.current.name+'.yaml','Hardware profiles (*.yaml)')
        if name:
            try:
                path = Path(name)
                if path.suffix != '.yaml':
                    path = Path(name+'.yaml')
                    if path.exists():
                        raise ValueError('File already exists. Choose the complete .yaml filename.')
                if (path.is_symlink() or path.resolve() == Path(__file__).with_name('ugv02_original.yaml').resolve()
                        or self.ui.library.folder.resolve() in path.resolve().parents):
                    raise ValueError('Choose a location outside the profile library.')
                atomic(path, self.current)
                self.message = 'Profile exported.'
            except (OSError,ValueError) as exc:
                self.message = str(exc)
            self.sync()

    def request(self, data):
        if self.busy or (data['op'] != 'list' and not self.writable()):
            return
        if not self.remote:
            try:
                self.receive(self.ui.library.request(data),data)
            except (ValueError, OSError) as exc:
                self.message = str(exc)
                self.sync()
            return
        # This separate SSH channel carries no motor or ROS commands.
        try:
            args = ssh_options(self.ui.host)
        except ValueError as exc:
            self.fail(str(exc))
            return
        cmd = ('source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash '
               '&& exec python3 -B -m ugv_bringup.profile_store')
        args.append(shlex.join(['docker','exec','-i','ugv_brain','bash','-c',cmd]))
        self.busy = True
        self.sync()
        proc = self.proc = QProcess(self)
        proc.finished.connect(lambda *_: self.complete(proc,data))
        proc.errorOccurred.connect(lambda *_: self.complete(proc,data))
        timer = QTimer(proc)
        timer.setSingleShot(True)
        timer.timeout.connect(proc.kill)
        timer.start(12000)
        proc.start('ssh',args)
        proc.write(json.dumps(data,allow_nan=False).encode())
        proc.closeWriteChannel()

    def fail(self, reason):
        self.ready = False
        self.running = None
        self.message = reason
        self.sync()

    def complete(self, proc, data):
        if self.proc is not proc:
            return
        self.proc = None
        self.busy = False
        proc.deleteLater()
        raw = bytes(proc.readAllStandardOutput())
        if proc.exitCode() or not raw or len(raw) > 1024*1024:
            self.fail('Cannot confirm the rover library. Check the Pi build and SSH link, then refresh.')
            return
        try:
            self.receive(json.loads(raw,object_pairs_hook=unique),data)
        except (TypeError, KeyError, ValueError, RecursionError) as exc:
            self.fail('Profile response rejected. '+str(exc)[:110])

    def receive(self, reply, data):
        if not isinstance(reply,dict) or reply.get('error'):
            raise ValueError(reply.get('error') if isinstance(reply,dict) else 'Invalid profile response')
        profiles = [validate(p) for p in reply['profiles']]
        if (not profiles or profiles[0] != ORIGINAL or len(profiles)>MAX_CUSTOM+1 or
                len({p.name.casefold() for p in profiles})!=len(profiles)):
            raise ValueError('Invalid hardware library')
        chosen = validate(reply['selected'])
        running = validate(reply['running']) if self.remote and reply['running'] else None
        op = data['op']
        if op != 'list':
            p = validate(data['profile'])
            if p not in profiles or (op=='select' and p != chosen):
                raise ValueError('Change could not be verified. Refresh the library.')
        else:
            p = next((q for q in profiles if q.name==chosen.name),ORIGINAL)
        self.ready = True
        self.running = running if self.remote else chosen
        self.profiles,self.selected = profiles,chosen
        if not self.remote:
            self.ui.set_profile(chosen)
        self.loading = True
        self.list.clear()
        for q in profiles:
            item = QListWidgetItem(q.name)
            item.setToolTip(q.name)
            self.list.addItem(item)
        self.loading = False
        self.render(p)
        if op=='save':
            self.message = 'Profile saved. Select it separately to use these values.'
        elif op=='select':
            self.message = ('Saved for next launch. Save the map before ugvsession stop, then run ugvsession drive.'
                            if self.remote else 'Simulation updated. The rover has not changed.')
        self.sync()
