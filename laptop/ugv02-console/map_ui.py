"""Map selection at launch and parked snapshots over a separate SSH channel."""
import json
import math
import shlex
import zlib

from PyQt6.QtCore import QPointF, QRectF, Qt, QProcess, QTimer, pyqtSignal
from PyQt6.QtGui import QColor, QPainter, QPolygonF
from PyQt6.QtWidgets import QButtonGroup, QComboBox, QDialog, QLineEdit, QPushButton, QVBoxLayout, QWidget

from live import decode_grid, ssh_options
from mission_ui import STYLE, button, label, row
from paint import Ink, BLUE, LIME, RECESS, SOFT, pen

MODES = {'new': 'New map', 'continue': 'Continue mapping', 'localize': 'Localisation only'}


class PoseCanvas(QWidget):
    changed = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setMinimumSize(400, 240)
        self.setCursor(Qt.CursorShape.CrossCursor)
        self.setAccessibleName('Drag from the rover centre towards its front')
        self.load(None)

    def load(self, grid):
        self.grid = grid
        self.pose = self.anchor = self.pan = None
        self.fit()

    def fit(self):
        self.zoom = 1.
        self.offset = QPointF()
        self.update()

    def transform(self):
        _, w, h, x, y, angle = self.grid
        c, s = math.cos(angle), math.sin(angle)
        scale = self.zoom * min((self.width()-38)/(abs(w*c)+abs(h*s)),
                                (self.height()-38)/(abs(h*c)+abs(w*s)))
        center = QPointF(x+(w*c-h*s)/2, y+(w*s+h*c)/2)
        origin = self.offset + QPointF(self.width()/2-center.x()*scale, self.height()/2+center.y()*scale)
        return origin, scale

    def free(self, x, y):
        image, w, h, ox, oy, angle = self.grid
        dx, dy = x-ox, y-oy
        c, s = math.cos(angle), math.sin(angle)
        u, v = (dx*c+dy*s)/w, (dy*c-dx*s)/h
        return 0 <= u < 1 and 0 <= v < 1 and image.pixelIndex(int(u*image.width()), int(v*image.height())) == 0

    def use_origin(self):
        if self.grid and self.free(0., 0.):
            self.pose = [0., 0., 0.]
            self.fit()
            self.changed.emit()

    def wheelEvent(self, e):
        if self.grid and self.anchor is None:
            zoom = min(12., max(1., self.zoom*(1.25 if e.angleDelta().y() > 0 else .8)))
            p = e.position() - QPointF(self.width()/2, self.height()/2)
            self.offset = p - (p-self.offset)*(zoom/self.zoom) if zoom > 1 else QPointF()
            self.zoom = zoom
            self.update()

    def mousePressEvent(self, e):
        if not self.grid or self.pan is not None or self.anchor is not None:
            return
        if e.button() == Qt.MouseButton.RightButton:
            self.pan = e.position()-self.offset
        elif e.button() == Qt.MouseButton.LeftButton:
            origin, scale = self.transform()
            p = (e.position()-origin)/scale
            self.pose = None
            self.anchor = e.position() if self.free(p.x(), -p.y()) else None
            self.changed.emit()
            self.update()

    def mouseMoveEvent(self, e):
        if self.pan is not None:
            self.offset = e.position()-self.pan
        elif self.anchor is not None:
            origin, scale = self.transform()
            p = (self.anchor-origin)/scale
            d = e.position()-self.anchor
            self.pose = ([p.x(), -p.y(), math.atan2(-d.y(), d.x())]
                         if math.hypot(d.x(), d.y()) >= 6 else None)
            self.changed.emit()
        else:
            return
        self.update()

    def mouseReleaseEvent(self, e):
        self.mouseMoveEvent(e)
        self.pan = self.anchor = None
        self.changed.emit()
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(RECESS))
        if not self.grid:
            return
        origin, scale = self.transform()
        img, w, h, ox, oy, angle = self.grid
        p.save()
        p.translate(origin)
        p.scale(scale, -scale)
        p.translate(ox, oy)
        p.rotate(math.degrees(angle))
        p.drawImage(QRectF(0., 0., w, h), img)
        p.restore()
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        ink = Ink(p)
        ink.line(origin.x()-6, origin.y(), origin.x()+6, origin.y(), BLUE, 2)
        ink.line(origin.x(), origin.y()-6, origin.x(), origin.y()+6, BLUE, 2)
        if self.pose:
            x, y, yaw = self.pose
            p.save()
            p.translate(origin+QPointF(x*scale, -y*scale))
            p.rotate(-math.degrees(yaw))
            p.setPen(pen(RECESS, 2))
            p.setBrush(QColor(LIME))
            p.drawPolygon(QPolygonF([QPointF(x, y) for x, y in
                                     [(0,-4),(19,-4),(19,-10),(38,0),(19,10),(19,4),(0,4)]]))
            p.drawEllipse(QPointF(), 7, 7)
            p.restore()
        ink.rect(9, 9, 102, 24, 5, RECESS)
        ink.label(60, 21, '+Y ↑    +X →', 12, SOFT, 600, 'center')


def can_save(ui):
    link = ui.mission_link
    return bool(link and link.online and not link.requested and
                (ui.live.get('drive_state') or {}).get('can_save_map') is True and
                not (ui.controller and (ui.controller.armed or ui.controller.pending)))


class MapDialog(QDialog):
    def __init__(self, ui, saving=False):
        super().__init__(ui if saving else None)
        self.ui, self.saving = ui, saving
        self.proc = self.selection = None
        self.setWindowTitle('UGV02   ·   Maps')
        self.setStyleSheet(STYLE)
        box = QVBoxLayout(self)
        box.setContentsMargins(22, 19, 22, 18)
        box.setSpacing(12)
        box.addWidget(label('Save a map' if saving else 'Start a map session', 'title'))
        if saving:
            self.setMinimumWidth(540)
            box.addWidget(label('Save the current grid and SLAM graph together on the Pi.', 'caption'))
            self.name = QLineEdit()
            self.name.setPlaceholderText('Map name, e.g. Ground floor 1')
            self.name.setMaxLength(48)
            self.name.textChanged.connect(self.refresh)
            box.addWidget(self.name)
        else:
            self.setMinimumWidth(704)
            self.modes = QButtonGroup(self)
            buttons = []
            for i, text in enumerate(MODES.values()):
                b = button(text)
                b.setCheckable(True)
                self.modes.addButton(b, i)
                buttons.append(b)
            buttons[0].setChecked(True)
            self.modes.idClicked.connect(self.select)
            row(box, *buttons, None)
            self.info = label('', 'caption')
            box.addWidget(self.info)
            self.panel = QWidget()
            details = QVBoxLayout(self.panel)
            details.setContentsMargins(0, 0, 0, 0)
            self.names = QComboBox()
            self.names.currentIndexChanged.connect(self.select)
            self.canvas = PoseCanvas()
            self.canvas.changed.connect(self.refresh)
            self.home = button('Use origin · 0°', self.canvas.use_origin)
            self.names.setMinimumWidth(250)
            row(details, self.names, None, self.home, button('Fit', self.canvas.fit))
            details.addWidget(self.canvas, 1)
            details.addWidget(label('Drag from the rover centre towards its front.    Scroll to zoom  ·  Right-drag to pan', 'caption'))
            box.addWidget(self.panel)
            self.panel.hide()
        self.message = label('', 'caption')
        self.message.setWordWrap(True)
        self.message.setMinimumHeight(32)
        box.addWidget(self.message)
        self.retry = button('Refresh', self.list_maps)
        self.retry.hide()
        self.submit = button('Save map' if saving else 'Start session', self.apply, 'primary')
        self.cancel = button('Cancel', self.reject)
        row(box, self.retry, None, self.cancel, self.submit)
        for b in self.findChildren(QPushButton):
            b.setAutoDefault(False)
        if saving:
            self.refresh()
        else:
            self.list_maps()

    @property
    def mode(self):
        return list(MODES)[self.modes.checkedId()]

    def list_maps(self):
        self.send({'op': 'list'}, 'Checking the rover for an active session and saved maps…')

    def select(self):
        if self.proc:
            return
        new = self.mode == 'new'
        centre = self.frameGeometry().center()
        self.panel.setVisible(not new)
        self.info.setText({
            'new': 'Build a fresh map. The current position and heading become the origin.',
            'continue': 'Extend a saved map. Save the updated version under a new name.',
            'localize': 'Navigate on a saved map without adding to its pose graph.'
        }[self.mode])
        self.canvas.load(None)
        self.home.setEnabled(False)
        if self.isVisible():
            self.layout().activate()
            self.resize(self.width(), self.minimumSizeHint().height() if new else max(556, self.height()))
            frame = self.frameGeometry()
            frame.moveCenter(centre)
            bounds = self.screen().availableGeometry()
            self.move(frame.x(), max(bounds.top(), min(frame.y(), bounds.bottom()-frame.height())))
        if new:
            self.message.setText('Existing maps stay on the Pi. Save this session from the Session tab before stopping.')
            self.submit.setEnabled(True)
        elif self.names.count():
            self.send(dict(op='preview', name=self.names.currentText()), 'Loading the saved map…')
        else:
            self.message.setText('No saved maps yet. Start a new map, then choose Save map on the Session tab.')
            self.submit.setEnabled(False)

    def refresh(self):
        if self.proc:
            return
        if self.saving:
            self.submit.setEnabled(bool(self.name.text().strip()))
            self.message.setText('Park and disarm. Wait for the map to settle, then save under a new name.')
        else:
            pose = self.canvas.pose
            self.submit.setEnabled(bool(pose and self.canvas.anchor is None))
            if pose:
                x, y, yaw = pose
                bearing = round(-math.degrees(yaw), 1) % 360
                self.message.setText(f'X {x:+.2f} m     Y {y:+.2f} m     Bearing {bearing:.1f}° clockwise from +X')
            else:
                self.message.setText('Set the starting pose on clear floor. Match the rover’s actual position and direction.')

    def apply(self):
        if self.saving:
            if not can_save(self.ui):
                self.message.setText('Wait for a connected, stationary rover with drive disarmed and no running mission.')
                return
            self.send(dict(op='save', name=self.name.text().strip()), 'Saving on the Pi. Keep the rover parked…')
        else:
            self.selection = dict(mode=self.mode)
            if self.mode != 'new':
                if not self.canvas.pose or self.canvas.anchor is not None:
                    return
                self.selection.update(name=self.names.currentText(), pose=self.canvas.pose)
            self.accept()

    def send(self, data, message):
        self.submit.setEnabled(False)
        self.retry.hide()
        self.message.setText(message)
        if self.saving:
            self.name.setEnabled(False)
            self.cancel.setEnabled(False)
        else:
            self.names.setEnabled(False)
            for b in self.modes.buttons():
                b.setEnabled(False)
        try:
            args = ssh_options(self.ui.host)
        except ValueError as exc:
            self.failed(str(exc))
            return
        command = ('source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash '
                   '&& exec python3 -B -m ugv_bringup.map_store')
        args.append(shlex.join(['docker','exec','-i','ugv_brain','bash','-c',command]))
        proc = self.proc = QProcess(self)
        proc.finished.connect(lambda *_: self.complete(proc, data))
        proc.errorOccurred.connect(lambda *_: self.complete(proc, data))
        timer = QTimer(proc)
        timer.setSingleShot(True)
        timer.timeout.connect(proc.kill)
        timer.start(75000 if self.saving else 25000)
        proc.start('ssh', args)
        proc.write(json.dumps(data).encode())
        proc.closeWriteChannel()

    def failed(self, error):
        self.message.setText(error)
        if self.saving:
            self.name.setEnabled(True)
            self.cancel.setEnabled(True)
            self.submit.setEnabled(True)
        else:
            self.submit.setEnabled(False)
            self.retry.show()

    def complete(self, proc, data):
        if self.proc is not proc:
            return
        self.proc = None
        proc.deleteLater()
        if not self.saving and data['op'] == 'preview':
            self.enable_choices()
        try:
            result = json.loads(bytes(proc.readAllStandardOutput()))
            if result.get('error'):
                self.failed(str(result['error'])[:200])
            elif self.saving and result['saved'] == data['name']:
                self.ui.log_offset = 0
                self.ui.live.log('SLAM', 'Saved map and pose graph · '+data['name'])
                self.accept()
            elif data['op'] == 'list':
                if result['active'] is True:
                    self.accept()  # No selection on reattach.
                    return
                self.names.blockSignals(True)
                self.names.clear()
                self.names.addItems(result['names'])
                self.names.blockSignals(False)
                self.enable_choices()
                self.select()
            else:
                self.canvas.load(decode_grid(result['grid']))
                self.home.setEnabled(self.canvas.free(0., 0.))
                self.refresh()
        except (ValueError, KeyError, TypeError, AttributeError, OverflowError, zlib.error):
            self.failed('Could not confirm the map request. Check the Pi build and SSH connection.')

    def enable_choices(self):
        self.names.setEnabled(True)
        for b in self.modes.buttons():
            b.setEnabled(True)

    def reject(self):
        if self.proc:
            if self.saving:
                return
            proc, self.proc = self.proc, None
            proc.kill()
            proc.waitForFinished(500)
        super().reject()
