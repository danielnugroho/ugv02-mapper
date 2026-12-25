"""Mission authoring and simulation. This widget receives no rover connection."""
from math import degrees
from pathlib import Path
from time import monotonic

from PyQt6.QtCore import Qt, QTimer, QSize, QSaveFile, QIODevice
from PyQt6.QtGui import QPainter, QTextCursor, QKeySequence, QShortcut
from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton, QComboBox, QMenu,
    QListWidget, QListWidgetItem, QStyledItemDelegate, QStyle, QPlainTextEdit,
    QStackedWidget, QDialog, QLineEdit, QMessageBox, QFileDialog, QSlider, QSizePolicy,
)

from mission import COMMANDS, EXAMPLES, POLICIES, FAILURES, RECOVERY, MAX_BYTES, pack, unpack, parse, parse_step
from mission_preview import Preview, Player
from hardware_profile import ORIGINAL
from mission_map import MissionMap
from paint import Ink, LIME, MINT, TEXT, DIM, BLUE, AMBER, RED, SOFT, families

STYLE = """
QWidget { color: #f0f3f5; font: 13px "Inter", "DejaVu Sans"; }
QWidget#editor {background: #0d1013;}
QDialog, QMenu, QComboBox QAbstractItemView {background:#181d22; color:#f0f3f5;}
QFrame#panel, QWidget#panel {background:#181d22; border:1px solid #2e353b; border-radius:11px;}
QLabel {background:transparent; border:none;}
QLabel#title {font-size:17px; font-weight:600;}
QLabel#caption {font-size:12px; color:#aab5bf;}
QPushButton, QComboBox, QLineEdit {
 background:#222a30; padding:6px 10px; border:1px solid #39434c; border-radius:6px; font-weight:600;
}
QPushButton:hover, QComboBox:hover, QMenu::item:selected {background:#303b43;}
QPushButton:focus, QComboBox:focus, QLineEdit:focus, QPlainTextEdit:focus {border-color:#7ecbff;}
QPushButton:checked, QPushButton#active { color:#c0fa72; background:#29392b; border-color:#4a6140;}
QPushButton#primary:enabled {color:#142012; background:#c0fa72; border-color:#c0fa72;}
QPushButton#primary:hover:enabled {background:#d7ffa6;}
QPushButton#danger:checked {background:#482d21; border-color:#956337; color:#ffc16d;}
QPushButton:disabled {background:#191f24; color:#69747d; border-color:#2d353a;}
QMenu::item {padding:8px 18px;}
QComboBox { padding-right:19px; }
QComboBox QAbstractItemView {selection-background-color:#364d38;}
QListWidget, QPlainTextEdit {background:#101418; border:1px solid #2e353b; border-radius:7px; padding:4px;}
QPlainTextEdit {font:14px "MONO"; color:#d9ebf8; selection-background-color:#344e62; padding:10px;}
QSlider::groove:horizontal {height:5px; background:#364149; border-radius:2px;}
QSlider::sub-page:horizontal {background:#c0fa72; border-radius:2px;}
QSlider::handle:horizontal {background:#c0fa72; width:13px; margin:-4px 0; border-radius:6px;}
QScrollBar:vertical {background:#12171b; width:10px;}
QScrollBar::handle:vertical {background:#47545c; min-height:20px; border-radius:4px;}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {height:0;}
"""


def label(text, style=''):
    widget = QLabel(text)
    widget.setTextFormat(Qt.TextFormat.PlainText)
    widget.setObjectName(style)
    return widget


def button(text, callback=None, style='', tip=''):
    b = QPushButton(text)
    if callback:
        b.clicked.connect(lambda: callback())
    b.setObjectName(style)
    b.setToolTip(tip)
    b.setCursor(Qt.CursorShape.PointingHandCursor)
    return b


def combo(items):
    widget = QComboBox()
    widget.addItems(items)
    return widget


def row(box, *items):
    layout = QHBoxLayout()
    layout.setSpacing(7)
    for item in items:
        if item is None:
            layout.addStretch()
        else:
            layout.addWidget(item)
    box.addLayout(layout)
    return layout


def panel(container, stretch):
    w = QWidget()
    w.setObjectName('panel')
    box = QVBoxLayout(w)
    box.setSpacing(10)
    box.setContentsMargins(15, 13, 15, 14)
    container.addWidget(w, stretch)
    return box


def duration(seconds):
    m, s = divmod(round(seconds), 60)
    return f'{m//60}:{m%60:02d}:{s:02d}' if m >= 60 else f'{m:02d}:{s:02d}'


class StepRow(QStyledItemDelegate):
    def sizeHint(self, option, index):
        return QSize(200, 48)

    def paint(self, p, option, index):
        p.save()
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        step = index.data(Qt.ItemDataRole.UserRole)
        ink = Ink(p)
        x, y, w = option.rect.x(), option.rect.center().y(), option.rect.width()
        selected = option.state & QStyle.StateFlag.State_Selected
        color = dict(D=MINT, T=BLUE, S=LIME, P=AMBER, W=AMBER, R=SOFT, G=BLUE)[step.op]
        if selected:
            ink.rect(x+1, y-21, w-2, 43, 6, '#253329', '#45573b')
        else:
            ink.line(x+9, y+24, x+w-9, y+24, '#232a30')
        ink.label(x+20, y, f'{index.row()+1:02}', 12, LIME if selected else DIM, 500, 'center', True)
        ink.rect(x+43, y-13, 27, 26, 5, '#253039')
        ink.label(x+56, y, step.op, 14, color, 700, 'center', True)
        ink.label(x+83, y, step.label, 14, TEXT, 600)
        ink.label(x+w-14, y, step.detail, 13, LIME if selected else SOFT, 500,
                  'right', True, limit=max(70, w-218))
        p.restore()


class StepDialog(QDialog):
    def __init__(self, parent, raw=''):
        super().__init__(parent)
        self.setWindowTitle('Edit step' if raw else 'Add step')
        self.setMinimumWidth(390)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 18, 18, 18)
        layout.setSpacing(12)
        self.kind = combo([op+'    '+info[0] for op, info in COMMANDS.items()])
        self.hint = label('', 'caption')
        self.value = QLineEdit()
        self.error = label('')
        self.error.setStyleSheet('color:'+RED)
        self.error.setWordWrap(True)
        for widget in (self.kind, self.hint, self.value, self.error):
            layout.addWidget(widget)
        ok = button('Apply' if raw else 'Add step', self.submit, 'primary')
        ok.setDefault(True)
        row(layout, None, button('Cancel', self.reject), ok)
        self.kind.currentIndexChanged.connect(self.kind_changed)
        self.kind_changed()
        if raw:
            self.kind.setCurrentIndex(list(COMMANDS).index(parse_step(raw).op))
            self.value.setText(raw.partition(':')[2].partition('#')[0].strip())
        self.value.setFocus()
        self.value.selectAll()

    def kind_changed(self):
        _, hint, default = COMMANDS[self.kind.currentText()[0]]
        self.hint.setText(hint)
        self.value.setText(default)
        self.error.clear()

    def submit(self):
        self.code = self.kind.currentText()[0] + ':' + self.value.text().strip()
        try:
            if '#' in self.code:
                raise ValueError('Add comments in Script view.')
            parse_step(self.code)
        except ValueError as exc:
            self.error.setText(str(exc))
            return
        self.accept()


class MissionEditor(QWidget):
    def __init__(self, parent):
        super().__init__(parent)
        self.setObjectName('editor')
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground)
        self.setStyleSheet(STYLE.replace('MONO', families()[1]))
        self.setCursor(Qt.CursorShape.ArrowCursor)
        self.timer = QTimer(self)
        self.timer.setInterval(33)
        self.timer.timeout.connect(self.tick)
        self.path, self.saved = None, ('', 'supervised', 'pause', 'pause')
        self.directory = Path.home() / 'Documents'
        self.plan = self.player = None
        self.loading = False
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        self.work = QWidget()
        outer.addWidget(self.work)
        self.run = None
        root = QVBoxLayout(self.work)
        root.setContentsMargins(18, 12, 18, 12)
        root.setSpacing(11)
        self.file_bar(root)
        middle = QHBoxLayout()
        middle.setSpacing(13)
        root.addLayout(middle, 1)
        self.transport(panel(middle, 56))
        self.step_editor(panel(middle, 44))
        self.status = label('')
        self.status.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.status.setMinimumWidth(110)
        self.check = button('Validate', self.validate)
        self.recovery = combo(['Pause for operator', 'Automatic recovery'])
        self.recovery.setToolTip('Supervised Nav2 goals only. A front stop can trigger a slow reverse\n'
                                 'of up to 25 cm and a new route, up to 3 times per goal.\n'
                                 'The offline preview does not simulate recovery.')
        self.recovery.currentIndexChanged.connect(self.update_title)
        footer = row(root, self.check, self.status, label('Obstacle recovery', 'caption'), self.recovery,
                     label('OFFLINE    /    Route preview', 'caption'))
        footer.setStretch(1, 1)
        for keys, action in (('Ctrl+N', self.new), ('Ctrl+O', self.open), ('Ctrl+S', self.save),
                             ('Ctrl+Shift+S', lambda: self.save(True))):
            shortcut = QShortcut(QKeySequence(keys), self.work)
            shortcut.setContext(Qt.ShortcutContext.WidgetWithChildrenShortcut)
            shortcut.activated.connect(action)
        name = next(iter(EXAMPLES))
        self.load(EXAMPLES[name].strip(), name=name)

    def observe(self, link):
        if not link.active:
            if self.run:
                self.run.hide()
                self.work.show()
            return
        if self.run is None:
            self.run = RunView()
            self.layout().addWidget(self.run)
        if not self.work.isHidden():
            self.pause()
            self.work.hide()
            self.run.show()
        self.run.follow(link.plan, link.status)

    def file_bar(self, root):
        self.title = label('', 'title')
        self.title.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.title.setMinimumWidth(100)
        examples = button('Examples')
        menu = QMenu(examples)
        for name in EXAMPLES:
            menu.addAction(name, lambda checked=False, n=name: self.example(n))
        examples.setMenu(menu)
        self.radio = combo(['Supervised', 'Independent'])
        self.radio.setToolTip('Supervised pauses the managed mission if contact is lost.\n'
                              'Independent continues. The legacy terminal executor ignores this setting.')
        self.radio.currentIndexChanged.connect(self.rebuild)
        self.failure = combo(['Pause', 'Abort', 'Skip'])
        self.failure.setToolTip('On step failure, pause for intervention, abort the mission, or skip the step.\n'
                                'Obstacle recovery is separate. The terminal executor ignores this setting.')
        self.failure.currentIndexChanged.connect(self.update_title)
        self.save_button = button('Save', self.save)
        self.save_as = button('Save as…', lambda: self.save(True))
        toolbar = row(root, self.title, button('New', self.new), button('Open…', self.open),
                      examples, self.save_button, self.save_as, None, label('Radio loss', 'caption'),
                      self.radio, label('Failure', 'caption'), self.failure)
        toolbar.setStretch(0, 2)
        toolbar.setStretch(6, 1)

    def transport(self, box):
        self.floor = combo(['Open grid', 'Sample workshop'])
        self.floor.currentIndexChanged.connect(self.rebuild)
        self.map = MissionMap()
        row(box, label('Route preview', 'title'), None, self.floor, button('Fit', self.map.fit))
        box.addWidget(self.map, 1)
        self.metrics, self.time = label(''), label('', 'caption')
        self.metrics.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.metrics.setStyleSheet('font-size:14px; font-weight:600;')
        row(box, self.metrics, self.time).setStretch(0, 1)
        self.seek = QSlider(Qt.Orientation.Horizontal)
        self.seek.setRange(0, 10000)
        self.seek.setMinimumHeight(17)
        self.seek.valueChanged.connect(self.scrub)
        box.addWidget(self.seek)
        self.back = button('‹', lambda: self.jump(-1), tip='Previous step')
        self.next = button('›', lambda: self.jump(1), tip='Next step')
        self.play = button('Simulate', self.toggle, 'primary')
        self.play.setMinimumWidth(95)
        self.reset = button('Reset', self.rewind)
        self.speed = combo(['1×', '2×', '5×', '10×', '20×'])
        self.speed.setCurrentIndex(2)
        self.loss = button('Lose link', self.lose, 'danger', 'Simulate loss of radio in playback only')
        self.loss.setCheckable(True)
        row(box, self.play, self.reset, self.back, self.next, self.speed, None, self.loss)
        self.message = label('', 'caption')
        self.message.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        row(box, self.message)

    def step_editor(self, box):
        self.visual = button('Visual', lambda: self.show_script(False))
        self.source = button('Script', lambda: self.show_script(True))
        for b in (self.visual, self.source):
            b.setCheckable(True)
        self.count = label('', 'title')
        self.line_number = label('', 'caption')
        row(box, self.count, None, self.line_number, self.visual, self.source)
        self.stack = QStackedWidget()
        self.steps = QListWidget()
        self.steps.setItemDelegate(StepRow(self.steps))
        self.steps.setUniformItemSizes(True)
        self.steps.currentRowChanged.connect(self.select_step)
        self.steps.itemDoubleClicked.connect(lambda: self.change('edit'))
        self.script = QPlainTextEdit()
        self.script.setPlaceholderText('D:1.0\nT:-90\nP:2')
        self.script.setTabChangesFocus(True)
        self.script.textChanged.connect(self.rebuild)
        self.script.cursorPositionChanged.connect(self.show_line)
        self.show_line()
        self.stack.addWidget(self.steps)
        self.stack.addWidget(self.script)
        box.addWidget(self.stack, 1)
        self.summary = label('', 'caption')
        self.summary.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        box.addWidget(self.summary)
        self.tools = QWidget()
        tools = QVBoxLayout(self.tools)
        tools.setContentsMargins(0, 0, 0, 0)
        self.actions = {}
        for key, title in [('add', '+ Add'), ('edit', 'Edit'), ('copy', 'Duplicate'),
                           ('up', '↑'), ('down', '↓'), ('delete', 'Delete')]:
            self.actions[key] = button(title, lambda k=key: self.change(k),
                                       'active' if key == 'add' else '', key.capitalize()+' step')
        row(tools, *self.actions.values())
        box.addWidget(self.tools)
        self.help = label('D metres   ·   T degrees (+ right)   ·   S m/s   ·   P pause\n'
                          'W wait   ·   G x,y[,yaw]   ·   R extra passes (0 forever)', 'caption')
        box.addWidget(self.help)
        self.show_script(False)

    @property
    def document(self):
        return (self.script.toPlainText(), POLICIES[self.radio.currentIndex()],
                FAILURES[self.failure.currentIndex()], RECOVERY[self.recovery.currentIndex()])

    def payload(self):
        if self.plan.errors:
            return None
        _, radio, failure, recovery = self.document
        plan = dict(radio=radio, failure=failure, steps=[[s.op, *s.args] for s in self.plan.steps])
        if recovery == 'auto':
            plan['recovery'] = recovery
        return plan

    @property
    def dirty(self):
        return self.document != self.saved

    def update_title(self):
        name = self.path.name if self.path else self.name
        self.title.setText(('• ' if self.dirty else '') + name)
        self.title.setToolTip(str(self.path or self.name))

    def load(self, text, policy='supervised', path=None, name='Untitled', failure='pause', recovery='pause'):
        self.loading = True
        self.name, self.path = name, path
        self.radio.setCurrentIndex(POLICIES.index(policy))
        self.failure.setCurrentIndex(FAILURES.index(failure))
        self.recovery.setCurrentIndex(RECOVERY.index(recovery))
        self.script.setPlainText(text)
        self.saved = self.document
        self.loading = False
        self.rebuild()
        self.show_script(bool(self.plan.errors and text.strip()))

    def confirm(self):
        self.pause()
        if not self.dirty:
            return True
        b = QMessageBox.StandardButton
        choice = QMessageBox.question(self, 'Unsaved mission', 'Save the changes to this mission?',
                                      b.Save | b.Discard | b.Cancel, b.Cancel)
        return choice == b.Discard or (choice == b.Save and self.save())

    def new(self):
        if self.confirm():
            self.load('')

    def example(self, name):
        if self.confirm():
            self.load(EXAMPLES[name].strip(), name=name)

    def open(self):
        if not self.confirm():
            return
        filename, _ = QFileDialog.getOpenFileName(self, 'Open mission', str(self.directory),
                                                   'Mission files (*.txt);;All files (*)')
        if not filename:
            return
        path = Path(filename)
        try:
            with path.open('rb') as f:
                text, policy, failure, recovery = unpack(f.read(MAX_BYTES+1).decode('utf-8'), with_recovery=True)
        except (OSError, ValueError) as exc:
            QMessageBox.warning(self, 'Cannot open mission', str(exc))
            return
        self.directory = path.parent
        self.load(text, policy, path, failure=failure, recovery=recovery)

    def save(self, choose=False):
        self.pause()
        path = self.path
        if self.plan.errors:
            self.validate()
            return False
        if choose or not path:
            dialog = QFileDialog(self, 'Save mission', str(path or self.directory), 'Mission files (*.txt)')
            dialog.setAcceptMode(QFileDialog.AcceptMode.AcceptSave)
            dialog.setDefaultSuffix('txt')
            if not dialog.exec():
                return False
            path = Path(dialog.selectedFiles()[0])
        try:
            data = pack(*self.document).encode('utf-8')
            target = QSaveFile(str(path))
            if (not target.open(QIODevice.OpenModeFlag.WriteOnly) or target.write(data) != len(data)
                    or not target.commit()):
                raise OSError(target.errorString())
        except (OSError, ValueError) as exc:
            QMessageBox.warning(self, 'Cannot save mission', str(exc))
            return False
        self.path, self.directory, self.saved = path, path.parent, self.document
        self.update_title()
        self.diagnostics('Saved locally')
        return True

    def show_line(self):
        self.line_number.setText(f'Line {self.script.textCursor().blockNumber()+1}')

    def show_script(self, enabled):
        self.stack.setCurrentIndex(int(enabled))
        self.visual.setChecked(not enabled)
        self.source.setChecked(enabled)
        self.tools.setVisible(not enabled)
        self.line_number.setVisible(enabled)
        self.summary.setVisible(not enabled)
        self.help.setVisible(enabled)
        if enabled:
            if self.steps.currentRow() >= 0:
                line = self.plan.steps[self.steps.currentRow()].line
                cursor = QTextCursor(self.script.document().findBlockByNumber(line-1))
                self.script.setTextCursor(cursor)
                self.script.ensureCursorVisible()
            self.script.setFocus()
        else:
            self.steps.setFocus()

    def change(self, key):
        self.pause()
        lines = self.script.toPlainText().split('\n')
        steps = self.plan.steps
        row = self.steps.currentRow()
        if key != 'add' and row < 0:
            return
        line = steps[row].line-1 if row >= 0 else 0
        if key in ('add', 'edit'):
            dialog = StepDialog(self, lines[line] if key == 'edit' else '')
            if not dialog.exec():
                return
            if key == 'edit':
                _, sep, note = lines[line].partition('#')
                lines[line] = dialog.code + (' #' + note if sep else '')
            else:
                row = len(steps) - int(bool(steps and steps[-1].op == 'R'))
                line = steps[row].line-1 if row < len(steps) else steps[-1].line if steps else len(lines)
                if not any(lines):
                    lines, line = [], 0
                lines.insert(line, dialog.code)
        elif key == 'delete':
            del lines[line]
            row = min(row, len(steps)-2)
        elif key == 'copy':
            lines.insert(line+1, lines[line])
            row += 1
        else:
            row += -1 if key == 'up' else 1
            other = steps[row].line-1
            lines[other], lines[line] = lines[line], lines[other]
        text = '\n'.join(lines)
        if any(s.partition('#')[0].strip() for s in lines):
            _, errors = parse(text)
            if errors:
                QMessageBox.warning(self, 'Cannot change step', errors[0][1])
                return
        cursor = self.script.textCursor()
        cursor.select(QTextCursor.SelectionType.Document)
        cursor.insertText(text)
        if not self.plan.errors:
            self.steps.setCurrentRow(row)
        elif self.plan.steps:
            self.validate()

    def select_step(self, row):
        if row < 0 or self.plan.errors:
            return
        if row < len(self.plan.visits) and self.plan.steps[row].op != 'R':
            self.seek_to(self.plan.visits[row].start)
        else:
            self.seek_to(self.plan.seconds)
            self.highlight(row)
        self.update_actions()

    def highlight(self, row):
        self.steps.blockSignals(True)
        self.steps.setCurrentRow(row)
        self.steps.blockSignals(False)
        self.update_actions()

    def update_actions(self):
        row = self.steps.currentRow()
        steps = self.plan.steps
        for name, b in self.actions.items():
            b.setEnabled(row >= 0 and not self.plan.errors)
        empty = not any(s.partition('#')[0].strip() for s in self.document[0].splitlines())
        self.actions['add'].setEnabled(not self.plan.errors or empty)
        if row < 0 or self.plan.errors:
            self.summary.setText('Use Script to fix the errors.' if self.document[0].strip() else
                                 'Double-click a step to edit it.')
            return
        repeat = steps[row].op == 'R'
        if repeat:
            self.summary.setText('One preview pass.' if self.plan.forever else
                                 f'{self.plan.laps} passes including the first run.')
        else:
            visit = self.player.visit if self.player.visit.row == row else self.plan.visits[row]
            x, y, yaw = visit.pose
            seconds = visit.end-visit.start
            time = 'Operator wait' if steps[row].op == 'W' and not steps[row].args[0] else f'~{seconds:.1f} s'
            self.summary.setText(f'{time}    /    End    X {x:+.2f}    Y {y:+.2f} m    Yaw {-degrees(yaw)%360:.0f}°')
        self.actions['copy'].setEnabled(not repeat)
        self.actions['up'].setEnabled(row > 0 and not repeat)
        self.actions['down'].setEnabled(row+1 < len(steps) and steps[row+1].op != 'R')

    def rebuild(self):
        if self.loading:
            return
        self.timer.stop()
        text, policy, _, _ = self.document
        workshop = bool(self.floor.currentIndex())
        self.last_visit = None
        self.plan = plan = Preview(text, workshop, getattr(self.window(), 'profile', ORIGINAL))
        eligible = policy == 'supervised' and any(s.op == 'G' for s in plan.steps)
        self.recovery.setEnabled(eligible)
        if not eligible:
            self.recovery.setCurrentIndex(0)
        self.player = Player(plan, policy)
        self.map.load(self.player, workshop)
        self.loss.setChecked(False)
        self.update_title()
        self.steps.blockSignals(True)
        self.steps.clear()
        if not plan.errors:
            for step in plan.steps:
                item = QListWidgetItem()
                item.setData(Qt.ItemDataRole.UserRole, step)
                item.setToolTip(f'Line {step.line}  ·  {step.label}  {step.detail}')
                self.steps.addItem(item)
        self.steps.blockSignals(False)
        count = self.steps.count()
        self.count.setText(f'{count} step' + ('' if count == 1 else 's'))
        for widget in (self.seek, self.loss, self.reset, self.save_button, self.save_as):
            widget.setEnabled(bool(count))
        self.diagnostics()
        self.render_player()
        self.update_actions()

    def diagnostics(self, prefix=''):
        issues = self.plan.errors or self.plan.warnings
        if issues:
            line, detail = issues[0]
            message = f'Line {line}  ·  {detail}' + (f'  (+{len(issues)-1})' if len(issues)>1 else '')
            color = RED if self.plan.errors else AMBER
        else:
            message, color = 'Plan valid   ·   ' + ('Sample floor checked' if self.floor.currentIndex()
                                                   else 'Open grid, no obstacle checks'), MINT
        if not self.plan.steps and not self.document[0].strip():
            message, color = 'Add a step or open an example to begin.', SOFT
        self.status.setStyleSheet('color:'+color)
        self.status.setText((prefix + '   /   ' if prefix else '') + message)
        self.status.setToolTip('\n'.join(f'Line {n}   {s}' for n, s in issues) or message)

    def validate(self):
        self.pause()
        errors, warnings = self.plan.errors, self.plan.warnings
        if errors:
            self.show_script(True)
            block = self.script.document().findBlockByNumber(errors[0][0]-1)
            cursor = QTextCursor(block)
            cursor.select(QTextCursor.SelectionType.LineUnderCursor)
            self.script.setTextCursor(cursor)
            self.script.centerCursor()
        issues = errors or warnings
        header = 'Fix the script before previewing.' if errors else 'Plan valid for offline playback.'
        details = '\n'.join(f'Line {n}    {s}' for n, s in issues[:12])
        if len(issues) > 12:
            details += f'\n… and {len(issues)-12} more.'
        message = header + ('\n\n'+details if details else '') + '\n\nNo live map or hardware checks.'
        QMessageBox.information(self, 'Mission validation', message)

    def render_player(self):
        player, plan = self.player, self.plan
        self.map.update()
        self.seek.blockSignals(True)
        self.seek.setValue(round(10000*player.clock/plan.seconds) if plan.seconds else 0)
        self.seek.blockSignals(False)
        self.play.setEnabled(bool(plan.visits) and not player.blocked)
        self.back.setEnabled(bool(plan.visits) and player.clock > 0)
        self.next.setEnabled(bool(plan.visits) and not player.finished)
        self.loss.setText('Restore link' if player.lost else 'Lose link')
        if not plan.visits:
            self.metrics.setText('No route')
            self.time.clear()
            self.play.setText('Simulate')
            self.message.setText('Select Validate to locate the error.' if self.document[0].strip() else
                                 'Start with + Add or type a plan in Script.')
            return
        visit = player.visit
        step = plan.steps[visit.row]
        row = self.steps.currentRow()
        repeat_selected = player.finished and row == len(plan.steps)-1 and plan.steps[-1].op == 'R'
        if row != visit.row and not repeat_selected:
            self.highlight(visit.row)
        elif self.last_visit is not visit:
            self.update_actions()
        self.last_visit = visit
        lap = '   ·   1 pass of ∞' if plan.forever else (
              f'   ·   Pass {visit.lap}/{plan.laps}' if plan.laps > 1 else '')
        self.metrics.setText(f'{plan.metres:.2f} m   ·   Step {visit.row+1}   {step.label}' + lap)
        self.time.setText(f'{duration(player.clock)}  /  ~{duration(plan.seconds)}' + (' + wait' if plan.waits else ''))
        if player.blocked:
            action, message = 'Paused', 'Link lost in simulation. Restore the link, then resume.'
        elif player.finished:
            action, message = 'Replay', 'Preview complete.' if not plan.forever else 'One preview pass complete.'
        elif player.awaiting:
            action = 'Continue'
            message = 'Operator wait. Continue to skip the remaining time.' if step.args[0] else 'Waiting for Continue.'
        else:
            action = 'Pause' if player.playing else 'Resume' if player.clock else 'Simulate'
            message = ('Supervised   ·   Link loss pauses playback until you resume.'
                       if player.policy == 'supervised' else 'Independent   ·   Playback continues on link loss.')
        if player.lost and not player.blocked:
            message = 'Link lost in simulation. Independent mode allows playback.'
        self.message.setStyleSheet('color:'+ (AMBER if player.lost else SOFT))
        self.message.setText(message)
        self.play.setText(action)
        self.metrics.setToolTip(self.metrics.text())

    def tick(self):
        now = monotonic()
        self.player.advance((now-self.last)*int(self.speed.currentText()[:-1]))
        self.last = now
        if not self.player.playing:
            self.timer.stop()
        self.render_player()

    def toggle(self):
        p = self.player
        if p.playing and not p.awaiting:
            self.pause()
            return
        waiting = p.awaiting
        p.play()
        if waiting:
            p.advance(0., release_wait=True)
        if p.playing:
            self.last = monotonic()
            self.timer.start()
        self.render_player()

    def lose(self):
        self.player.set_loss(self.loss.isChecked())
        if self.player.blocked:
            self.timer.stop()
        self.render_player()

    def pause(self):
        self.timer.stop()
        self.player.playing = False
        self.render_player()

    def seek_to(self, t):
        self.timer.stop()
        self.player.seek(t)
        self.render_player()

    def jump(self, direction):
        p = self.player
        index = p.index + direction
        if direction < 0 and p.clock > p.visit.start:
            index = p.index
        self.seek_to(self.plan.visits[max(0, index)].start if index < len(self.plan.visits) else self.plan.seconds)

    def rewind(self):
        self.player.set_loss(False)
        self.loss.setChecked(False)
        self.seek_to(0.)

    def scrub(self, value):
        self.seek_to(value * self.plan.seconds / 10000)


class RunView(QWidget):
    """Immutable rover snapshot, including after reconnect. Draft stays separate."""
    def __init__(self):
        super().__init__()
        self.revision = self.position = None
        main = QVBoxLayout(self)
        main.setContentsMargins(18, 12, 18, 12)
        self.title = label('Uploaded mission', 'title')
        self.policy = label('', 'caption')
        row(main, self.title, None, self.policy)
        body = QHBoxLayout()
        main.addLayout(body, 1)
        route = panel(body, 56)
        self.map = MissionMap()
        self.map.schematic = True
        row(route, label('Planned route', 'title'), None, button('Fit', self.map.fit))
        route.addWidget(self.map, 1)
        sequence = panel(body, 44)
        self.count = label('', 'title')
        sequence.addWidget(self.count)
        self.steps = QListWidget()
        self.steps.setItemDelegate(StepRow(self.steps))
        self.steps.setUniformItemSizes(True)
        self.steps.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        self.steps.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        sequence.addWidget(self.steps, 1)
        self.event = label('', 'caption')
        main.addWidget(self.event)

    def follow(self, plan, status):
        if self.revision != status['revision']:
            self.revision = status['revision']
            self.position = None
            text = '\n'.join(row[0]+':'+','.join(map(str, row[1:])) for row in plan['steps'])
            self.player = Player(Preview(text, profile=getattr(self.window(), 'profile', ORIGINAL)), plan['radio'])
            self.map.load(self.player, False)
            self.policy.setText(f"Radio loss   /   {plan['radio'].title()}      Failure   /   {plan['failure'].title()}"
                                + ('      Automatic recovery' if plan.get('recovery') else ''))
            self.steps.clear()
            for step in self.player.plan.steps:
                item = QListWidgetItem()
                item.setData(Qt.ItemDataRole.UserRole, step)
                self.steps.addItem(item)
        pos = status['lap'], status['step']
        if self.position != pos:
            self.position = pos
            lap, number = pos
            self.title.setText(f'Uploaded mission    /    Pass {lap}')
            self.count.setText(f'Step {number} of {sum(s.op != "R" for s in self.player.plan.steps)}')
            self.steps.setCurrentRow(number-1)
            visit = next((v for v in self.player.plan.visits
                          if v.row == number-1 and v.lap == (1 if self.player.plan.forever else lap)), None)
            if visit:
                self.player.seek(visit.start)
                self.map.update()
        self.event.setText(status['reason'] if status.get('recovering') else
                           status['last_failure'] or 'The rover keeps its own copy. Your editor draft is preserved.')
