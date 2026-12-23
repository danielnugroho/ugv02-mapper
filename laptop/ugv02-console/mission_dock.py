"""Persistent live controls, visually separate from the offline simulator."""
from PyQt6.QtCore import Qt, QEvent
from PyQt6.QtWidgets import (QApplication, QMessageBox, QHBoxLayout, QVBoxLayout,
                             QWidget, QSizePolicy)
from mission_ui import STYLE, label, button
from mission import COMMANDS
from paint import AMBER, MINT, RED


class MissionDock(QWidget):
    HEIGHT = 84

    def __init__(self, window, link):
        super().__init__(window)
        self.ui, self.link = window, link
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground)
        self.setObjectName('missionDock')
        self.setStyleSheet(STYLE + '''
            QWidget#missionDock {background:#192129; border-top:1px solid #4d6577;}
            QPushButton#abort:enabled {background:#602d32; color:#ffbdbd; border-color:#b05455;}
            QPushButton#pause:enabled {background:#ffc16d; color:#181d22;}
        ''')
        layout = QVBoxLayout(self)
        layout.setContentsMargins(15, 8, 15, 10)
        layout.setSpacing(5)
        top = QHBoxLayout()
        top.setSpacing(16)
        self.title = label('ROVER')
        self.title.setStyleSheet('font-size:14px; font-weight:700; color:'+MINT)
        self.detail = label('')
        self.detail.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        top.addWidget(self.title)
        top.addWidget(self.detail, 1)
        layout.addLayout(top)
        strip = QHBoxLayout()
        layout.addLayout(strip)
        self.note = label('')
        self.note.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        strip.addWidget(self.note, 1)
        self.buttons = {}
        for action, text in [('stage','Upload'), ('start','Start mission'), ('continue','Continue'),
                             ('skip','Skip step'), ('resume','Resume'), ('pause','Pause'), ('abort','Abort')]:
            b = button(text, lambda a=action: self.request(a),
                       'primary' if action in ('start', 'resume') else action)
            self.buttons[action] = b
            strip.addWidget(b)
        self.setCursor(Qt.CursorShape.ArrowCursor)
        QApplication.instance().installEventFilter(self)
        self.refresh()

    def eventFilter(self, obj, event):
        if (event.type() == QEvent.Type.KeyPress and self.isVisible() and self.link.active
                and QApplication.activeWindow() is self.ui and event.key() in (Qt.Key.Key_Space, Qt.Key.Key_Escape)):
            if not event.isAutoRepeat() and self.link.status['state'] in ('running','waiting','stopping'):
                self.request('pause')
            return True
        return False

    def confirm_exit(self):
        if not self.link.active:
            return True
        independent = self.link.plan['radio'] == 'independent'
        msg = ('The rover can keep driving without the console.' if independent else
               'The rover will pause when supervision expires.')
        return self.ask('Disconnect from mission?', msg+'\nTo end the mission, choose No, then Abort.')

    def ask(self, title, message):
        b = QMessageBox.StandardButton
        return QMessageBox.question(self, title, message, b.Yes | b.No, b.No) == b.Yes

    def request(self, action):
        link, editor = self.link, self.ui.editor
        s = link.status
        if not link.online:
            return
        plan = editor.payload() if action == 'stage' else None
        if action == 'stage':
            editor.pause()
            if not plan or link.active:
                return
        if action in ('start','resume','skip','continue'):
            if action == 'start' and (not self.ui.editing or editor.payload() != link.plan):
                return
            mission = link.plan
            step = mission['steps'][s['step']-1]
            warning = f"Step {s['step']}  ·  {step[0]}  {', '.join(map(str,step[1:]))}"
            if action == 'skip':
                warning += '\nSkip this step and continue from the current position?'
            if mission['radio'] == 'independent':
                warning += '\nIndependent mode can keep moving if radio contact is lost.'
            if mission['failure'] == 'skip':
                warning += '\nA failed step can be skipped from an unexpected position.'
            if any(row[0]=='G' for row in mission['steps']):
                warning += '\nNav2 may arrive at a different heading. Check any following relative moves.'
            if mission['steps'][-1] == ['R', 0]:
                warning += '\nThis plan repeats indefinitely.'
            if not self.ask('Allow physical rover motion?',
                            f"{action.title()} the uploaded mission on {self.ui.host}?\n"
                            f"Radio loss = {mission['radio']}    Failure = {mission['failure']}\n"
                            +warning+'\nCheck the area and keep the physical power cutoff accessible.'):
                return
            if (s['revision'], s['epoch']) != (link.status.get('revision'), link.status.get('epoch')):
                return
            editor.pause()
        if not link.send(action, plan):
            self.note.setText('Request not sent. Check the rover connection.')

    def refresh(self):
        link, editor = self.link, self.ui.editor
        s = link.status
        state, plan = s.get('state', 'idle'), link.plan
        online = link.online
        editor.observe(link)
        ready = online and not s.get('inhibit')
        draft = editor.payload() if self.ui.editing else None
        self.title.setText('ROVER    /    '+(state.upper() if online else 'LINK UNCONFIRMED'))
        self.title.setStyleSheet('font-size:14px; font-weight:700; color:'+(
            RED if not online else AMBER if state in ('paused','stopping','waiting') else MINT))
        detail = ''
        if plan:
            step = plan['steps'][s['step']-1]
            count = len(plan['steps']) - int(plan['steps'][-1][0] == 'R')
            detail = (f"Pass {s['lap']}   ·   Step {s['step']}/{count}    "
                      f"{COMMANDS[step[0]][0]}  {', '.join(f'{x:g}' for x in step[1:])}"
                      f"    /    {plan['radio'].title()}    /    Failure = {plan['failure']}")
            if s.get('remaining') is not None:
                detail += f"    /    Nav2 {s['remaining']:.2f} m left"
        self.detail.setText(detail)
        note = (link.error or s.get('inhibit') or s.get('reason') or s.get('last_failure')
                or ('Review the uploaded plan.' if plan else 'Upload a plan in Missions. Upload does not start motion.'))
        if not online:
            note = (link.error or 'Connecting to the onboard supervisor…')
            if link.active:
                note = 'Motion unconfirmed. '+('Independent mission may continue.' if plan['radio']=='independent'
                                               else 'Awaiting supervised stop status.')
        elif s.get('cancelling'):
            note = 'Motion inhibited. Waiting for Nav2 to confirm cancellation.'
        elif plan and not link.active and self.ui.editing and plan != draft:
            note = 'Draft differs from rover.  '+note
        elif state == 'running' and not s.get('last_failure'):
            note = 'Space or Esc pauses the rover. Monitor shows live video and SLAM.'
        self.note.setText(note)
        self.note.setToolTip(note + ('\n'+s['last_failure'] if s.get('last_failure') else ''))
        self.note.setStyleSheet('color:'+(AMBER if link.error or not online or s.get('inhibit') else '#dae4eb'))
        enabled = dict(stage=online and bool(draft) and not link.active,
                       start=ready and state == 'ready' and draft == plan and bool(draft),
                       pause=online and state in ('running','waiting','stopping'),
                       resume=ready and state == 'paused', skip=ready and state == 'paused' and not s.get('deferred'),
                       abort=online and link.active, **{'continue':online and state == 'waiting'})
        for name, b in self.buttons.items():
            b.setEnabled(enabled[name])
            b.setVisible(name in ('abort','pause') or
                         (name in ('stage','start') and not link.active) or
                         (name in ('resume','skip') and state == 'paused') or
                         (name == 'continue' and state == 'waiting'))
