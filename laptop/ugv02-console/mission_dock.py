"""Persistent live controls, visually separate from the offline simulator."""
from PyQt6.QtCore import Qt, QEvent
from PyQt6.QtWidgets import (QApplication, QDialog, QMessageBox, QHBoxLayout, QVBoxLayout,
                             QRadioButton, QWidget, QSizePolicy)
from mission_ui import STYLE, label, button, row
from mission import COMMANDS
from paint import AMBER, MINT, RED
from rover_config import BRIDGE


EXPLORE_ROUTE = ('The rover uses G goals and can try other viewpoints. It tries to return to map origin '
                 '(G 0 0) even with incomplete coverage. The origin can differ from this position.')
EXPLORE_SAFETY = ('Nav2 may reverse repeatedly in 50 cm steps. Between goals the rover can move '
                  'forward or back, or retrace a curved path in reverse for up to '
                  f'{BRIDGE["exploration"]["backtrack_max_m"]:.2f} m. Keep the area behind it clear. '
                  'Use level ground and block stairs and drop-offs. Watch the rover and keep the '
                  'physical power cutoff accessible.')


class ExploreDialog(QDialog):
    """One confirmation for this run only, independent of the mission editor."""
    def __init__(self, parent, host):
        super().__init__(parent)
        self.setWindowTitle('Start exploration')
        self.setStyleSheet('''
            QRadioButton {spacing:9px;}
            QRadioButton:checked {color:#c0fa72; font-weight:600;}
            QRadioButton::indicator {width:12px; height:12px; border:2px solid #798897; border-radius:8px;}
            QRadioButton::indicator:checked {background:#c0fa72; border-color:#4a6140;}
        ''')
        self.setFixedWidth(520)
        box = QVBoxLayout(self)
        box.setContentsMargins(22, 20, 22, 20)
        box.setSpacing(12)
        box.addWidget(label(f'Explore on {host}', 'title'))

        def paragraph(text):
            line = label(text)
            line.setWordWrap(True)
            box.addWidget(line)

        paragraph('This replaces any uploaded plan. Your editor draft stays on the laptop. '
                  + EXPLORE_ROUTE)
        box.addWidget(label('RADIO LOSS', 'caption'))
        supervised = QRadioButton('Supervised   /   Pause if the console disconnects')
        self.independent = QRadioButton('Independent   /   Continue mapping and return without the console')
        box.addWidget(supervised)
        box.addWidget(self.independent)
        supervised.setChecked(True)
        warning = label('While disconnected you cannot pause or abort from the laptop.')
        warning.setWordWrap(True)
        warning.setStyleSheet('color:'+AMBER)
        box.addWidget(warning)
        paragraph(EXPLORE_SAFETY)
        cancel = button('Cancel', self.reject)
        start = button('Start Explore', self.accept, 'primary')
        start.setAutoDefault(False)
        cancel.setDefault(True)
        row(box, None, cancel, start)
        # Qt's preferred height assumes a wider dialog and clips wrapped warnings.
        self.ensurePolished()
        self.setMinimumHeight(box.totalHeightForWidth(self.width()))


class MissionDock(QWidget):
    HEIGHT = 90

    def __init__(self, window, link):
        super().__init__(window)
        self.ui, self.link = window, link
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground)
        self.setObjectName('missionDock')
        self.setStyleSheet(STYLE + '''
            QWidget#missionDock {background:#192129; border-top:1px solid #4d6577;}
            QPushButton#abort:enabled {background:#602d32; color:#ffbdbd; border-color:#b05455;}
            QPushButton#manual:enabled, QPushButton#mission:enabled {
                color:#a3d8ff; background:#193448; border-color:#487699;
            }
            QPushButton#manual:hover, QPushButton#mission:hover {background:#29506c;}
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
        for action, text in [('manual','Take manual control'), ('mission','Mission control'),
                             ('explore','Explore'),
                             ('restart','Restart mission'), ('retry','Repeat step'), ('stage','Upload'), ('start','Start mission'), ('continue','Continue'),
                             ('skip','Skip step'), ('resume','Resume'), ('pause','Pause'), ('abort','Abort')]:
            b = button(text, lambda a=action: self.request(a),
                       'primary' if action in ('start', 'resume') else action)
            self.buttons[action] = b
            (top if action in ('manual','mission') else strip).addWidget(b)
        self.buttons['manual'].setToolTip('Stop the mission, cancel navigation and open Monitor with drive locked.')
        self.buttons['mission'].setToolTip('Stop manual driving and open Missions. Motion requires confirmation.')
        self.buttons['explore'].setToolTip('Choose Supervised or Independent exploration. The Pi selects goals and returns to map origin.')
        self.setCursor(Qt.CursorShape.ArrowCursor)
        QApplication.instance().installEventFilter(self)
        self.refresh()

    def eventFilter(self, obj, event):
        if (event.type() != QEvent.Type.KeyPress or not self.isVisible()
                or QApplication.activeWindow() is not self.ui
                or event.key() not in (Qt.Key.Key_Space, Qt.Key.Key_Escape)):
            return False
        ctrl = self.ui.controller
        if ctrl:
            if not (ctrl.armed or ctrl.pending):
                return False
            if not event.isAutoRepeat():
                ctrl.stop('Space pressed' if event.key() == Qt.Key.Key_Space else 'Esc pressed')
                self.ui.pressed = self.ui.focus_id = ''
            return True
        if self.link.active:
            if not event.isAutoRepeat() and self.link.status['state'] in ('running','waiting','stopping'):
                self.request('pause')
            return True
        return False

    def confirm_exit(self):
        if self.ui.controller:
            self.ui.controller.stop('Disconnecting')
        if not self.link.pending_explore and (not self.link.active or self.link.status.get('state') == 'paused'):
            return True
        msg = ('The rover can keep driving without the console.' if self.link.independent else
               'The rover will pause when supervision expires.')
        if self.link.pending_explore or self.link.status.get('survey'):
            return self.ask('Disconnect from Explore?', msg+'\nDisconnecting does not abort the run.')
        return self.ask('Disconnect from mission?', msg+'\nTo end the mission, choose No, then Abort.')

    def ask(self, title, message):
        b = QMessageBox.StandardButton
        return QMessageBox.question(self, title, message, b.Yes | b.No, b.No) == b.Yes

    def request(self, action):
        link, editor = self.link, self.ui.editor
        s = link.status
        if not link.online:
            return
        if s.get('switching') or (link.requested and action not in ('pause','abort')):
            return
        if action in ('manual', 'mission'):
            if action == s.get('mode'):
                return
            if self.ui.controller:
                self.ui.controller.stop('Switching to mission control')
            if link.send(action):
                self.refresh()
            else:
                self.note.setText('Control change unconfirmed. Check the rover.')
            return
        if s.get('mode') != 'mission':
            return
        if action == 'explore' or (action == 'resume' and s.get('survey')):
            if (link.pending_explore or not s.get('can_explore') or s.get('inhibit') or
                    (action == 'explore' and link.active) or
                    (action == 'resume' and s['state'] != 'paused')):
                return
            editor.pause()
            radio = None
            if action == 'explore':
                dialog = ExploreDialog(self, self.ui.host)
                accepted = dialog.exec()
                radio = 'independent' if dialog.independent.isChecked() else 'supervised'
                dialog.deleteLater()
                # Restore the window that handles Space and Esc after the modal.
                self.ui.activateWindow()
                if not accepted:
                    return
            else:
                survey = s['survey']
                if survey.get('coverage'):
                    prompt = (f'Retry the return to map origin (G 0 0) on {self.ui.host}? '
                              f"Coverage is {survey['coverage']}. This retries only the return trip.")
                else:
                    prompt = f'Resume exploration from here on {self.ui.host}?\n\n'+EXPLORE_ROUTE
                warning = ('Independent mode can keep driving without the console. '
                           'You cannot pause or abort while disconnected.' if link.independent else
                           'Supervised mode pauses motion if the console disconnects.')
                if not self.ask('Allow exploration?', '\n\n'.join((prompt, warning, EXPLORE_SAFETY))):
                    return
            if (s['revision'], s['epoch']) != (link.status.get('revision'), link.status.get('epoch')):
                return
            if not link.send(action, radio=radio):
                self.note.setText('Request not sent. Check the rover connection.')
            return
        if s.get('survey') and link.active and action not in ('abort', 'pause'):
            return
        plan = editor.payload() if action == 'stage' else None
        if action == 'stage':
            editor.pause()
            if not plan or link.active:
                return
        if action in ('start','resume','skip','continue','restart','retry'):
            if action == 'start' and (not self.ui.editing or editor.payload() != link.plan):
                return
            mission = link.plan
            number = 1 if action == 'restart' else s['step']
            step = mission['steps'][number-1]
            warning = f"Step {number}  ·  {step[0]}  {', '.join(map(str,step[1:]))}"
            if action == 'restart':
                warning += '\nBegin pass 1 at the current pose. The map stays live.'
            elif action == 'retry':
                warning += '\nRepeat the full movement from the current pose.'
            elif action == 'resume' and s.get('deferred'):
                warning += '\nThis step has finished. Advance to the next step.'
            elif action == 'resume' and s.get('relative') is not None:
                warning += f"\nFinish {self.remaining(s, step)} from the current pose."
            elif action == 'resume' and step[0] == 'G':
                warning += '\nAsk Nav2 to replan to the same map goal from here.'
            elif action == 'skip':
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
                            f"{self.buttons[action].text()} on {self.ui.host}?\n"
                            f"Radio loss = {mission['radio']}    Failure = {mission['failure']}\n"
                            +warning+'\nCheck the area and keep the physical power cutoff accessible.'):
                return
            if (s['revision'], s['epoch']) != (link.status.get('revision'), link.status.get('epoch')):
                return
            editor.pause()
        if not link.send(action, plan):
            self.note.setText('Request not sent. Check the rover connection.')

    @staticmethod
    def remaining(status, step):
        value = status['relative']
        if step[0] == 'T':
            return f"{value:.1f}° {'left' if step[1] < 0 else 'right'}"
        return f"{value:.2f} m {'backward' if step[1] < 0 else 'forward'}"

    def refresh(self):
        link, editor = self.link, self.ui.editor
        s = link.status
        state, plan = s.get('state', 'idle'), link.plan
        online = link.online
        mode = s.get('mode')
        switching = s.get('switching') or link.requested
        manual = mode == 'manual'
        mission = mode == 'mission' and not switching
        paused = mission and state == 'paused'
        survey = s.get('survey')
        relative = paused and plan and not s.get('deferred') and plan['steps'][s['step']-1][0] in ('D','T')
        editor.observe(link)
        ready = online and not s.get('inhibit')
        draft = editor.payload() if self.ui.editing else None
        title = 'MANUAL' if manual else 'MISSION    /    '+state.upper()
        if survey and not manual:
            title = 'EXPLORE  /  '+state.upper()
        if manual and link.active:
            title += '    /    EXPLORATION PAUSED' if survey else '    /    MISSION PAUSED'
        if switching:
            title = 'SWITCHING TO '+switching.upper()
        incomplete = mission and survey and survey.get('coverage') == 'incomplete'
        if incomplete and state == 'completed':
            title = 'EXPLORE    /    INCOMPLETE COVERAGE'
        self.title.setText(title if online else 'LINK UNCONFIRMED')
        self.title.setStyleSheet('font-size:14px; font-weight:700; color:'+(
            RED if not online else AMBER if incomplete or state in ('paused','stopping','waiting') else MINT))
        detail = ''
        if survey:
            legs = survey['legs']
            detail = f"{survey['radio'].title()} · {legs} {'viewpoint' if legs == 1 else 'viewpoints'} reached"
            if state == 'running':
                detail += ' · '+survey['detail']
        if plan:
            step = plan['steps'][s['step']-1]
            count = len(plan['steps']) - int(plan['steps'][-1][0] == 'R')
            detail = (f"Pass {s['lap']}   ·   Step {s['step']}/{count}    "
                      f"{COMMANDS[step[0]][0]}  {', '.join(f'{x:g}' for x in step[1:])}"
                      f"    /    {plan['radio'].title()}    /    Failure = {plan['failure']}")
            if s.get('remaining') is not None:
                detail = f"Nav2 {s['remaining']:.2f} m left    /    " + detail
            if s.get('relative') is not None and state == 'paused' and not s.get('deferred'):
                detail = (f"Step {s['step']}/{count}    /    {self.remaining(s, step)} remaining"
                          f"    /    Pass {s['lap']}    /    {plan['radio'].title()}")
        if s.get('cancelling') and s.get('reason'):
            # The lower strip is reserved for the cancellation warning.
            detail += '    /    '+s['reason']
        self.detail.setText(detail)
        self.detail.setToolTip(detail)
        idle = ('Choose Explore or upload a plan in Missions.' if s.get('can_explore')
                else 'Upload a plan in Missions. Upload does not start motion.')
        note = (link.error or s.get('inhibit') or s.get('reason') or s.get('last_failure')
                or ('Review the uploaded plan.' if plan else idle))
        if not online:
            note = (link.error or 'Connecting to the onboard supervisor…')
            if link.independent and (link.pending_explore or (survey and link.active and state != 'paused')):
                note = 'Motion unconfirmed. Independent Explore may continue without the console.'
            elif manual or switching:
                note = 'Control unconfirmed. Check the rover before continuing.'
            elif link.active and state == 'paused':
                note = 'Last reported state was paused. Check the rover before continuing.'
            elif link.active:
                note = 'Motion unconfirmed. '+('Independent mission may continue.' if link.independent
                                               else 'Awaiting supervised stop status.')
        elif link.pending_explore:
            note = f'Waiting for the rover to confirm {link.pending_explore.title()} Explore.'
        elif s.get('cancelling'):
            note = 'Motion inhibited. Waiting for Nav2 to confirm cancellation.'
        elif switching:
            note = ('Waiting for fresh wheel standstill.' if s.get('switching') else
                    'Waiting for the rover to confirm the change. Check that motion stops.')
        elif manual:
            note = link.error or ('Reposition in Monitor. Return to mission control when ready.' if link.active
                                  else 'Drive in Monitor. Select Mission control to upload or run a plan.')
        elif paused and s.get('reason'):
            # Readiness can change while the original pause stays in force.
            reasons = dict.fromkeys(filter(None, (s['reason'], s.get('inhibit'), link.error)))
            note = '  ·  '.join(reasons)
            if note == 'Manual takeover':
                note += '  ·  Choose how to continue from this pose.'
        elif plan and not link.active and self.ui.editing and plan != draft:
            note = 'Draft differs from rover.  '+note
        elif state == 'running' and not s.get('last_failure'):
            note = 'Space or Esc pauses the rover. Monitor shows live video and SLAM.'
            if survey and s.get('remaining') is not None:
                note = f"{s['remaining']:.2f} m left  ·  Space or Esc pauses the rover."
        self.note.setText(note)
        self.note.setToolTip(note + ('\n'+s['last_failure'] if s.get('last_failure') else ''))
        self.note.setStyleSheet('color:'+(AMBER if link.error or not online or s.get('inhibit') else '#dae4eb'))
        resume = 'Resume'
        if paused and survey:
            resume = 'Retry return' if survey.get('coverage') else 'Resume exploration'
        elif paused:
            if s.get('deferred'):
                resume = 'Advance'
            elif s.get('relative') is not None:
                resume = 'Finish remaining'
            elif step[0] == 'G':
                resume = 'Retry goal'
        self.buttons['resume'].setText(resume)
        enabled = dict(manual=mission, mission=manual, stage=bool(draft) and not link.active,
                       explore=ready and not link.active and not link.pending_explore and s.get('can_explore'),
                       start=ready and state == 'ready' and draft == plan and bool(draft),
                       pause=state in ('running','waiting','stopping'),
                       resume=ready and paused and not link.pending_explore, skip=ready and paused and not s.get('deferred'),
                       retry=ready and relative, restart=ready and paused,
                       abort=link.active, **{'continue':state == 'waiting'})
        visible = {'mission'} if manual else {'manual'}
        if mission:
            if not link.active:
                visible.update(('stage','start'))
                if s.get('can_explore'):
                    visible.add('explore')
            else:
                visible.add('abort')
                if paused and survey:
                    visible.add('resume')
                elif paused:
                    visible.update(('restart','resume'))
                    if relative:
                        visible.add('retry')
                    if not s.get('deferred'):
                        visible.add('skip')
                else:
                    visible.add('pause')
                    if state == 'waiting':
                        visible.add('continue')
        if link.requested == 'manual' and not s.get('switching') and link.active:
            visible.update(('pause','abort'))
        for name, b in self.buttons.items():
            pending_stop = link.requested == 'manual' and not s.get('switching') and name in ('pause','abort')
            b.setEnabled(bool(online and (not switching or pending_stop) and name in visible and enabled[name]))
            b.setVisible(name in visible)
