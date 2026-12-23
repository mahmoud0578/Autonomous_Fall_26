"""Main window: layout and the 8 Hz update loop (low-power Pi 5 profile)."""
import math

from PyQt5.QtCore import QEvent, Qt, QTimer
from PyQt5.QtGui import QImage
from PyQt5.QtWidgets import (QApplication, QButtonGroup, QFrame, QGridLayout, QHBoxLayout, QLabel,
                             QPushButton, QVBoxLayout, QWidget)

from .core import PoseZero, RunLogger, RunManager, TouchCounter, wrap
from .widgets import (AMBER, BG, BLUE, GREEN, INK, LINE, MUTED, PANEL, RED, CameraView, History,
                      TrackView)

STYLE = f'''
QWidget {{ color: {INK}; font-family: "Ubuntu","Noto Sans","DejaVu Sans"; font-size: 14px; }}
MainWindow {{ background: {BG}; }}
QFrame#panel {{ background: {PANEL}; border: none; }}
QFrame#panel QLabel, QLabel {{ background: transparent; }}
QLabel[role="muted"] {{ color: {MUTED}; font-size: 13px; }}
QLabel[role="value"] {{ font-size: 19px; font-weight: bold; }}
QPushButton {{ background: {PANEL}; border: 1px solid {MUTED}; border-radius: 4px; padding: 6px 12px; }}
QPushButton:hover {{ border-color: {INK}; background: #F3F5F7; }}
QPushButton:pressed {{ background: {LINE}; }}
QPushButton:disabled {{ color: #7A838C; border-color: {LINE}; background: #EEF0F2; }}
QPushButton:checked {{ background: {INK}; color: white; border-color: {INK}; }}
QPushButton#start {{ background: {BLUE}; color: white; border-color: {BLUE}; font-size: 17px; font-weight: bold; }}
QPushButton#start:hover {{ background: #084FAE; }}
QPushButton#start:disabled {{ background: #EEF0F2; color: #7A838C; border-color: {LINE}; }}
QPushButton#estop {{ background: {RED}; color: white; border: none; font-size: 19px; font-weight: bold; }}
QPushButton#estop:hover {{ background: #A01212; }}
QPushButton#estop:disabled {{ background: #F6DADA; color: {RED}; }}
'''

STATE_TEXT = {'IDLE': 'Waiting', 'LANE_FOLLOWING': 'Following the lane',
              'SWITCH_LEFT': 'Changing to the left lane', 'SWITCH_RIGHT': 'Changing to the right lane',
              'FINISHED': 'Finished', 'ESTOP': 'Emergency stop'}
HEALTH = (('camera', 'Camera'), ('lane_view', 'Lane picture'), ('lane_offset', 'Lane offset'),
          ('heading_error', 'Heading error'), ('imu', 'IMU'), ('odom', 'Odometry'),
          ('range', 'Distance sensor'), ('state', 'State'))


def label(text='', role=None, align=None):
    w = QLabel(text)
    if role:
        w.setProperty('role', role)
    if align:
        w.setAlignment(align)
    return w


def button(text, slot=None, name=None, height=36, checkable=False):
    b = QPushButton(text)
    b.setFocusPolicy(Qt.NoFocus)   # so Space always reaches the emergency stop
    b.setMinimumHeight(height)
    b.setCheckable(checkable)
    if name:
        b.setObjectName(name)
    if slot:
        b.clicked.connect(lambda _=False: slot())
    return b


def panel():
    f = QFrame()
    f.setObjectName('panel')
    lay = QVBoxLayout(f)
    lay.setContentsMargins(14, 12, 14, 12)
    lay.setSpacing(8)
    return f, lay


class MainWindow(QWidget):
    def __init__(self, cfg, telemetry, link):
        super().__init__()
        self.cfg, self.tel, self.link = cfg, telemetry, link
        self.runs = RunManager(cfg['rules'])
        self.log = RunLogger(cfg['gui']['log_dir'])
        self.zero = PoseZero()
        self.touch = TouchCounter(cfg['track']['lane_width'], cfg['robot']['width'])
        self.task = 1
        self.estopped = False
        self.saw_other_state = False
        self.last_raw = None
        self.imu_zero = 0.0
        self.shown_msg = None
        self.view = 'lane_view'
        self.notice = ''
        self.setWindowTitle('MCT443s AMR operator')
        self.setStyleSheet(STYLE)
        self.setAttribute(Qt.WA_StyledBackground)
        self._build()
        # An event filter, not a QShortcut: shortcuts need the window to be "active",
        # which X servers without a window manager do not always report.
        QApplication.instance().installEventFilter(self)
        self.select_task(1)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(125)  # 8 Hz cuts Pi 5 GUI/VNC current spikes by ~60%
        self.resize(1280, 770)
        self.setMinimumSize(1060, 710)

    # ------------------------------------------------------------ layout
    def _build(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(12, 10, 12, 10)
        root.setSpacing(10)

        head = QHBoxLayout()
        self.task_group = QButtonGroup(self)
        for n, text in ((1, 'Task 1: Lane following'), (2, 'Task 2: Obstacle avoidance')):
            b = button(text, lambda n=n: self.select_task(n), checkable=True)
            self.task_group.addButton(b, n)
            head.addWidget(b)
        head.addSpacing(8)
        head.addWidget(label('Track:', 'muted'))
        self.len_minus = button('−', lambda: self.adjust_track_length(-0.2), height=32)
        self.len_minus.setFixedWidth(34)
        self.len_minus.setToolTip('Decrease track length by 0.2 m')
        head.addWidget(self.len_minus)
        self.len_label = label('', 'value', Qt.AlignCenter)
        self.len_label.setMinimumWidth(68)
        head.addWidget(self.len_label)
        self.len_plus = button('+', lambda: self.adjust_track_length(0.2), height=32)
        self.len_plus.setFixedWidth(34)
        self.len_plus.setToolTip('Increase track length by 0.2 m')
        head.addWidget(self.len_plus)
        self.len_preset = button('10 m', self.toggle_track_preset, height=32)
        self.len_preset.setToolTip('Quick toggle between 2.8 m test track and 10.0 m full track')
        head.addWidget(self.len_preset)
        head.addSpacing(10)
        self.state = label('', 'value')
        head.addWidget(self.state, 1)
        self.connection = label()
        head.addWidget(self.connection)
        root.addLayout(head)
        self._refresh_track_length()

        self.track = TrackView(self.cfg)
        root.addWidget(self.track)

        body = QHBoxLayout()
        body.setSpacing(10)
        body.addWidget(self._camera_panel(), 5)
        body.addWidget(self._motion_panel(), 4)
        body.addWidget(self._run_panel(), 0)
        root.addLayout(body, 1)

        foot = QHBoxLayout()
        foot.setSpacing(18)
        self.health = {}
        for key, name in HEALTH:
            w = label()
            w.setToolTip(self.cfg['topics'].get(key) or 'Not used')
            self.health[key] = (w, name)
            foot.addWidget(w)
        foot.addStretch(1)
        root.addLayout(foot)

    def _camera_panel(self):
        f, lay = panel()
        lay.setContentsMargins(0, 0, 0, 8)
        self.camera = CameraView()
        lay.addWidget(self.camera, 1)
        row = QHBoxLayout()
        row.setContentsMargins(10, 0, 10, 0)
        self.view_group = QButtonGroup(self)
        for i, (key, text) in enumerate((('lane_view', 'Lane detection'), ('camera', 'Raw camera'))):
            b = button(text, lambda key=key: self.select_view(key), height=30, checkable=True)
            b.setChecked(i == 0)
            self.view_group.addButton(b)
            row.addWidget(b)
        row.addStretch(1)
        lay.addLayout(row)
        return f

    def _motion_panel(self):
        f, lay = panel()
        self.offset_plot = History('Offset from lane centre', -14, 14, round(self.touch.limit * 100, 1),
                                   '{:+.1f}', 'cm')
        self.speed_plot = History('Speed', 0, 1.0, None, '{:.2f}', 'm/s')
        lay.addWidget(self.offset_plot, 3)
        lay.addWidget(self.speed_plot, 2)
        grid = QGridLayout()
        grid.setVerticalSpacing(2)
        self.values = {}
        for i, (key, name) in enumerate((('heading', 'Heading error'), ('imu', 'IMU heading'),
                                         ('range', 'Obstacle ahead'), ('dist', 'Distance driven'))):
            r, c = divmod(i, 2)
            grid.addWidget(label(name, 'muted'), r * 2, c)
            self.values[key] = label('No data', 'value')
            grid.addWidget(self.values[key], r * 2 + 1, c)
        lay.addLayout(grid)
        return f

    def _run_panel(self):
        f, lay = panel()
        f.setFixedWidth(330)
        lay.setSpacing(6)
        top = QHBoxLayout()
        self.clock = label('0.00 s')
        self.clock.setStyleSheet('font-size: 32px; font-weight: bold;')
        top.addWidget(self.clock, 1)
        self.break_text = label('', 'muted', Qt.AlignRight | Qt.AlignVCenter)
        top.addWidget(self.break_text)
        lay.addLayout(top)

        self.start_btn = button('Start run 1', self.start_run, 'start', 42)
        lay.addWidget(self.start_btn)
        row = QHBoxLayout()
        self.done_btn = button('Mark finished', lambda: self.end_run(True), height=34)
        self.abort_btn = button('Stop, not finished', lambda: self.end_run(False), height=34)
        row.addWidget(self.done_btn)
        row.addWidget(self.abort_btn)
        lay.addLayout(row)

        row = QHBoxLayout()
        self.touch_text = label()
        row.addWidget(self.touch_text, 1)
        self.minus = button('−', lambda: self.change_touches(-1), height=28)
        self.plus = button('+', lambda: self.change_touches(1), height=28)
        for b, tip in ((self.minus, 'Remove a tape touch'), (self.plus, 'Add a tape touch')):
            b.setFixedWidth(38)
            b.setToolTip(tip)
            row.addWidget(b)
        lay.addLayout(row)

        self.results = label()
        self.results.setTextFormat(Qt.RichText)
        self.results.setAlignment(Qt.AlignTop)
        self.results.setMinimumHeight(114)
        lay.addWidget(self.results)
        row = QHBoxLayout()
        self.total = label()
        row.addWidget(self.total, 1)
        self.new_btn = button('Clear runs', self.new_set, height=28)
        row.addWidget(self.new_btn)
        lay.addLayout(row)
        lay.addStretch(1)

        self.notice_text = label()
        self.notice_text.setWordWrap(True)
        self.notice_text.setStyleSheet(f'color: {AMBER}; font-size: 13px;')
        lay.addWidget(self.notice_text)
        self.estop_btn = button('EMERGENCY STOP (Space)', self.emergency_stop, 'estop', 54)
        lay.addWidget(self.estop_btn)
        self.release_btn = button('Release emergency stop', self.release_stop, height=32)
        lay.addWidget(self.release_btn)
        return f

    # ------------------------------------------------------------ actions
    def eventFilter(self, _, event):
        if event.type() == QEvent.KeyPress and event.key() == Qt.Key_Space:
            if not self.estopped:
                self.emergency_stop()
            return True
        return False

    def select_task(self, n):
        if self.runs.active is None:
            self.task = n
            self.track.task = n
            self.track.clear()
            self.notice = ''
        self.task_group.button(self.task).setChecked(True)
        self._refresh_runs()

    def set_track_length(self, meters):
        if self.runs.active is not None:
            return
        self.cfg['track']['length'] = round(max(0.6, min(15.0, float(meters))), 1)
        if hasattr(self.link, 'set_track_length'):
            self.link.set_track_length(self.cfg['track']['length'])
        self.track.clear()
        self._refresh_track_length()
        self.track.update()

    def adjust_track_length(self, delta):
        self.set_track_length(self.cfg['track']['length'] + delta)

    def toggle_track_preset(self):
        cur = float(self.cfg['track']['length'])
        self.set_track_length(2.8 if abs(cur - 10.0) < 0.05 else 10.0)

    def _refresh_track_length(self):
        cur = float(self.cfg['track']['length'])
        self.len_label.setText(f'{cur:.1f} m')
        self.len_preset.setText('2.8 m' if abs(cur - 10.0) < 0.05 else '10 m')

    def select_view(self, key):
        self.view, self.shown_msg = key, None

    def start_run(self):
        if self.estopped or not self.runs.start(self.task):
            return
        raw, imu = self.tel.latest('odom'), self.tel.latest('imu')
        if raw:
            self.zero.reset(raw[:3])
        if imu:
            self.imu_zero = imu[0]
        self.saw_other_state = self.touch.on_tape = False
        self.track.clear()
        self.notice = ''
        try:
            self.log.open(self.task, len(self.runs.for_task(self.task)) + 1)
        except OSError as e:
            self.notice = f'This run is not being saved: {e.strerror}'
        if hasattr(self.link, 'set_track_length'):
            self.link.set_track_length(self.cfg['track']['length'])
        self.link.command(f'start_task{self.task}')
        self._refresh_runs()

    def end_run(self, completed):
        if self.runs.active is None:
            return
        self.link.command('stop')
        run = self.runs.finish(completed)
        try:
            self.log.close(run)
        except OSError as e:
            self.notice = f'Could not save runs.csv: {e.strerror}'
        self._refresh_runs()

    def emergency_stop(self):
        self.link.set_estop(True)      # first, before any bookkeeping
        self.estopped = True
        self.end_run(False)
        self._refresh_runs()

    def release_stop(self):
        self.link.set_estop(False)
        self.estopped = False
        self._refresh_runs()

    def change_touches(self, d):
        """During a run, or afterwards to correct the last one."""
        if self.runs.active is not None:
            self.runs.touches = max(0, self.runs.touches + d)
        else:
            done = self.runs.for_task(self.task)
            if not done or done[-1] is not self.runs.runs[-1]:
                return
            done[-1].touches = max(0, done[-1].touches + d)
            try:
                self.log.summarise(done[-1], replace_last=True)
            except OSError as e:
                self.notice = f'Could not save runs.csv: {e.strerror}'
        self._refresh_runs()

    def new_set(self):
        self.runs.clear(self.task)
        self.track.clear()
        self._refresh_runs()

    def closeEvent(self, e):
        if self.runs.active is not None:
            self.end_run(False)
        self.timer.stop()
        e.accept()

    # ------------------------------------------------------------ updates
    def _refresh_runs(self):
        active, per = self.runs.active is not None, self.cfg['rules']['runs_per_task']
        done = self.runs.for_task(self.task)
        left = self.runs.runs_left(self.task)
        self.start_btn.setEnabled(not active and not self.estopped and left > 0)
        self.start_btn.setText('Running' if active else
                               f'Start run {len(done) + 1}' if left > 0 else f'All {per} runs used')
        self.done_btn.setEnabled(active)
        self.abort_btn.setEnabled(active)
        self.new_btn.setEnabled(bool(done) and not active)
        self.new_btn.setToolTip('Clears them from this window. Saved files are kept.')
        self.estop_btn.setEnabled(not self.estopped)
        self.estop_btn.setText('ROBOT STOPPED' if self.estopped else 'EMERGENCY STOP (Space)')
        self.release_btn.setEnabled(self.estopped)
        for b in self.task_group.buttons():
            b.setEnabled(not active)
        for b in (self.len_minus, self.len_plus, self.len_preset):
            b.setEnabled(not active)
        can_fix = active or (bool(done) and done[-1] is self.runs.runs[-1])
        self.minus.setEnabled(can_fix)
        self.plus.setEnabled(can_fix)

        n = self.runs.touches if active else done[-1].touches if done else 0
        lost = n // self.cfg['rules']['touches_per_mark']
        extra = f', −{lost} mark{"s" if lost > 1 else ""}' if lost else ''
        self.touch_text.setText(f'Tape touches: <b>{n}</b>{extra}')

        best = self.runs.best(self.task)
        rows = []
        for i in range(per):
            if i < len(done):
                r = done[i]
                t = f'{r.seconds:.2f} s' if r.completed else 'Not finished'
                if r.completed and r.seconds == best:
                    t = f'<b>{t} (best)</b>'
                rms = '' if math.isnan(r.rms_offset) else f'{r.rms_offset * 100:.1f} cm'
                cells = (f'Run {i + 1}', t, str(r.touches), rms)
            else:
                cells = (f'Run {i + 1}', '', '', '')
            rows.append(cells)
        html = '<table width="100%" cellpadding="2">'
        html += '<tr>' + ''.join(f'<td width="{w}%" style="color:{MUTED}">{h}</td>'
                                 for h, w in (('', 17), ('Time', 37), ('Touches', 20), ('RMS', 26))) + '</tr>'
        html += ''.join('<tr>' + ''.join(f'<td>{c}</td>' for c in r) + '</tr>' for r in rows)
        total = self.runs.combined()
        a, b = self.runs.best(1), self.runs.best(2)
        self.results.setText(html + '</table>')
        need = ' and '.join(str(i) for i, v in ((1, a), (2, b)) if v is None)
        self.total.setText(f'Task 1 + 2 best: <b>{total:.2f} s</b>' if total is not None
                           else f'No finished run yet: task {need}')

    def tick(self):
        self.link.poll()
        g, rules = self.cfg['gui'], self.cfg['states']
        odom, offset = self.tel.get('odom'), self.tel.get('lane_offset')
        rng, imu, head = self.tel.get('range'), self.tel.get('imu'), self.tel.get('heading_error')
        state = self.tel.get('state')
        active = self.runs.active is not None

        pose = None
        if odom:
            raw = odom[:3]
            # Odometry was reset on the robot: measure from the new origin.
            if self.last_raw and math.dist(raw[:2], self.last_raw[:2]) > 0.3:
                self.zero.reset(raw)
            self.last_raw = raw
            pose = self.zero.apply(raw)
        self.track.set_pose(pose, rng, g['obstacle_distance'], active)
        self.track.update()

        if active:
            changing = state in rules['changing']
            if not changing:
                self.runs.sample(offset)
            if self.touch.update(offset, changing):
                self.runs.touches += 1
                self._refresh_runs()
            self.log.row([self.runs.elapsed(), *(pose or (None,) * 3), odom[3] if odom else None,
                          offset, head, rng, state])
            finished = state in rules['finished']
            self.saw_other_state |= not finished     # ignore FINISHED left over from the last run
            if (finished and self.saw_other_state) or (
                    g['finish_from_odom'] and pose and pose[0] >= self.cfg['track']['length']):
                self.end_run(True)

        self.offset_plot.add(None if offset is None else offset * 100)
        self.speed_plot.add(odom[3] if odom else None)
        self.offset_plot.update()
        self.speed_plot.update()
        none = 'No data'
        self.values['heading'].setText(none if head is None else f'{math.degrees(head):+.1f}°')
        self.values['imu'].setText(
            none if imu is None else f'{math.degrees(wrap(imu[0] - self.imu_zero)):+.1f}°')
        close = rng is not None and rng < g['obstacle_distance']
        self.values['range'].setText(none if rng is None else f'{rng:.2f} m')
        self.values['range'].setStyleSheet(f'color: {RED};' if close else '')
        self.values['dist'].setText(none if pose is None else f'{max(0, pose[0]):.2f} m')

        self._update_status(state, active)
        self._update_camera()

    def _update_status(self, state, active):
        used = [k for k, _ in HEALTH if self.cfg['topics'].get(k)]
        live = any(self.tel.rate(k)[0] == 'ok' for k in used)
        if self.estopped:
            text, col = 'Emergency stop is on', RED
        elif state is None:
            text, col = 'No state from the robot', MUTED
        elif not live:
            text, col = 'Lost contact with the robot', RED
        else:
            text, col = STATE_TEXT.get(state, state), INK
        self.state.setText(text)
        self.state.setStyleSheet(f'color: {col};')

        lost = []
        for key, (w, name) in self.health.items():
            status, hz = self.tel.rate(key)
            if key not in used:
                text, col = 'not used', MUTED
            elif status == 'never':
                text, col = 'waiting', MUTED
            elif key == 'state':
                text, col = ('OK', GREEN) if live else ('LOST', RED)
            elif status == 'lost':
                text, col = 'LOST', RED
                lost.append(name.lower())
            else:
                text, col = f'{hz:.0f} Hz', GREEN
            w.setText(f'<span style="font-size:12px">{name} <b style="color:{col}">{text}</b></span>')
        self.connection.setText(self.link.label + ('' if self.link.label.startswith('Demo') else
                                ': receiving data' if live else ': no data from the robot'))
        col = AMBER if self.link.label.startswith('Demo') else GREEN if live else RED
        self.connection.setStyleSheet(f'font-weight: bold; color: {col};')

        warn = []
        if self.notice:
            warn.append(self.notice)
        if hasattr(self.link, 'estop_listeners'):
            if self.link.estop_listeners() == 0:
                warn.append('No robot node is listening to the emergency stop.')
            if self.link.command_listeners() == 0:
                warn.append('No robot node is listening for Start.')
        if active and lost:
            warn.append('Lost during this run: ' + ', '.join(lost) + '.')
        self.notice_text.setText(' '.join(warn))

        self.clock.setText(f'{self.runs.elapsed():.2f} s' if active else
                           f'{self.runs.for_task(self.task)[-1].seconds:.2f} s'
                           if self.runs.for_task(self.task) else '0.00 s')
        left = self.runs.break_left(self.task)
        if left is None:
            self.break_text.setText('')
        else:
            s = int(abs(left))
            self.break_text.setText(f'Next run within\n{s // 60}:{s % 60:02d}' if left >= 0
                                    else f'Break over by\n{s // 60}:{s % 60:02d}')

    def _update_camera(self):
        msg = self.tel.latest(self.view)
        status, _ = self.tel.rate(self.view)
        topic = self.cfg['topics'].get(self.view)
        if msg is None:
            self.camera.show_image(None, f'Waiting for {topic}' if topic else 'This picture is not set up')
            return
        if msg is self.shown_msg and status == 'ok':
            return
        if msg is not self.shown_msg:
            self.shown_msg = msg
            if isinstance(msg, QImage):
                self.picture = msg
            else:
                from .ros_link import to_qimage
                self.picture = to_qimage(msg)
        if self.picture is None:
            self.camera.show_image(None, f'Cannot show this image encoding: {getattr(msg, "encoding", "?")}')
        else:
            self.camera.show_image(self.picture, 'Camera picture lost' if status == 'lost' else '')
