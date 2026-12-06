"""rqt 裁判与环境控制面板。"""

import json
import math
import queue
import threading
import time
from collections import deque

import rospy
from geometry_msgs.msg import Point, Pose, Quaternion
from python_qt_binding.QtCore import QTimer
from python_qt_binding.QtWidgets import (QComboBox, QDoubleSpinBox, QGroupBox,
                                         QGridLayout, QHBoxLayout, QLabel,
                                         QLineEdit, QMessageBox, QPlainTextEdit,
                                         QPushButton, QSpinBox, QTableWidget,
                                         QTableWidgetItem, QVBoxLayout,
                                         QWidget)
from rqt_gui_py.plugin import Plugin

from rescue_sim.msg import MatchEvent, RefereeState
from rescue_sim.srv import (ControlMatch, ControlMatchRequest, EnvCommand,
                            EnvCommandRequest, StartMatch, StartMatchRequest)

TEMPLATES = ['target_supply', 'target_core', 'target_injured',
             'target_hazard', 'speed_bump', 'obstacle_cube']
GROUPS = ['targets', 'speed_bumps', 'obstacles', 'extras']


class RefereePlugin(Plugin):
    def __init__(self, context):
        super(RefereePlugin, self).__init__(context)
        self.setObjectName('RescueReferee')
        self._widget = RefereeWidget()
        context.add_widget(self._widget)

    def shutdown_plugin(self):
        self._widget.shutdown()


class RefereeWidget(QWidget):
    def __init__(self):
        super(RefereeWidget, self).__init__()
        self._lock = threading.Lock()
        self._state = None
        self._catalog = {}
        self._physics_paused = False
        self._pause_requested = False
        self._pending_events = deque(maxlen=2000)
        self._pending_logs = deque(maxlen=2000)

        self._start_srv = rospy.ServiceProxy('/referee/start_match', StartMatch)
        self._control_srv = rospy.ServiceProxy('/referee/control_match',
                                               ControlMatch)
        self._env_srv = rospy.ServiceProxy('/env/command', EnvCommand)

        self._call_queue = queue.Queue()
        self._worker = threading.Thread(target=self._worker_loop, daemon=True)
        self._worker.start()

        self._build_ui()

        self._state_sub = rospy.Subscriber(
            '/referee/state', RefereeState, self._on_state, queue_size=1)
        from std_msgs.msg import String
        self._catalog_sub = rospy.Subscriber(
            '/env/catalog', String, self._on_catalog, queue_size=1)
        self._event_sub = rospy.Subscriber(
            '/referee/events', MatchEvent, self._on_event, queue_size=100)

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(200)

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        root = QVBoxLayout(self)

        root.addWidget(self._build_status_bar())
        root.addWidget(self._build_match_controls())

        middle = QHBoxLayout()
        middle.addWidget(self._build_score_box(), 1)
        middle.addWidget(self._build_event_box(), 2)
        root.addLayout(middle)

        root.addWidget(self._build_target_table(), 2)
        root.addWidget(self._build_env_box())

    def _build_status_bar(self):
        box = QGroupBox('Match State')
        layout = QHBoxLayout(box)
        self._state_label = QLabel('IDLE')
        self._time_label = QLabel('0.0 / 180.0 s')
        self._paused_label = QLabel('Running')
        self._epoch_label = QLabel('epoch -  rev -')
        for label in (self._state_label, self._time_label,
                      self._paused_label, self._epoch_label):
            label.setStyleSheet('font-weight: bold;')
            layout.addWidget(label)
        layout.addStretch(1)
        self._end_label = QLabel('')
        layout.addWidget(self._end_label)
        return box

    def _build_match_controls(self):
        box = QGroupBox('Match Control')
        layout = QHBoxLayout(box)

        layout.addWidget(QLabel('Team'))
        self._team_combo = QComboBox()
        self._team_combo.addItems(['red', 'blue'])
        layout.addWidget(self._team_combo)

        layout.addWidget(QLabel('Start Zone'))
        self._zone_combo = QComboBox()
        self._zone_combo.addItems(['1', '2', '3', '4'])
        layout.addWidget(self._zone_combo)

        layout.addWidget(QLabel('Seed'))
        self._seed_spin = QSpinBox()
        self._seed_spin.setRange(-1, 999999)
        self._seed_spin.setValue(7)
        layout.addWidget(self._seed_spin)

        layout.addWidget(QLabel('Duration'))
        self._duration_spin = QDoubleSpinBox()
        self._duration_spin.setRange(5.0, 3600.0)
        self._duration_spin.setValue(180.0)
        self._duration_spin.setSuffix(' s')
        layout.addWidget(self._duration_spin)

        self._new_button = QPushButton('New Match')
        self._new_button.clicked.connect(self._new_match)
        self._start_button = QPushButton('Start')
        self._start_button.clicked.connect(self._start_match)
        self._stop_button = QPushButton('Finish')
        self._stop_button.clicked.connect(self._stop_match)
        self._pause_button = QPushButton('Pause Physics')
        self._pause_button.clicked.connect(self._toggle_pause)
        for button in (self._new_button, self._start_button,
                       self._stop_button, self._pause_button):
            layout.addWidget(button)
        layout.addStretch(1)
        return box

    def _build_score_box(self):
        box = QGroupBox('Score')
        layout = QGridLayout(box)
        self._red_label = QLabel('Red: 0')
        self._blue_label = QLabel('Blue: 0')
        self._own_label = QLabel('Own: 0')
        self._opponent_label = QLabel('Opponent: 0')
        for index, label in enumerate((self._red_label, self._blue_label,
                                       self._own_label, self._opponent_label)):
            label.setStyleSheet('font-size: 16px; font-weight: bold;')
            layout.addWidget(label, index // 2, index % 2)
        return box

    def _build_event_box(self):
        box = QGroupBox('Events')
        layout = QVBoxLayout(box)
        self._event_view = QPlainTextEdit()
        self._event_view.setReadOnly(True)
        self._event_view.setMaximumBlockCount(500)
        layout.addWidget(self._event_view)
        return box

    def _build_target_table(self):
        box = QGroupBox('Targets')
        layout = QVBoxLayout(box)
        self._table = QTableWidget(0, 9)
        self._table.setHorizontalHeaderLabels(
            ['Name', 'Type', 'Placement', 'Settled', 'Penalized', 'Points', 'x', 'y', 'z'])
        self._table.setEditTriggers(QTableWidget.NoEditTriggers)
        self._table.setSelectionBehavior(QTableWidget.SelectRows)
        self._table.horizontalHeader().setStretchLastSection(True)
        self._table.itemSelectionChanged.connect(self._on_row_selected)
        layout.addWidget(self._table)
        return box

    def _build_env_box(self):
        box = QGroupBox('Environment Control')
        layout = QGridLayout(box)

        layout.addWidget(QLabel('Template'), 0, 0)
        self._template_combo = QComboBox()
        self._template_combo.addItems(TEMPLATES)
        layout.addWidget(self._template_combo, 0, 1)

        layout.addWidget(QLabel('Count'), 0, 2)
        self._count_spin = QSpinBox()
        self._count_spin.setRange(1, 50)
        layout.addWidget(self._count_spin, 0, 3)

        layout.addWidget(QLabel('x'), 0, 4)
        self._x_spin = QDoubleSpinBox()
        self._x_spin.setRange(-1.6, 1.6)
        self._x_spin.setSingleStep(0.05)
        layout.addWidget(self._x_spin, 0, 5)
        layout.addWidget(QLabel('y'), 0, 6)
        self._y_spin = QDoubleSpinBox()
        self._y_spin.setRange(-1.6, 1.6)
        self._y_spin.setSingleStep(0.05)
        layout.addWidget(self._y_spin, 0, 7)
        layout.addWidget(QLabel('yaw'), 0, 8)
        self._yaw_spin = QDoubleSpinBox()
        self._yaw_spin.setRange(-3.15, 3.15)
        self._yaw_spin.setSingleStep(0.1)
        layout.addWidget(self._yaw_spin, 0, 9)

        spawn_button = QPushButton('Spawn')
        spawn_button.clicked.connect(self._spawn_model)
        layout.addWidget(spawn_button, 0, 10)

        layout.addWidget(QLabel('Model'), 1, 0)
        self._name_edit = QLineEdit()
        layout.addWidget(self._name_edit, 1, 1, 1, 2)
        delete_button = QPushButton('Delete')
        delete_button.clicked.connect(self._delete_model)
        layout.addWidget(delete_button, 1, 3)
        move_button = QPushButton('Move Here')
        move_button.clicked.connect(self._move_model)
        layout.addWidget(move_button, 1, 4, 1, 2)

        layout.addWidget(QLabel('Group'), 1, 6)
        self._group_combo = QComboBox()
        self._group_combo.addItems(GROUPS)
        layout.addWidget(self._group_combo, 1, 7)
        delete_group_button = QPushButton('Delete Group')
        delete_group_button.clicked.connect(self._delete_group)
        layout.addWidget(delete_group_button, 1, 8)

        remove_bumps = QPushButton('Remove Bumps')
        remove_bumps.clicked.connect(lambda: self._env_command('remove_obstacles'))
        restore_bumps = QPushButton('Restore Bumps')
        restore_bumps.clicked.connect(lambda: self._env_command('restore_obstacles'))
        randomize = QPushButton('Randomize Targets')
        randomize.clicked.connect(self._randomize_targets)
        reset_scene = QPushButton('Reset Scene')
        reset_scene.clicked.connect(self._reset_scene)
        for column, button in enumerate((remove_bumps, restore_bumps,
                                         randomize, reset_scene)):
            layout.addWidget(button, 2, column * 2, 1, 2)
        return box

    # ------------------------------------------------------------ callbacks
    def _on_state(self, msg):
        with self._lock:
            self._state = msg

    def _on_catalog(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self._lock:
            self._catalog = data
            self._physics_paused = bool(data.get('physics_paused', False))
            self._pause_requested = self._physics_paused

    def _on_event(self, msg):
        with self._lock:
            self._pending_events.append(msg)

    def _on_row_selected(self):
        rows = self._table.selectionModel().selectedRows()
        if not rows:
            return
        item = self._table.item(rows[0].row(), 0)
        if item is not None:
            self._name_edit.setText(item.text())

    def _refresh(self):
        with self._lock:
            state = self._state
            events = list(self._pending_events)
            self._pending_events.clear()
            logs = list(self._pending_logs)
            self._pending_logs.clear()

        for line in logs:
            self._event_view.appendPlainText(line)
        for event in events:
            self._append_event(event)
        if state is not None:
            self._update_state(state)
        with self._lock:
            catalog = dict(self._catalog)
            paused = self._physics_paused
        if catalog:
            self._paused_label.setText('Paused' if paused else 'Running')
            self._pause_button.setText(
                'Resume Physics' if paused else 'Pause Physics')
            self._epoch_label.setText('epoch %d  rev %d' % (
                catalog.get('scene_epoch', 0),
                catalog.get('catalog_revision', 0)))

    def _append_event(self, event):
        stamp = time.strftime('%H:%M:%S')
        parts = ['[%s]' % stamp, event.event_type]
        if event.team:
            parts.append(event.team)
        if event.target_name:
            parts.append(event.target_name)
        if event.points:
            parts.append('%+d' % event.points)
        if event.message:
            parts.append(event.message)
        self._event_view.appendPlainText(' '.join(parts))

    def _update_state(self, state):
        self._state_label.setText(state.match_state)
        self._time_label.setText('%.1f / %.1f s' % (
            state.elapsed, state.duration))
        self._paused_label.setText('Paused' if state.physics_paused else 'Running')
        self._epoch_label.setText('epoch %d  rev %d' % (
            state.scene_epoch, state.catalog_revision))
        self._end_label.setText(state.end_reason)
        self._red_label.setText('Red: %d' % state.red_score)
        self._blue_label.setText('Blue: %d' % state.blue_score)
        self._own_label.setText('Own: %d' % state.own_score)
        self._opponent_label.setText('Opponent: %d' % state.opponent_score)
        self._pause_button.setText(
            'Resume Physics' if state.physics_paused else 'Pause Physics')
        self._fill_table(state.targets)

    def _fill_table(self, targets):
        self._table.setRowCount(len(targets))
        for row, target in enumerate(targets):
            values = [
                target.name, target.type, target.placement,
                'Y' if target.settled else '',
                'Y' if target.penalized else '',
                str(target.points),
                '%.3f' % target.pose.position.x,
                '%.3f' % target.pose.position.y,
                '%.3f' % target.pose.position.z,
            ]
            for column, value in enumerate(values):
                item = self._table.item(row, column)
                if item is None:
                    item = QTableWidgetItem(value)
                    self._table.setItem(row, column, item)
                elif item.text() != value:
                    item.setText(value)

    # ------------------------------------------------------------- actions
    def _new_match(self):
        self._call(self._start_srv, StartMatchRequest(
            team=self._team_combo.currentText(),
            start_zone=int(self._zone_combo.currentText()),
            duration=self._duration_spin.value(),
            random_seed=self._seed_spin.value(),
            reset_scene=True, auto_start=True), 'New Match')

    def _start_match(self):
        self._call(self._control_srv,
                   ControlMatchRequest(command='start', reason='panel'),
                   'Start')

    def _stop_match(self):
        self._call(self._control_srv,
                   ControlMatchRequest(command='stop', reason='panel'),
                   'Finish')

    def _toggle_pause(self):
        # 本地翻转，避免 /env/catalog 尚未到达时连续两次发出同一个命令
        self._pause_requested = not self._pause_requested
        self._env_command('pause' if self._pause_requested else 'resume')

    def _spawn_model(self):
        self._env_command(
            'spawn', model_type=self._template_combo.currentText(),
            count=self._count_spin.value(), pose=self._current_pose())

    def _delete_model(self):
        name = self._name_edit.text().strip()
        if name:
            self._env_command('delete', model_name=name)

    def _move_model(self):
        name = self._name_edit.text().strip()
        if not name:
            return
        if not self._confirm_running('Moving models during a match may affect scoring'):
            return
        self._env_command('move', model_name=name, pose=self._current_pose())

    def _delete_group(self):
        if not self._confirm_running('Deleting a model group during a match changes the field'):
            return
        self._env_command('delete_group',
                          group=self._group_combo.currentText())

    def _randomize_targets(self):
        if not self._confirm_running('Randomizing targets may produce artificial scores'):
            return
        self._env_command('randomize_targets',
                          params_json=json.dumps(
                              {'seed': self._seed_spin.value()}))

    def _reset_scene(self):
        if not self._confirm_running('Resetting the scene clears current scoring'):
            return
        self._env_command('reset_scene', params_json=json.dumps({
            'seed': self._seed_spin.value(),
            'start_zone': int(self._zone_combo.currentText())}))

    def _current_pose(self):
        yaw = self._yaw_spin.value()
        return Pose(
            position=Point(x=self._x_spin.value(), y=self._y_spin.value(),
                           z=0.0),
            orientation=Quaternion(x=0.0, y=0.0,
                                   z=math.sin(yaw / 2.0),
                                   w=math.cos(yaw / 2.0)))

    def _confirm_running(self, text):
        if self._state is None or self._state.match_state != 'RUNNING':
            return True
        answer = QMessageBox.question(
            self, 'Confirm', text + '\n\nContinue?',
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        return answer == QMessageBox.Yes

    def _env_command(self, command, **kwargs):
        request = EnvCommandRequest()
        request.command = command
        for key, value in kwargs.items():
            setattr(request, key, value)
        self._call(self._env_srv, request, command)

    def _call(self, proxy, request, label):
        self._call_queue.put((proxy, request, label))

    def _worker_loop(self):
        while True:
            item = self._call_queue.get()
            if item is None:
                return
            proxy, request, label = item
            try:
                rospy.wait_for_service(proxy.resolved_name, timeout=5.0)
                response = proxy(request)
                if not response.success:
                    self._post_log('%s failed: %s' % (label, response.message))
            except Exception as exc:  # noqa: BLE001 - 面板需要显示所有调用错误
                self._post_log('%s call failed: %s' % (label, exc))

    def _post_log(self, text):
        with self._lock:
            self._pending_logs.append(text)

    # ------------------------------------------------------------ lifecycle
    def shutdown(self):
        self._timer.stop()
        self._call_queue.put(None)
        self._state_sub.unregister()
        self._catalog_sub.unregister()
        self._event_sub.unregister()
