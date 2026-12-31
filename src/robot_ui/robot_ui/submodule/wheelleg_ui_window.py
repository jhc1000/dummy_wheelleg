"""Wheelleg UI layout and interaction."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

from PyQt5 import QtCore, QtGui, QtWidgets

if TYPE_CHECKING:
    from ..robot_ui_node import RobotUiNode


MODES = (('Land', 'land'), ('Stand', 'stand'),
         ('Horizontal', 'horizontal'), ('Vertical', 'vertical'))
ARROWS = (('▲', 'forward', 0, 1, QtCore.Qt.Key_Up),
          ('◀', 'left', 1, 0, QtCore.Qt.Key_Left),
          ('▶', 'right', 1, 2, QtCore.Qt.Key_Right),
          ('▼', 'backward', 2, 1, QtCore.Qt.Key_Down))

STYLE = """
QGroupBox { font-weight: bold; border: 1px solid #b8b8b8; margin-top: 20px; }
QGroupBox::title { subcontrol-origin: margin; subcontrol-position: top left; left: 8px; }
QPushButton { min-height: 34px; padding: 3px 10px; }
QPushButton[selection="true"]:checked { background: #278447; color: white; }
QPushButton[activation="true"]:unchecked { background: #bd3030; color: white; }
QPushButton[activation="true"]:checked { background: #278447; color: white; }
QPushButton#stopButton { background-color: #bd3030; color: white; border: 1px solid #a42828; border-radius: 4px; }
QPushButton#stopButton:checked { background-color: #278447; color: white; border: 1px solid #216d3b; border-radius: 4px; }
"""


class WheellegUiWindow(QtWidgets.QMainWindow):
    """Two-column control panel with a shared mode and movement selection."""

    def __init__(self, node: "RobotUiNode", parent=None) -> None:
        super().__init__(parent)
        self._node = node
        self._selected_actions = {'mode': None, 'move': None}
        self._action_buttons = {}
        self._action_groups = {}
        for section in self._selected_actions:
            group = QtWidgets.QButtonGroup(self)
            group.setExclusive(True)
            self._action_groups[section] = group
        self.setWindowTitle('Wheelleg Control')
        self.resize(960, 650)
        self.setStyleSheet(STYLE)

        root = QtWidgets.QWidget()
        self.setCentralWidget(root)
        outer = QtWidgets.QVBoxLayout(root)
        if node._ui_preview:
            banner = QtWidgets.QLabel('UI 미리보기 · 외부 명령 전송 꺼짐')
            banner.setStyleSheet('color: #98630b; padding: 4px;')
            outer.addWidget(banner)
        splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        outer.addWidget(splitter, 1)
        left, right = QtWidgets.QWidget(), QtWidgets.QWidget()
        left_layout = QtWidgets.QVBoxLayout(left)
        right_layout = QtWidgets.QVBoxLayout(right)
        for build in (self._build_activation, self._build_calibration,
                      self._build_modes, self._build_parameters):
            left_layout.addWidget(build())
        left_layout.addStretch()
        right_layout.addWidget(self._build_move())
        right_layout.addWidget(self._build_log(), 1)
        splitter.addWidget(left)
        splitter.addWidget(right)
        splitter.setStretchFactor(0, 1)
        splitter.setStretchFactor(1, 2)

        node.log_listener = self._append_log
        node.ros_log_listener = self._append_ros_log
        self.log('UI ready')

    @staticmethod
    def _button(text, slot):
        button = QtWidgets.QPushButton(text)
        button.setFocusPolicy(QtCore.Qt.NoFocus)
        button.clicked.connect(slot)
        return button

    @staticmethod
    def _center_section(layout):
        # 테두리 안쪽의 위아래 여백을 같게 유지한다.
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setAlignment(QtCore.Qt.AlignVCenter)
        return layout

    def _build_activation(self):
        box = QtWidgets.QGroupBox('Activation')
        row = self._center_section(QtWidgets.QHBoxLayout(box))
        self._activation_buttons = {}
        for label, target in (('CAN', 'can'), ('Wheelleg', 'wheelleg')):
            button = self._button(f'{label} OFF', lambda checked, t=target: self._activation(t, checked))
            button.setCheckable(True)
            button.setProperty('activation', True)
            self._activation_buttons[target] = (button, label)
            row.addWidget(button)
        return box

    def _build_calibration(self):
        box = QtWidgets.QGroupBox('Calibration')
        row = self._center_section(QtWidgets.QHBoxLayout(box))
        for label, target in (('Joint', 'joint'), ('Wheel', 'wheel')):
            row.addWidget(self._button(label, lambda _, t=target: self._calibration(t)))
        return box

    def _action_button(self, label, command, section):
        button = self._button(label, lambda _, c=command, s=section: self._action(c, s))
        button.setCheckable(True)
        if command == 'stop':
            button.setObjectName('stopButton')
        else:
            button.setProperty('selection', True)
        self._action_groups[section].addButton(button)
        self._action_buttons[command] = button
        return button

    def _build_modes(self):
        box = QtWidgets.QGroupBox('Mode Change')
        grid = self._center_section(QtWidgets.QGridLayout(box))
        for i, (label, command) in enumerate(MODES):
            grid.addWidget(self._action_button(label, command, 'mode'), i // 2, i % 2)
        return box

    def _build_parameters(self):
        box = QtWidgets.QGroupBox('Parameter Setting')
        grid = self._center_section(QtWidgets.QGridLayout(box))
        self._parameter_edits = {}
        for row, (label, name, default) in enumerate((
                ('Wheel max speed', 'wheel_speed', '10.0'),
                ('Sequence duration [s]', 'sequence_duration', '2.0'))):
            edit = QtWidgets.QLineEdit(default)
            edit.setValidator(QtGui.QDoubleValidator(0.01, 100000.0, 3, edit))
            edit.returnPressed.connect(lambda n=name: self._apply_parameter(n))
            edit.installEventFilter(self)
            self._parameter_edits[name] = edit
            grid.addWidget(QtWidgets.QLabel(label), row, 0)
            grid.addWidget(edit, row, 1)
            grid.addWidget(self._button('Apply', lambda _, n=name: self._apply_parameter(n)), row, 2)
        return box

    def _build_move(self):
        box = QtWidgets.QGroupBox('Move Robot')
        grid = self._center_section(QtWidgets.QGridLayout(box))
        for label, command, row, col, key in ARROWS:
            grid.addWidget(self._action_button(label, command, 'move'), row, col)
            self._shortcut(key, lambda c=command: self._action(c, 'move'))
        grid.addWidget(self._action_button('STOP', 'stop', 'move'), 1, 1)
        self._shortcut(QtCore.Qt.Key_Space, lambda: self._action('stop', 'move'))
        return box

    def _shortcut(self, key, slot):
        shortcut = QtWidgets.QShortcut(QtGui.QKeySequence(key), self)
        shortcut.setAutoRepeat(False)
        shortcut.activated.connect(slot)

    def eventFilter(self, obj, event):
        if (isinstance(obj, QtWidgets.QLineEdit) and event.type() == QtCore.QEvent.ShortcutOverride
                and event.key() == QtCore.Qt.Key_Space):
            event.ignore()
            return True
        return super().eventFilter(obj, event)

    def _build_log(self):
        box = QtWidgets.QGroupBox('Log Monitor')
        column = QtWidgets.QVBoxLayout(box)
        self._log_view = QtWidgets.QPlainTextEdit()
        self._log_view.setReadOnly(True)
        self._log_view.setMaximumBlockCount(1000)
        column.addWidget(self._log_view, 1)
        column.addWidget(self._button('Clear', self._log_view.clear))
        return box

    def _append_log(self, text):
        now = QtCore.QTime.currentTime().toString('HH:mm:ss')
        self._log_view.appendPlainText(f'[{now}] {text}')

    def _append_ros_log(self, msg):
        self._append_log(f'[ROS {msg.name}] {msg.msg}')

    def log(self, text):
        self._append_log(text)
        self._node.get_logger().info(f'[UI] {text}')

    def _activation(self, target, enable):
        button, label = self._activation_buttons[target]
        button.setEnabled(False)

        def done(success, message):
            state = enable if success else not enable
            button.setChecked(state)
            button.setText(f'{label} {"ON" if state else "OFF"}')
            button.setEnabled(True)
            self.log(f'{label} activation: {message} (success={success})')

        self._node.request_activation(target, enable, done)

    def _calibration(self, target):
        self._node.request_calibration(
            target, lambda ok, msg: self.log(f'calibration {target}: {msg} (success={ok})'))

    def _select_action(self, command, section):
        group = self._action_groups[section]
        group.setExclusive(False)
        for button in group.buttons():
            button.setChecked(False)
        if command is not None:
            self._action_buttons[command].setChecked(True)
        group.setExclusive(True)
        self._selected_actions[section] = command

    def _action(self, command, section):
        previous = self._selected_actions[section]
        self._select_action(command, section)

        def done(success, message):
            if not success and self._selected_actions[section] == command:
                self._select_action(previous, section)
            self.log(f'{command}: {message} (success={success})')

        self._node.request_wheelleg_mode(command, done)

    def _apply_parameter(self, name):
        edit = self._parameter_edits[name]
        try:
            value = float(edit.text())
            if not math.isfinite(value) or not 0.01 <= value <= 100000:
                raise ValueError
        except ValueError:
            self.log(f'{name}: 유효한 양수를 입력하세요')
            return
        self._node.request_ui_parameter(
            name, value, lambda ok, msg: self.log(f'{name}: {msg} (success={ok})'))
        edit.clearFocus()

    def closeEvent(self, event):
        self._node.log_listener = None
        self._node.ros_log_listener = None
        super().closeEvent(event)
