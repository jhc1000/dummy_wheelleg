"""wheelleg_ui_window

wheelleg 구동에 필요한 UI만 담은 PyQt5 창. `robot_ui_node`에 붙는다.
(.ui 생성 파일인 UI_window_latest.py 없이 코드로 레이아웃 구성)

연결 대상:
- /can_node_command            : activation / calibration
- /robot/control_node_command  : land / stand / default / horizontal / vertical
- /wheelleg/move_legs          : 방향키 이동, 정지 (MoveLegs action)
"""
from __future__ import annotations

from typing import TYPE_CHECKING

from PyQt5 import QtCore, QtGui, QtWidgets

if TYPE_CHECKING:  # 순환 import 방지
    from ..robot_ui_node import RobotUiNode

# (버튼 라벨, can_node_command target)
TARGETS = (('ALL', 'robot'), ('Joint', 'wheelleg'), ('Wheel', 'wheel'))

# (버튼 라벨, control_node_command command)
MODES = (('Land', 'land'), ('Stand', 'stand'), ('Default', 'default'),
         ('Horizontal', 'horizontal'), ('Vertical', 'vertical'))

# (라벨, MoveLegs mode, grid row, grid col, 키보드 단축키)
ARROWS = (('▲', 'forward', 0, 1, QtCore.Qt.Key_Up),
          ('◀', 'left', 1, 0, QtCore.Qt.Key_Left),
          ('▶', 'right', 1, 2, QtCore.Qt.Key_Right),
          ('▼', 'backward', 2, 1, QtCore.Qt.Key_Down))

MOVE_DURATION = 2.0  # [s] 방향키 1회 이동 시간 기본값 (UI에서 변경 가능)
MOVE_DURATION_RANGE = (0.2, 60.0)  # [s] 입력 허용 범위


class WheellegUiWindow(QtWidgets.QMainWindow):
    """wheelleg 전용 조작 창."""

    def __init__(self, node: "RobotUiNode", parent=None) -> None:
        super().__init__(parent)
        self._node = node
        self.setWindowTitle('Wheelleg UI')
        self.resize(720, 720)
        self._move_duration = MOVE_DURATION

        root = QtWidgets.QWidget(self)
        self.setCentralWidget(root)
        layout = QtWidgets.QVBoxLayout(root)

        top = QtWidgets.QHBoxLayout()
        top.addWidget(self._build_activation())
        top.addWidget(self._build_calibration())
        layout.addLayout(top)
        layout.addWidget(self._build_modes())
        layout.addWidget(self._build_speed())
        layout.addWidget(self._build_duration())
        layout.addWidget(self._build_move())
        layout.addWidget(self._build_log(), stretch=1)

        # 노드의 서비스 응답 / action 결과도 로그 창에 표시
        self._node.log_listener = self._append_log
        self.log('UI ready.')

    # ------------------------------------------------------------------
    # 레이아웃
    # ------------------------------------------------------------------
    @staticmethod
    def _button(text: str, slot, height: int = 36) -> QtWidgets.QPushButton:
        button = QtWidgets.QPushButton(text)
        button.setMinimumHeight(height)
        button.setFocusPolicy(QtCore.Qt.NoFocus)  # 방향키가 포커스 이동에 쓰이지 않도록
        button.clicked.connect(slot)
        return button

    def _build_activation(self) -> QtWidgets.QGroupBox:
        box = QtWidgets.QGroupBox('Activation')
        row = QtWidgets.QHBoxLayout(box)
        self._activation_buttons = {}
        for label, target in TARGETS:
            button = self._button(f'{label} OFF', lambda checked, t=target: self._activation(t, checked))
            button.setCheckable(True)
            button.setStyleSheet('QPushButton:checked { background: #2e7d32; color: white; }')
            self._activation_buttons[target] = (button, label)
            row.addWidget(button)
        return box

    def _build_calibration(self) -> QtWidgets.QGroupBox:
        box = QtWidgets.QGroupBox('Calibration')
        row = QtWidgets.QHBoxLayout(box)
        for label, target in TARGETS:
            row.addWidget(self._button(label, lambda _, t=target: self._calibration(t)))
        return box

    def _build_modes(self) -> QtWidgets.QGroupBox:
        box = QtWidgets.QGroupBox('Mode')
        row = QtWidgets.QHBoxLayout(box)
        for label, command in MODES:
            row.addWidget(self._button(label, lambda _, c=command: self._mode(c)))
        return box

    def _build_speed(self) -> QtWidgets.QGroupBox:
        box = QtWidgets.QGroupBox('Wheel Max Speed')
        row = QtWidgets.QHBoxLayout(box)
        self._speed_edit = QtWidgets.QLineEdit('10.0')
        self._speed_edit.setMinimumHeight(36)
        self._speed_edit.setFocusPolicy(QtCore.Qt.ClickFocus)  # 시작할 때 포커스를 갖지 않도록
        self._speed_edit.returnPressed.connect(self._apply_speed)
        self._speed_edit.installEventFilter(self)
        row.addWidget(self._speed_edit)
        row.addWidget(self._button('Apply', self._apply_speed))
        return box

    def _build_duration(self) -> QtWidgets.QGroupBox:
        box = QtWidgets.QGroupBox('Move Time [s]')
        row = QtWidgets.QHBoxLayout(box)
        self._duration_edit = QtWidgets.QLineEdit(str(MOVE_DURATION))
        self._duration_edit.setMinimumHeight(36)
        self._duration_edit.setFocusPolicy(QtCore.Qt.ClickFocus)
        self._duration_edit.returnPressed.connect(self._apply_duration)
        self._duration_edit.installEventFilter(self)
        row.addWidget(self._duration_edit)
        row.addWidget(self._button('Apply', self._apply_duration))
        return box

    def eventFilter(self, obj, event) -> bool:
        # 입력칸에 포커스가 있어도 Space는 STOP으로 동작하게 함
        if (isinstance(obj, QtWidgets.QLineEdit) and event.type() == QtCore.QEvent.ShortcutOverride
                and event.key() == QtCore.Qt.Key_Space):
            event.ignore()
            return True
        return super().eventFilter(obj, event)

    def _build_move(self) -> QtWidgets.QGroupBox:
        box = QtWidgets.QGroupBox('Move  (키보드: 방향키, Space=STOP)')
        grid = QtWidgets.QGridLayout(box)
        for label, mode, row, col, key in ARROWS:
            grid.addWidget(self._button(label, lambda _, m=mode: self._move(m), 48), row, col)
            self._shortcut(key, lambda m=mode: self._move(m))
        stop = self._button('STOP', self._stop, 48)
        stop.setStyleSheet('background: #c62828; color: white; font-weight: bold;')
        grid.addWidget(stop, 1, 1)
        self._shortcut(QtCore.Qt.Key_Space, self._stop)
        return box

    def _shortcut(self, key, slot) -> None:
        shortcut = QtWidgets.QShortcut(QtGui.QKeySequence(key), self)
        shortcut.setAutoRepeat(False)  # 키를 누르고 있어도 goal은 한 번만 전송
        shortcut.activated.connect(slot)

    def _build_log(self) -> QtWidgets.QGroupBox:
        box = QtWidgets.QGroupBox('System Log')
        column = QtWidgets.QVBoxLayout(box)
        self._log_view = QtWidgets.QPlainTextEdit()
        self._log_view.setReadOnly(True)
        self._log_view.setMaximumBlockCount(500)
        self._log_view.setFocusPolicy(QtCore.Qt.NoFocus)
        column.addWidget(self._log_view)
        column.addWidget(self._button('Clear', self._log_view.clear, 28))
        return box

    # ------------------------------------------------------------------
    # 로그
    # ------------------------------------------------------------------
    def _append_log(self, text: str) -> None:
        now = QtCore.QTime.currentTime().toString('HH:mm:ss')
        self._log_view.appendPlainText(f'[{now}] {text}')

    def log(self, text: str) -> None:
        self._append_log(text)
        self._node.get_logger().info(f'[UI] {text}')

    # ------------------------------------------------------------------
    # 슬롯
    # ------------------------------------------------------------------
    def _activation(self, target: str, enable: bool) -> None:
        button, label = self._activation_buttons[target]
        ok = self._node.send_can_command('activation', target, enable)
        if not ok:  # 전송 실패 시 버튼 상태 원복
            enable = not enable
            button.setChecked(enable)
        button.setText(f'{label} {"ON" if enable else "OFF"}')
        self.log(f'activation {target} -> {"ON" if enable else "OFF"} (sent={ok})')

    def _calibration(self, target: str) -> None:
        ok = self._node.send_can_command('calibration', target, True)
        self.log(f'calibration {target} (sent={ok})')

    def _mode(self, command: str) -> None:
        ok = self._node.send_control_command(command, 'robot', True)
        self.log(f'mode {command} (sent={ok})')

    def _apply_speed(self) -> None:
        text = self._speed_edit.text().strip()
        try:
            speed = float(text)
        except ValueError:
            self.log(f'wheel speed: not a number "{text}"')
            return
        ok = self._node.set_wheel_speed(speed)
        self.log(f'set wheel speed {speed:g} (sent={ok})')
        self._speed_edit.clearFocus()  # 방향키를 다시 주행에 사용

    def _apply_duration(self) -> None:
        text = self._duration_edit.text().strip()
        low, high = MOVE_DURATION_RANGE
        try:
            duration = float(text)
        except ValueError:
            duration = -1.0
        if not low <= duration <= high:  # nan도 여기서 걸러짐
            self.log(f'move time must be {low:g} ~ {high:g} s (got "{text}")')
            self._duration_edit.setText(str(self._move_duration))  # 사용 중인 값으로 원복
        else:
            self._move_duration = duration
            self.log(f'move time set to {duration:g} s')
        self._duration_edit.clearFocus()

    def _move(self, mode: str) -> None:
        ok = self._node.send_wheelleg_command(mode, self._move_duration)
        self.log(f'move {mode} {self._move_duration:g} s (sent={ok})')

    def _stop(self) -> None:
        ok = self._node.stop_wheelleg()
        self.log(f'STOP (sent={ok})')