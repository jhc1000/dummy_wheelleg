# UI 구성 가이드라인

## 0. UI window 섹션 구성
- UI window 는 Activation, Calibration, Mode Change, Move Robot, Parameter Setting, Log Monitor 섹션으로 나누어서 구성한다.
- UI window 구성시 왼쪽 오른쪽으로 나누어서 왼쪽에 Activation, Calibration, Mode Change, Parameter Setting 섹션들을 위에서 아래로 나열하고 오른쪽에는 Move Robot, Log Monitor 섹션을 위에서 아래로 나열한다.

## 1. Activation
- Activation 은 ToggleButton 들로 구성되어 있다.
- 이 섹션의 ToggleButton 은 누르기전/누른후 상태를 구분하여 누르기전엔 빨간색, 누른 후에는 초록색으로 눌러진 상태를 나타낸다.
- Activation 섹션은 CAN, Wheelleg 버튼으로 구성되어 있다.
- 각 버튼을 누르면 lifecycle_msgs/srv/ChangeState 서비스를 요청해서 activate 요청을 보내고 버튼은 초록색으로 활성화된다. 다시 버튼을 누르면 deactivate 요청을 보내고 버튼은 빨간색으로 비활성화된다.

## 2. Calibration
- Calibration 은 PushButton 들로 구성되어 있다.
- Calibration 섹션은 Joint, Wheel 버튼으로 구성되어 있다.
- Calibration 은 /can_node_command 이름의 RobotCommand 서비스를 호출해서 robot_can_node 노드에 command= 'calibration', target='joint' or 'wheel', enable=true 로 구성해서 보낸다.

## 3. Mode Change
- Mode Change 는 ToggleButton 들로 구성되어 있다.
- 이 섹션의 ToggleButton 은 누르기전/누른후 상태를 구분하여 누르기전엔 기본색, 누른 후에는 초록색으로 눌러진 상태를 나타낸다. 그리고 Mode Change 내의 다른 버튼들의 상태와 연동하여 다른 버튼이 활성화 되면 그 이외의 버튼들은 기본색으로 비활성화 되게 한다.
- Activation 섹션은 Land, Stand, Horizontal, Vertical 버튼으로 구성되어 있다.
- 각 버튼을 누르면 /wheelleg/control_node_command 이름의 RobotCommand 서비스를 호출해서 robot_control_node 에 command= {모드 이름}, target='wheelleg', enable=true 로 구성해서 보낸다.

## 4. Parameter Setting
- Parameter Setting 은 각 파라미터 마다 QLineEdit 과 PushButton 으로 구성되어 각 파라미터 값을 QLineEdit 에서 변경하여 PushButton 을 눌러서 ros2 param set 명령어를 보내게 한다.
- 파라미터는 다음과 같다 : wheel 최고 속도, 시퀸스 duration

## 5. Move Robot
- Move Robot은 앞뒤좌우 화살표 버튼과 가운데 Stop 버튼 으로 구성된다. 각 버튼은 ToggleButton이다.
- 이 섹션의 화살표 ToggleButton 은 누르기전/누른후 상태를 구분하여 누르기전엔 기본색, 누른 후에는 초록색으로 눌러진 상태를 나타낸다. 그리고 Move Robot 내의 다른 버튼들의 상태와 연동하여 다른 버튼이 초록색으로 활성화 되면 그 이외의 버튼들은 기본색으로 비활성화 되게 한다.
- 이 섹션의 Stop ToggleButton 도 누르기전/누른후 상태를 구분하여 누르기전엔 빨간색, 누른 후에는 초록색으로 눌러진 상태를 나타낸다. 그리고 Mode Change 내의 다른 버튼들의 상태와 연동하여 다른 버튼이 활성화 되면 비활성화 되게 한다.
- 각 버튼을 누르면 /wheelleg/control_node_command 이름의 RobotCommand 서비스를 호출해서 robot_control_node 에 command= {방향(forward/backward/left/right/stop)}, target='wheelleg', enable=true 로 구성해서 보낸다.

## 6. Log Monitor
- Ros2 Logger 를 띄우는 모니터 창이다.
