# dummy_wheelleg 배포 워크스페이스 실행 가이드

## 1. 대상과 사전 조건

이 문서는 `~/dummy_wheelleg_ws`에서 wheelleg 전용 ROS 2 구성을 설치하고, RViz 또는 Gazebo Sim으로 표시한 뒤 UI로 제어하는 순서를 설명합니다. 패키지는 `robot_interfaces`, `robot_can`, `robot_control`, `robot_description`, `robot_gazebo`, `robot_ui`입니다. `monitoring` 노드는 `robot_description` 패키지 안에 포함되어 있습니다.

기존 워크스페이스의 `docs/dummy_wheelleg_exec.md` 및 패키지 launch 구성을 기준으로 했습니다. ROS 배포판은 기존 가이드 기준 Jazzy입니다. 다른 배포판을 쓰면 아래 `jazzy`를 실제 배포판 이름으로 바꿔 주세요.

## 2. ROS 및 의존성 설치

ROS 2 Jazzy와 `colcon`이 설치된 환경에서 실행합니다. 먼저 워크스페이스 의존성을 rosdep으로 설치합니다.

```bash
sudo apt update
sudo apt install -y python3-rosdep python3-colcon-common-extensions
sudo rosdep init  # 이미 초기화했다면 생략
rosdep update

cd ~/dummy_wheelleg_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

RViz, Gazebo Sim, UI용 시스템 패키지가 rosdep으로 해결되지 않는 경우 다음을 설치합니다.

```bash
sudo apt install -y \
  ros-jazzy-rviz2 \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-xacro \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-gz-ros2-control \
  python3-pyqt5
```

## 3. 빌드 및 환경 설정
`--symlink-install` : py 파일들은 빌드시 빌드되는게 아니라 share 등에 src 에 있는 코드를 참조하는 메타데이터 파일을 만드는거여서 이 조건 적용하면 src 에 있는 py 파일을 바꾸면 빌드 안해도 자동으로 적용
```bash
cd ~/dummy_wheelleg_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install  
source install/setup.bash
```

새 터미널을 열 때마다 ROS와 워크스페이스 환경을 다시 source합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dummy_wheelleg_ws/install/setup.bash
```

## 4. RViz 시각화와 UI 조종

각 명령은 별도 터미널에서 실행합니다. 모든 터미널에서 환경 설정을 먼저 source합니다.

### 터미널 A: dummy_wheelleg RViz 표시

![RViz 시각화](media/Rviz_demo.png)

```bash
ros2 launch robot_description dummy_wheelleg_rviz.launch.py
```

`dummy_wheelleg.urdf`의 모델 및 관절 상태를 RViz에 표시합니다.

### 터미널 B: wheelleg 제어 노드

두 제어 노드를 하나의 launch로 함께 실행합니다.

```bash
ros2 launch robot_control wheelleg_control.launch.py
```

### 터미널 C: UI

![UI 화면](media/UI_demo.png)

```bash
ros2 run robot_ui robot_ui_node
```

UI에서 지원되는 이동/자세 명령을 선택해 전송합니다. 실제 UI의 명령 항목은 현재 패키지 구현에 따릅니다. UI 창을 띄우려면 그래픽 데스크톱 세션이 필요합니다.

## 5. Gazebo Sim 시각화와 UI 조종

![Gazebo 시연](media/gazebo_demo_720.gif)

RViz 구동과 별도로 실행합니다. Gazebo Sim을 사용할 수 있는 ROS 환경에서 아래를 실행합니다.

### 터미널 A: Gazebo Sim 모델 시작

```bash
ros2 launch robot_gazebo dummy_wheelleg_gz_sim.launch.py
```

### 터미널 B: 제어 노드 및 Gazebo 연결

```bash
ros2 launch robot_control dummy_wheelleg_gazebo_control.launch.py
```

### 터미널 C: UI 명령

```bash
ros2 run robot_ui robot_ui_node
```

## 6. Dummy CAN 경로 (하드웨어 없는 흐름 확인)

Gazebo 경로와 별도로 dummy CAN 모터, CAN 브리지 및 제어 노드를 실행할 수 있습니다. 각 명령은 별도 터미널에서 실행합니다. Dummy 모터는 launch에 포함된 기본 wheelleg 설정을 사용하므로 config 경로를 직접 지정할 필요가 없습니다.

```bash
ros2 launch robot_can dummy_can.launch.py
```

```bash
ros2 run robot_can robot_can_node --ros-args -p robot_type:=wheelleg
```

```bash
ros2 launch robot_control wheelleg_control.launch.py
```

별도 터미널에서 UI를 실행합니다.

```bash
ros2 run robot_ui robot_ui_node
```

토픽 흐름은 다음 명령으로 살펴볼 수 있습니다.

```bash
ros2 topic list | grep -E 'joint_states|motor_states'
ros2 topic echo /wheelleg/joint_states_desired --once
ros2 topic echo /wheelleg/joint_states_can --once
```

## 7. Monitoring만 실행

![Web Monitoring DashBoard](media/web_monitoring_demo.png)

UI monitoring 대시보드 노드만 실행합니다. RViz 시각화는 4절의 `dummy_wheelleg_rviz.launch.py`를 별도로 실행하세요.

```bash
ros2 launch robot_ui robot_monitoring.launch.py
```

## 8. 확인 및 제한

- RViz는 ROS 토픽과 TF를 확인하기 좋고, Gazebo Sim은 물리 시뮬레이션 의존성이 추가됩니다.
- Dummy CAN은 실제 CAN 하드웨어 통신을 검증하지 않습니다. 실제 장치에는 별도의 드라이버/인터페이스 설정이 필요합니다.
- UI는 디스플레이 및 PyQt5 환경이 필요합니다.
- 실행 파일과 launch 이름은 패키지 소스에 들어 있는 entry point 및 launch 파일 이름을 그대로 사용했습니다. 명령이 `not found`로 끝나면 빌드 및 `source install/setup.bash` 여부를 먼저 확인하세요.
