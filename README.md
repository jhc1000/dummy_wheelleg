# dummy_wheelleg_ws

Wheelleg 로봇의 ROS 2 제어·시뮬레이션·시각화 프로젝트입니다. ROS 2 Jazzy 기준으로 구성하며, Dummy CAN 경로와 Gazebo Sim 경로에서 제어 흐름을 확인할 수 있습니다.

> **프로젝트 상태:** 포트폴리오용 개발 프로젝트입니다. Dummy CAN 경로는 실제 CAN 하드웨어 통신을 검증하지 않습니다. 저장소의 카메라/IMU 기반 인식, DB telemetry, 브라우저 원격 제어는 향후 확장 제안이며 현재 구현으로 간주하지 않습니다.

## 주요 기능

- ROS 2 `robot_control_node`와 `wheelleg_control_node`를 이용한 명령·wheelleg 제어
- CAN 프레임과 관절 상태를 연결하는 `robot_can_node`, 설정 기반 dummy motor 노드
- RViz용 URDF/관절 시각화 및 Gazebo Sim용 wheelleg 모델
- PyQt UI와 모터/자세 상태를 보여 주는 HTML 모니터링
- ROS 2 action, service, message 인터페이스를 공유하는 패키지 구성

## 패키지 구성

| 패키지 | 역할 |
| --- | --- |
| `robot_interfaces` | 공용 ROS 2 message, service, action 정의 |
| `robot_control` | robot command, wheelleg action server, 제어 및 Gazebo bridge 노드 |
| `robot_can` | CAN frame 변환과 dummy motor 노드 |
| `robot_description` | URDF/Xacro, RViz 설정, joint state/TF 시각화 |
| `robot_gazebo` | Gazebo Sim world, 모델 launch, ros2_control 설정 |
| `robot_ui` | 사용자 UI와 HTML 모니터링 |

## 아키텍처

![프로젝트 아키텍처](docs/media/project_architecture.png)

![ROS 노드 아키텍처](docs/media/node_architecture.png)

## 요구 사항

- Ubuntu와 ROS 2 Jazzy
- `colcon` 및 ROS 의존성: `rosdep`으로 설치
- RViz 시각화에는 RViz, `xacro`, `robot_state_publisher`, `joint_state_publisher` 관련 패키지
- Gazebo 경로에는 `ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`
- UI 실행에는 그래픽 데스크톱 세션과 PyQt5

세부 설치 패키지 목록과 실행별 제한은 [실행 가이드](docs/exec.md)를 참고하세요.

## 빌드

```bash
cd ~/dummy_wheelleg_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

새 터미널에서는 다음 환경을 다시 불러옵니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dummy_wheelleg_ws/install/setup.bash
```

## 실행

각 명령은 별도 터미널에서 실행하고, 모든 터미널에서 ROS 및 워크스페이스 환경을 source하세요.

### RViz와 UI

```bash
ros2 launch robot_description dummy_wheelleg_rviz.launch.py
ros2 launch robot_control wheelleg_control.launch.py
ros2 run robot_ui robot_ui_node
```

### Gazebo Sim과 UI

먼저 Gazebo 모델을 시작한 뒤 제어 bridge와 UI를 각각 실행합니다.

```bash
ros2 launch robot_gazebo dummy_wheelleg_gz_sim.launch.py
ros2 launch robot_control dummy_wheelleg_gazebo_control.launch.py
ros2 run robot_ui robot_ui_node
```

### Dummy CAN 경로

각 명령을 별도 터미널에서 실행합니다. `dummy_can.launch.py`는 패키지의 기본 wheelleg motor YAML을 사용합니다.

```bash
ros2 launch robot_can dummy_can.launch.py
ros2 run robot_can robot_can_node --ros-args -p robot_type:=wheelleg
ros2 launch robot_control wheelleg_control.launch.py
ros2 run robot_ui robot_ui_node
```

Dummy CAN은 소프트웨어 흐름 확인용이며 실제 CAN bus, motor driver, hardware safety를 검증하지 않습니다.

### 모니터링

```bash
ros2 launch robot_ui robot_monitoring.launch.py
```

## 시각 자료

### RViz

![RViz wheelleg 시각화](docs/media/Rviz_demo.png)

### UI

![Wheelleg UI](docs/media/UI_demo.png)

### Gazebo Sim

![Gazebo wheelleg 데모](docs/media/gazebo_demo_720.gif)

### HTML 모니터링

![HTML monitoring 화면](docs/media/web_monitoring_demo.png)

## 협업 및 개발 계획

팀 작업은 Issue에서 목표와 완료 조건을 정하고, 작업별 feature/fix/docs 브랜치에서 진행한 뒤 PR 리뷰와 CI 검증을 통과해 `main`에 병합하는 방식으로 관리합니다. 저장소 초기화, 브랜치 규칙, PR/CI, 공개 전 LICENSE 및 파일 정리 절차는 [repository management 가이드](docs/repository_management.md)를 참고하세요.

팀원의 저장소 관리 규칙은 [team member 가이드](docs/team_member_guide.md)를 참고하세요.

포트폴리오 확장 방향은 [progress 계획서](docs/progress.md)에 정리되어 있습니다. 계획에 적힌 기능은 구현 완료 상태와 구분합니다.

## 라이선스

이 프로젝트는 [Apache License 2.0](LICENSE)으로 배포됩니다. 상업적 이용, 수정, 재배포가 가능하며, 배포 시 라이선스 사본과 관련 저작권·고지 사항을 보존하고 수정한 파일을 표시해야 합니다. 라이선스는 특허 허여 조항도 포함하며 상표 사용 권한은 부여하지 않고, 소프트웨어는 보증 없이 제공됩니다. 외부 구성요소는 각자의 라이선스를 따릅니다.
