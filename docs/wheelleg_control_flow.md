# Wheelleg 제어 흐름

이 문서는 [Control 노드 구성 가이드라인](control_architecture_guildline.md)의 명령 경로와 STOP 개선 내용을 정리한다. 기본 비피드백 노드를 기준으로 하며, 설계 제안과 실제 상태 검증은 구분한다.

## 노드와 인터페이스

| 노드 | 역할 |
| --- | --- |
| `robot_ui_node` | 자세·방향·STOP 요청, 활성화·보정 및 파라미터 요청, 응답과 ROS 로그 표시 |
| `robot_control_node` | 상위 명령 검증, 자세 YAML 시퀀스 관리, Wheelleg 액션 전송과 STOP 우선 전달 |
| `wheelleg_control_node` | 자세 목표 보간, 방향별 바퀴 속도 설정, 최신 관절 목표 발행과 STOP 처리 |
| `gazebo_bridge_node` | 관절 목표를 Gazebo 컨트롤러 입력으로 변환하고 바퀴 속도를 전달 |
| Gazebo / `gz_ros2_control` | `leg_position_controller`와 `wheel_velocity_controller`를 통해 시뮬레이션 관절에 명령 적용 |

```text
robot_ui_node
  └─ /robot/control_node_command (RobotCommand)
       └─ robot_control_node
            ├─ /wheelleg/move_legs     (MoveLegs)
            ├─ /wheelleg/move_position (MovePosition)
            └─ /wheelleg/stop          (String)
                 ↓
            wheelleg_control_node
                 ├─ /wheelleg/joint_states_desired (JointState)
                 └─ /wheelleg/{LF,RF,LR,RR}_leg_pose_desired
                      ↓
            gazebo_bridge_node
                 ├─ /leg_position_controller/commands
                 └─ /wheel_velocity_controller/commands
                      ↓
            Gazebo / gz_ros2_control
                 └─ /joint_states (시뮬레이션 관절 상태)
```

브리지는 관절 목표와 바퀴 속도를 컨트롤러 명령으로 변환한다. 다리 목표는 내부 도 단위에서 rad로 변환하고 관절별 부호를 보정한다. 바퀴 속도는 rad/s다. 기본 제어 노드는 Gazebo의 `/joint_states`를 CAN 피드백으로 사용하지 않는다.

## Mode Change

1. UI는 `land`, `stand`, `horizontal`, `vertical` 중 선택한 명령을 `/robot/control_node_command`로 보낸다. `target=wheelleg`, `enable=true`를 사용한다.
2. `robot_control_node`는 자세 YAML에서 단계별 관절 목표를 읽고 `MoveLegs`의 `mode`, `target_positions`, `duration`에 담는다.
3. `wheelleg_control_node`는 현재 출력 목표에서 요청 목표까지 보간해 `/wheelleg/joint_states_desired`를 발행한다.
4. 상위 노드는 액션 결과와 목표 관절·다리 위치를 확인해 다음 단계를 진행한다. 기본 경로의 목표 일치는 물리적인 도달 확인을 의미하지 않는다.
5. STOP, 실패 또는 새 명령이 오면 이전 시퀀스의 후속 콜백이 진행되지 않도록 실행 세대와 goal 상태를 확인한다.

`sequence_duration`은 자세 시퀀스 시간 설정에 사용한다. 다리 구간 보간에는 `max_segment_duration` 상한이 적용되므로 실제 단계 시간은 설정값과 함께 확인한다.

## Move Robot

방향 명령은 Wheelleg 전용 `/wheelleg/move_position` 액션으로 전달한다. `MovePosition` 필드는 기존 메시지와 같으며 Wheelleg에서는 방향 지시값으로 해석한다.

| 명령 | target_x | target_y | target_z | 바퀴 목표 패턴 (LF, RF, LR, RR) |
| --- | ---: | ---: | ---: | --- |
| forward | 1 | 0 | 0 | +v, +v, +v, +v |
| backward | -1 | 0 | 0 | -v, -v, -v, -v |
| left | 0 | -1 | 0 | +v, -v, -v, +v |
| right | 0 | 1 | 0 | -v, +v, +v, -v |
| stop | 0 | 0 | 0 | 0, 0, 0, 0 |

`v`는 `wheel_speed`다. 방향 이동은 새 명령, STOP, 취소 또는 실패까지 목표를 유지한다. Wheelleg 방향 이동의 `duration`은 속도 유지 시간으로 사용하지 않는다. UI의 속도 설정은 Wheelleg 파라미터로 전달하며 다음 이동부터 적용한다. 허용 상한은 `wheel_speed_limit`을 따른다.

## STOP과 선점

1. UI가 `/robot/control_node_command`에 `stop`을 요청한다.
2. `robot_control_node`는 시퀀스 실행 세대를 갱신하고 대기 goal 식별자를 `/wheelleg/stop`으로 전달한다. 실행 중인 goal이 있으면 취소도 요청한다.
3. `wheelleg_control_node`는 이전 목표 실행을 무효화하고 바퀴 목표 0과 마지막 다리 목표를 발행한다. 명령 잠금으로 이전 목표가 STOP 뒤에 다시 발행되지 않게 한다.
4. 유지 타이머는 최신 목표를 재발행한다. 새 이동 명령을 받으면 새 목표로 전환한다.

서비스 성공은 STOP 요청 접수를 뜻한다. 실제 바퀴와 몸체가 멈추는 시점은 별도로 확인한다. 이 경로는 하드웨어 비상정지 기능을 보장하지 않는다.

## Gazebo STOP 응답 개선

목표 속도는 즉시 0으로 바뀌었으나 실제 바퀴 속도는 서서히 줄었다. 사용자 확인에서 의도하지 않은 발행자는 없었다. 시험으로 `src/robot_description/urdf/dummy_wheelleg_gz_sim.urdf.xacro`의 바퀴 4개 `effort` 제한을 `0.2 → 1.0 Nm`로 변경했다. velocity 컨트롤러와 STOP 경로는 유지했다.

변경 후 사용자는 정지가 빨라졌다고 관찰했다. Xacro 변환 결과에서 네 바퀴의 제한값을 확인했다. 정지 시간과 플러그인 내부의 제한값 반영 방식은 추가 검증이 필요하다. effort 기반 PID로 전환하지 않았다.

### 목표와 실제 상태 확인

```bash
ros2 topic echo /wheel_velocity_controller/commands
ros2 topic echo /joint_states
ros2 topic info /joint_states -v
ros2 control list_controllers
```

`/joint_states`의 `name`과 `velocity`를 같은 메시지에서 대응해 `LF_w_joint`, `RF_w_joint`, `LR_w_joint`, `RR_w_joint`를 확인한다. 같은 초기 속도에서 STOP 후 목표가 0이 되는 시점과 실제 속도가 허용 오차 안에 들어오는 시점을 비교한다. 몸체 미끄러짐과 흔들림도 관찰한다.

바퀴 관절 속도만 출력하려면 아래 명령을 사용한다. 출력 단위는 rad/s이며 `Ctrl+C`로 종료한다.

```bash
PYTHONUNBUFFERED=1 ros2 topic echo /joint_states --flow-style --no-lost-messages | python3 -u -c 'import sys,yaml; wheels={"LF_w_joint","RF_w_joint","LR_w_joint","RR_w_joint"}; [print(" | ".join(f"{n}: {v:.3f} rad/s" for n,v in zip(m.get("name",[]),m.get("velocity",[])) if n in wheels),flush=True) for line in sys.stdin if line.startswith("{") for m in [yaml.safe_load(line)]]'
```

### 바퀴 속도 출력 코드 설명

| 코드 | 역할 |
| --- | --- |
| `PYTHONUNBUFFERED=1` | ROS CLI 출력이 파이프에서 버퍼에 쌓이지 않도록 한다. |
| `ros2 topic echo /joint_states` | 관절 상태 메시지를 읽는다. Gazebo의 상태 발행자가 제공하는 속도를 확인한다. |
| `--flow-style` | YAML을 `{...}` 형태로 출력해 메시지 단위로 파싱하기 쉽게 한다. |
| `--no-lost-messages` | 메시지 유실 진단 출력이 데이터에 섞이지 않게 한다. |
| `\| python3 -u -c ...` | 출력을 Python에 전달하고 버퍼링 없이 필터 코드를 실행한다. |
| `wheels={...}` | 출력할 네 바퀴 관절 이름을 지정한다. |
| `line.startswith("{")`, `yaml.safe_load(line)` | YAML 메시지 줄을 골라 Python 딕셔너리로 변환한다. |
| `zip(m.get("name",[]),m.get("velocity",[]))` | 같은 인덱스의 관절 이름과 속도를 짝지어 읽는다. |
| `if n in wheels` | 네 바퀴 관절에 해당하는 값만 선택한다. |
| `{v:.3f}`, `flush=True` | 속도를 소수점 셋째 자리까지 표시하고 즉시 출력한다. |

예를 들어 `LF_w_joint: 3.200 rad/s`는 해당 바퀴의 관절 각속도다. STOP 후 값이 0에 가까워지는 시간을 목표 속도와 비교한다. `yaml` 모듈이 없으면 Python의 PyYAML 설치 여부를 확인한다.

`robot_description` 변경 후에는 다시 빌드하고 Gazebo를 재시작한다.

```bash
colcon build --packages-select robot_description --symlink-install
source install/setup.bash
```

## 상태와 좌표

다리 위치 토픽은 URDF 바퀴 중심을 `base_link` 기준 미터로 표현한다. `*_leg_pose_desired`는 목표 관절값에서 계산한다. FK에 사용할 URDF를 읽지 못하면 경고를 남기고 해당 검증을 생략한다. 두 노드의 `urdf_path`는 같은 모델을 가리키도록 설정한다.

로봇 위치는 관절각만으로 알 수 없다. 외부 위치 추정기가 있으면 Wheelleg의 `robot_pose_source_topic`에 해당 `PoseStamped` 토픽을 설정한다. 입력은 `/wheelleg/robot_pose`로 전달된다. 기본값은 비어 있으며 위치를 임의로 생성하지 않는다.

## 검증

자세 전환, 방향 이동 유지, 주행 중 STOP, STOP 직후 새 이동, 연속 STOP을 시뮬레이션에서 확인한다. STOP 뒤 이전 목표가 다시 발행되지 않는지와 다리 목표 유지 상태를 함께 점검한다.

순기구학 및 피드백 관련 단위 테스트는 워크스페이스 루트에서 실행한다.

```bash
PYTHONPATH=src/robot_control python3 -m pytest -q src/robot_control/test
```

## WheellegController 보조 모듈

`src/robot_control/robot_control/WheellegController/`에는 노드 실행 파일에서 사용하는 계산·데이터 처리 코드와 `poses.yaml`을 둔다. 이 모듈들은 독립 ROS 노드를 실행하지 않는다.

| 파일 | 사용 위치 | 역할 |
| --- | --- | --- |
| `wheelleg_pose_sequences.py` | 기본 및 CAN 제어 노드 | 자세 YAML을 읽고 모드별 관절 목표 목록을 제공한다. |
| `wheelleg_kinematics.py` | 기본 및 CAN 제어 노드 | URDF와 관절 목표로 바퀴 중심의 좌표를 계산한다. |
| `wheelleg_feedback.py` | CAN 제어 노드 | 모터 상태와 수신 시간을 검사해 CAN 피드백의 유효성을 판단한다. |

### wheelleg_pose_sequences.py

- `WheellegPoseSequences._load_pose_sequences()`는 같은 폴더의 `poses.yaml`을 읽어 모드별 시퀀스를 구성한다. `posture1`과 `posture2`는 각각 `vertical`, `horizontal` 별칭으로도 사용한다.
- `_get_pose_sequence(mode)`는 요청 모드의 관절 목표 목록을 복사해 반환한다. 모드가 없으면 빈 목록을 반환한다.
- YAML을 읽지 못하면 경고를 남기고 기본 자세값을 사용한다. 상위 노드는 목표 목록을 단계별 `MoveLegs` 요청에 사용한다.

### wheelleg_kinematics.py

- `WheellegKinematics(urdf_path)`는 URDF에서 각 다리 관절의 원점, 회전축, 회전을 읽는다.
- `wheel_centers(positions)`는 내부 관절값 12개를 도에서 rad로 변환하고 부호를 보정한 뒤 순기구학으로 각 바퀴 중심 좌표를 계산한다.
- 결과는 `LF`, `RF`, `LR`, `RR`별 좌표이며 목표 다리 위치 토픽 발행과 상위 노드의 목표 확인에 사용한다. 실제 센서 측정값은 아니다.

### wheelleg_feedback.py

- `WheellegFeedbackHealth.update(msg)`는 모터별 온라인 상태, 오류 코드, 메시지 시간을 저장한다.
- `valid(now_ns)`는 수신 타임아웃과 각 모터의 상태·시간을 검사한다. 누락, 오류, 오래된 피드백이 있으면 `False`를 반환한다.
- `robot_control_node_can`과 `wheelleg_control_node_can`에서 사용한다. 기본 비피드백 노드는 이 모듈을 사용하지 않는다.

모듈 위치를 바꿀 때는 기본·CAN 노드의 import, 테스트 import, `setup.py`의 패키지 데이터 설정을 함께 확인한다. 자세 YAML과 Python 모듈이 설치되는지도 빌드 후 확인한다.

## CAN 피드백 버전

기본 실행 파일 `robot_control_node`, `wheelleg_control_node`는 CAN 상태를 구독하지 않는다. CAN 피드백 구현은 `robot_control_node_can.py`, `wheelleg_control_node_can.py`에 별도로 보관한다.

CAN 버전은 `/wheelleg/joint_states_can`과 `/robot/motor_states`의 온라인 상태 및 프레임 시간을 확인한다. 실제 관절값으로 시퀀스 도달을 판단하고 STOP 시 최근 관절 위치를 유지한다. 피드백이 유효하지 않으면 마지막 목표를 유지한다.

CAN 버전을 사용할 때는 기본 노드를 종료한 뒤 두 실행 파일을 함께 사용한다.

```bash
ros2 run robot_control robot_control_node_can
ros2 run robot_control wheelleg_control_node_can
```

두 버전은 같은 action/service 이름을 사용하므로 동시에 실행하지 않는다. CAN 버전의 기본 파라미터는 `joint_feedback_timeout` 0.5초, `joint_position_tolerance` 2도, `foot_position_tolerance` 0.03m, `settle_timeout` 10초다.
