# dummy_wheelleg 고도화 아이디어 백로그

**작성일:** 2026-12-22  
**목표:** 현재 프로젝트를 바탕으로 검토할 고도화 아이디어를 관심 분야별로 정리한다. 이 문서는 확정된 개발 일정이나 구현 약속이 아니라, 팀 논의와 포트폴리오 방향을 정할 때 참고하는 후보 목록이다.

## 현재 프로젝트 범위

현재 소스에는 wheelleg 제어와 robot control 명령 노드, CAN 프레임과 관절 상태를 연결하는 `robot_can_node`, 더미 모터 노드, Gazebo Sim 모델·컨트롤러·ROS bridge, RViz 로봇 모델/관절 시각화, PyQt5 데스크톱 UI, 토픽 값을 HTML 파일로 보여주는 모니터링 노드가 있다. 실행 안내는 [exec.md](exec.md)에서 확인할 수 있다.

현재 Gazebo/RViz는 로봇의 기본 시뮬레이션과 관절 상태 시각화에 사용되며, 카메라·LiDAR 센서 토픽을 perception/제어까지 연결하는 파이프라인은 아직 없다. Xacro에 IMU 관련 흔적은 있지만 Gazebo Sim IMU 센서 플러그인은 활성화되어 있지 않다. HTML 모니터링은 토픽 기반 파일 출력으로, backend API·사용자 권한·DB에 telemetry를 저장하는 웹 서비스와는 구분한다. 더미 CAN도 실제 CAN 하드웨어 검증을 대신하지 않는다.

아래에서 **현재**는 저장소 코드와 실행 문서에서 확인한 범위이고, **제안**은 아직 구현하지 않은 확장 방향이다. 각 방향은 결과와 검증 자료를 포트폴리오로 설명할 수 있도록 적었으며, 실제 범위는 추후 논의에 따라 선택한다.

### 공지에서 제안한 분야와 문서의 대응

| 공지의 관심 분야 | 이 문서에서 볼 제안 |
|---|---|
| `robot_control` 제어·알고리즘 개선 | 1. 제어·알고리즘 중심 |
| 카메라/LiDAR 가상 센서와 인식·제어 | 3. 비전·AI 인식 중심, 방향 1 |
| Gazebo/RViz 시뮬레이션·시각화 | 3. 비전·AI 인식 중심, 방향 2 |
| PyQt5 로봇 구동 UI | 2. 서비스·어플리케이션 중심, 방향 1 |
| Web Monitoring과 DB | 2. 서비스·어플리케이션 중심, 방향 2 |
| 시스템 설계·개발 관리 / 기획·비즈니스 | 4, 5번의 보조 관점 제안 |

![현재 프로젝트 구성](media/project_architecture.png)

![현재 ROS 노드와 통신 흐름](media/node_architecture.png)

현재 HTML 모니터링의 예시는 [web_monitoring_demo.png](media/web_monitoring_demo.png), Gazebo 시연은 [gazebo_demo_720.gif](media/gazebo_demo_720.gif)에서 볼 수 있다.

---

## 1. 제어·알고리즘 중심

### 방향 1 — 보행·주행 gait와 궤적 생성기

**목표:** 현재 `wheelleg_control_node`의 동작을 명시적인 gait/trajectory 모듈로 발전시켜, 입력 자세나 이동 명령을 관절 궤적으로 변환하고 Gazebo에서 반복 검증한다.

- gait 상태를 `stand`, `walk`, `step_over`, `recover`, `stop`처럼 정의하고 각 상태의 진입·종료 조건을 작성한다.
- 각 다리의 발끝 경로를 위상(phase), 보폭, 주기, lift 높이로 파라미터화한다. 기존 `WheellegController/poses.yaml`과 설정 파일을 출발점으로 사용한다.
- 발끝 목표를 역기구학으로 관절 목표에 변환하고 관절 속도·가속도 제한, 명령 변화율 제한을 추가한다.
- 현재 `/wheelleg/joint_states_desired` 흐름을 유지하고 Gazebo bridge/controller에 연결해 Dummy CAN과 시뮬레이션 경로에서 같은 상위 명령을 재사용한다.
- ROS bag으로 입력 명령, 목표/실제 관절 상태, 로봇 자세를 기록해 gait 버전별 비교를 재생 가능하게 한다.

**포트폴리오 증거:** 상태도, 발끝 궤적 그래프, gait 파라미터 표, RViz/Gazebo 영상, bag 재생 비교. 측정 지표는 보행 주기, 목표 추종 오차, 관절 속도/가속도 제한 위반 수, 장애물 통과 성공률로 둔다.

**참고:** [ROS 2 Control 소개와 구성도](https://control.ros.org/jazzy/doc/getting_started/getting_started.html)는 컨트롤러와 hardware abstraction을 나누는 구조를 설명한다. 현재 프로젝트에서도 제어 알고리즘을 명령 생성부와 CAN/Gazebo 출력부로 분리할 때 참고할 수 있다. [ROS 2 bag](https://github.com/ros2/rosbag2)는 토픽 기록과 재생을 지원한다.

### 방향 2 — IMU 피드백 기반 자세 안정화

**목표:** wheelleg 로봇의 몸체 pitch/roll 변화에 반응하는 closed-loop 안정화 기능을 시뮬레이션부터 단계적으로 구현한다.

- Gazebo URDF/Xacro에 IMU 센서를 추가하고 `/imu/data`와 joint state를 제공한다. 시뮬레이터 데이터와 실제 센서 데이터는 별도 입력 어댑터로 다룬다.
- 먼저 complementary filter 또는 EKF로 자세를 추정하고, 제한된 pitch/roll 보정을 넣은 PID로 기준 성능을 만든다. 물리 모델과 안전 제약이 검증된 다음 MPC를 비교 후보로 둔다.
- body 자세 오차를 다리 목표 높이/관절 목표로 변환하고, 보정량·속도 제한과 timeout 시 hold/stop 동작을 둔다.
- 평지, 경사, 단차, 외란 조건을 시나리오로 만들고 여러 초기 자세와 파라미터에서 반복 실행한다.

**포트폴리오 증거:** IMU 입력부터 보정 명령까지의 블록도, PID 기준선과 개선안 비교, pitch/roll 시간 그래프, 회복 시간 및 안정 성공률. 실제 IMU와 실물 로봇 검증은 시뮬레이션 성능과 분리해서 결과를 보고한다.

**참고:** [ros2_control 하드웨어 컴포넌트](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/hardware_components_userdoc.html)는 센서·액추에이터·시스템을 분리하고 lifecycle과 상태/명령 인터페이스로 관리하는 방식을 소개한다. [ros2_control 제어 구조](https://control.ros.org/jazzy/doc/getting_started/getting_started.html)에는 Controller Manager와 hardware abstraction의 관계를 보여 주는 참고 이미지가 있다.

---

## 2. 서비스·어플리케이션 중심 — 풀스택 로봇 서비스

### 방향 1 — PyQt5 데스크톱 조작 UI 개선

**목표:** 현재 `robot_ui`의 PyQt5 창을 로봇 상태와 명령 결과를 명확히 보여 주는 운용 화면으로 발전시킨다.

- 주행/자세 명령, 속도 설정, 정지 동작을 한 화면에서 찾기 쉽게 구성하고, 동작 상태에 따라 사용할 수 없는 버튼은 비활성화한다.
- `robot_control_node`의 서비스/액션 경로를 통해 명령하고, goal 수락·진행률·완료/실패·취소 결과를 화면에 표시한다. 응답을 받지 못하거나 연결이 끊기면 상태를 분명히 알린다.
- ROS executor와 UI 이벤트 처리를 분리해 통신 지연 중에도 화면이 멈추지 않도록 한다. 연결 상태, 마지막 상태 수신 시각, 통신 오류를 함께 보여 준다.
- 버튼별 사용 흐름과 안전한 정지 동작을 확인하고, 창 크기/화면 해상도/장시간 구동에 따른 usability를 점검한다.

**포트폴리오 증거:** 화면 설계안과 최종 UI, 노드-UI 명령 흐름도, 명령별 상태 전이, 조작 시나리오 영상, 통신 오류와 응답 지연 처리 사례.

**참고:** [Riverbank Computing의 PyQt 소개](https://www.riverbankcomputing.com/software)는 PyQt5와 Qt 위젯 생태계, Qt의 signal/slot 기반 상호작용을 설명한다. UI 이벤트 처리와 ROS 통신을 분리하는 설계에 참고할 수 있다.

### 방향 2 — Web Monitoring과 telemetry DB 통합

**목표:** 현재 토픽 값을 HTML 파일로 보여 주는 모니터링을 브라우저에서 로봇 상태를 확인하고 운행 이력을 조회할 수 있는 풀스택 서비스로 발전시킨다.

- ROS 2 adapter/backend가 관심 토픽(모터 상태, joint state, leg pose, robot status)을 구독하고, 필요한 명령은 `RobotCommand` 서비스와 `MoveLegs` 액션으로 전달한다. 브라우저와는 REST API 및 WebSocket으로 통신한다.
- ROS 2 graph를 브라우저에 직접 노출하지 않는다. API에서 입력 검증, 인증/역할 권한, 허용 명령, 정지 정책을 적용하고 명령 요청과 결과를 기록한다.
- PostgreSQL 또는 TimescaleDB에 telemetry와 운행/장비 metadata를 저장하고, 대시보드에서 현재 상태와 과거 온도·오류·명령 추이를 함께 조회한다. ROS bag이나 영상 파일은 DB에 넣지 않고 파일/객체 저장소에 둔 뒤 metadata와 경로만 연결한다.
- 데이터 schema와 보존 기간을 먼저 정하고, 저장량·누락률·조회 지연을 측정한다. 로컬 개발 환경은 Docker Compose로 backend, DB, dashboard를 재현 가능하게 구성한다.

**포트폴리오 증거:** 서비스 구성도, API 명세, DB schema/migration, 실시간·과거 데이터 dashboard, 데이터 누락·조회 지연 측정, 명령 권한/기록 시연.

**참고:** [rosbridge protocol](https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/ROSBRIDGE_PROTOCOL.md)와 [FastAPI WebSockets](https://fastapi.tiangolo.com/advanced/websockets/)는 ROS와 브라우저/backend 사이의 메시지 전달 방식을 살펴볼 자료다. [Timescale hypertables](https://docs.timescale.com/use-timescale/latest/hypertables/), [Grafana data sources](https://grafana.com/docs/grafana/latest/datasources/), [dashboard 안내](https://grafana.com/docs/grafana/latest/visualizations/dashboards/)는 시계열 저장과 시각화 참고 자료다.

---

## 3. 비전·AI 인식 중심

### 방향 1 — 가상 카메라·LiDAR 인식과 이동 판단

**목표:** Gazebo의 가상 카메라 또는 LiDAR에서 받은 센서 데이터를 인식해 장애물 회피, 표식 정렬, 저속·정지 판단 중 한 가지 동작으로 연결한다.

- 처음에는 한 종류 센서를 골라 파이프라인을 끝까지 연결한다. 카메라는 AprilTag 검출/간단한 segmentation, LiDAR는 scan 기반 장애물 검출을 출발점으로 삼을 수 있다.
- `robot_description`의 Gazebo 모델에 센서를 배치하고 센서 프레임, update rate, noise, ROS topic을 설정한다. Gazebo Transport 데이터는 `ros_gz_bridge` 또는 `ros_gz_image`로 ROS 2 메시지에 연결한다.
- 인식 노드는 결과를 표준 ROS 메시지 또는 별도 인터페이스로 발행한다. `robot_control`은 거리·신뢰도·센서 timeout을 확인하고 안전한 저속/정지/정렬 동작만 선택한다.
- 먼저 시뮬레이션 데이터로 검출률, 거리/pose 오차, 처리 지연, timeout 반응을 기록한다. 실제 센서 검증은 시뮬레이션 결과와 구분한다.

**포트폴리오 증거:** 센서→ROS bridge→인식→제어 흐름도, topic/TF 목록, RViz 인식 결과 화면, 검출 정확도와 지연 표, 인식에 따라 정지/이동하는 데모.

**참고:** [Gazebo Sensors](https://gazebosim.org/docs/latest/sensors/)는 카메라·LiDAR 등 시뮬레이션 센서와 센서 데이터를 다룬다. [ros_gz_bridge](https://github.com/gazebosim/ros_gz/blob/ros2/ros_gz_bridge/README.md)와 [ROS-Gazebo 연동 안내](https://gazebosim.org/docs/harmonic/ros2_integration/)는 Gazebo Transport 토픽을 ROS 2로 연결하는 구성을 보여 준다. 카메라 인식에는 [apriltag_ros](https://index.ros.org/p/apriltag_ros/), segmentation에는 [Ultralytics segmentation](https://docs.ultralytics.com/tasks/segment/)을 후보로 둘 수 있다. 의존성은 Jazzy 호환성을 확인한 뒤 선택한다.

### 방향 2 — Gazebo/RViz 시뮬레이션·시각화 환경

**목표:** 센서 인식·제어 기능을 반복 재현할 수 있도록 Gazebo world와 RViz 표시 환경을 구성하고, 인식 결과와 로봇 동작을 한 화면 흐름으로 확인한다.

- Gazebo world에 평지, 경사, 단차, 장애물, 표식과 조명 변화를 구성하고 같은 시험 조건을 반복 실행할 수 있게 한다. 카메라/LiDAR 센서 위치와 frame을 모델 설정으로 관리한다.
- RViz config에 RobotModel, TF, Image/PointCloud2 또는 LaserScan, 인식 결과 Marker/MarkerArray, 목표 경로와 관절 상태를 필요한 순서로 배치한다.
- Gazebo 시뮬레이션 상태, 센서 ROS topic, RViz 시각화가 같은 시간과 frame을 사용하는지 확인한다. 설정 파일과 launch로 재현 가능한 실행 구성을 제공한다.
- 기본 world와 난이도가 다른 world를 비교해 인식이 실패하는 조건을 기록한다. 측정 항목은 scenario별 성공률, 센서 데이터 지연/누락, frame 오류, 시뮬레이션 재현성으로 둔다.

**포트폴리오 증거:** Gazebo world와 센서 배치 화면, RViz layout, 시나리오별 데모/GIF, topic·TF 구성도, 동일 조건 반복 결과.

**참고:** [Gazebo Sensors](https://gazebosim.org/docs/latest/sensors/)와 [ROS 2 Gazebo 연동](https://gazebosim.org/docs/harmonic/ros2_integration/)은 센서 및 시뮬레이터-ROS 연결을 설명한다. RViz의 Image/PointCloud2/Marker 표시 구성은 [RViz 시각화 안내](https://docs.ros.org/en/rolling/Tutorials/Intermediate/RViz/RViz-Main.html)와 [ROS Marker 기초](https://docs.vulcanexus.org/en/latest/ros2_documentation/source/Developer-Tools/Visualization/RViz/Marker-Sending-Basic-Shapes/Marker-Sending-Basic-Shapes.html)를 참고할 수 있다.

---

## 4. 프로젝트·설계 및 관리 중심

### 방향 1 — 요구사항부터 검증까지 추적 가능한 시스템 설계

**목표:** 기능을 추가하기 전에 사용자 요구, 시스템 요구, ROS 인터페이스, 시험 기준을 연결해 설계 의사결정을 포트폴리오에 남긴다.

- 활용 시나리오와 운영자/정비자 페르소나, 운용환경, 위험 가정을 ConOps 문서로 정의한다.
- 요구사항마다 ID, 근거, 우선순위, 담당 패키지/노드, 검증 방법과 합격 기준을 둔다. 예: `REQ-CTRL-01` 명령 timeout 시 hold 전환, `REQ-VIZ-02` 인식 confidence 낮을 때 이동 명령 금지.
- 토픽·서비스·액션의 이름, 타입, 단위, QoS, frame, 오류/timeout 정책을 Interface Control Document로 정리한다. 인터페이스 변경은 사용자(UI)부터 actuator 경로까지 영향 분석한다.
- 요구사항 ↔ 설계 ↔ 코드/PR ↔ 시험 결과의 양방향 링크와 변경 로그를 관리한다. 위험 항목에는 확률/영향, 완화 조치, 확인 증거, 잔여 위험을 기록한다.

**포트폴리오 증거:** ConOps, 시스템/노드 아키텍처, 인터페이스 표, 요구사항-검증 추적표, 위험 register, 설계 리뷰 결정 기록.

**참고:** [NASA Systems Engineering Handbook](https://science.nasa.gov/wp-content/uploads/2023/04/nasa_systems_engineering_handbook_0.pdf)는 요구사항 흐름, 양방향 추적성, 시스템 아키텍처와 Verification & Validation 계획을 다룬다. NASA의 [Technical Planning](https://www.nasa.gov/reference/6-1-technical-planning/)과 [Technical Risk Management](https://www.nasa.gov/reference/6-4-technical-risk-management/)는 프로젝트 범위에 맞게 계획/위험관리를 tailoring하는 기준을 제공한다.

### 방향 2 — 재현 가능한 개발·검증 파이프라인

**목표:** 새 PC/CI runner에서도 빌드와 핵심 시뮬레이션 검증을 반복할 수 있게 해서 프로젝트 품질을 팀 단위로 보여 준다.

- ROS 2 Jazzy와 의존성을 고정한 Docker 개발 환경을 만들고, clean build와 `rosdep` dependency check를 자동화한다.
- PR마다 lint, Python unit test, interface package build, launch 파일 import/parse, URDF/Xacro 및 YAML 정적 검사를 실행한다.
- headless Gazebo 시나리오에서 최소 동작 테스트를 자동 실행하고, 필요하면 rosbag 입력을 재생해 출력 토픽과 action 결과를 검증한다.
- 결과물(빌드 로그, 테스트 요약, bag/영상 artifact), 실행한 commit, ROS distro, 설정 버전을 함께 저장한다. 하드웨어 검증이 필요한 시험은 별도 단계로 명시한다.

**포트폴리오 증거:** CI 배지, workflow 파일, clean build 로그, 테스트 리포트, 시뮬레이션 재현 절차, 결함을 잡은 사례.

**참고:** [ROS Industrial CI](https://github.com/ros-industrial/industrial_ci) 프로젝트는 ROS 저장소용 자동 빌드/검사 환경의 사례다. [colcon quick start](https://colcon.readthedocs.io/en/main/user/quick-start.html)는 workspace build 흐름을 정리한다. [rosbag2](https://github.com/ros2/rosbag2)는 기록된 토픽의 playback을 지원해 시나리오 회귀 검증의 입력으로 사용할 수 있다.

---

## 5. 기획·비즈니스 직무 중심

### 방향 1 — 고객 문제와 사용 시나리오 검증

**목표:** “wheelleg 로봇을 만들었다”가 아니라 “어떤 사용자의 어떤 작업을 왜 개선하는가”를 조사하고, 한 개의 검증 가능한 제품 가설로 정리한다.

- 후보 시나리오를 2~3개 만든다. 예: 제조/물류 시설의 단차가 있는 구역 점검, 접근이 불편한 설비 주변 촬영, 사람이 반복 순찰하는 구역의 원격 점검. 현재 로봇 기능으로 검증할 수 없는 작업은 제품 약속으로 제시하지 않는다.
- 현장 작업자/운영자/안전 담당자 인터뷰를 계획하고, 작업 빈도, 이동 경로, 단차, 위험 구역, 현재 소요시간, 장애 시 대응을 조사한다.
- 대안(사람, wheeled AMR, quadruped, 기존 점검 장비)과 비교해 구매자/사용자/관리자, 핵심 pain point, 가치 제안, 도입 제약을 문서화한다.
- 가장 중요한 문제 하나를 골라 프로토타입 시연과 usability test를 하고, 관찰 결과에 따라 요구사항 우선순위를 갱신한다.

**포트폴리오 증거:** 인터뷰 계획/요약, persona, user journey, 경쟁 대안 비교표, 가치 제안 캔버스, 제품 요구사항, 사용자 테스트 수정 전후.

**참고:** [NIST MEP Robotics and Manufacturing Automation](https://www.nist.gov/mep/robotics-and-manufacturing-automation)는 현장 운영을 평가하고 우선 자동화 기회와 business case를 만드는 접근을 소개한다. [SBA의 시장 조사 및 사업 계획 자료](https://www.sba.gov/counseling/plan-your-business/)는 고객·시장·대안 및 가치/성장 계획을 정리할 때 참고할 수 있다.

### 방향 2 — 운영 KPI·ROI와 도입 모델

**목표:** 제품 가설을 시간/비용/품질 지표와 시범 도입 계획으로 바꿔 사업성 설명 자료를 만든다.

- 도입 전 기준선과 pilot 측정 항목을 합의한다. 예: 작업 완료 시간, 사람 개입 횟수, 점검 누락률, 위험 구역 진입 횟수, 가동률, 충전/정비 시간.
- 구매/운영 비용에 로봇 본체뿐 아니라 센서, 설치·통합, 교육, 배터리/정비, software 운영, 데이터 보관과 안전 검증을 포함해 TCO를 계산한다.
- 고객 업무량과 비용 가정에 기반해 절감시간, 작업 품질 변화, payback period를 시나리오별로 계산한다. 검증 전에는 수치를 사실처럼 제시하지 않고 입력 가정과 민감도 표를 공개한다.
- 구매형, 월 구독형 모니터링, Robotics-as-a-Service, 현장 점검 서비스형을 비교한다. 서비스 수준, 원격 지원, uptime 약속, 배터리/부품 책임, 데이터 소유권을 정의한다.
- 작은 범위의 pilot에서 baseline 대비 결과를 측정한 뒤, 다음 고객/현장으로 확장할 기준을 세운다.

**포트폴리오 증거:** KPI 정의서, 비용 모델 스프레드시트, ROI 민감도 분석, pilot 제안서, 위험/가정 목록, 결과 리뷰.

**참고:** [NIST의 제조 로봇 측정 연구](https://nvlpubs.nist.gov/nistpubs/gcr/2024/NIST.GCR.24-054.pdf)는 자동화 도입에서 ROI, 회수 기간, 총소유비용이 중요한 business case 요소임을 정리한다. [NIST MEP 로봇 자동화 가이드](https://www.nist.gov/mep/robotics-and-manufacturing-automation)는 사업 전략에 맞춘 case 개발과 결과 측정을 다룬다. [SBA 사업계획 가이드](https://www.sba.gov/business-guide/plan-your-business/write-your-business-plan)는 고객, 시장 분석 및 성장/재무 계획을 구조화하는 참고 자료다.

---

## 추천 진행 순서

다섯 갈래를 동시에 넓히기보다 공통 기반을 먼저 만들고, 한 가지 제품 시나리오에 기술 증거를 연결한다.

1. **사용 시나리오 선택:** 현장 문제와 사용자 가설을 정하고 요구사항/검증 지표를 정의한다.
2. **시뮬레이션·시각화 기반:** Gazebo world와 센서 시나리오를 구성하고 RViz에서 TF, 센서, 인식 결과를 확인해 반복 가능한 기준 환경을 만든다.
3. **제어 핵심 개선:** gait/trajectory 또는 IMU 안정화 중 한 축을 구현해 비교 가능한 baseline을 만든다.
4. **인식 기능 연결:** 고정한 시나리오에 카메라 AprilTag/segmentation 또는 LiDAR 장애물 검출 중 하나를 연결해 이동 판단으로 이어 간다.
5. **운영 화면·서비스화:** PyQt5 조작 화면을 다듬고, 웹 대시보드와 telemetry 저장 기능을 필요 범위에 맞춰 확장한다.
6. **사업성 증거:** KPI와 비용 가정을 pilot 수준으로 정리하고, 검증 전 수치와 실제 측정값을 분리해 발표한다.

## 공통 포트폴리오 패키지

- 1페이지 제품 요약: 문제, 사용자, 해결 방식, 현재 범위, 검증되지 않은 가정
- 아키텍처/인터페이스 그림과 실행 가능한 데모 영상
- 재현 방법: ROS distro, 의존성, launch 명령, test/bag 시나리오
- 정량 결과: 기준선, 비교 버전, 실험 조건, 측정값, 실패 사례
- 역할 설명: 본인이 결정·구현·검증한 부분과 다른 팀/외부 의존 부분

