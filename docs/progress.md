# dummy_wheelleg 포트폴리오 고도화 제안

**작성일:** 2026-12-22  
**목표:** 현재 dummy wheelleg ROS 2 프로젝트를 관심 직무에 맞춰 발전시키고, 구현 결과와 검증 자료를 포트폴리오로 설명할 수 있도록 확장 방향을 정리한다.

## 현재 프로젝트 범위

현재 소스에는 wheelleg 제어 노드, robot control 명령 노드, CAN 프레임과 관절 상태 사이를 연결하는 `robot_can_node`, 더미 모터 노드, Gazebo Sim 모델/컨트롤러, RViz 시각화, PyQt UI, 토픽 기반 HTML 모니터링 노드가 있다. 실행 안내는 [exec.md](exec.md)에서 확인할 수 있다.

아래 내용에서 **현재**는 저장소 코드와 실행 문서에서 확인한 범위이고, **제안**은 아직 구현하지 않은 확장 방향이다. 특히 지금의 dummy CAN은 실제 CAN 하드웨어 검증을 대신하지 않으며, 저장소에는 카메라·IMU 기반 인식 파이프라인과 데이터베이스, 브라우저 제어용 API가 없다. HTML 모니터링은 존재하지만 사용자/권한 관리, 저장형 telemetry, 장기 데이터 분석을 제공하는 웹 서비스와는 구분한다.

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

### 방향 1 — 원격 조작·운영 웹 앱

**목표:** 현재 데스크톱 UI와 HTML 모니터링을 브라우저 기반 운영 화면으로 확장한다. 운영자가 로봇 상태를 확인하고 제한된 명령을 요청할 수 있게 한다.

- 브라우저는 HTTPS/REST와 WebSocket을 쓰는 backend API에 연결한다. backend는 ROS 2 adapter를 통해 현재 `RobotCommand` 서비스와 `MoveLegs` 액션을 호출하고, 상태 토픽을 브라우저 메시지로 변환한다.
- ROS 2 노드를 브라우저에 직접 노출하지 않는다. 서버에서 인증, 역할 권한, 입력 검증, 명령 허용 목록, rate limit, stop/hold 정책을 적용하고 명령 요청·결과를 audit log로 남긴다.
- 운영 화면은 연결 상태, 로봇 모드, 관절·모터 상태, 온도/오류, 최근 명령, 명령 진행 상태, 비상 정지/hold 상태를 우선 표시한다.
- 첫 버전은 로컬 Docker Compose에서 API + 기존 ROS 2 workspace + browser UI로 실행한다. 이후 여러 로봇/사용자, 네트워크 장애 처리, TLS와 배포 설정을 더한다.

**포트폴리오 증거:** 서비스 시퀀스 다이어그램, API 계약(OpenAPI), 화면 흐름, 사용자 권한 표, 지연 시간과 연결 복구 실험, end-to-end 데모 영상.

**참고:** [rosbridge protocol](https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/ROSBRIDGE_PROTOCOL.md)는 ROS 메시지를 JSON/CBOR 기반 요청으로 전달하는 WebSocket/TCP transport-agnostic 프로토콜을 정의한다. [FastAPI WebSockets](https://fastapi.tiangolo.com/advanced/websockets/)는 browser와 backend 사이의 양방향 연결 구현 예를 제공한다. 제품 구조에서는 안전·인증 경계를 위해 backend를 통제 지점으로 둔다.

### 방향 2 — telemetry 저장소와 운영 dashboard

**목표:** 현재 HTML이 실시간 구독 데이터만 보여주는 구조에서, 과거 운행을 검색하고 고장·성능 추이를 분석할 수 있는 서비스로 발전시킨다.

- `telemetry_gateway`가 관심 토픽(`/robot/motor_states`, joint state, leg pose, robot status)을 구독해 시간, 로봇 ID, 신호 이름, 값, 품질/오류 정보를 표준 스키마로 변환한다.
- TimescaleDB/PostgreSQL에는 고빈도 telemetry와 장비/운행/사용자 같은 relational metadata를 분리해 저장한다. 원본 카메라 영상과 ROS bag은 DB 행에 넣기보다 파일/오브젝트 스토리지에 두고 메타데이터와 URI만 연결한다.
- Grafana 또는 전용 웹 dashboard에서 실시간 상태뿐 아니라 시간 구간별 온도, 오류율, 명령 수, uptime, task 결과를 보여 준다. 임계값 경보와 dashboard provisioning도 코드로 관리한다.
- 데이터 보존 기간, downsampling, 익명화/접근권한을 먼저 정하고 bag 재생 데이터와 실시간 데이터의 중복/시각 기준을 다룬다.

**포트폴리오 증거:** 데이터 모델, ingest 흐름도, DB migration, 시계열 dashboard, 지연/누락률과 저장 용량 실험, 장애 알림 데모.

**참고:** [Timescale hypertables](https://docs.timescale.com/use-timescale/latest/hypertables/)는 시계열 테이블을 시간 구간으로 자동 분할해 삽입과 구간 조회에 활용하는 방법을 설명한다. [Grafana data sources](https://grafana.com/docs/grafana/latest/datasources/)와 [dashboard 개요](https://grafana.com/docs/grafana/latest/visualizations/dashboards/)는 SQL/시계열 저장소 연결, 시각화 및 alert 설정을 안내한다. [rosbag2](https://github.com/ros2/rosbag2)는 ROS 원본 데이터를 재현 가능한 운행 기록으로 남기는 데 적합하다.

---

## 3. 비전·AI 인식 중심

### 방향 1 — AprilTag 기반 정밀 위치·도킹 보조

**목표:** RGB 카메라에서 기준 마커를 검출해 로봇과 표식 사이의 상대 위치/자세를 계산하고, 저속 접근이나 특정 작업 위치 정렬에 사용한다.

- Gazebo 모델에 카메라와 카메라 정보 토픽을 추가하고, 실물 단계에서는 카메라 intrinsics와 카메라-베이스 외부 파라미터를 보정한다.
- `apriltag_ros`를 연결해 검출 ID, pose, TF를 발행한다. 타깃 프레임과 작업 위치를 정하고, 신뢰도/거리/시야 조건이 기준에 맞을 때만 정렬 명령을 허용한다.
- 인식 노드는 `robot_interfaces`의 별도 메시지 또는 `vision_msgs` 표준 메시지로 결과를 발행한다. 제어 노드는 검출 결과를 받아도 저속·정지 조건 및 명령 제한을 적용한다.
- tag 크기, 거리, 카메라 각도, 노출/조명 조건을 바꾼 데이터셋으로 위치 오차, 검출률, 실패 조건을 측정한다.

**포트폴리오 증거:** 카메라→검출→TF→정렬 명령 흐름도, RViz 축/마커 화면, 거리별 pose 오차 표, 성공·실패 영상.

**참고:** [ROS Index의 apriltag_ros 설명](https://index.ros.org/p/apriltag_ros/)은 이미지 입력에서 태그 ID와 pose, TF를 출력하는 ROS 2 노드 구조를 안내한다. 표시된 배포판과 프로젝트의 Jazzy가 다를 수 있으므로 의존성 채택 전에 Jazzy 빌드 호환성을 확인한다. [vision_msgs](https://github.com/ros-perception/vision_msgs/blob/ros2/README.md)는 2D/3D detection과 classification 결과를 전달하는 공통 ROS 메시지를 정의한다.

### 방향 2 — 바닥·단차·장애물 인식 및 통과 판단

**목표:** 바닥, 경사로, 단차, 장애물 같은 주행 관련 클래스를 카메라 영상에서 인식하고, 관측 결과를 안전한 이동/정지 판단에 연결한다.

- 실제 적용 환경을 정한 뒤 Gazebo 렌더 이미지와 촬영 이미지로 작은 라벨 데이터셋을 만든다. 시뮬레이션 이미지에만 맞춘 모델이 되지 않도록 실환경 조명/표면을 포함한다.
- YOLO segmentation 같은 경량 segmentation 모델을 baseline으로 학습하고, inference 노드에서 mask/class/confidence를 ROS topic으로 발행한다.
- 단안 영상만으로 정확한 거리나 통과 가능 높이를 단정하지 않는다. depth/stereo 또는 카메라 기하와 로봇 자세를 결합해 traversability를 계산하고, 불확실하면 정지/저속 모드로 보낸다.
- 데이터셋 분리, 클래스별 precision/recall 또는 mIoU, inference 지연, 저조도/가림 조건 성능을 기록한다. 모델 버전과 데이터셋 버전을 함께 남긴다.

**포트폴리오 증거:** 데이터 라벨 예시, mask overlay, confusion matrix, 모델 지연 비교, 인식 결과가 Gazebo 속도/정지 명령에 반영되는 데모.

**참고:** [Ultralytics segmentation 문서](https://docs.ultralytics.com/tasks/segment/)는 instance mask 학습·추론 및 mask mAP 평가 예를 설명한다. [YOLO task 개요](https://docs.ultralytics.com/tasks/)는 detection, segmentation, depth 등 출력 형태를 구분한다. NVIDIA GPU 환경을 선택한다면 [Isaac ROS Visual SLAM](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam)과 [Nvblox](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox)를 위치추정/3D 재구성 참고 사례로 검토할 수 있다.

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
2. **시뮬레이션 재현성:** Docker/CI, rosbag, Gazebo 시나리오를 준비해 바뀐 코드의 성능을 반복 측정한다.
3. **제어 핵심 개선:** gait/trajectory 또는 IMU 안정화 중 한 축을 구현해 비교 가능한 baseline을 만든다.
4. **인식 기능 추가:** 고정된 task에 AprilTag 도킹 또는 terrain segmentation 중 하나를 결합한다.
5. **운영 서비스화:** 로봇 상태/이벤트를 기록하고, browser dashboard와 API로 안전하게 시연한다.
6. **사업성 증거:** KPI와 비용 가정을 pilot 수준으로 정리하고, 검증 전 수치와 실제 측정값을 분리해 발표한다.

## 공통 포트폴리오 패키지

- 1페이지 제품 요약: 문제, 사용자, 해결 방식, 현재 범위, 검증되지 않은 가정
- 아키텍처/인터페이스 그림과 실행 가능한 데모 영상
- 재현 방법: ROS distro, 의존성, launch 명령, test/bag 시나리오
- 정량 결과: 기준선, 비교 버전, 실험 조건, 측정값, 실패 사례
- 역할 설명: 본인이 결정·구현·검증한 부분과 다른 팀/외부 의존 부분

