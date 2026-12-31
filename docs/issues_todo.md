# 261230수업내용까지로 구현 가능할 Task 구현 List



## 1. lifecycle을 이용한 Activation 구현 (coding&UI 위주)

### (기본) wheelleg_control_node 를 LifecycleNode 로 변경
- `robot_control/wheelleg_control_node` 를 LifecycleNode 로 변경하고 실행시 configure 상태까지 진행 되게 하기

- `/joint_state_desired` 를 보내는 publisher를 lifecycle_publisher 로 바꾸어서 activation 전에는 토픽 보내기 않게 하기

- (검증) 터미널에서 cli 명령어 `ros2 lifecycle get/list/set` 를 통해 구현 확인하기

### (심화) robot_ui_node 의 Activation 버튼 작동 연동
- [x] `robot_ui/robot_ui_node` 에서 Activation 버튼이 `wheelleg_control_node` 에게 `lifecycle_msgs/srv/ChangeState` 을 보내게 하기

> [!NOTE]
> **참고 문서** · [UI 아키텍처 가이드라인](ui_architecture_guildline.md)

- (검증) `robot_ui_node` 와 `wheelleg_control_node` 켜서 Activation 작동을 연동 확인하기

### (추가) robot_can_node 도 LifecycleNode 로 변경
- `robot_can/robot_can_node` 를 LifecycleNode 로 변경하고 실행시 configure 상태까지 진행되게 하기

-  activate 시에만 CAN 신호를 보내고, `/joint_state_can` 을 보내도록 변경

- (검증) 터미널에서 cli 명령어 `ros2 lifecycle get/list/set` 를 통해 구현 확인하기



## 2. Robot 에 Lidar 를 달아서 맵 만들기(SLAM) 구현 (urdf&시뮬레이션 위주)

### (기본) Robot 에 Lidar 달린 urdf 파일 만들기
- `robot_description/urdf/dummy_wheelleg_gz_sim.urdf.xacro` 를 복사해서 `dummy_wheelleg_lidar_gz_sim.urdf.xacro` 만들기

- `dummy_wheelleg_gz_sim.urdf.xacro` 와 `turtlebot3_waffle(또는 burger).urdf` 를 참고해서 로봇 위에 Lidar를 설치하기 (link, joint, gazebo reference의 sensor 코드 추가)

- `slam_toolbox` 기능 적용하게 urdf 에 odom, base_footprint link 만들기

- `robot_gazebo/launch` 에 `dummy_wheelleg_gz_sim.launch.py` 참고해서 lidar 달린 로봇을 gazebo에 띄우는 launch 파일 만들기

- (검증) `launch.py` 파일 실행해서 로봇 위에 lidar 가 잘 뜨는 지 확인

- (검증) `rivz2` 실행 또는 ros2 topic 명령어로 /scan 토픽이 잘 나오는지 확인

### (심화) Lidar로 인식할 world 파일 만들기
- `robot_gazebo/worlds` 에 Lidar 가 인식할 벽과 기둥들이 있는 `.sdf` 파일을 새로 만들기

- 이전 단계에서 만든 `launch.py` 파일이 로봇과 월드를 같이 gazebo에 띄우도록 코드 변경

- (검증) 변경한 `launch.py` 실행해서 로봇과 월드가 같이 gazebo에 뜨는지 확인

- (검증) `rivz2` 실행하여 `/scan` 결과가 잘 나오는지 확인

### (추가) slam_toolbox 이용해서 /map 생성 하고 저장하기 (수업내용)
- `/map` 생성하기
```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```
- slam_params 옵션 활용해서 나만의 세팅 mapper_params_online_async.yaml 만들어서 적용해도 됌. 나만의 세팅 mapper_params_online_async.yaml 파일은 robot_gazebo/config 폴더에 저장하기

- `/map` 저장하기
```bash
ros2 run nav2_map_server map_saver_cli -f ~/dummy_wheelleg/src/robot_gazebo/maps/map
```
- /map 저장은 robot_gazebo/maps 폴더에 저장하기



## 3. NAV2 구현 전 로봇 이동 알고리즘 구현 (coding&알고리즘 위주)

### ✅ (기본) robot_control_node 와 wheelleg_control_node 연동 구조를 바꿔서 로봇의 반응성을 빠르게 하기
- [x] UI의 방향키로 보낸 명령이 속도와 시간으로 움직이는 것이 아닌 속도만으로 이동하게 바꾸기
- [x] stop 명령 보냈을때 바로 서게 하기
- [x] (검증) UI 노드와 Control 노드 켜서 구현 확인 하기
- [x] (검증) Gazebo launch 로 gazebo 환경에서 작동 확인

> [!NOTE]
> **참고 문서** · [Wheelleg 제어 흐름](wheelleg_control_flow.md)

### (심화) NAV2 에서 보내는 /cmd_vel 에 맞게 control 코드 재가공
- `/cmd_vel` 를 받는 모드를 `robot_control_node`에 만들기
- 해당 모드일 때 2차원 이동 밖에 못하는 `dummy_wheelleg` 에 맞게 받은 `/cmd_vel` 명령을 앞뒤/좌우 이동 시퀸스 구분해서 보내기
- (검증) cli 명령어 `ros2 topic pub` 로 구현 확인하기

### (추가) nav2_bringup 으로 NAV2를 통해 로봇 움직이기
- (검증) `nav2_bringup` 과 `rviz2` 로 GUI 에서 NAV2 를 통해 로봇이 이동하는지 확인하기
```bash
ros2 launch nav2_bringup bringup_launch.py
rviz2 -d /opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz
```
