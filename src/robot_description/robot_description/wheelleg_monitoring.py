import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import PoseStamped, QuaternionStamped
import numpy as np
from math import pi
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

class WheellegMonitor(Node):
    def __init__(self):
        super().__init__('wheelleg_monitor')
        
        # Spec-aligned defaults (legacy names kept as fallbacks)
        self.declare_parameter('wheelleg_joint_state_topic', '/wheelleg/joint_states_desired')
        self.declare_parameter('ascender_joint_state_topic', '/ascender/joint_states_desired')
        self.declare_parameter('wheel_joint_state_topic', '/wheelleg/joint_states_desired')
        self.declare_parameter('robot_position_topic', 'robot_position')
        # self.declare_parameter('robot_position_topic', '/surface_gps/pose_world')
        # self.declare_parameter('robot_position_topic', 'modified_imu')
        #self.declare_parameter('/imu/data', 'imu_orientation')
        
        wheelleg_joint_state_topic = self.get_parameter('wheelleg_joint_state_topic').get_parameter_value().string_value
        ascender_joint_state_topic = self.get_parameter('ascender_joint_state_topic').get_parameter_value().string_value
        wheel_joint_state_topic = self.get_parameter('wheel_joint_state_topic').get_parameter_value().string_value
        robot_position_topic = self.get_parameter('robot_position_topic').get_parameter_value().string_value
        #imu_topic = self.get_parameter('/imu/data').get_parameter_value().string_value
        #self.modified_quaternion = None
        # self.modified_quaternion = PoseStamped
        # self.modified_quaternion.pose.orientation.x = 0.0
        # self.modified_quaternion.pose.orientation.y = 0.0
        # self.modified_quaternion.pose.orientation.z = 0.0
        # self.modified_quaternion.pose.orientation.w = 1.0 
        
        # Subscriptions (spec + legacy topic names 모두 수신해서 호환성 유지)
        # legacy 실제 publish 이름: /wheelleg/joint_state_desired (singular)
        # spec 이름: /wheelleg/joint_states_desired (plural)
        self.joint_state_sub = self.create_subscription(JointState, wheelleg_joint_state_topic, self.wheelleg_joint_state_callback, 10)
        self._legacy_wheelleg_sub = self.create_subscription(JointState, 'wheelleg_joint_state_desired', self.wheelleg_joint_state_callback, 10)
        self._legacy_wheelleg_sub2 = self.create_subscription(JointState, '/wheelleg/joint_state_desired', self.wheelleg_joint_state_callback, 10)

        self.ascender_joint_state_sub = self.create_subscription(JointState, ascender_joint_state_topic, self.ascender_joint_state_callback, 10)
        self._legacy_asc_sub = self.create_subscription(JointState, 'ascender_joint_state_desired', self.ascender_joint_state_callback, 10)
        self._legacy_asc_sub2 = self.create_subscription(JointState, '/ascender/joint_state_desired', self.ascender_joint_state_callback, 10)
        
        # self.modified_imu_sub = self.create_subscription(
        #     PoseStamped,
        #     'modified_imu',
        #     self.robot_position_callback,
        #     10
        # )
        
        self.wheel_joint_state_sub = self.create_subscription(
            JointState,
            wheel_joint_state_topic,
            self.wheel_joint_state_callback,
            10
        )
        # legacy wheel controller publish topic
        self._legacy_wheel_sub = self.create_subscription(
            JointState,
            'wheel_joint_state_desired',
            self.wheel_joint_state_callback,
            10
        )
        
        
        # self.imu_sub = self.create_subscription(
        #     Imu,
        #     '/imu/data',
        #     self.imu_callback,
        #     10
        # )


        self.robot_position_sub = self.create_subscription(
            PoseStamped,
            robot_position_topic,
            self.robot_position_callback,
            10
        )

        
        
        # Publisher
        self.rviz_joint_state_pub = self.create_publisher(
            JointState,
            'joint_states',
            10
        )

        self.tf_broadcaster = TransformBroadcaster(self)
        # Hold current joint states
        self.current_joint_states = {}
        
        # Hold current IMU orientation
        self.current_orientation = None

    def wheelleg_joint_state_callback(self, msg: JointState):
        # spec(/wheelleg/joint_states_desired)과 legacy(wheelleg_joint_state_desired) 모두 지원.
        # spec 형식: name=[wheelleg_q1..q12, wheel_fl..wheel_rr], position(rad-like degrees in legacy convention)
        spec_leg = [f'wheelleg_q{i+1}' for i in range(12)]
        legacy_leg = [
            'LF_hr_joint', 'LF_hp2_joint', 'LF_k_joint',
            'RF_hr_joint', 'RF_hp2_joint', 'RF_k_joint',
            'LR_hr_joint', 'LR_hp2_joint', 'LR_k_joint',
            'RR_hr_joint', 'RR_hp2_joint', 'RR_k_joint',
        ]
        name_to_pos = {n: p for n, p in zip(msg.name, msg.position)}
        name_to_vel = {n: v for n, v in zip(msg.name, msg.velocity)}

        if all(n in name_to_pos for n in spec_leg):
            vals = [float(name_to_pos[n]) for n in spec_leg]
        elif all(n in name_to_pos for n in legacy_leg):
            vals = [float(name_to_pos[n]) for n in legacy_leg]
        elif len(msg.position) >= 12:
            vals = [float(v) for v in msg.position[:12]]
        else:
            return

        # 기존 RViz 모니터링 규약(도 -> 라디안 + 부호 보정) 유지
        signs = [1, 1, -1, 1, -1, 1, 1, 1, -1, 1, -1, 1]
        for joint, value, sign in zip(legacy_leg, vals, signs):
            self.current_joint_states[joint] = sign * value * (pi / 180)

        # spec 메시지에 wheel이 함께 들어오는 경우도 처리
        wheel_spec = {'wheel_fl': 'LF_w_joint', 'wheel_fr': 'RF_w_joint', 'wheel_rl': 'LR_w_joint', 'wheel_rr': 'RR_w_joint'}
        for src, dst in wheel_spec.items():
            if src in name_to_vel:
                self.current_joint_states[dst] = float(name_to_vel[src])
            elif src in name_to_pos and len(msg.velocity) == 0:
                # wheel 속도가 position 슬롯에 들어온 경우(스켈레톤 호환)
                pass
        self.publish_joint_states()

    def ascender_joint_state_callback(self, msg: JointState):
        name_to_pos = {n: p for n, p in zip(msg.name, msg.position)}
        if 'ascender_q21' in name_to_pos and 'ascender_q22' in name_to_pos:
            right = float(name_to_pos['ascender_q21'])
            left = float(name_to_pos['ascender_q22'])
        elif len(msg.position) >= 2:
            right = float(msg.position[0])
            left = float(msg.position[1])
        else:
            return
        # 기존 규약 유지
        self.current_joint_states['ascender_right_joint'] = right * (pi / 180)
        self.current_joint_states['ascender_left_joint'] = left * (pi / 180)
        self.publish_joint_states()

    def wheel_joint_state_callback(self, msg: JointState):
        name_to_vel = {n: v for n, v in zip(msg.name, msg.velocity)}
        name_to_pos = {n: p for n, p in zip(msg.name, msg.position)}
        mapping = {'LF_w_joint': ['LF_w_joint', 'wheel_fl'], 'RF_w_joint': ['RF_w_joint', 'wheel_fr'],
                   'LR_w_joint': ['LR_w_joint', 'wheel_rl'], 'RR_w_joint': ['RR_w_joint', 'wheel_rr']}
        updated = False
        if msg.velocity:
            for dst, keys in mapping.items():
                for k in keys:
                    if k in name_to_vel:
                        self.current_joint_states[dst] = float(name_to_vel[k])
                        updated = True
                        break
            # 이름 없고 velocity만 4개인 legacy 형식
            if not name_to_vel and len(msg.velocity) >= 4:
                for i, dst in enumerate(['LF_w_joint', 'RF_w_joint', 'LR_w_joint', 'RR_w_joint']):
                    self.current_joint_states[dst] = float(msg.velocity[i])
                updated = True
        if updated:
            self.publish_joint_states()
    
    # def imu_callback(self, msg: Imu):
    #     # Update the current orientation based on the IMU data
    #     self.current_orientation = msg.orientation
    #     # self.get_logger().info(f"CALLBACKIMUUUUUUUUUUUUUUUUUUUUU {self.current_orientation}")
    
    
    # def modified_imu_callback(self, msg: PoseStamped):
    #     # Store the modified IMU quaternion
    #     self.modified_quaternion = msg
    #     #self.modified_quaternion.pose.orientation = msg.pose.orientation
    #     # self.get_logger().info(f"Modified IMU quaternion received: {self.modified_quaternion.pose.orientation}")

    
    
    def publish_joint_states(self):
        joint_state_msg = JointState()
        joint_state_msg.header.stamp = self.get_clock().now().to_msg()
        joint_state_msg.name = list(self.current_joint_states.keys())
        joint_state_msg.position = list(self.current_joint_states.values())
        self.rviz_joint_state_pub.publish(joint_state_msg)

    def robot_position_callback(self, msg: PoseStamped):
        # Publish transform for the robot's global position
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'  # This should be your fixed, global frame
        t.child_frame_id = 'base_link'
        t.transform.translation.x = msg.pose.position.x
        t.transform.translation.y = msg.pose.position.y
        t.transform.translation.z = msg.pose.position.z
        
        # t.transform.rotation.x = self.modified_quaternion.pose.orientation.x
        # t.transform.rotation.y = self.modified_quaternion.pose.orientation.y
        # t.transform.rotation.z = self.modified_quaternion.pose.orientation.z
        # t.transform.rotation.w = self.modified_quaternion.pose.orientation.w
        
        
        t.transform.rotation.x = msg.pose.orientation.x
        t.transform.rotation.y = msg.pose.orientation.y
        t.transform.rotation.z = msg.pose.orientation.z
        t.transform.rotation.w = msg.pose.orientation.w
        
        # # Use the latest IMU orientation if available
        # if self.current_orientation:
        #     t.transform.rotation.x = self.current_orientation.x
        #     t.transform.rotation.y = self.current_orientation.y
        #     t.transform.rotation.z = self.current_orientation.z
        #     t.transform.rotation.w = self.current_orientation.w
        # else:
        #     t.transform.rotation.x = 0.0
        #     t.transform.rotation.y = 0.0
        #     t.transform.rotation.z = 0.0
        #     t.transform.rotation.w = 1.0  # Identity quaternion
        
        # Broadcast the transform
        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    wheelleg_monitor = WheellegMonitor()
    rclpy.spin(wheelleg_monitor)
    wheelleg_monitor.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
