#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
import math

class ServoJointStateAdapter(Node):
    def __init__(self):
        super().__init__('servo_joint_state_adapter')
        
        self.declare_parameter('command_topic', '/servo_node/joint_position_cmds')
        self.declare_parameter('joint_state_topic', '/joint_states')
        self.declare_parameter('mirror_topic', '/move_group/fake_controller_joint_states')
        self.declare_parameter('publish_hz', 125.0)
        self.declare_parameter('max_step_rad', 0.12)

        self.declare_parameter('joint_names', ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"])
        self.declare_parameter('lower_limits', [-1.8, -2.5, -2.8, -3.10, -1.5, -3.14])
        self.declare_parameter('upper_limits', [1.8, 2.8, -0.1, 3.10, 1.5, 3.14])
        self.declare_parameter('initial_positions', [0.0, 2.44, -2.44, 0.01, 0.31, 0.01])
        # self.declare_parameter('lower_limits', [-1.5, 0.7, -2.7, -1.6, -1.5, -1.5])
        # self.declare_parameter('upper_limits', [1.5, 2.85, 0.1, 1.6, 1.5, 1.5])
        # self.declare_parameter('initial_positions', [0.0, 2.0, -1.2535, 0.0, 0.0, 0.0])
        # 2. 获取参数
        cmd_topic = self.get_parameter('command_topic').value
        js_topic = self.get_parameter('joint_state_topic').value
        mirror_topic = self.get_parameter('mirror_topic').value
        publish_hz = self.get_parameter('publish_hz').value
        self.max_step_rad = self.get_parameter('max_step_rad').value

        self.joint_names = self.get_parameter('joint_names').value
        self.lower_limits = self.get_parameter('lower_limits').value
        self.upper_limits = self.get_parameter('upper_limits').value
        initial_positions = self.get_parameter('initial_positions').value

        if len(initial_positions) != len(self.joint_names):
            initial_positions = [0.0] * len(self.joint_names)
            self.get_logger().warn("initial_positions 长度不匹配，已重置为 0.0")
            
        if len(self.lower_limits) != len(self.joint_names) or len(self.upper_limits) != len(self.joint_names):
            self.lower_limits = [-3.14] * len(self.joint_names)
            self.upper_limits = [3.14] * len(self.joint_names)
            self.get_logger().warn("关节限位长度不匹配，已重置为默认值 (-3.14 ~ 3.14)")

        self.positions = list(initial_positions)

        # 初始化发布器与订阅器
        self.pub = self.create_publisher(JointState, js_topic, 10)

        self.pub_mirror = self.create_publisher(JointState, mirror_topic, 10)
        
        self.sub = self.create_subscription(Float64MultiArray, cmd_topic, self.on_command, 10)
        self.timer = self.create_timer(1.0 / publish_hz, self.publish_once)

        self.get_logger().info(
            f"servo_joint_state_adapter started: cmd={cmd_topic}, state={js_topic}, "
            f"joints={','.join(self.joint_names)}"
        )

    @staticmethod
    def clamp(value, lo, hi):
        """核心数学工具：绝对限幅"""
        return max(lo, min(hi, value))

    def on_command(self, msg):
        # 安全拦截 1: 检查命令数组长度
        if len(msg.data) < len(self.joint_names):
            self.get_logger().warning(
                f"servo command size {len(msg.data)} < joint size {len(self.joint_names)}",
                throttle_duration_sec=1.0
            )
            return

        next_pos = []
        for i, raw in enumerate(msg.data[:len(self.joint_names)]):
            # 防治 NaN / Inf (极其关键！)
            if not math.isfinite(raw):
                self.get_logger().warning(
                    f"non-finite servo command on {self.joint_names[i]}",
                    throttle_duration_sec=1.0
                )
                return

            # 物理限位死区
            lo = self.lower_limits[i]
            hi = self.upper_limits[i]
            clamped = self.clamp(raw, lo, hi)

            # 最大步长/速度控制
            prev = self.positions[i]
            delta = clamped - prev
            if abs(delta) > self.max_step_rad:
                clamped = prev + math.copysign(self.max_step_rad, delta)

            next_pos.append(clamped)

        self.positions = next_pos

    def publish_once(self):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self.joint_names
        js.position = self.positions

        self.pub.publish(js)
        self.pub_mirror.publish(js)

def main(args=None):
    rclpy.init(args=args)
    node = ServoJointStateAdapter()
    try: 
        rclpy.spin(node)
    except KeyboardInterrupt: 
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__': 
    main()