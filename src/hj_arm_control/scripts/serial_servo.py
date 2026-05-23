#!/usr/bin/env python3

import imp
from pickle import FALSE
from re import L
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Int8
import serial
import threading
import struct
import math
import time

import os
import json
from hj_arm_control.msg import CustomData
from sensor_msgs.msg import JointState
from control_msgs.msg import JointJog
from hj_arm_control.msg import TcInfo
def clamp(value, lo, hi):
    return max(lo, min(hi, value))

def normalize_quat_xyzw(q):
    n = math.sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3])
    if n < 1e-9: return (0.0, 0.0, 0.0, 1.0)
    return (q[0]/n, q[1]/n, q[2]/n, q[3]/n)

def quat_to_rotvec(q):
    q = normalize_quat_xyzw(q)
    if q[3] < 0.0: q = (-q[0], -q[1], -q[2], -q[3])
    sin_half = math.sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2])
    if sin_half < 1e-9: return (0.0, 0.0, 0.0)
    angle = 2.0 * math.atan2(sin_half, q[3])
    axis = (q[0]/sin_half, q[1]/sin_half, q[2]/sin_half)
    return (axis[0]*angle, axis[1]*angle, axis[2]*angle)

def quaternion_multiply(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2
    )

def quaternion_inverse(q):
    return (-q[0], -q[1], -q[2], q[3])

class SerialServoTwistBridge(Node):
    def __init__(self):
        super().__init__('serial_servo_twist_bridge')
        
        # 1. 基础参数
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('twist_topic', '/servo_node/delta_twist_cmds')
        self.declare_parameter('status_topic', '/servo_node/status')
        self.declare_parameter('command_frame', 'link_6')
        
        # 2. 核心数学与增益参数
        self.declare_parameter('position_scale', 0.001)
        self.declare_parameter('linear_gain', 2.6)
        self.declare_parameter('angular_gain', 1.0)
        self.declare_parameter('max_linear_speed', 1.5)
        self.declare_parameter('max_angular_speed', 0.8)
        
        # 3. 姿态弱化与坐标轴映射 (恢复原版逻辑)
        self.declare_parameter('weak_orientation_mode', True)
        self.declare_parameter('weak_orientation_scale', 0.6)
        self.declare_parameter('soft_warning_orientation_scale', 0.5)
        self.declare_parameter('axis_sign_x', -1.0)
        self.declare_parameter('axis_sign_y', 1.0)
        self.declare_parameter('axis_sign_z', 1.0)
        
        # 4. 噪声死区与状态保护
        self.declare_parameter('linear_deadband_mps', 0.001)
        self.declare_parameter('angular_deadband_rps', 0.005)
        self.declare_parameter('soft_warning_angular_status', [1, 5])
        self.declare_parameter('hard_stop_angular_status', [2, 4])
        self.declare_parameter('packet_max_age_sec', 0.35)
        self.declare_parameter('serial_reopen_after_stall_sec', 2.5)
        self.declare_parameter('serial_pause_after_close_sec', 0.25)
        self.declare_parameter('serial_dtr_reset_on_reopen', False)
        self.declare_parameter('control_loop_hz', 50.0)
        self.declare_parameter('key0_double_tap_sec', 0.25)
        self.declare_parameter('real_joints_topic', '/real_joints')
        self.declare_parameter('enable_velocity_filter', True)
        self.declare_parameter('linear_filter_alpha', 0.15)
        self.declare_parameter('angular_filter_alpha', 0.15)

        # 获取参数
        self.serial_port = self.get_parameter('serial_port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.twist_topic = self.get_parameter('twist_topic').value
        self.status_topic = self.get_parameter('status_topic').value
        self.command_frame = self.get_parameter('command_frame').value
        
        self.position_scale = self.get_parameter('position_scale').value
        self.linear_gain = self.get_parameter('linear_gain').value
        self.angular_gain = self.get_parameter('angular_gain').value
        self.max_linear_speed = self.get_parameter('max_linear_speed').value
        self.max_angular_speed = self.get_parameter('max_angular_speed').value
        
        self.weak_orientation_mode = self.get_parameter('weak_orientation_mode').value
        self.weak_orientation_scale = self.get_parameter('weak_orientation_scale').value
        self.soft_warning_orientation_scale = self.get_parameter('soft_warning_orientation_scale').value
        self.axis_sign_x = self.get_parameter('axis_sign_x').value
        self.axis_sign_y = self.get_parameter('axis_sign_y').value
        self.axis_sign_z = self.get_parameter('axis_sign_z').value
        
        self.linear_deadband_mps = self.get_parameter('linear_deadband_mps').value
        self.angular_deadband_rps = self.get_parameter('angular_deadband_rps').value
        self.soft_warning_angular_status = self.get_parameter('soft_warning_angular_status').value
        self.hard_stop_angular_status = self.get_parameter('hard_stop_angular_status').value
        self.packet_max_age_sec = max(0.05, float(self.get_parameter('packet_max_age_sec').value))
        self.serial_reopen_after_stall_sec = float(self.get_parameter('serial_reopen_after_stall_sec').value)
        self.serial_pause_after_close_sec = float(self.get_parameter('serial_pause_after_close_sec').value)
        self.serial_dtr_reset_on_reopen = self.get_parameter('serial_dtr_reset_on_reopen').value
        _hz = float(self.get_parameter('control_loop_hz').value)
        _hz = max(10.0, min(200.0, _hz))
        self.enable_velocity_filter = self.get_parameter('enable_velocity_filter').value
        self.linear_filter_alpha = clamp(float(self.get_parameter('linear_filter_alpha').value), 0.0, 1.0)
        self.angular_filter_alpha = clamp(float(self.get_parameter('angular_filter_alpha').value), 0.0, 1.0)

        # 发布器与订阅器
        self.pub = self.create_publisher(TwistStamped, self.twist_topic, 10)
        self.status_sub = self.create_subscription(Int8, self.status_topic, self.on_status, 10)
        
        self.real_joints_topic = self.get_parameter('real_joints_topic').value
        self._key0_double_window_sec = max(
            0.15, float(self.get_parameter('key0_double_tap_sec').value)
        )
        self.joint_state_sub = self.create_subscription(JointState, '/joint_states', self.joint_state_cb, 10)
        self.real_joints_sub = self.create_subscription(
            JointState, self.real_joints_topic, self.real_joints_cb, 10
        )
        self.joint_jog_pub = self.create_publisher(JointJog, '/servo_node/delta_joint_cmds', 10)
        self.tc_info_pub = self.create_publisher(TcInfo, '/servo_node/tc_info', 10)
        self.custom_data_pub = self.create_publisher(CustomData, '/servo_node/custom_data', 10)

        self.latest_status = 0
        self.active = False
        self.prev_t = None
        self.prev_xyz = (0.0, 0.0, 0.0)
        self.prev_quat = (0.0, 0.0, 0.0, 1.0)
        self.latest_data = None
        self._filt_linear = None
        self._filt_angular = None
        
        self._last_rx_ok_mono = time.monotonic()
        self._serial_reopen_requested = False
        self._last_auto_reopen_mono = 0.0
        self.ser = None


        #设置模式切换
        self.control_mode = 'CUSTOM'
        self.current_joints = {}
        # DM 串口 /real_joints 反馈的当前六位关节（与 pose_a 等同结构）
        self.pose_current = {}
        self.active_target_joints = None
        # GOTO 链：当前段到达后依次执行队列中的姿态（如 B→C / C→B）
        self.goto_pose_queue = []
        # 键2：True 下次链式为 B→C，False 下次为 C→B（每次按下键2触发后翻转）
        self._key2_chain_forward = True
        # 键0：双击（两次上升沿在时间窗内）→ pose_current；超时仅一次上升沿 → pose_a
        self._key0_prev = False
        self._key0_first_rise_mono = None
        # 键1：双击 → pose_d2；单击（超时一次上升沿）→ pose_d1；时间窗同 key0_double_tap_sec
        self._key1_prev = False
        self._key1_first_rise_mono = None

        self.isReverse = False

        # Home
        self.pose_a = {
            'joint_1': 0.0, 'joint_2': 2.44, 'joint_3': -2.44, 
            'joint_4': 0.01, 'joint_5': 0.31, 'joint_6': 0.01
        }
        
        # 存矿
        self.pose_rb = {
            'joint_1': -1.28, 'joint_2': 2.6186, 'joint_3': -2.34, 
            'joint_4': 0.0193, 'joint_5': 0.9, 'joint_6': -0.1055
        }
        
        self.pose_rc = {
            'joint_1': -1.28, 'joint_2': 2.6186, 'joint_3': -2.7, 
            'joint_4': 0.0193, 'joint_5': 0.1, 'joint_6': -0.1055
        }

        self.pose_lb = {
            'joint_1': 1.25, 'joint_2': 2.6186, 'joint_3': -2.44, 
            'joint_4': -0.0193, 'joint_5': 0.9, 'joint_6': -0.1055
        }
        
        self.pose_lc = {
            'joint_1': 1.25, 'joint_2': 2.6186, 'joint_3': -2.7, 
            'joint_4': -0.0193, 'joint_5': -0.1, 'joint_6': -0.1055
        }

        #兑矿姿势
        self.pose_d1 = {
            'joint_1': -0.2, 'joint_2': 1.7828, 'joint_3': -1.7926, 
            'joint_4': 1.5978, 'joint_5': -1.5444, 'joint_6': 3.10
        }
        self.pose_d2 = {
            'joint_1': 0.2, 'joint_2': 1.7828, 'joint_3': -1.7926, 
            'joint_4': -1.5978, 'joint_5': -1.5444, 'joint_6': 3.10
        }

        threading.Thread(target=self.serial_read_loop, daemon=True).start()                         
        self.create_timer(1.0 / 50, self.control_loop)

    def _goto_pose_current(self):
        names = [f"joint_{i}" for i in range(1, 7)]
        if not all(n in self.pose_current for n in names):
            self.get_logger().warn(
                "【触发】前往 pose_current 跳过：尚未收到完整 /real_joints（需 joint_1～joint_6）",
                throttle_duration_sec=2.0,
            )
            return
        # 取出原始pose并对joint_3, joint_4, joint_6取反
        target = {}
        for i in range(1, 7):
            n = f"joint_{i}"
            v = float(self.pose_current[n])
            if i in [3, 4, 6]:
                v = -v
            target[n] = v
        self.get_logger().info("【触发】前往 pose_current（键0 双击, joint3/4/6已取反）")
        self.goto_pose_queue = []
        self.active_target_joints = target
        self.control_mode = "GOTO"
 

    def _key0_double_tick(self, key0_now: bool):
        now = time.monotonic()
        w = self._key0_double_window_sec

        if self.control_mode != "CUSTOM":
            self._key0_prev = key0_now
            self._key0_first_rise_mono = None
            return

        if self._key0_first_rise_mono is not None and (now - self._key0_first_rise_mono) > w:
            self.get_logger().info("【触发】前往位置 A（键0 单击）")
            self.goto_pose_queue = []
            self.active_target_joints = self.pose_a
            self.control_mode = "GOTO"
            self._key0_first_rise_mono = None

        if key0_now and not self._key0_prev:
            if self._key0_first_rise_mono is not None:
                dt = now - self._key0_first_rise_mono
                if dt <= w:
                    self._goto_pose_current()
                self._key0_first_rise_mono = None
            else:
                self._key0_first_rise_mono = now

        self._key0_prev = key0_now

    def _key1_double_tick(self, key1_now: bool):
        now = time.monotonic()
        w = self._key0_double_window_sec

        if self.control_mode != "CUSTOM":
            self._key1_prev = key1_now
            self._key1_first_rise_mono = None
            return

        if self._key1_first_rise_mono is not None and (now - self._key1_first_rise_mono) > w:
            self.get_logger().info("【触发】前往位置 D1（键1 单击）")
            self.goto_pose_queue = []
            self.active_target_joints = self.pose_d1
            self.control_mode = "GOTO"
            self._key1_first_rise_mono = None

        if key1_now and not self._key1_prev:
            if self._key1_first_rise_mono is not None:
                dt = now - self._key1_first_rise_mono
                if dt <= w:
                    self.get_logger().info("【触发】前往位置 D2（键1 双击）")
                    self.goto_pose_queue = []
                    self.active_target_joints = self.pose_d2
                    self.control_mode = "GOTO"
                self._key1_first_rise_mono = None
            else:
                self._key1_first_rise_mono = now

        self._key1_prev = key1_now

    def _build_pose_e(self):
        """关节 1～5 取当前反馈，joint_6 固定 1.79；joint_states 未就绪时返回 None。"""
        names = [f'joint_{i}' for i in range(1, 6)]
        if not all(n in self.current_joints for n in names):
            return None
        pose = {n: float(self.current_joints[n]) for n in names}
        return pose

    def _reset_velocity_filter(self):
        self._filt_linear = None
        self._filt_angular = None

    def _ema3(self, prev_vec, current_vec, alpha):
        if prev_vec is None:
            return current_vec
        return tuple((1.0 - alpha) * prev_vec[i] + alpha * current_vec[i] for i in range(3))

    def on_status(self, msg):
        self.latest_status = int(msg.data)

    def _close_serial_hw(self):
        if self.ser is None:
            return
        try:
            if self.ser.is_open:
                try:
                    self.ser.reset_input_buffer()
                    self.ser.reset_output_buffer()
                except Exception:
                    pass
                self.ser.close()
        except Exception:
            pass
        self.ser = None

    def _open_serial_hw(self) -> bool:
        self._close_serial_hw()
        time.sleep(self.serial_pause_after_close_sec)
        try:
            self.ser = serial.Serial(self.serial_port, self.baudrate, timeout=0.1,dsrdtr=FALSE,rtscts=FALSE)
            
            self.ser.dtr=False
            self.ser.rts=False

            time.sleep(0.5)

            try:
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()
            except Exception:
                pass

            self.get_logger().info(f"串口已打开: {self.serial_port}")
            return True
        except Exception as e:
            self.get_logger().warn(f"串口打开失败: {e}", throttle_duration_sec=3.0)
            self.ser = None
            return False


    def serial_read_loop(self):
        # --- 协议 A：cmd_id=0x0302，data 固定 30 字节---
        # 帧布局: SOF(1) + data_length(2) + seq(1) + crc8(1) + cmd_id(2) + data(n) + crc16(2)
        SOF_A = 0xA5
        HEADER_A = bytes([SOF_A])
        CMD_A_UPLINK = 0x0302
        PACKET_A_DATA_LEN = 30
        PACKET_A_PAYLOAD_FMT = "<B H B h B B 3e 4e B 3H B"

        # --- 协议 B 配置 (遥控器键盘 21字节) ---
        PACKET_B_LEN = 21
        HEADER_B = b"\xA9\x53"

        rx_buffer = bytearray()

        last_raw_rx_time = time.monotonic()
        while rclpy.ok():
            try:
                if self.ser is None or not self.ser.is_open:
                    if not self._open_serial_hw():
                        time.sleep(1.0)
                        continue
                    last_raw_rx_time = time.monotonic()

                in_waiting = self.ser.in_waiting
                if in_waiting <= 0:
                    if time.monotonic() - last_raw_rx_time > 1.0:
                        self.get_logger().warn("串口无数据，已重开")
                        self._close_serial_hw()
                        time.sleep(1.0)
                        continue
                    time.sleep(0.001)
                    continue
                
                last_raw_rx_time = time.monotonic()
                
                if in_waiting > 2048:
                    self.ser.reset_input_buffer() 
                    rx_buffer.clear()
                    self.get_logger().warn("串口缓冲区超过 2048 字节，已重置")
                    continue

                # 将串口里的数据全部吸入缓冲区
                rx_buffer.extend(self.ser.read(in_waiting))
                # 开始在缓冲区里“分拣”数据包
                while True:
                    if len(rx_buffer) < 2:
                        break

                    # 1. 同时寻找两种包头的位置
                    idx_a = rx_buffer.find(HEADER_A)
                    idx_b = rx_buffer.find(HEADER_B)

                    # 2. 如果两个包头都没找到
                    if idx_a == -1 and idx_b == -1:
                        # 保留最后一个字节，防止刚好切断了包头（0xA5 或 0xA9）
                        if rx_buffer[-1] == SOF_A or rx_buffer[-1] == 0xA9:
                            rx_buffer[:] = rx_buffer[-1:]
                        else:
                            self.get_logger().warn("串口缓冲区数据异常，已清空")
                            rx_buffer.clear()
                        break

                    # 3. 找出最靠前的包头；若出现「0xA5 紧挨在 A9 53 之前」，多为载荷里的假 0xA5，
                    #    应优先按协议 B 对齐（单字节 SOF 在混流下极易误同步）。
                    valid_indices = [i for i in (idx_a, idx_b) if i != -1]
                    first_header_idx = min(valid_indices)
                    if (
                        idx_b != -1
                        and idx_a != -1
                        and idx_b == idx_a + 1
                        and first_header_idx == idx_a
                    ):
                        first_header_idx = idx_b



                    # ==========================================
                    # 分支 A：0xA5 帧 + cmd_id=0x0302
                    # ==========================================
                    if len(rx_buffer) >= 1 and rx_buffer[0] == SOF_A:
                        if len(rx_buffer) < 5:
                            break
                        data_len = struct.unpack_from("<H", rx_buffer, 1)[0]
                        frame_len = 5 + 2 + data_len + 2
                        if data_len > 512 or frame_len > 2048:
                            del rx_buffer[:1]
                            continue
                        if len(rx_buffer) < frame_len:
                            break
                        cmd_id = struct.unpack_from("<H", rx_buffer, 5)[0]
                        if cmd_id != CMD_A_UPLINK or data_len != PACKET_A_DATA_LEN:
                            # 勿整段跳过 frame_len：假 0xA5 时会误删其后真实 A/B 数据；单字节滑窗恢复同步
                            del rx_buffer[:1]
                            continue
                        payload = bytes(rx_buffer[7 : 7 + PACKET_A_DATA_LEN])
                        try:
                            (
                                _status_err,
                                key_flags,
                                delta_key,
                                _wheel_pos,
                                _joy_x,
                                _joy_y,
                                px,
                                py,
                                pz,
                                ex,
                                ey,
                                ez,
                                ew,
                                _mode_flags,
                                _enc0,
                                _enc1,
                                _enc2,
                                _reserved,
                            ) = struct.unpack(PACKET_A_PAYLOAD_FMT, payload)
                            
                            # 解析 key_flags 的低8位作为8个按键
                            key_flags_keys = []
                            for i in range(8):
                                key_flags_keys.append((key_flags >> i) & 0x01)

                            
                            # key_flags_keys[0]~[7] 分别为最低8位按键值
                            self.get_logger().info(f"key_flags_keys: {key_flags_keys}")
                        except struct.error:
                            self.get_logger().warn("包A(0x0302)载荷解析失败，单字节前移重同步", throttle_duration_sec=2.0)
                            del rx_buffer[:1]
                            continue

                        self._key0_double_tick(bool(key_flags_keys[0]))
                        self._key1_double_tick(bool(key_flags_keys[1]))

                        if key_flags_keys[2] and self.control_mode == 'CUSTOM':
                            if self._key2_chain_forward:
                                self.get_logger().info("【触发】先到 B，再到 C")
                                self.active_target_joints = self.pose_rb
                                self.goto_pose_queue = [self.pose_rc]
                            else:
                                self.get_logger().info("【触发】先到 C，再到 B")
                                self.active_target_joints = self.pose_rc
                                self.goto_pose_queue = [self.pose_rb,self.pose_a]
                            self._key2_chain_forward = not self._key2_chain_forward
                            self.control_mode = 'GOTO'
                        
                        elif key_flags_keys[3] and self.control_mode == 'CUSTOM':
                            if self._key2_chain_forward:
                                self.get_logger().info("【触发】先到 B，再到 C")
                                self.active_target_joints = self.pose_lb
                                self.goto_pose_queue = [self.pose_lc]
                            else:
                                self.get_logger().info("【触发】先到 C，再到 B")
                                self.active_target_joints = self.pose_lc
                                self.goto_pose_queue = [self.pose_lb,self.pose_a]
                            self._key2_chain_forward = not self._key2_chain_forward
                            self.control_mode = 'GOTO'

                        elif key_flags_keys[5] and self.control_mode == 'CUSTOM':
                            pose_e = self._build_pose_e()
                            if pose_e is None:
                                self.get_logger().warn(
                                    "【触发】前往 E 跳过：尚未收到完整 joint_states（需 joint_1～joint_5）",
                                    throttle_duration_sec=2.0,
                                )
                            else:
                                if self.isReverse:
                                    pose_e['joint_6'] = 3.10
                                else:
                                    pose_e['joint_6'] = -0.01
                                self.isReverse = not self.isReverse
                                self.get_logger().info("【触发】前往位置 E ")
                                self.goto_pose_queue = []
                                self.active_target_joints = pose_e
                                self.control_mode = 'GOTO'

                        msg = CustomData()
                        # KEY5 与 delta_key 语义：任一为增量有效则 delta_valid
                        msg.delta_valid = bool((key_flags & 0x10) != 0 or (delta_key & 0x10) != 0)
                        msg.xyz.x = float(px)
                        msg.xyz.y = float(py)
                        msg.xyz.z = float(pz)
                        msg.quat.x = float(ex)
                        msg.quat.y = float(ey)
                        msg.quat.z = float(ez)
                        msg.quat.w = float(ew)

                        msg.key_back_a = key_flags_keys[5]
                        msg.key_back_b = key_flags_keys[6]
                        #self.get_logger().info(f"msg: {msg}")
                        self.custom_data_pub.publish(msg)

                        self.latest_data = msg
                        self._last_rx_ok_mono = time.monotonic()
                        del rx_buffer[:frame_len]

                    # ==========================================
                    # 分支 B：处理 21 字节的遥控器键盘包
                    # ==========================================
                    elif rx_buffer.startswith(HEADER_B):
                        if len(rx_buffer) < PACKET_B_LEN:
                            break # 长度不够，等下一波数据
                        
                        data_packet = bytes(rx_buffer[:PACKET_B_LEN])
                        
                        tc_msg = TcInfo()

                        tc_msg.mouse_x, tc_msg.mouse_y, tc_msg.mouse_z = struct.unpack('<3h', data_packet[10:16])

                        mouse_btn_byte = data_packet[16]
                        tc_msg.mouse_left = (mouse_btn_byte >> 0) & 0b11
                        tc_msg.mouse_right = (mouse_btn_byte >> 2) & 0b11
                        tc_msg.mouse_mid = (mouse_btn_byte >> 4) & 0b11

                        keys_val = struct.unpack('<H', data_packet[17:19])[0]
                        tc_msg.key_w = (keys_val >> 0) & 1
                        tc_msg.key_s = (keys_val >> 1) & 1
                        tc_msg.key_a = (keys_val >> 2) & 1
                        tc_msg.key_d = (keys_val >> 3) & 1
                        tc_msg.key_shift = (keys_val >> 4) & 1
                        tc_msg.key_ctrl = (keys_val >> 5) & 1
                        tc_msg.key_q = (keys_val >> 6) & 1
                        tc_msg.key_e = (keys_val >> 7) & 1
                        tc_msg.key_r = (keys_val >> 8) & 1
                        tc_msg.key_f = (keys_val >> 9) & 1
                        tc_msg.key_g = (keys_val >> 10) & 1
                        tc_msg.key_z = (keys_val >> 11) & 1
                        tc_msg.key_x = (keys_val >> 12) & 1
                        tc_msg.key_c = (keys_val >> 13) & 1
                        tc_msg.key_v = (keys_val >> 14) & 1
                        tc_msg.key_b = (keys_val >> 15) & 1
                        
                        self.get_logger().info(f"tc_msg: {tc_msg}")

                        self.tc_info_pub.publish(tc_msg)

                        self.latest_tc_info = tc_msg


                        del rx_buffer[:PACKET_B_LEN]

            except (serial.SerialException, OSError) as e:
                self.get_logger().warn(f"串口异常，将重开: {e}", throttle_duration_sec=2.0)
                rx_buffer.clear()
                self._close_serial_hw()
                time.sleep(self.serial_pause_after_close_sec)
            except Exception as e:
                self.get_logger().warn(f"串口读包异常: {e}", throttle_duration_sec=2.0)
    def publish_zero(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.command_frame
        self.pub.publish(msg)

    def publish_twist(self, vx, vy, vz, wx, wy, wz):
        """带有死区过滤和硬限幅的发布函数"""
        if abs(vx) < self.linear_deadband_mps: vx = 0.0
        if abs(vy) < self.linear_deadband_mps: vy = 0.0
        if abs(vz) < self.linear_deadband_mps: vz = 0.0
        if abs(wx) < self.angular_deadband_rps: wx = 0.0
        if abs(wy) < self.angular_deadband_rps: wy = 0.0
        if abs(wz) < self.angular_deadband_rps: wz = 0.0

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.command_frame
        msg.twist.linear.x = clamp(vx, -self.max_linear_speed, self.max_linear_speed)
        msg.twist.linear.y = clamp(vy, -self.max_linear_speed, self.max_linear_speed)
        msg.twist.linear.z = clamp(vz, -self.max_linear_speed, self.max_linear_speed)
        msg.twist.angular.x = clamp(wx, -self.max_angular_speed, self.max_angular_speed)
        msg.twist.angular.y = clamp(wy, -self.max_angular_speed, self.max_angular_speed)
        msg.twist.angular.z = clamp(wz, -self.max_angular_speed, self.max_angular_speed)

        self.pub.publish(msg)

    def joint_state_cb(self, msg):
        """实时更新当前机械臂的关节位置"""
        for i, name in enumerate(msg.name):
            self.current_joints[name] = msg.position[i]

    def real_joints_cb(self, msg: JointState):
        """订阅 serial_dm 发布的 /real_joints，写入 pose_current 并同步到 current_joints。"""
        if len(msg.position) < 6:
            return
        for i in range(6):
            name = msg.name[i] if i < len(msg.name) else f"joint_{i + 1}"
            p = float(msg.position[i])
            self.pose_current[name] = p

    def control_loop(self):
        if self.control_mode == 'GOTO' and self.active_target_joints is not None:
            self.publish_zero() # 停止发送笛卡尔速度

            jog_msg = JointJog()
            jog_msg.header.stamp = self.get_clock().now().to_msg()
            jog_msg.header.frame_id = self.command_frame

            max_error = 0.0
            kp = 2.0       # 速度比例增益
            max_vel = 2.0  # 最大关节速度(rad/s)

            for j_name, j_target in self.active_target_joints.items():
                if j_name in self.current_joints:
                    current_pos = self.current_joints[j_name]
                    error = j_target - current_pos
                    
                    vel = error * kp
                    vel = clamp(vel, -max_vel, max_vel)

                    jog_msg.joint_names.append(j_name)
                    jog_msg.velocities.append(vel)

                    if abs(error) > max_error:
                        max_error = abs(error)

            self.joint_jog_pub.publish(jog_msg)

            # 当所有关节距离目标都小于 0.05 rad 时，认为到达
            if max_error < 0.05:
                if self.goto_pose_queue:
                    self.active_target_joints = self.goto_pose_queue.pop(0)
                    self.get_logger().info("【链式】已到达当前段，继续下一目标。")
                    time.sleep(0.25)
                    self.prev_t = None
                else:
                    self.get_logger().info("【到达】目标位置。")
                    self.control_mode = 'CUSTOM'
                    self.active_target_joints = None
                    self.prev_t = None # 重置时间，防止切回瞬间速度跳变

            return


        data = self.latest_data
        stall = time.monotonic() - self._last_rx_ok_mono


        # if stall > 4.0:
        #     self.get_logger().fatal("请求重启")
        #     os.exit(1)

        packet_fresh = stall <= self.packet_max_age_sec
        if data and data.delta_valid and not packet_fresh:
            self.get_logger().warn(
                f"已连续约 {stall:.2f}s 无一帧通过尾字节/校验（单帧解析极快，不是“解析慢”；多为断流、波特率/帧格式与代码不一致或 USB）。"
                f" 超过 packet_max_age_sec={self.packet_max_age_sec:.2f}s 将忽略旧 delta_valid。",
                throttle_duration_sec=3.0,
            )

        if not data or not packet_fresh:
            self.publish_zero()
            self.active = False
            self.prev_t = None
            self._reset_velocity_filter()
            return

        if not data.delta_valid:
            self.prev_xyz = (data.xyz.x, data.xyz.y, data.xyz.z)
            self.prev_quat = (data.quat.x, data.quat.y, data.quat.z, data.quat.w)
            self.active = True
            self.publish_zero()
            self._reset_velocity_filter()
            return

        now = time.time()
        xyz = (data.xyz.x, data.xyz.y, data.xyz.z)
        quat = normalize_quat_xyzw((data.quat.x, data.quat.y, data.quat.z, data.quat.w))

        if self.prev_t is None:
            self.prev_t = now
            self.prev_xyz, self.prev_quat = xyz, quat
            self.active = True
            self.publish_zero()
            self._reset_velocity_filter()
            return

        dt = max(1e-3, now - self.prev_t)
        self.prev_t = now

        step_xyz = (xyz[0]-self.prev_xyz[0], xyz[1]-self.prev_xyz[1], xyz[2]-self.prev_xyz[2])
        #q_step = quaternion_multiply(quaternion_inverse(self.prev_quat), quat)
        q_step = quaternion_multiply(quat,quaternion_inverse(self.prev_quat))

        quat_rotvec = quat_to_rotvec(q_step)
        
        self.prev_xyz, self.prev_quat = xyz, quat

        vx = self.linear_gain * (self.axis_sign_x * step_xyz[0] * self.position_scale) / dt
        vy = self.linear_gain * (self.axis_sign_y * step_xyz[1] * self.position_scale) / dt
        vz = self.linear_gain * (self.axis_sign_z * step_xyz[2] * self.position_scale) / dt
        
        wx = self.angular_gain * quat_rotvec[0] / dt
        wy = self.angular_gain * quat_rotvec[1] / dt
        wz = self.angular_gain * quat_rotvec[2] / dt

        if self.weak_orientation_mode:
            wx *= self.weak_orientation_scale
            wy *= self.weak_orientation_scale
            wz *= self.weak_orientation_scale

        if self.latest_status in self.soft_warning_angular_status:
            wx *= self.soft_warning_orientation_scale
            wy *= self.soft_warning_orientation_scale
            wz *= self.soft_warning_orientation_scale

        # if self.latest_status in self.hard_stop_angular_status:
        #     wx = 0.0
        #     wy = 0.0
        #     wz = 0.0

        if self.enable_velocity_filter:
            lin_now = (vx, vy, vz)
            ang_now = (wx, wy, wz)
            self._filt_linear = self._ema3(self._filt_linear, lin_now, self.linear_filter_alpha)
            self._filt_angular = self._ema3(self._filt_angular, ang_now, self.angular_filter_alpha)
            vx, vy, vz = self._filt_linear
            wx, wy, wz = self._filt_angular

        self.publish_twist(vx, vy, vz, wz, -wy, -wx)

def main(args=None):
    rclpy.init(args=args)
    node = SerialServoTwistBridge()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.publish_zero()
        if getattr(node, "ser", None) is not None:
            try:
                if node.ser.is_open:
                    node.ser.close()
            except Exception:
                pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__': main()