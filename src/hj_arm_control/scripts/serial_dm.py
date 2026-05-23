#!/usr/bin/env python3

import queue
import struct
import threading
from typing import List, Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import serial

from hj_arm_control.msg import TcInfo, CustomData


class SerialDmBridge(Node):
    def __init__(self):
        super().__init__("serial_dm_bridge")

        self.declare_parameter("serial_port", "/dev/ttyACM0")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter(
            "joint_names",
            ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"],
        )
        self.declare_parameter("serial_timeout_sec", 0.02)
        self.declare_parameter(
            "serial_write_timeout_sec",
            0.5,
        )
        self.declare_parameter(
            "tx_blocking_write",
            True,
        )
        self.declare_parameter("reconnect_period_sec", 1.0)
        self.declare_parameter("real_joints_topic", "/real_joints")

        self.serial_port = self.get_parameter("serial_port").value
        self.baudrate = int(self.get_parameter("baudrate").value)
        self.joint_state_topic = self.get_parameter("joint_state_topic").value
        self.joint_names = list(self.get_parameter("joint_names").value)
        self.serial_timeout_sec = float(self.get_parameter("serial_timeout_sec").value)
        self.serial_write_timeout_sec = float(
            self.get_parameter("serial_write_timeout_sec").value
        )
        self.tx_blocking_write = bool(self.get_parameter("tx_blocking_write").value)
        reconnect_period = float(self.get_parameter("reconnect_period_sec").value)
        self.real_joints_topic = self.get_parameter("real_joints_topic").value

        self.ser = None
        self._serial_lock = threading.Lock()
        self._tx_queue: queue.Queue[bytes] = queue.Queue(maxsize=1)
        self._tx_stop = threading.Event()
        self._tx_thread = threading.Thread(target=self._tx_worker_loop, daemon=True)

        self._open_serial()
        self._tx_thread.start()

        self.sub = self.create_subscription(
            JointState, self.joint_state_topic, self.on_joint_state, 10
        )

        self.custom_data_sub = self.create_subscription(CustomData, '/servo_node/custom_data', self.on_custom_data, 10)
        self.tc_info_sub = self.create_subscription(TcInfo, '/servo_node/tc_info', self.on_tc_info, 10)
        self.tc_info = TcInfo()
        self.custom_data = CustomData()
        self.reconnect_timer = self.create_timer(reconnect_period, self._ensure_serial)

        self.real_joints_pub = self.create_publisher(
            JointState, self.real_joints_topic, 10
        )
        self._rx_stop = threading.Event()
        self._rx_thread = threading.Thread(target=self.serial_read_loop, daemon=True)
        self._rx_thread.start()

        self.get_logger().info(
            f"serial_dm_bridge started: topic={self.joint_state_topic}, "
            f"real_joints={self.real_joints_topic}, "
            f"port={self.serial_port}, baud={self.baudrate}, "
            f"tx_blocking_write={self.tx_blocking_write}"
        )

    def on_tc_info(self, msg: TcInfo):
        self.tc_info = msg

    def on_custom_data(self, msg: CustomData):
        self.custom_data = msg

    def _open_serial(self):
        wt = None if self.tx_blocking_write else self.serial_write_timeout_sec
        with self._serial_lock:
            try:
                if self.ser is not None:
                    try:
                        self.ser.close()
                    except Exception:
                        pass
                    self.ser = None
                self.ser = serial.Serial(
                    self.serial_port,
                    self.baudrate,
                    timeout=self.serial_timeout_sec,
                    write_timeout=wt,
                )
                self.get_logger().info(f"Serial opened: {self.serial_port}")
            except Exception as exc:
                self.ser = None
                self.get_logger().warning(f"Serial open failed: {exc}")

    def _close_serial_locked(self) -> None:
        if self.ser is not None:
            try:
                if self.ser.is_open:
                    self.ser.close()
            except Exception:
                pass
            self.ser = None

    def _ensure_serial(self):
        with self._serial_lock:
            need_open = self.ser is None or (not self.ser.is_open)
        if need_open:
            self._open_serial()

    def _enqueue_tx_packet(self, packet: bytes) -> None:
        try:
            self._tx_queue.put_nowait(packet)
        except queue.Full:
            try:
                _ = self._tx_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self._tx_queue.put_nowait(packet)
            except queue.Full:
                pass

    def _tx_worker_loop(self) -> None:
        while rclpy.ok() and not self._tx_stop.is_set():
            try:
                pkt = self._tx_queue.get(timeout=0.15)
            except queue.Empty:
                continue
            with self._serial_lock:
                ser = self.ser
                if ser is None or not ser.is_open:
                    continue
                try:
                    ser.write(pkt)
                except Exception as exc:
                    self.get_logger().error(f"串口发送失败: {exc}")
                    self._close_serial_locked()

    def _extract_joint_positions(self, msg: JointState) -> List[float]:
        if len(msg.position) < 6:
            return []

        if len(msg.name) >= 6:
            pos_map = {name: pos for name, pos in zip(msg.name, msg.position)}
            if all(name in pos_map for name in self.joint_names):
                return [float(pos_map[name]) for name in self.joint_names[:6]]

        return [float(p) for p in msg.position[:6]]

    def _custom_data_to_bytes(self, data: CustomData) -> bytes:
        return struct.pack(
            "<2B",
            int(data.key_back_a),
            int(data.key_back_b),
        )

    def _tc_info_to_bytes(self, info: TcInfo) -> bytes:
        return struct.pack(
            "<3h19B",
            int(info.mouse_x),
            int(info.mouse_y),
            int(info.mouse_z),
            int(info.mouse_left) & 0xFF,
            int(info.mouse_right) & 0xFF,
            int(info.mouse_mid) & 0xFF,
            int(info.key_w) & 0xFF,
            int(info.key_s) & 0xFF,
            int(info.key_a) & 0xFF,
            int(info.key_d) & 0xFF,
            int(info.key_shift) & 0xFF,
            int(info.key_ctrl) & 0xFF,
            int(info.key_q) & 0xFF,
            int(info.key_e) & 0xFF,
            int(info.key_r) & 0xFF,
            int(info.key_f) & 0xFF,
            int(info.key_g) & 0xFF,
            int(info.key_z) & 0xFF,
            int(info.key_x) & 0xFF,
            int(info.key_c) & 0xFF,
            int(info.key_v) & 0xFF,
            int(info.key_b) & 0xFF,
        )

    def on_joint_state(self, msg: JointState):
        joint_positions = self._extract_joint_positions(msg)
        if len(joint_positions) != 6:
            self.get_logger().warning(
                "joint_states position 数量不足 6，已丢弃", throttle_duration_sec=1.0
            )
            return

        payload = struct.pack("<6f", *joint_positions)
        packet = bytearray([0xAA])
        packet.extend(payload)
        packet.extend(self._tc_info_to_bytes(self.tc_info))
        packet.extend(self._custom_data_to_bytes(self.custom_data))
        # 0xAA is not included in checksum calculation
        checksum = (sum(packet[1:]) & 0xFF)
        packet.append(checksum)
        packet.append(0x55)
 
        with self._serial_lock:
            ok = self.ser is not None and self.ser.is_open
        if not ok:
            self.get_logger().warning(
                "串口未连接，数据未发送", throttle_duration_sec=1.0
            )
            return

        self._enqueue_tx_packet(bytes(packet))

    def serial_read_loop(self):
        """接收帧: 0x55 + 6×float(关节位置) + 校验字节 + 0xAA，校验为 6 个 float 字节之和的低 8 位。"""
        HEADER = 0xAA
        TAIL = 0x55
        PACKET_SIZE = 1 + 6 * 4 + 1 + 1  # 27

        rx_buffer = bytearray()

        while rclpy.ok() and not self._rx_stop.is_set():
            try:
                with self._serial_lock:
                    ser = self.ser
                    if ser is None or not ser.is_open:
                        ser = None
                    else:
                        n = ser.in_waiting or 1
                        chunk = ser.read(n)
                if ser is None:
                    self._rx_stop.wait(timeout=0.05)
                    continue
                if chunk:
                    rx_buffer.extend(chunk)

                while len(rx_buffer) >= PACKET_SIZE:
                    idx = rx_buffer.find(HEADER)
                    if idx < 0:
                        rx_buffer.clear()
                        break
                    if idx > 0:
                        del rx_buffer[:idx]
                    if len(rx_buffer) < PACKET_SIZE:
                        break
                    if rx_buffer[PACKET_SIZE - 1] != TAIL:
                        del rx_buffer[0]
                        continue

                    chk = rx_buffer[25]
                    if (sum(rx_buffer[1:25]) & 0xFF) != chk:
                        self.get_logger().warning(
                            "串口接收校验失败，丢弃并重新同步",
                            throttle_duration_sec=1.0,
                        )
                        del rx_buffer[0]
                        continue

                    joints = struct.unpack("<6f", rx_buffer[1:25])
                    msg = JointState()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.name = list(self.joint_names[:6])
                    msg.position = [float(j) for j in joints]
                    self.real_joints_pub.publish(msg)

                    #self.get_logger().info(f"real_joints: {msg}")

                    del rx_buffer[:PACKET_SIZE]

            except serial.SerialException as exc:
                self.get_logger().warning(f"串口读错误: {exc}")
                with self._serial_lock:
                    self._close_serial_locked()
            except Exception as exc:
                self.get_logger().error(f"serial_read_loop: {exc}")

        self._rx_stop.set()

    def destroy_node(self):
        self._rx_stop.set()
        self._tx_stop.set()
        try:
            self._tx_thread.join(timeout=1.0)
        except Exception:
            pass
        with self._serial_lock:
            self._close_serial_locked()
        try:
            self._rx_thread.join(timeout=1.0)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialDmBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
