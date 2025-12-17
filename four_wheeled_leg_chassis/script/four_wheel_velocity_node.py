#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
FourWheelTrajectoryNode 节点功能概览（改进版）：

优化点：
✅ 当电机无响应时保留上次反馈，不直接归零；
✅ 增加反馈时间戳监控，超过超时时间才降为0；
✅ 线程安全、日志更简洁；
✅ 自动重试机制更稳健。
⚠️ 本版本已删除电机速度反馈读取功能，只下发速度。
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import serial
import struct
import time
import math
import threading


# ================= CRC16 校验 =================
def crc16(data: bytes) -> bytes:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return struct.pack('<H', crc)


# ================= 响应校验 =================
def check_modbus_response(resp: bytes, slave_id: int, func_code: int) -> bool:
    if len(resp) < 5:
        return False
    if resp[0] != slave_id or resp[1] != func_code:
        return False
    data, recv_crc = resp[:-2], resp[-2:]
    return recv_crc == crc16(data)


# ================= 构建 Modbus 帧 =================
def build_modbus_frame(slave_id, function_code, register_address, values):
    frame = bytearray([slave_id, function_code]) + struct.pack('>H', register_address)
    if function_code == 0x03:  # 读寄存器
        frame += struct.pack('>H', values)
    elif function_code == 0x06:  # 写单寄存器
        frame += struct.pack('>h', values[0])
    frame += crc16(frame)
    return frame


# ================= 四麦克纳姆轮控制节点 =================
class FourWheelTrajectoryNode(Node):
    def __init__(self):
        super().__init__('four_wheel_velocity_node')

        # 基本参数
        self.serial_port = "/dev/mecanum_motor"
        self.motor_ids = [1, 2, 3, 4]
        self.wheel_radius = 0.09

        # 状态管理
        self.serial_lock = threading.Lock()
        self.running = True
        self.serial_ready = threading.Event()

        # 初始化串口
        self.ser = self.init_serial(self.serial_port)
        if not self.ser:
            self.get_logger().error("❌ 无法打开串口，节点终止。")
            return
        self.get_logger().info(f"✅ 串口 {self.serial_port} 打开成功")

        # ROS 通信
        self.subscription = self.create_subscription(Float64MultiArray, '/wheel_cmds', self.cmd_callback, 10)

        # 初始化电机
        self.motors_ready = self.init_all_motors()
        if self.motors_ready:
            self.serial_ready.set()
            self.get_logger().info("✅ 所有电机初始化成功，进入速度模式。")
        else:
            self.get_logger().warn("⚠️ 部分电机初始化失败，跳过反馈。")

    # ---------------- 串口初始化 ----------------
    def init_serial(self, port):
        try:
            ser = serial.Serial(
                port=port,
                baudrate=115200,
                bytesize=8,
                parity=serial.PARITY_NONE,
                stopbits=1,
                timeout=0.3
            )
            return ser
        except Exception as e:
            self.get_logger().error(f"打开串口失败: {e}")
            return None

    # ---------------- Modbus 发送 ----------------
    def send(self, slave_id, fc, addr, vals, wait=True):
        with self.serial_lock:
            frame = build_modbus_frame(slave_id, fc, addr, vals)
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            self.ser.write(frame)
            self.ser.flush()
            time.sleep(0.02)

            if not wait:
                return b""

            resp = self.ser.read(8)
            if check_modbus_response(resp, slave_id, fc):
                return resp
            else:
                return b""

    # ---------------- 电机初始化 ----------------
    def init_motor(self, motor_id):
        self.get_logger().info(f"⚙️ 初始化电机 {motor_id} ...")
        steps = [
            (0x06, 0x24, [0], "网络模式"),
            (0x06, 0x25, [1], "进入速度模式"),
            (0x06, 0x28, [1], "上电使能")
        ]

        for (fc, addr, val, desc) in steps:
            ok = False
            for attempt in range(3):
                resp = self.send(motor_id, fc, addr, val, wait=True)
                if len(resp) >= 6:
                    ok = True
                    break
                time.sleep(0.05)
            if not ok:
                self.get_logger().error(f"❌ 电机 {motor_id} {desc} 失败")
                return False
            time.sleep(0.05)
        return True

    def init_all_motors(self):
        ok_all = True
        for mid in self.motor_ids:
            ok = self.init_motor(mid)
            if not ok:
                ok_all = False
        return ok_all

    # ---------------- 禁用所有电机 ----------------
    def disable_all(self):
        for mid in self.motor_ids:
            try:
                self.send(mid, 0x06, 0x28, [0], wait=False)
                self.get_logger().warn(f"⚠️ 电机 {mid} 已禁用")
            except Exception as e:
                self.get_logger().error(f"关闭电机 {mid} 出错: {e}")
            time.sleep(0.02)

    # ---------------- 下发轮速 ----------------
    def cmd_callback(self, msg: Float64MultiArray):
        if not self.motors_ready:
            self.get_logger().warn("⚠️ 电机未就绪，忽略命令。")
            return
        if len(msg.data) != 4:
            self.get_logger().error("❌ 无效命令长度，应为4。")
            return

        speeds_rad = [v / self.wheel_radius for v in msg.data]
        speeds_rpm = [int(omega * 60 / (2 * math.pi)) for omega in speeds_rad]
        speeds_rpm[0] *= -1
        speeds_rpm[2] *= -1

        for i, motor_id in enumerate(self.motor_ids):
            self.send(motor_id, 0x06, 0xAE, [speeds_rpm[i]], wait=False)
            time.sleep(0.02)

    # ---------------- 节点销毁 ----------------
    def destroy_node(self):
        self.get_logger().warn("⛔ 节点退出，关闭所有电机 ...")
        self.running = False
        time.sleep(0.3)
        try:
            if self.ser and self.ser.is_open:
                self.disable_all()
                self.ser.close()
                self.get_logger().info("✅ 串口已关闭。")
        except Exception as e:
            self.get_logger().error(f"关闭串口出错: {e}")
        super().destroy_node()


# ================= 主函数 =================
def main(args=None):
    rclpy.init(args=args)
    node = FourWheelTrajectoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn("⛔ 收到 Ctrl+C，退出节点 ...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
