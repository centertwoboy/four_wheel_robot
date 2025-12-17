#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import struct
import time

#收到速度指令 vx={vx}, vy={vy}, ω={omega} → 轮速={speeds}")
# 发送速度命令
# ========== CRC16 校验 ==========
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


# ========== 构建 Modbus 帧 ==========
def build_modbus_frame(slave_id, function_code, register_address, values):
    frame = bytearray()
    frame.append(slave_id)
    frame.append(function_code)
    frame += struct.pack('>H', register_address)

    if function_code == 0x03:
        frame += struct.pack('>H', values)
    elif function_code == 0x06:
        frame += struct.pack('>h', values[0])
    elif function_code in (0x10, 0x16):
        quantity = len(values)
        frame += struct.pack('>H', quantity)
        frame.append(quantity * 2)
        for val in values:
            frame += struct.pack('>h', val)

    frame += crc16(frame)
    return frame


# ========== 解析读取响应 ==========
def parse_read_response(resp):
    if len(resp) >= 5 and resp[1] == 0x03:
        byte_count = resp[2]
        if byte_count >= 2:
            return struct.unpack('>H', resp[3:5])[0]
    return None


# ========== 麦轮逆运动学 ==========
def mecanum_inverse_kinematics(vx, vy, omega):
    L = 1.0
    omega = -omega
    w1 = -vx - vy + omega * L
    w2 = -vx + vy + omega * L
    w3 =  vx - vy + omega * L
    w4 =  vx + vy + omega * L
    return [int(w1), int(w2), int(w3), int(w4)]


# ========== ROS2 节点 ==========
class FourWheelTrajectoryNode(Node):
    def __init__(self):
        super().__init__('four_wheel_trajectory')

        # 订阅 Twist 指令
        self.subscription = self.create_subscription(
            Twist,
            '/trajectory_controller/four_wheel_trajectory',
            self.cmd_callback,
            10
        )

        # 串口配置
        self.serial_port = "/dev/ttyUSB0"
        self.motor_ids = [1, 2, 3, 4]
        self.ser = self.init_serial(self.serial_port)
        self.fail_count = {m: 0 for m in self.motor_ids}

        if self.ser is None:
            self.get_logger().error("❌ 无法打开串口，节点停止。")
            return

        self.get_logger().info(f"✅ 串口 {self.serial_port} 打开成功。")

        # 电机初始化
        all_ready = self.init_all_motors()
        if not all_ready:
            self.get_logger().warn("⚠️ 部分电机初始化失败，将尝试保持通信但不掉电。")
        else:
            self.get_logger().info("✅ 所有电机已进入速度模式并使能。")

    # ---------------- 串口初始化 ----------------
    def init_serial(self, port):
        try:
            ser = serial.Serial(
                port=port,
                baudrate=115200,
                bytesize=8,
                parity=serial.PARITY_NONE,
                stopbits=1,
                timeout=0.5
            )
            return ser
        except Exception as e:
            self.get_logger().error(f"打开串口失败: {e}")
            return None

    # ---------------- 发送命令 ----------------
    def send(self, slave_id, fc, addr, vals, desc="", wait=True):
        frame = build_modbus_frame(slave_id, fc, addr, vals)
        self.ser.write(frame)
        self.ser.flush()
        if wait:
            time.sleep(0.03)
            return self.ser.read(64)
        return b''

    # ---------------- 检查电机状态 ----------------
    def check_motor_ready(self, motor_id):
        mode = parse_read_response(self.send(motor_id, 0x03, 0x25, 1, wait=True))
        enable = parse_read_response(self.send(motor_id, 0x03, 0x28, 1, wait=True))

        if mode is None or enable is None:
            self.get_logger().warn(f"⚠️ 电机 {motor_id} 状态读取失败 (mode={mode}, enable={enable})，忽略本次。")
            return True  # 临时容错
        return mode == 1 and enable == 1

    # ---------------- 初始化单个电机 ----------------
    def init_motor(self, motor_id):
        self.get_logger().info(f"⚙️ 初始化电机 {motor_id} ...")
        self.send(motor_id, 0x06, 0x24, [0], wait=True)   # 网络模式
        time.sleep(0.05)
        self.send(motor_id, 0x06, 0x25, [1], wait=True)   # 速度模式
        time.sleep(0.05)
        self.send(motor_id, 0x06, 0x28, [1], wait=True)   # 使能
        time.sleep(0.1)

        for i in range(5):
            if self.check_motor_ready(motor_id):
                self.get_logger().info(f"✅ 电机 {motor_id} 已就绪。")
                return True
            time.sleep(0.2)
        self.get_logger().error(f"❌ 电机 {motor_id} 初始化失败。")
        return False

    # ---------------- 初始化全部电机 ----------------
    def init_all_motors(self):
        all_ok = True
        for motor_id in self.motor_ids:
            ok = self.init_motor(motor_id)
            if not ok:
                all_ok = False
            time.sleep(0.1)
        return all_ok

    # ---------------- 禁用全部电机 ----------------
    def disable_all(self):
        for motor_id in self.motor_ids:
            self.send(motor_id, 0x06, 0x28, [0], wait=False)
            self.get_logger().warn(f"⚠️ 电机 {motor_id} 已禁用")
            time.sleep(0.02)

    # ---------------- 速度指令回调 ----------------
    def cmd_callback(self, msg: Twist):
        vx = int(msg.linear.x)
        vy = int(msg.linear.y)
        omega = int(msg.angular.z)
        speeds = mecanum_inverse_kinematics(vx, vy, omega)

        self.get_logger().info(f"�� 收到速度指令 vx={vx}, vy={vy}, ω={omega} → 轮速={speeds}")
        # 发送速度命令
        for i, motor_id in enumerate(self.motor_ids):
            speed = speeds[i]
            self.send(motor_id, 0x06, 0xAE, [speed], wait=False)
            time.sleep(0.02)

    # ---------------- 节点退出 ----------------
    def destroy_node(self):
        self.get_logger().warn("⛔ 节点退出，关闭所有电机 ...")
        if self.ser and self.ser.is_open:
            self.disable_all()
            self.ser.close()
            self.get_logger().info("✅ 串口已关闭。")
        super().destroy_node()


# ========== 主入口 ==========
def main(args=None):
    rclpy.init(args=args)
    node = FourWheelTrajectoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn("�� 收到 Ctrl+C 中断，退出节点 ...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
