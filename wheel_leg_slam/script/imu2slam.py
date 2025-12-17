#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
ROS2 IMU 串口节点（整合版）

功能：
- 解析串口 IMU + AHRS 数据
- /imu/data_raw: 包含 orientation + angular_velocity + linear_acceleration
- /imu/euler: 发布 roll/pitch/yaw 方便可视化
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3Stamped
import serial, struct, threading, time
#import tf_transformations
import math

# 串口协议定义 
FRAME_HEAD = 'fc' # 数据帧头 
TYPE_IMU = '40' # 原始 IMU 数据帧类型 
TYPE_AHRS = '41' # AHRS 数据帧类型 
IMU_LEN = '38' # IMU 数据长度（十六进制） 
AHRS_LEN = '30' # AHRS 数据长度（十六进制）


class IMUSerialNode(Node):
    def __init__(self):
        super().__init__('imu_serial_node')

        # 参数
        self.declare_parameter('port', '/dev/IMU')
        self.declare_parameter('baudrate', 115200)
        self.port = self.get_parameter('port').get_parameter_value().string_value
        self.baud = self.get_parameter('baudrate').get_parameter_value().integer_value

        # 打开串口
        try:
            self.serial = serial.Serial(self.port, self.baud, timeout=1)
            self.get_logger().info(f"✅ 串口 {self.port} 打开成功 (baud={self.baud})")
        except Exception as e:
            self.get_logger().error(f"❌ 打开串口失败: {e}")
            return

        # 发布器
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 30)
        self.euler_pub = self.create_publisher(Vector3Stamped, '/imu/euler', 10)

        # 最新 IMU 数据缓存
        self.latest_acc = [0.0, 0.0, 0.0]
        self.latest_gyro = [0.0, 0.0, 0.0]

        # 串口读取线程
        self.running = True
        self.thread = threading.Thread(target=self.read_serial)
        self.thread.start()

    def quaternion_from_euler(self,roll, pitch, yaw):
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        qw = cr * cp * cy + sr * sp * sy
        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy
        return qx, qy, qz, qw

    def read_serial(self):
        """串口读取循环"""
        while self.running:
            try:
                head = self.serial.read().hex()
                if head != FRAME_HEAD:
                    continue

                type_ = self.serial.read().hex()
                length_hex = self.serial.read().hex()
                length = int(length_hex, 16)

                # -------------------- IMU 数据 --------------------
                if type_ == TYPE_IMU and length_hex == IMU_LEN:
                    _ = self.serial.read(4)  # 跳过 SN/CRC
                    data_s = b''
                    while len(data_s) < length:
                        data_s += self.serial.read(length - len(data_s))
                    if len(data_s) != 56:
                        continue

                    vals = struct.unpack('12f ii', data_s[:56])
                    self.latest_gyro = vals[0:3]
                    self.latest_acc = vals[3:6]

                # -------------------- AHRS 数据 --------------------
                elif type_ == TYPE_AHRS and length_hex == AHRS_LEN:
                    _ = self.serial.read(4)
                    data_s = b''
                    while len(data_s) < length:
                        data_s += self.serial.read(length - len(data_s))
                    if len(data_s) != 48:
                        continue

                    vals = struct.unpack('10f ii', data_s[:48])
                    roll_deg, pitch_deg, yaw_deg = vals[3:6]

                    # 欧拉角 -> 弧度 -> 四元数
                    roll = math.radians(roll_deg)
                    pitch = math.radians(pitch_deg)
                    yaw = math.radians(yaw_deg)
                    qx, qy, qz, qw = self.quaternion_from_euler(roll, pitch, yaw)

                    # # --------------- 新增检查 ---------------
                    # if any(math.isnan(v) or math.isinf(v) for v in [qx, qy, qz, qw]):
                    #     self.get_logger().warn("⚠ 无效四元数，跳过发布")
                    #     continue

                    # -------- 发布 /imu/data_raw --------
                    imu_msg = Imu()
                    imu_msg.header.stamp = self.get_clock().now().to_msg()
                    imu_msg.header.frame_id = 'imu_link'

                    imu_msg.orientation.x = qx
                    imu_msg.orientation.y = qy
                    imu_msg.orientation.z = qz
                    imu_msg.orientation.w = qw

                    imu_msg.angular_velocity.x = self.latest_gyro[0]
                    imu_msg.angular_velocity.y = self.latest_gyro[1]
                    imu_msg.angular_velocity.z = self.latest_gyro[2]

                    imu_msg.linear_acceleration.x = self.latest_acc[0]
                    imu_msg.linear_acceleration.y = self.latest_acc[1]
                    imu_msg.linear_acceleration.z = self.latest_acc[2]

                    # Covariance 设置
                    imu_msg.orientation_covariance = [0.01,0.0,0.0,0.0,0.01,0.0,0.0,0.0,0.01]
                    imu_msg.angular_velocity_covariance = [0.02,0.0,0.0,0.0,0.02,0.0,0.0,0.0,0.02]
                    imu_msg.linear_acceleration_covariance = [0.1,0.0,0.0,0.0,0.1,0.0,0.0,0.0,0.1]

                    self.imu_pub.publish(imu_msg)

                    # -------- 发布 /imu/euler --------
                    euler_msg = Vector3Stamped()
                    euler_msg.header = imu_msg.header
                    euler_msg.vector.x = roll_deg
                    euler_msg.vector.y = pitch_deg
                    euler_msg.vector.z = yaw_deg
                    self.euler_pub.publish(euler_msg)

                else:
                    # 未知帧，丢弃
                    _ = self.serial.read(length)

            except Exception as e:
                self.get_logger().warn(f"⚠ 串口读取异常: {e}")
                time.sleep(0.05)

    def destroy_node(self):
        self.running = False
        if hasattr(self, 'serial') and self.serial.is_open:
            self.serial.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = IMUSerialNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Ctrl+C 停止节点')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
