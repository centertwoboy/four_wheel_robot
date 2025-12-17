#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
IMUSerialNode 功能概览：

功能：
- 通过串口读取 IMU/ AHRS 数据
- 解析原始 IMU 数据（角速度 + 线加速度），发布 /imu/data_raw
- 解析 AHRS 姿态角（roll, pitch, yaw），发布 /imu/euler

数据流：
 /dev/IMU 串口数据
          │
          ▼
 ┌───────────────────┐
 │  串口读取线程       │
 │  read_serial()     │
 └─────────┬─────────┘
           │
   ┌───────┴────────┐
   │     数据解析    │
   │  - IMU 数据帧  │
   │  - AHRS 数据帧 │
   └───────┬────────┘
           │
 ┌─────────┴────────────┐
 │       ROS 发布器      │
 │  - /imu/data_raw      │
 │  - /imu/euler         │
 └───────────────────────┘

说明：
- IMU 数据用于机器人运动状态估计、SLAM、姿态控制
- AHRS 数据提供 roll/pitch/yaw，可用于 TF 或姿态可视化
- 串口读取独立线程，保证节点循环不阻塞
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3Stamped
import serial, struct, threading, time

# 串口协议定义
FRAME_HEAD = 'fc'   # 数据帧头
TYPE_IMU = '40'     # 原始 IMU 数据帧类型
TYPE_AHRS = '41'    # AHRS 数据帧类型
IMU_LEN = '38'      # IMU 数据长度（十六进制）
AHRS_LEN = '30'     # AHRS 数据长度（十六进制）

class IMUSerialNode(Node):
    """
    串口 IMU 节点：
    - 订阅 /dev/IMU 串口数据
    - 解析 IMU/ AHRS 数据帧
    - 发布 /imu/data_raw (sensor_msgs/Imu)
    - 发布 /imu/euler (geometry_msgs/Vector3Stamped)
    """

    def __init__(self):
        super().__init__('imu_serial_node')

        # 参数声明与读取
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

        # ROS 发布器
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.euler_pub = self.create_publisher(Vector3Stamped, '/imu/euler', 10)

        # 串口读取线程
        self.running = True
        self.thread = threading.Thread(target=self.read_serial)
        self.thread.start()

    def read_serial(self):
        """
        串口读取循环：
        - 读取帧头
        - 判断帧类型（IMU / AHRS）
        - 解包数据
        - 发布对应 ROS 消息
        """
        while self.running:
            try:
                # 读取帧头
                head = self.serial.read().hex()
                if head != FRAME_HEAD:
                    continue  # 不是帧头，丢弃

                # 读取帧类型和长度
                type_ = self.serial.read().hex()
                length_hex = self.serial.read().hex()

                # IMU 数据解析
                if type_ == TYPE_IMU and length_hex == IMU_LEN:
                    _ = self.serial.read(4)  # 跳过 SN/CRC
                    data_s = self.serial.read(int(IMU_LEN, 16))
                    if len(data_s) != 56:
                        continue
                    vals = struct.unpack('12f ii', data_s[:56])
                    gyro_x, gyro_y, gyro_z = vals[0:3]
                    acc_x, acc_y, acc_z = vals[3:6]

                    msg = Imu()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = 'imu_link'
                    msg.linear_acceleration.x = acc_x
                    msg.linear_acceleration.y = acc_y
                    msg.linear_acceleration.z = acc_z
                    msg.angular_velocity.x = gyro_x
                    msg.angular_velocity.y = gyro_y
                    msg.angular_velocity.z = gyro_z
                    self.imu_pub.publish(msg)

                # AHRS 数据解析
                elif type_ == TYPE_AHRS and length_hex == AHRS_LEN:
                    _ = self.serial.read(4)
                    data_s = self.serial.read(int(AHRS_LEN, 16))
                    if len(data_s) != 48:
                        continue
                    vals = struct.unpack('10f ii', data_s[:48])
                    roll, pitch, yaw = vals[3:6]

                    msg = Vector3Stamped()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.vector.x = roll
                    msg.vector.y = pitch
                    msg.vector.z = yaw
                    self.euler_pub.publish(msg)
                    self.get_logger().info(
                        f"AHRS -> roll={roll:.2f}, pitch={pitch:.2f}, yaw={yaw:.2f}"
                    )

                else:
                    # 未知帧类型，丢弃
                    _ = self.serial.read(int(length_hex, 16))

            except Exception as e:
                self.get_logger().warn(f"⚠️ 串口读取异常: {e}")
                time.sleep(0.1)

    def destroy_node(self):
        """销毁节点时停止线程并关闭串口"""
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
        node.get_logger().info('Ctrl+C 停止节点。')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
