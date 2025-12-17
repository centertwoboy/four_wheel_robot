#!/usr/bin/env python3
# -*- coding: UTF-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import serial
import math
import tf2_ros
from geometry_msgs.msg import TransformStamped


def parse_data(data: bytes):
    speed = data[0] * 256 + data[1]
    start_angle = (data[2] * 256 + data[3]) / 100.0
    distances_and_intensities = []

    for x in range(4, 50, 3):
        distance = data[x] * 256 + data[x + 1]
        intensity = float(data[x + 2])
        distances_and_intensities.append((distance, intensity))

    end_angle = (data[52] * 256 + data[53]) / 100.0
    return speed, start_angle, distances_and_intensities, end_angle


class LidarToSlamNode(Node):
    def __init__(self):
        super().__init__('lidar_to_slam')

        # 串口初始化
        self.ser = serial.Serial('/dev/wheeltec_laser', 230400, timeout=0.1)

        # LaserScan 发布
        self.laser_pub = self.create_publisher(LaserScan, '/scan', 10)

        # # TF 广播器
        # self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        # self.create_timer(0.1, self.broadcast_dynamic_tf)

        # 定时读取激光数据
        self.create_timer(0.005, self.read_lidar_data)

        # ------- 新增：用于拼接 360° 数据 -------
        self.buffer_points = []
        self.last_start_angle = None

        self.get_logger().info("✅ LidarToSlamNode started with 360° frame merging!")


    def broadcast_dynamic_tf(self):
        """发布 base_link → laser_frame"""
        t = TransformStamped()
        now = self.get_clock().now().to_msg()

        t.header.stamp = now
        t.header.frame_id = "base_link"
        t.child_frame_id = "laser_frame"

        t.transform.translation.x = 0.20
        t.transform.translation.y = 0.00
        t.transform.translation.z = 0.20

        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0

        self.tf_broadcaster.sendTransform(t)


    def read_lidar_data(self):
        """读取激光雷达数据"""
        try:
            if self.ser.in_waiting >= 60:
                header = self.ser.read(3)
                if header == b'\xA5\x5A\x3A':
                    data = self.ser.read(55)
                    if len(data) == 55:
                        speed, start_angle, pts, end_angle = parse_data(data)

                        # ----------- 新增：检测是否完成一圈并拼接 -----------
                        self.process_frame(speed, start_angle, pts, end_angle)

        except Exception as e:
            self.get_logger().warn(f"Lidar read error: {e}")


    def process_frame(self, speed, start_angle, pts, end_angle):
        """将每个数据包加入缓冲区，并在转一圈后发布拼接后的扫描"""

        if self.last_start_angle is None:
            self.last_start_angle = start_angle

        # 检测转一圈：角度从大 → 小（如 350° 跳到 20°）
        if self.last_start_angle >340 and start_angle < 20 and len(self.buffer_points) > 10:
            self.publish_full_scan(speed)
            self.buffer_points = []

        # 加入当前包
        self.buffer_points.append((start_angle, pts))
        self.last_start_angle = start_angle


    def publish_full_scan(self, speed):
        """发布完整 360° 的 LaserScan"""

        all_angles = []
        all_ranges = []
        all_intensities = []

        # 拼接所有数据包
        for start_angle, pts in self.buffer_points:
            for idx, (d, intens) in enumerate(pts):
                angle = start_angle + idx * 0.8     # 0.8° 分辨率
                if angle >= 360:
                    angle -= 360
                all_angles.append(angle)
                all_ranges.append(d / 1000.0)
                all_intensities.append(intens)

        # 排序（角度必须升序）
        zipped = list(zip(all_angles, all_ranges, all_intensities))
        zipped.sort(key=lambda x: x[0])
        all_angles, all_ranges, all_intensities = zip(*zipped)

        # 构造 LaserScan
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = "laser_frame"

        scan.angle_min = math.radians(0.0)
        scan.angle_max = math.radians(359.2)
        scan.angle_increment = math.radians(0.8)

        scan.scan_time = 1.0 / max(speed, 1)
        scan.time_increment = 0.0
        scan.range_min = 0.2
        scan.range_max = 12.0

        scan.ranges = list(all_ranges)
        scan.intensities = list(all_intensities)

        self.laser_pub.publish(scan)

        self.get_logger().info(f"📡 Published full 360° scan: {len(scan.ranges)} points")


def main(args=None):
    rclpy.init(args=args)
    node = LidarToSlamNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
