#!/usr/bin/env python3
# -*- coding: UTF-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import serial
import math

# ================= 数据解析 =================
def parse_data(data: bytes):
    speed = data[0] * 256 + data[1]
    start_angle = (data[2] * 256 + data[3]) / 100.0
    distances_and_intensities = []
    
    # 解析一个数据包里的点
    for x in range(4, 50, 3):
        distance = data[x] * 256 + data[x + 1]
        intensity = float(data[x + 2])
        distances_and_intensities.append((distance, intensity))
        
    end_angle = (data[52] * 256 + data[53]) / 100.0
    return speed, start_angle, distances_and_intensities, end_angle


class LidarToSlamNode(Node):
    def __init__(self):
        super().__init__('lidar_to_slam')

        # 1. 串口配置
        try:
            # 请确保波特率正确，部分雷达可能是 115200 或 230400
            self.ser = serial.Serial('/dev/wheeltec_laser', 230400, timeout=0.1)
            self.get_logger().info("✅ 雷达串口打开成功")
        except Exception as e:
            self.get_logger().error(f"❌ 雷达串口失败: {e}")
            self.ser = None

        self.laser_pub = self.create_publisher(LaserScan, '/scan', 10)
        
        # 定时读取
        self.create_timer(0.005, self.read_lidar_data)

        self.buffer_points = []
        self.last_start_angle = None

    def read_lidar_data(self):
        if not self.ser: return
        try:
            if self.ser.in_waiting >= 60:
                header = self.ser.read(3)
                if header == b'\xA5\x5A\x3A':
                    data = self.ser.read(55)
                    if len(data) == 55:
                        speed, start_angle, pts, end_angle = parse_data(data)
                        self.process_frame(speed, start_angle, pts, end_angle)
        except Exception: pass

    def process_frame(self, speed, start_angle, pts, end_angle):
        # 初始化
        if self.last_start_angle is None: 
            self.last_start_angle = start_angle

        # 核心逻辑：检测是否转完了一圈 (360度)
        # 当角度从大变小 (例如 359 -> 1)，说明过零点了
        if self.last_start_angle > 300 and start_angle < 50:
            if len(self.buffer_points) > 10: # 确保数据量足够
                self.publish_full_scan(speed)
            self.buffer_points = [] # 清空缓存，开始新的一圈

        self.buffer_points.append((start_angle, pts))
        self.last_start_angle = start_angle

    def publish_full_scan(self, speed):
        # 1. 展平所有点，只保留 (距离, 强度)
        # 我们假设这些点是覆盖 360 度的
        all_ranges = []
        all_intensities = []
        
        # 简单将所有包里的点取出来
        for start_angle, pts in self.buffer_points:
            for d, i in pts:
                all_ranges.append(d / 1000.0) # 毫米转米
                all_intensities.append(i)

        count = len(all_ranges)
        if count == 0: return

        # 2. 构造消息
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = "laser_frame"

        # 【核心修复】动态计算分辨率
        # 强制认为这些点均匀分布在 360 度 (2*PI) 上
        scan.angle_min = 0.0
        scan.angle_max = 2.0 * math.pi
        scan.angle_increment = (2.0 * math.pi) / count

        # 扫描时间 (假设 speed 单位是 RPM)
        # 限制最小速度防止除以0
        safe_speed = max(speed, 60.0) 
        scan.scan_time = 1.0 / (safe_speed / 60.0)
        scan.time_increment = scan.scan_time / count
        
        scan.range_min = 0.05
        scan.range_max = 12.0 # 你的雷达最大距离
        
        # 3. 填充数据
        # 注意：这里我们假设数据已经是按旋转顺序排列的（串口读入顺序）
        scan.ranges = all_ranges
        scan.intensities = all_intensities

        self.laser_pub.publish(scan)
        # 调试用：打印点数，看看是否稳定
        # self.get_logger().info(f"发布一帧: {count} 个点")

def main(args=None):
    rclpy.init(args=args)
    node = LidarToSlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser: node.ser.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()