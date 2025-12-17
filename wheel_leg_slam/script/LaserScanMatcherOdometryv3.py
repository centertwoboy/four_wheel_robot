#!/usr/bin/env python3
# -*- coding: UTF-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose2D, TransformStamped, Quaternion
import tf2_ros
import numpy as np
import math
import time
from scipy.spatial import cKDTree

# ------------------ ICP 工具函数 ------------------ #
def icp_1d_angles(ranges, angle_min, angle_inc):
    points = []
    for i, r in enumerate(ranges):
        # 过滤掉无效点和太近的点
        if np.isfinite(r) and r > 0.05:
            angle = angle_min + i * angle_inc
            x = r * math.cos(angle)
            y = r * math.sin(angle)
            points.append([x, y])
    return np.array(points)

def simple_icp(src, dst, max_corr_dist=0.5): # 稍微调大一点匹配距离
    if len(src) < 20 or len(dst) < 20:
        return 0.0, 0.0, 0.0

    tree = cKDTree(dst)
    src_corr = []
    dst_corr = []

    for p in src:
        dist, idx = tree.query(p)
        if dist < max_corr_dist:
            src_corr.append(p)
            dst_corr.append(dst[idx])

    if len(src_corr) < 20:
        return 0.0, 0.0, 0.0

    src_corr = np.array(src_corr)
    dst_corr = np.array(dst_corr)

    src_mean = np.mean(src_corr, axis=0)
    dst_mean = np.mean(dst_corr, axis=0)

    src_c = src_corr - src_mean
    dst_c = dst_corr - dst_mean

    W = dst_c.T @ src_c
    U, _, Vt = np.linalg.svd(W)
    R = U @ Vt

    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt

    yaw = math.atan2(R[1, 0], R[0, 0])
    t = dst_mean - (R @ src_mean)

    return t[0], t[1], yaw

# -------------------------------------------------- #

class LaserScanMatcherOdometry(Node):
    def __init__(self):
        super().__init__("laser_odom_node")

        self.initialized = False
        self.prev_points = None
        self.last_time = None

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.vx = 0.0
        self.vy = 0.0
        self.vyaw = 0.0

        self.scan_sub = self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        
        # 【修改 1】发布到标准 /odom 话题
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.get_logger().info("🚀 激光里程计 (ICP Odom) 已启动!")

    def scan_callback(self, scan: LaserScan):
        curr_points = icp_1d_angles(scan.ranges, scan.angle_min, scan.angle_increment)

        if not self.initialized:
            self.prev_points = curr_points
            self.last_time = time.time()
            self.initialized = True
            return

        # 保护机制：如果点太少，不进行匹配，防止报错
        if len(curr_points) < 30 or len(self.prev_points) < 30:
            return

        dx, dy, dyaw = simple_icp(self.prev_points, curr_points)

        # 转换到全局坐标系 (Odom Frame)
        c = math.cos(self.yaw)
        s = math.sin(self.yaw)
        global_dx = c * dx - s * dy
        global_dy = s * dx + c * dy

        self.x += global_dx
        self.y += global_dy
        self.yaw += dyaw

        now = time.time()
        dt = now - self.last_time
        if dt > 0:
            self.vx = global_dx / dt
            self.vy = global_dy / dt
            self.vyaw = dyaw / dt
        self.last_time = now

        self.prev_points = curr_points

        # 发布 TF 和 Odom
        self.publish_tf(scan.header.stamp)
        self.publish_odom(scan.header.stamp)

    def publish_tf(self, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        # 【修改 2】Frame ID 必须是 odom
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = self.yaw_to_quaternion(self.yaw)

        self.tf_broadcaster.sendTransform(t)

    def publish_odom(self, stamp):
        msg = Odometry()
        msg.header.stamp = stamp
        # 【修改 3】Frame ID 必须是 odom
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"

        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation = self.yaw_to_quaternion(self.yaw)

        msg.twist.twist.linear.x = self.vx
        msg.twist.twist.linear.y = self.vy
        msg.twist.twist.angular.z = self.vyaw

        self.odom_pub.publish(msg)

    def yaw_to_quaternion(self, yaw):
        qz = math.sin(yaw / 2)
        qw = math.cos(yaw / 2)
        return Quaternion(x=0.0, y=0.0, z=qz, w=qw)

def main(args=None):
    rclpy.init(args=args)
    node = LaserScanMatcherOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()