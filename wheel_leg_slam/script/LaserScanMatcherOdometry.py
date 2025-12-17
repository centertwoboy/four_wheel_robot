#!/usr/bin/env python3
# -*- coding: UTF-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose2D, TransformStamped
import tf2_ros
import numpy as np
import math
import time
from scipy.spatial import cKDTree


# ------------------ ICP 工具函数 ------------------ #
def icp_1d_angles(ranges, angle_min, angle_inc):
    """
    将 1D LaserScan 转为 2D 点云 (x, y)
    """
    points = []
    for i, r in enumerate(ranges):
        if np.isfinite(r) and r > 0.05:
            angle = angle_min + i * angle_inc
            x = r * math.cos(angle)
            y = r * math.sin(angle)
            points.append([x, y])

    return np.array(points)


def simple_icp(src, dst, max_corr_dist=0.3):
    """
    ICP 最近邻（简化 2D）:
    - src: 上一帧点云
    - dst: 当前帧点云
    """

    if len(src) < 20 or len(dst) < 20:
        return 0.0, 0.0, 0.0

    # KD-tree for dst (current scan)
    tree = cKDTree(dst)

    src_corr = []
    dst_corr = []

    # 最近邻匹配建立 correspondences
    for p in src:
        dist, idx = tree.query(p)
        if dist < max_corr_dist:
            src_corr.append(p)
            dst_corr.append(dst[idx])

    if len(src_corr) < 20:
        return 0.0, 0.0, 0.0

    src_corr = np.array(src_corr)
    dst_corr = np.array(dst_corr)

    # ---- SVD 解最优 R, t ----
    src_mean = np.mean(src_corr, axis=0)
    dst_mean = np.mean(dst_corr, axis=0)

    src_c = src_corr - src_mean
    dst_c = dst_corr - dst_mean

    W = dst_c.T @ src_c
    U, _, Vt = np.linalg.svd(W)

    R = U @ Vt

    # 确保 R 是旋转矩阵（det=1）
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt

    yaw = math.atan2(R[1, 0], R[0, 0])
    t = dst_mean - (R @ src_mean)

    return t[0], t[1], yaw


# -------------------------------------------------- #


class LaserScanMatcherOdometry(Node):
    def __init__(self):
        super().__init__("laser_scan_matcher_odometry")

        # ---- 参数 ----
        self.use_imu = False
        self.use_odom = False
        self.use_alpha_beta = True

        # ---- 状态变量 ----
        self.initialized = False
        self.prev_points = None
        self.last_time = None

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.vx = 0.0
        self.vy = 0.0
        self.vyaw = 0.0

        # ---- 订阅 scan ----
        self.scan_sub = self.create_subscription(
            LaserScan, "/scan", self.scan_callback, 10
        )

        # ---- 发布 Pose2D ----
        self.pose_pub = self.create_publisher(Pose2D, "/pose2D", 10)

        # ---- 发布 Odometry ----
        self.odom_pub = self.create_publisher(Odometry, "/lsm_odom", 10)

        # ---- TF ----
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.get_logger().info("🚀 LaserScanMatcherOdometry started!")

    # --------------------------------------------------
    def scan_callback(self, scan: LaserScan):

        # 1) scan → 点云
        curr_points = icp_1d_angles(
            scan.ranges, scan.angle_min, scan.angle_increment
        )

        if not self.initialized:
            self.prev_points = curr_points
            self.last_time = time.time()
            self.initialized = True
            return

        if len(curr_points) < 50 or len(self.prev_points) < 50:
            return

        # 2) ICP 求 Δ位姿
        dx, dy, dyaw = simple_icp(self.prev_points, curr_points)

        # 3) 转换到全局坐标系
        c = math.cos(self.yaw)
        s = math.sin(self.yaw)

        global_dx = c * dx - s * dy
        global_dy = s * dx + c * dy

        self.x += global_dx
        self.y += global_dy
        self.yaw += dyaw

        # 4) 速度计算
        now = time.time()
        dt = now - self.last_time
        if dt > 0:
            self.vx = global_dx / dt
            self.vy = global_dy / dt
            self.vyaw = dyaw / dt
        self.last_time = now

        # 更新 prev
        self.prev_points = curr_points

        # 5) 发布 TF
        self.publish_tf(scan.header.stamp)

        # 6) 发布 pose 和 odom
        self.publish_pose()
        self.publish_odom(scan.header.stamp)

    # --------------------------------------------------
    def publish_tf(self, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = "world"
        t.child_frame_id = "base_link"

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0

        q = self.yaw_to_quaternion(self.yaw)
        t.transform.rotation = q

        self.tf_broadcaster.sendTransform(t)

    # --------------------------------------------------
    def publish_pose(self):
        msg = Pose2D()
        msg.x = self.x
        msg.y = self.y
        msg.theta = self.yaw
        self.pose_pub.publish(msg)

    # --------------------------------------------------
    def publish_odom(self, stamp):
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = "world"
        msg.child_frame_id = "base_link"

        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation = self.yaw_to_quaternion(self.yaw)

        msg.twist.twist.linear.x = self.vx
        msg.twist.twist.linear.y = self.vy
        msg.twist.twist.angular.z = self.vyaw

        self.odom_pub.publish(msg)

    # --------------------------------------------------
    def yaw_to_quaternion(self, yaw):
        qz = math.sin(yaw / 2)
        qw = math.cos(yaw / 2)

        from geometry_msgs.msg import Quaternion
        return Quaternion(x=0.0, y=0.0, z=qz, w=qw)


# --------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = LaserScanMatcherOdometry()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
