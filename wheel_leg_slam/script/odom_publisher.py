#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
import numpy as np
import tf_transformations
from rclpy.qos import QoSProfile
from tf2_ros import TransformBroadcaster

# ------------------ Helper 函数 ------------------
def s(x): return np.sin(x)   # sin
def c(x): return np.cos(x)   # cos

# ================== LegWheelOdometry ==================
class LegWheelOdometry(Node):
    """
    四足带麦克纳姆轮机器人里程计节点
    功能：
    - 订阅 /wheel_cmds （轮子速度）
    - 订阅 /alpha_angles 和 /beta_angles（腿部关节角度和速度）
    - 计算机体速度 vx, vy, wz（基于虚拟并联机构理论）
    - 积分得到位姿 x, y, yaw
    - 发布 /odom（Odometry）和 /tf（TransformStamped）
    """

    def __init__(self):
        super().__init__('leg_wheel_odometry')

        # ---------------- 参数 ----------------
        self.declare_parameter('L', 0.34)          # 虚拟连杆长度 L
        self.declare_parameter('L_l', 0.09)       # 四足机构 X 偏移
        self.declare_parameter('L_w', 0.09)       # 四足机构 Y 偏移
        self.declare_parameter('m', 0.15)         # 轮子偏移量
        self.declare_parameter('control_rate', 50.0)  # 定时器频率
        self.declare_parameter('print_rate', 5.0)     # 打印状态频率

        # 参数读取
        self.L = self.get_parameter('L').value
        self.L_l = self.get_parameter('L_l').value
        self.L_w = self.get_parameter('L_w').value
        self.m = self.get_parameter('m').value
        self.rate = self.get_parameter('control_rate').value
        self.print_rate = self.get_parameter('print_rate').value

        # ---------------- 状态 ----------------
        self.alpha = np.zeros(4)     # α 关节角度
        self.beta  = np.zeros(4)     # β 关节角度
        self.dalpha = np.zeros(4)    # α 关节角速度
        self.dbeta  = np.zeros(4)    # β 关节角速度
        self.Vw = np.zeros(4)        # 轮子速度

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_time = self.get_clock().now()
        self.last_print_time = self.get_clock().now()

        # ---------------- ROS2 通信 ----------------
        qos = QoSProfile(depth=10)
        # 订阅轮子实际速度
        self.create_subscription(Float64MultiArray, '/wheel_feedback', self.wheel_cb, qos)
        # 订阅 α/β 关节角度和速度
        self.create_subscription(JointState, '/alpha_angles', self.alpha_cb, qos)
        self.create_subscription(JointState, '/beta_angles', self.beta_cb, qos)

        # 发布 Odometry 和 TF
        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', qos)

        # 定时器（控制周期）
        self.timer = self.create_timer(1.0 / self.rate, self.timer_cb)

        self.get_logger().info('✅ leg_wheel_odometry 节点启动成功')

    # ================== 回调 ==================
    def wheel_cb(self, msg: Float64MultiArray):
        """轮子速度回调"""
        if len(msg.data) >= 4:
            self.Vw[:] = msg.data[:4]

    def alpha_cb(self, msg: JointState):
        """α 关节角回调"""
        if len(msg.position) >= 4:
            self.alpha[:] = msg.position[:4]
        if len(msg.velocity) >= 4:
            self.dalpha[:] = msg.velocity[:4]

    def beta_cb(self, msg: JointState):
        """β 关节角回调"""
        if len(msg.position) >= 4:
            self.beta[:] = msg.position[:4]
        if len(msg.velocity) >= 4:
            self.dbeta[:] = msg.velocity[:4]

    # ================== 雅可比矩阵计算 ==================
    def compute_J_base(self, leg_angles):
        """
        计算腿端对底盘的雅可比矩阵（4x3）
        输入：leg_angles = [α1, β1, α2, β2, α3, β3, α4, β4]
        输出：Jb 4x3
        """
        L = self.L; L_l = self.L_l; L_w = self.L_w; m = self.m
        a = leg_angles[0::2]  # α
        b = leg_angles[1::2]  # β

        # 各腿在底盘坐标系的方位角
        th = np.zeros(4)
        th[0] = np.pi/2 - a[0]
        th[1] = -a[1]
        th[2] = np.pi - a[2]
        th[3] = 3*np.pi/2 - a[3]

        # 四腿位置偏移
        p = np.array([[ L_l,  L_w],
                      [ L_l, -L_w],
                      [-L_l,  L_w],
                      [-L_l, -L_w]], dtype=float)

        s_b = s(b); c_b = c(b); s_th = s(th); c_th = c(th)
        Lix = L * s_b * c_th
        Liy = L * s_b * s_th
        my = np.array([ m, -m,  m, -m ], dtype=float)
        rm_x = p[:,0] + Lix
        rm_y = p[:,1] + Liy + my

        Jb = np.zeros((4,3), dtype=float)
        # 根据虚拟并联机构理论计算
        Jb[0,:] = [1.0, -1.0, -(rm_x[0] + rm_y[0])]
        Jb[1,:] = [1.0,  1.0,  (rm_x[1] - rm_y[1])]
        Jb[2,:] = [1.0,  1.0,  (rm_x[2] - rm_y[2])]
        Jb[3,:] = [1.0, -1.0, -(rm_x[3] + rm_y[3])]
        return Jb

    def compute_J_legs(self, leg_angles):
        """
        计算腿关节对轮子速度的雅可比（4x8）
        输入：leg_angles = [α1, β1, α2, β2, α3, β3, α4, β4]
        输出：Jl 4x8
        """
        L = self.L
        a = leg_angles[0::2]
        b = leg_angles[1::2]

        s_beta = s(b); c_beta = c(b)
        cos_a = c(a); sin_a = s(a)
        comb_pos = cos_a + sin_a
        comb_mix = cos_a - sin_a
        comb_sin_minus_cos = sin_a - cos_a

        Jl = np.zeros((4,8), dtype=float)
        Jl[0,0] =  L * s_beta[0] * comb_pos[0]
        Jl[0,1] =  L * c_beta[0] * comb_sin_minus_cos[0]
        Jl[1,2] = -L * s_beta[1] * comb_pos[1]
        Jl[1,3] =  L * c_beta[1] * comb_mix[1]
        Jl[2,4] =  L * s_beta[2] * comb_pos[2]
        Jl[2,5] =  L * c_beta[2] * comb_sin_minus_cos[2]
        Jl[3,6] = -L * s_beta[3] * comb_pos[3]
        Jl[3,7] =  L * c_beta[3] * comb_mix[3]
        return Jl

    # ================== 定时器回调 ==================
        """
        定时器周期性计算机器人里程计
        步骤：
        1. 拼接腿部关节角度与速度
        2. 计算底盘雅可比与腿雅可比
        3. 求解机器人机体速度 twist = [vx, vy, wz]
        4. 积分更新 x, y, yaw
        5. 发布 Odometry 与 TF
        6. 定期打印
        """
        # 拼接角度和速度
    # ---------------- 定时器 ----------------
    def timer_cb(self):

        # 拼接角度/速度
        leg_angles = np.zeros(8)
        leg_vels = np.zeros(8)
        for i in range(4):
            leg_angles[2*i] = self.alpha[i]
            leg_angles[2*i+1] = self.beta[i]
            leg_vels[2*i] = self.dalpha[i]
            leg_vels[2*i+1] = self.dbeta[i]

        # 雅可比
        Jb = self.compute_J_base(leg_angles)
        Jl = self.compute_J_legs(leg_angles)

        twist = np.linalg.pinv(Jb) @ (self.Vw - Jl @ leg_vels)
        vx, vy, wz = twist.flatten()

        # ----------- 积分 odom -----------
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        self.x += (vx * np.cos(self.yaw) - vy * np.sin(self.yaw)) * dt
        self.y += (vx * np.sin(self.yaw) + vy * np.cos(self.yaw)) * dt
        self.yaw += wz * dt

        # ----------- 发布 Odometry -----------
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y

        quat = tf_transformations.quaternion_from_euler(0,0,self.yaw)
        odom.pose.pose.orientation.x = quat[0]
        odom.pose.pose.orientation.y = quat[1]
        odom.pose.pose.orientation.z = quat[2]
        odom.pose.pose.orientation.w = quat[3]

        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz

        self.odom_pub.publish(odom)

        # ----------- 发布 TF（正确方式）-----------
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = quat[0]
        t.transform.rotation.y = quat[1]
        t.transform.rotation.z = quat[2]
        t.transform.rotation.w = quat[3]

        self.tf_broadcaster.sendTransform(t)

        # # ----------- 打印（限频）-----------
        # if (now - self.last_print_time).nanoseconds * 1e-9 >= (1.0 / self.print_rate):
        #     self.get_logger().info(
        #         f'📍 x={self.x:.3f} y={self.y:.3f} yaw={np.degrees(self.yaw):.2f}° '
        #         f'| vx={vx:.3f} vy={vy:.3f} wz={wz:.3f}'
        #     )
        #    self.last_print_time = now

# ================== 主函数 ==================
def main(args=None):
    rclpy.init(args=args)
    node = LegWheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
