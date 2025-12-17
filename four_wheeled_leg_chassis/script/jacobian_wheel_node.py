#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
leg_wheel_controller.py

ROS2 节点：四轮麦克纳姆轮速度控制器

功能概览：
----------------
融合腿部关节状态（α/β）与平台线速度 [vx, vy, wz]，计算四轮目标轮速：
    V_w = J_base(vx,vy,wz; α,β) * [vx,vy,wz]^T + J_legs(α,β) * [dot_α, dot_β]^T

ROS 接口：
----------------
订阅：
    /cmd (geometry_msgs/Twist) :
        平台线速度 vx, vy (m/s) 和角速度 wz (rad/s)
    /alpha_angles (sensor_msgs/JointState) :
        α 关节角度与角速度（rad, rad/s）
    /beta_angles (sensor_msgs/JointState) :
        β 关节角度与角速度（rad, rad/s）

发布：
    /wheel_cmds (std_msgs/Float64MultiArray) :
        四个轮子的目标速度（m/s）

数据流：
----------------
    [cmd_vel] ──┐
                │
    [α/β关节角度] ──> 轮速计算 (J_base + J_legs) ──> /wheel_cmds

注意事项：
----------------
- 所有角度单位为弧度 (rad)
- θ 与 α 的映射关系：
      θ1 = π/2 - α1
      θ2 = -α2
      θ3 = π - α3
      θ4 = 3π/2 - α4
- 节点周期由参数 control_rate 控制
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import numpy as np

# ------------------ Helper 函数 ------------------
def s(x): return np.sin(x)
def c(x): return np.cos(x)


# ======================================================
#                  主控制类
# ======================================================
class LegWheelController(Node):
    """
    四轮麦克纳姆轮速度控制节点

    功能：
    - 接收平台速度和腿部关节角度/角速度
    - 计算轮速：V_w = J_base @ [vx,vy,wz]^T + J_legs @ [dot_α, dot_β]^T
    - 发布四轮目标速度到 /wheel_cmds

    数据流：
        [cmd_vel (vx,vy,wz)] ┐
                               ├─> 轮速计算 (J_base + J_legs) ─> /wheel_cmds
        [α/β角度与角速度] ────┘
    """
    def __init__(self):
        super().__init__('leg_wheel_controller')

        # ---------------- 参数设置 ----------------
        self.declare_parameter('L', 0.34)       # 平台长度
        self.declare_parameter('L_l', 0.09)     # 前后腿臂长度
        self.declare_parameter('L_w', 0.09)     # 左右腿臂长度
        self.declare_parameter('m', 0.15)       # 腿部质量修正参数
        self.declare_parameter('R', 0.09)       # 轮半径
        self.declare_parameter('control_rate', 10.0)  # 控制周期频率 Hz

        self.L = self.get_parameter('L').value
        self.L_l = self.get_parameter('L_l').value
        self.L_w = self.get_parameter('L_w').value
        self.m = self.get_parameter('m').value
        self.R = self.get_parameter('R').value
        self.rate = self.get_parameter('control_rate').value

        # 状态变量
        self.alpha = np.zeros(4)  # α角
        self.beta = np.zeros(4)   # β角
        self.dalpha = np.zeros(4) # α角速度
        self.dbeta = np.zeros(4)  # β角速度
        self.current_twist = np.zeros(3)  # [vx, vy, wz]

        # ---------------- ROS 通信接口 ----------------
        self.wheel_pub = self.create_publisher(Float64MultiArray, '/wheel_cmds', 10)

        # 订阅平台速度和关节状态
        self.create_subscription(Twist, '/cmd', self.cmd_vel_cb, 10)
        self.create_subscription(JointState, '/alpha_angles', self.alpha_cb, 10)
        self.create_subscription(JointState, '/beta_angles', self.beta_cb, 10)

        # 定时器：周期性计算轮速
        self.timer = self.create_timer(1.0 / self.rate, self.timer_cb)

        self.get_logger().info('✅ leg_wheel_controller 启动成功（订阅 /cmd_vel 模式）')


    # ======================================================
    #                   cmd_vel 订阅回调
    # ======================================================
    def cmd_vel_cb(self, msg: Twist):
        """
        更新平台线速度和角速度

        输入：
        - msg.linear.x : vx (m/s)
        - msg.linear.y : vy (m/s)
        - msg.angular.z: wz (rad/s)
        """
        self.current_twist[:] = [msg.linear.x, msg.linear.y, msg.angular.z]


    # ======================================================
    #                αβ角度订阅回调
    # ======================================================
    def alpha_cb(self, msg: JointState):
        """
        更新 α 关节角度和角速度
        """
        if len(msg.position) >= 4:
            self.alpha[:] = msg.position[:4]
        if len(msg.velocity) >= 4:
            self.dalpha[:] = msg.velocity[:4]

    def beta_cb(self, msg: JointState):
        """
        更新 β 关节角度和角速度
        """
        if len(msg.position) >= 4:
            self.beta[:] = msg.position[:4]
        if len(msg.velocity) >= 4:
            self.dbeta[:] = msg.velocity[:4]


    # ======================================================
    #                主循环：计算轮速
    # ======================================================
    def timer_cb(self):
        """
        定时计算四轮麦克纳姆轮速度
        数据流：
        1. 构造腿部角度向量 leg_angles = [α1,β1,α2,β2,...]
        2. 构造腿部角速度向量 leg_vels = [dot_α1,dot_β1,...]
        3. 构造雅可比矩阵 J_base, J_legs
        4. 轮速计算：V_w = J_base @ twist_vec + J_legs @ leg_vec
        5. 发布到 /wheel_cmds
        """
        leg_angles = np.zeros(8)
        leg_vels = np.zeros(8)
        for i in range(4):
            leg_angles[2*i] = self.alpha[i]
            leg_angles[2*i+1] = self.beta[i]
            leg_vels[2*i] = self.dalpha[i]
            leg_vels[2*i+1] = self.dbeta[i]

        # 计算雅可比矩阵
        Jb = self.compute_J_base(leg_angles)
        Jl = self.compute_J_legs(leg_angles)

        twist_vec = self.current_twist.reshape((3, 1))
        leg_vec = leg_vels.reshape((8, 1))

        # 计算轮速
        Vw = (Jb @ twist_vec + Jl @ leg_vec).flatten()

        msg = Float64MultiArray()
        msg.data = Vw.tolist()
        self.wheel_pub.publish(msg)

        self.get_logger().info(f'⚙️ 当前轮速 Vw = {np.round(Vw, 2)}')


    # ======================================================
    #                 计算雅可比矩阵
    # ======================================================
    def compute_J_base(self, leg_angles):
        """
        构造 J_base (4x3)：平台速度 -> 轮速  
        输入：
            leg_angles: [α1,β1,...]
        输出：
            Jb: (4x3) 平台速度 -> 四轮速度
        """
        L = self.L; L_l = self.L_l; L_w = self.L_w; m = self.m
        a = leg_angles[0::2]
        b = leg_angles[1::2]

        # θ 映射关系
        th = np.zeros(4)
        th[0] = np.pi/2 - a[0]
        th[1] = -a[1]
        th[2] = np.pi - a[2]
        th[3] = 3*np.pi/2 - a[3]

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
        Jb[0,:] = [1.0, -1.0, -(rm_x[0] + rm_y[0])]
        Jb[1,:] = [1.0,  1.0,  (rm_x[1] - rm_y[1])]
        Jb[2,:] = [1.0,  1.0,  (rm_x[2] - rm_y[2])]
        Jb[3,:] = [1.0, -1.0, -(rm_x[3] + rm_y[3])]
        return Jb


    def compute_J_legs(self, leg_angles):
        """
        构造 J_legs (4x8)：腿部关节速度 -> 轮速
        输入：
            leg_angles: [α1,β1,...]
        输出：
            Jl: (4x8) α/β关节速度 -> 四轮速度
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


# ======================================================
#                    主函数入口
# ======================================================
def main(args=None):
    """
    初始化 ROS2 节点并启动 leg_wheel_controller
    """
    rclpy.init(args=args)
    node = LegWheelController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
