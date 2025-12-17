#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
import time
import threading

class MotorAngleConverter(Node):
    """
    融合 MotorListener + JointAngleSplitter 功能：
    - 订阅 /joint_states（原始编码器）
    - 转换 counts -> rad，并发布 /joint_states_converted
    - 拆分为 α/β 角，计算角速度，发布 /alpha_angles 和 /beta_angles
    """

    def __init__(self,
                 factor_tpdo=0.000011984247763,  # counts -> rad
                 mech_zero=262144,               # 机械零点 counts
                 auto_detect=True,
                 print_interval=1.0):
        super().__init__('motor_angle_converter')

        # ---------------- 参数 ----------------
        self.factor_tpdo = factor_tpdo
        self.mech_zero = mech_zero
        self.auto_detect = auto_detect
        self.print_interval = print_interval
        self.beta_offset = math.pi / 2 * 10 / 90  # β角偏置

        # ---------------- 状态 ----------------
        self.last_print_time = time.time()
        self.last_positions = None
        self.last_time = None
        self.lock = threading.Lock()

        # ---------------- ROS接口 ----------------
        self.sub = self.create_subscription(JointState, '/joint_states', self.joint_callback, 10)
        self.pub_converted = self.create_publisher(JointState, '/joint_states_converted', 10)
        self.pub_alpha = self.create_publisher(JointState, '/alpha_angles', 10)
        self.pub_beta = self.create_publisher(JointState, '/beta_angles', 10)

        self.get_logger().info(
            f"✅ MotorAngleConverter started.\n"
            f"Publishing /joint_states_converted, /alpha_angles, /beta_angles\n"
            f"factor={self.factor_tpdo}, mech_zero={self.mech_zero}, β offset={math.degrees(self.beta_offset):.1f}°"
        )

    # ---------------- 主回调 ----------------
    def joint_callback(self, msg: JointState):
        with self.lock:
            positions = list(msg.position)
            velocities = list(msg.velocity)
            efforts = list(msg.effort)
            names = list(msg.name)

        # ---------- 自动检测单位 ----------
        need_conversion = False
        if self.auto_detect:
            if len(positions) > 0 and max(abs(p) for p in positions) > 10000:
                need_conversion = True
        else:
            need_conversion = True

        # ---------- 编码器 -> 弧度 ----------
        if need_conversion:
            positions_rad = [(p - self.mech_zero) * self.factor_tpdo for p in positions]
            velocities_rad = [v * self.factor_tpdo for v in velocities]
        else:
            positions_rad = positions
            velocities_rad = velocities

        # ---------- 发布 /joint_states_converted ----------
        converted_msg = JointState()
        converted_msg.header = msg.header
        converted_msg.name = names if names else [f'joint{i}' for i in range(len(positions_rad))]
        converted_msg.position = positions_rad
        converted_msg.velocity = velocities_rad
        converted_msg.effort = efforts
        self.pub_converted.publish(converted_msg)

        # ---------- 计算 α/β 角速度 ----------
        current_time = self.get_clock().now().nanoseconds / 1e9
        if self.last_positions is None:
            self.last_positions = positions_rad
            self.last_time = current_time
            return

        dt = current_time - self.last_time
        if dt <= 0.0001:
            return

        joint_vel = [(positions_rad[i] - self.last_positions[i]) / dt for i in range(len(positions_rad))]
        self.last_positions = positions_rad
        self.last_time = current_time

        # ---------- α/β 映射 ----------
        alpha_indices = [0, 2, 6, 4]  # α1, α2, α3, α4
        beta_indices  = [1, 3, 7, 5]  # β1, β2, β3, β4

        alpha_positions = [positions_rad[i] for i in alpha_indices]
        beta_positions  = [-positions_rad[i] + self.beta_offset for i in beta_indices]
        alpha_velocities = [joint_vel[i] for i in alpha_indices]
        beta_velocities  = [-joint_vel[i] for i in beta_indices]

        # ---------- 发布 α/β ----------
        stamp = self.get_clock().now().to_msg()
        alpha_msg = JointState()
        beta_msg = JointState()
        alpha_msg.header.stamp = beta_msg.header.stamp = stamp
        alpha_msg.name = [f'alpha{i+1}' for i in range(4)]
        beta_msg.name  = [f'beta{i+1}'  for i in range(4)]
        alpha_msg.position = alpha_positions
        alpha_msg.velocity = alpha_velocities
        beta_msg.position = beta_positions
        beta_msg.velocity = beta_velocities

        self.pub_alpha.publish(alpha_msg)
        self.pub_beta.publish(beta_msg)

        # ---------- 打印调试 ----------
        if time.time() - self.last_print_time > self.print_interval:
            deg_alpha = [round(math.degrees(a),1) for a in alpha_positions]
            deg_beta  = [round(math.degrees(b),1) for b in beta_positions]
            vel_alpha = [round(v,3) for v in alpha_velocities]
            vel_beta  = [round(v,3) for v in beta_velocities]
            self.get_logger().info(
                f"Joint angles α(deg): {deg_alpha}, β(deg): {deg_beta} | "
                f"α˙(rad/s): {vel_alpha}, β˙(rad/s): {vel_beta}"
            )
            self.last_print_time = time.time()


def main():
    rclpy.init()
    node = MotorAngleConverter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
