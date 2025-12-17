#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
JoyTeleop 节点功能概览：

功能：
- 订阅 /joy 手柄消息 (sensor_msgs/Joy)
- 根据摇杆控制轮子速度，发布 /cmd (geometry_msgs/Twist)
- 根据按键切换电机上电/掉电模式，发布 /device/set_mode (Int32)
- 安全按钮未按下时立即停止轮子
- 支持死区处理、防止手柄轻微漂移导致误动作

数据流：
 /joy (手柄输入)
          │
          ▼
 ┌─────────────────────┐
 │   JoyTeleop 节点     │
 │  - 摇杆 -> vx, vy, ω │
 │  - 按键 -> 电机模式   │
 │  - 死区处理           │
 └─────────┬───────────┘
           │
 ┌─────────┴───────────┐
 │      ROS 发布器       │
 │  - /cmd (Twist)      │
 │  - /device/set_mode   │
 └─────────────────────┘
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import time

speed = 300.0  # 默认速度，可用于腿部控制（未启用）

class JoyTeleop(Node):
    """
    手柄遥控节点：
    - 摇杆控制轮子线速度与角速度
    - 按键切换麦轮电机上电/掉电
    - 安全按钮未按下时停止轮子
    """
    def __init__(self):
        super().__init__('joy_teleop')

        # ------------------- ROS 发布器 -------------------
        self.wheel_pub = self.create_publisher(Twist, '/cmd', 10)           # 轮子速度指令
        self.mode_pub = self.create_publisher(Int32, '/device/set_mode', 10) # 电机模式指令
        #self.leg_pub = self.create_publisher(JointTrajectory, '/trajectory_controller/joint_trajectory', 10)

        # ------------------- 控制参数 -------------------
        self.linear_scale = 5.0       # 线速度缩放系数
        self.angular_scale = 5.0      # 角速度缩放系数
        self.deadzone_threshold = 0.05 # 摇杆死区阈值

        self.motor_enabled = True      # 默认电机上电
        self.last_button_state = [0] * 12  # 缓存上一次按键状态

        self.start_time = time.time()
        self.get_logger().info("🎮 手柄控制节点已启动 (轮子+腿)")

        # ------------------- 订阅手柄消息 -------------------
        self.subscription = self.create_subscription(Joy, '/joy', self.joy_callback, 10)

    # ------------------- 死区处理 -------------------
    def apply_deadzone(self, value):
        """当摇杆值小于阈值时归零，避免轻微漂移"""
        return value if abs(value) >= self.deadzone_threshold else 0.0

    # ------------------- 设置电机模式 -------------------
    def set_mode(self, mode):
        """发布电机模式指令"""
        msg = Int32()
        msg.data = mode
        self.mode_pub.publish(msg)
        self.get_logger().info(f'设置设备模式为: {mode}')

    # ------------------- 手柄回调 -------------------
    def joy_callback(self, joy_msg):
        # 节点启动前等待稳定输入
        if time.time() - self.start_time < 3.0:
            self.get_logger().info("⏳ 正在启动，等待稳定输入...")
            return

        # 按键 X (按钮索引2) 切换电机掉电/上电
        if joy_msg.buttons[2] == 1 and self.last_button_state[2] == 0:
            if self.motor_enabled:
                self.set_mode(3)  # 掉电
                self.motor_enabled = False
                self.get_logger().warn("🔌 麦轮电机已掉电")
            else:
                self.set_mode(4)  # 上电
                self.motor_enabled = True
                self.get_logger().info("⚡️ 麦轮电机已上电")

        # 安全按钮未按下时：停止轮子
        if joy_msg.buttons[5] != 1:
            if self.last_button_state[5] == 1:

                # === 新增：先发送一次 0 速度 Twist ===
                zero_cmd = Twist()
                zero_cmd.linear.x = 0.0
                zero_cmd.linear.y = 0.0
                zero_cmd.angular.z = 0.0
                self.wheel_pub.publish(zero_cmd)

                self.send_stop_command()
                self.get_logger().info("🛑 安全按钮释放，立即停止轮子")
            self.last_button_state = joy_msg.buttons
            return

        # 读取摇杆值并应用死区
        vx = self.apply_deadzone(joy_msg.axes[1]) * self.linear_scale
        vy = self.apply_deadzone(joy_msg.axes[0]) * self.linear_scale
        omegaz = self.apply_deadzone(joy_msg.axes[3]) * self.angular_scale

        # 发布轮子速度指令
        cmd = Twist()
        cmd.linear.x = vx
        cmd.linear.y = vy
        cmd.angular.z = omegaz
        self.wheel_pub.publish(cmd)

        self.get_logger().info(f'🛞 轮子速度: vx={vx:.1f} vy={vy:.1f} omega={omegaz:.1f}')

        # 更新按键状态缓存
        self.last_button_state = joy_msg.buttons

    # ------------------- 停止轮子 -------------------
    def send_stop_command(self):
        """发布零速度指令立即停止轮子"""
        self.wheel_pub.publish(Twist())

# ------------------- 主函数 -------------------
def main(args=None):
    rclpy.init(args=args)
    node = JoyTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("节点被中断退出。")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
