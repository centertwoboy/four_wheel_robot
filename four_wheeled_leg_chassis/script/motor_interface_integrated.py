#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
import threading
import time

# ---------------- 模式定义（与 C++ 一致） ----------------
MODE_TO_ENABLE = 4
MODE_TO_DISABLE = 3
MODE_TO_TARGET_POSITION = 2


class MotorInterface(Node):
    """ROS2 Motor interface for EtherCAT position control with pseudo-velocity mode."""
    """
    融合 关节电机角度换算+电机位置控制+电机速度控制 功能：
    - 订阅 /joint_states（原始编码器）
    - 转换 counts -> rad，并发布 /joint_states_converted
    - 拆分为 α/β 角，计算角速度，发布 /alpha_angles 和 /beta_angles   leg_motor_converter.py
    - 实现电机位置控制 motor_position_move.py
      ros2 topic pub --once /joint_target_position sensor_msgs/JointState "{name: ['joint0','joint1','joint2','joint3','joint4','joint5','joint6','joint7'], position: [0.1, -1.5, 0.733, -0.606, 0.729, -0.607, 0.755, -0.599] }"
    - 实现电机速度控制 motor_speed_move.py   未实现
      ros2 topic pub --once /joint_target_position sensor_msgs/JointState "{name: ['joint0','joint1','joint2','joint3','joint4','joint5','joint6','joint7'], velocity: [1.0, 0.0, 0.5, 0.0, -1.0, 0.0, 0.2, 0.0] }"
    """
    def __init__(self, control_hz=100):
        super().__init__('motor_interface_py')

        # ---------------- ROS 通信接口 ----------------
        self.mode_pub = self.create_publisher(Int32, '/device/set_mode', 10)
        self.traj_pub = self.create_publisher(JointTrajectory, '/trajectory_controller/joint_trajectory', 10)
        self.state_sub = self.create_subscription(JointState, '/joint_states', self.state_callback, 10)
        self.reach_sub = self.create_subscription(Int32, '/four_wheeled_leg_chassis/isAllReached', self.reach_callback, 10)

        # ---------------- 内部状态变量 ----------------
        self.joint_positions = [0.0] * 8
        self.joint_velocities = [0.0] * 8
        self.joint_efforts = [0.0] * 8
        self.is_all_reached = False

        # 控制周期（伪速度控制时使用）
        self.dt = 1.0 / control_hz
        self.running = True
        self.lock = threading.Lock()

        # 后台线程：持续 spin 接收 ROS2 数据
        threading.Thread(target=self._update_loop, daemon=True).start()

        self.get_logger().info(f"Motor interface started at {control_hz} Hz.")

    # ------------------- 回调函数 -------------------
    def state_callback(self, msg: JointState):
        """从 /joint_states 更新电机角度与速度。"""
        with self.lock:
            self.joint_positions = list(msg.position)
            self.joint_velocities = list(msg.velocity)
            self.joint_efforts = list(msg.effort)

    def reach_callback(self, msg: Int32):
        """接收 /four_wheeled_leg_chassis/isAllReached 状态。"""
        self.is_all_reached = (msg.data == 1)

    def _update_loop(self):
        """后台线程定期 spin，保证订阅数据更新。"""
        while self.running:
            rclpy.spin_once(self, timeout_sec=0.01)

    # ------------------- 模式控制 -------------------
    def send_mode(self, mode: int):
        msg = Int32()
        msg.data = mode
        self.mode_pub.publish(msg)
        self.get_logger().info(f"Set mode to {mode}")

    def enable_all(self):
        """使能所有电机"""
        self.send_mode(MODE_TO_ENABLE)

    def disable_all(self):
        """禁用所有电机"""
        self.send_mode(MODE_TO_DISABLE)

    def set_mode_position(self):
        """切换到位置模式"""
        self.send_mode(MODE_TO_TARGET_POSITION)

    # ------------------- 位置控制 -------------------
    def move_to_positions(self, positions, velocities=None, duration=0.0):
        """发布 JointTrajectory 到 ROS2，总线使用位置模式控制。"""
        msg = JointTrajectory()
        msg.joint_names = [f'joint{i}' for i in range(8)]

        pt = JointTrajectoryPoint()
        pt.positions = positions
        pt.velocities = velocities if velocities else [500] * 8
        pt.time_from_start.sec = int(duration)
        pt.time_from_start.nanosec = int((duration % 1.0) * 1e9)
        msg.points.append(pt)

        self.traj_pub.publish(msg)

    # ------------------- 伪速度控制（积分法） -------------------
    def send_velocity_commands(self, velocities):
        """
        根据当前角度积分生成新的目标位置，并发布。
        velocities: list of 8 joint velocities [counts/s]
        """
        with self.lock:
            current_positions = self.joint_positions.copy()

        # 计算新目标角度
        next_positions = [
            current_positions[i] + velocities[i] * self.dt for i in range(8)
        ]

        # 发布新的目标位置
        self.move_to_positions(next_positions)
        return next_positions

    # ------------------- 状态接口 -------------------
    def get_joint_angles(self):
        with self.lock:
            return self.joint_positions.copy()

    def get_joint_velocities(self):
        with self.lock:
            return self.joint_velocities.copy()

    def wait_until_reached(self, timeout=10.0):
        start = time.time()
        while rclpy.ok():
            if self.is_all_reached:
                self.get_logger().info("All motors reached target.")
                return True
            if time.time() - start > timeout:
                self.get_logger().warn("Timeout waiting for target reach.")
                return False
            time.sleep(0.05)

    def stop(self):
        """停止后台线程"""
        self.running = False


# ------------------- 示例主程序 -------------------
def main():
    rclpy.init()
    motor = MotorInterface(control_hz=100)  # 控制频率100Hz
    motor.enable_all()
    motor.set_mode_position()

    try:
        motor.get_logger().info("Start pseudo-velocity control... (Ctrl+C to stop)")
        for _ in range(1000):  # 持续发送约10秒
            # 假设目标速度为每个电机 1000 counts/s
            velocities = [1000.0] * 8
            motor.send_velocity_commands(velocities)
            time.sleep(motor.dt)
    except KeyboardInterrupt:
        pass
    finally:
        motor.disable_all()
        motor.stop()
        motor.destroy_node()
        rclpy.shutdown()
        print("Motor interface stopped.")


if __name__ == '__main__':
    main()
