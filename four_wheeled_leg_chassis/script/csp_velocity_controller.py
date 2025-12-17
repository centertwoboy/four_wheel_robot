#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Int32
import threading


DEFAULT_FACTOR_TPDO = 0.000011984247763  # rad → counts
DEFAULT_MECH_ZERO   = 262144
DEFAULT_DT          = 0.01
DEFAULT_MODE        = 7


class CSPVelocityNode(Node):
    def __init__(self):
        super().__init__("csp_velocity_node")

        self.factor = DEFAULT_FACTOR_TPDO
        self.inv_factor = 1.0 / self.factor
        self.dt = DEFAULT_DT

        self.current_counts = [DEFAULT_MECH_ZERO] * 8
        self.target_vel = [0.0] * 8
        self.active = False

        self.time_acc = 0.0  # ★保证 point 时间递增
        self.lock = threading.RLock()

        self.mode_pub = self.create_publisher(Int32, "/device/set_mode", 10)
        self.traj_pub = self.create_publisher(JointTrajectory,
                                              "/trajectory_controller/joint_trajectory",
                                              10)

        self.create_subscription(JointState,
                                 "/joint_target_velocity",
                                 self.velocity_cb,
                                 10)

        self.create_timer(self.dt, self.csp_loop)

        msg = Int32(); msg.data = DEFAULT_MODE
        self.mode_pub.publish(msg)
        self.get_logger().info("切换到 CSP 模式")

    def velocity_cb(self, msg):
        with self.lock:
            if len(msg.velocity) < 8:
                return

            self.target_vel = msg.velocity[:8]

            if all(abs(v) < 1e-6 for v in self.target_vel):
                self.active = False
                self.get_logger().info("收到 zero velocity，停止")
            else:
                self.active = True
                self.get_logger().info(f"收到速度: {self.target_vel}")

    def csp_loop(self):
        with self.lock:
            if not self.active:
                return

            # ---- 更新位置 ----
            delta = [int(v * self.inv_factor * self.dt)
                     for v in self.target_vel]
            for i in range(8):
                self.current_counts[i] += delta[i]

            self.time_acc += self.dt  # ★ 关键：time_from_start 累加

            traj = JointTrajectory()
            traj.header.stamp = self.get_clock().now().to_msg()
            traj.joint_names = [f"joint{i}" for i in range(8)]

            pt = JointTrajectoryPoint()
            pt.positions = [float(c) for c in self.current_counts]
            pt.time_from_start.sec = int(self.time_acc)
            pt.time_from_start.nanosec = int((self.time_acc % 1.0) * 1e9)

            traj.points = [pt]
            self.traj_pub.publish(traj)


def main(args=None):
    rclpy.init(args=args)
    node = CSPVelocityNode()
    rclpy.spin(node)


if __name__ == "__main__":
    main()
