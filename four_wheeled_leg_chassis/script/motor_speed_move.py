#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Int32
import threading

# ---------------- 默认参数 ----------------
DEFAULT_FACTOR_TPDO = 0.000011984247763  # rad → counts
DEFAULT_MECH_ZERO   = 262144             # counts
DEFAULT_DT          = 0.01               # 控制周期 10ms
DEFAULT_MODE        = 7                  # CSP 模式

class CSPVelocityNode(Node):
    def __init__(self):
        super().__init__('csp_velocity_node')

        # 参数
        self.factor = DEFAULT_FACTOR_TPDO
        self.mech_zero = DEFAULT_MECH_ZERO
        self.dt = DEFAULT_DT

        # 状态变量
        self.target_vel = [0.0] * 8  # rad/s
        self.current_counts = [self.mech_zero] * 8
        self.active = False
        self.lock = threading.RLock()

        # 发布者
        self.mode_pub = self.create_publisher(Int32, "/device/set_mode", 10)
        self.traj_pub = self.create_publisher(JointTrajectory,
                                              "/trajectory_controller/joint_trajectory",
                                              10)

        # 订阅者
        self.create_subscription(JointState,
                                 "/joint_target_velocity",
                                 self.velocity_cb, 10)

        # 10ms 定时器
        self.create_timer(self.dt, self.csp_loop)

        # 切换到 CSP 模式
        msg = Int32()
        msg.data = DEFAULT_MODE
        self.mode_pub.publish(msg)
        self.get_logger().info("⚙️ 已切换至 CSP 模式 (Velocity)")

    # ------------------- Velocity callback -------------------
    def velocity_cb(self, msg: JointState):
        with self.lock:
            n = min(8, len(msg.velocity))
            if n == 0:
                return

            # 保存收到的速度
            for i in range(n):
                self.target_vel[i] = msg.velocity[i]

            # 启动控制
            self.active = True

            self.get_logger().info(f"📥 收到速度命令: {self.target_vel}")

    # ------------------- Main CSP loop -------------------
    def csp_loop(self):
        with self.lock:
            if not self.active:
                return  # 不动

            # 若速度全 0 → 停止运动（但保持模式）
            if all(abs(v) < 1e-6 for v in self.target_vel):
                return

            # 计算 counts 增量
            delta_counts = [
                int(v / self.factor * self.dt)
                for v in self.target_vel
            ]

            # 新位置
            self.current_counts = [
                self.current_counts[i] + delta_counts[i]
                for i in range(8)
            ]

            # 发布 CSP 位置点
            traj = JointTrajectory()
            traj.joint_names = [f"joint{i}" for i in range(8)]

            pt = JointTrajectoryPoint()
            pt.positions = [float(c) for c in self.current_counts]
            pt.time_from_start.sec = 0
            pt.time_from_start.nanosec = int(self.dt * 1e9)

            traj.points = [pt]

            self.traj_pub.publish(traj)

    # -------------------- End --------------------


def main(args=None):
    rclpy.init(args=args)
    node = CSPVelocityNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("节点退出")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
