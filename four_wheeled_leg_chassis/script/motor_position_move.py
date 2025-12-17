#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import threading, time

# ---------------- 默认参数 ----------------
DEFAULT_SPEED_COUNTS_PER_S = 300.0             # 默认速度 counts/s
DEFAULT_TARGET_MODE        = 7                 # csp模式
DEFAULT_FACTOR_TPDO        = 0.000011984247763 # counts -> rad
DEFAULT_MECH_ZERO          = 262144            # 机械零点（counts）

class MotorInterfaceJoyStyle(Node):
    """
    到位控制（无轨迹规划）节点（仿 JoyTeleop 风格）
    功能：
    - /joint_target_position: 接收目标 JointState（position: rad 或 counts）
    - 每次目标发布前可切模式（默认 7，可配置）
    - 可选发送两点 [当前, 目标]（force_two_points=true）以队列方式走路径
    - 可选是否包含 velocities（include_velocities）
    - 打印 Δcounts，方便诊断“看起来不动”的情况
    """
    def __init__(self):
        super().__init__('motor_interface_py')

        # ---------- 参数声明 ----------
        self.declare_parameter('factor_tpdo', DEFAULT_FACTOR_TPDO)
        self.declare_parameter('mech_zero', DEFAULT_MECH_ZERO)
        self.declare_parameter('input_is_counts', False)            # True: 输入已是 counts
        self.declare_parameter('target_mode', DEFAULT_TARGET_MODE)  # 发布前切换的模式
        self.declare_parameter('force_mode_on_publish', True)       # 每次目标前切模式
        self.declare_parameter('publish_delay_ms', 50.0)            # 切模式后等待 ms
        self.declare_parameter('speed_counts_per_s', DEFAULT_SPEED_COUNTS_PER_S)
        self.declare_parameter('time_from_start_sec', 1.0)          # Duration
        self.declare_parameter('delta_threshold_counts', 1)         # “无变化”阈值
        self.declare_parameter('force_two_points', False)           # 是否发送两点
        self.declare_parameter('include_velocities', True)          # 是否填 velocities

        # ---------- 参数读取 ----------
        self.factor_tpdo  = float(self.get_parameter('factor_tpdo').value)
        self.mech_zero    = int(self.get_parameter('mech_zero').value)
        self.input_counts = bool(self.get_parameter('input_is_counts').value)
        self.target_mode  = int(self.get_parameter('target_mode').value)
        self.force_mode   = bool(self.get_parameter('force_mode_on_publish').value)
        self.pub_delay    = max(0.0, float(self.get_parameter('publish_delay_ms').value)) / 1000.0
        self.speed_cps    = float(self.get_parameter('speed_counts_per_s').value)
        self.tfs_sec      = float(self.get_parameter('time_from_start_sec').value)
        self.delta_th     = int(self.get_parameter('delta_threshold_counts').value)
        self.force_two    = bool(self.get_parameter('force_two_points').value)
        self.use_vel      = bool(self.get_parameter('include_velocities').value)

        # ---------- ROS 话题 ----------
        self.mode_pub = self.create_publisher(Int32, '/device/set_mode', 10)
        self.leg_pub  = self.create_publisher(JointTrajectory, '/trajectory_controller/joint_trajectory', 10)
        self.state_sub= self.create_subscription(JointState, '/joint_states', self.state_cb, 10)
        self.goal_sub = self.create_subscription(JointState, '/joint_target_position', self.goal_cb, 10)

        # ---------- 内部状态 ----------
        self.joint_names = [f'joint{i}' for i in range(8)]
        self.current_counts = [self.mech_zero]*8   # 当前关节读数（counts）
        self._lock = threading.RLock()             # 多线程锁

        self.get_logger().info(
            "✅ MotorInterface (JoyStyle+): 每次目标切模式，支持两点入队，可关 velocities，打印 Δcounts。"
        )

    # ---------------- /joint_states 回调 ----------------
    def state_cb(self, msg: JointState):
        """回读当前电机 counts 值"""
        with self._lock:
            try:
                arr = [int(p) for p in msg.position]
                self.current_counts = (arr[:8] + [self.mech_zero]*8)[:8]
            except Exception:
                pass

    # ---------------- /joint_target_position 回调 ----------------
    def goal_cb(self, msg: JointState):
        """接收目标角度/位置并发布到 JointTrajectory"""
        # 1) 读取输入
        try:
            incoming = [float(p) for p in msg.position]
        except Exception:
            self.get_logger().warn("目标消息格式异常：position 解析失败。")
            return

        with self._lock:
            curr = list(self.current_counts)
            counts = list(curr)

        # 2) 映射到 8 个关节
        n = min(8, len(incoming))
        if msg.name and len(msg.name) >= n:
            # 按 name 映射
            name_to_idx = {f'joint{k}': k for k in range(8)}
            for j, nm in enumerate(msg.name[:n]):
                idx = name_to_idx.get(nm)
                if idx is not None:
                    counts[idx] = self._to_counts(incoming[j])
        else:
            # 按顺序映射
            for i in range(n):
                counts[i] = self._to_counts(incoming[i])

        # 3) Δcounts 检查（提示用）
        deltas = [abs(int(counts[i]) - int(curr[i])) for i in range(8)]
        all_small = all(d < self.delta_th for d in deltas)
        if all_small:
            self.get_logger().warn(
                f"目标与当前几乎一致（Δ<{self.delta_th} counts）：{deltas}，可能看起来不动。"
            )

        # 4) 每次目标前切模式
        if self.force_mode:
            self._set_mode(self.target_mode)
            if self.pub_delay > 0.0:
                time.sleep(self.pub_delay)

        # 5) 构造 JointTrajectory（可选两点）
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.joint_names = self.joint_names

        points = []

        # 当前点 → 目标点
        if self.force_two:
            pt_curr = JointTrajectoryPoint()
            pt_curr.positions = [float(int(c)) for c in curr]
            if self.use_vel:
                pt_curr.velocities = [self.speed_cps, self.speed_cps]*4
            pt_curr.time_from_start = Duration(sec=0, nanosec=0)
            points.append(pt_curr)

        pt_target = JointTrajectoryPoint()
        pt_target.positions = [float(int(c)) for c in counts]
        if self.use_vel:
            pt_target.velocities = [self.speed_cps, self.speed_cps]*4
        pt_target.time_from_start = Duration(
            sec=int(self.tfs_sec),
            nanosec=int((self.tfs_sec - int(self.tfs_sec))*1e9)
        )
        points.append(pt_target)

        traj.points = points

        # 6) 发布
        try:
            self.leg_pub.publish(traj)
            if self.force_two:
                self.get_logger().info(
                    f"🔹 两点到位 [curr→target] counts_curr={curr} counts_target={[int(c) for c in counts]} "
                    f"Δ={deltas} vel={'on' if self.use_vel else 'off'} t≈{self.tfs_sec:.2f}s"
                )
            else:
                self.get_logger().info(
                    f"🔹 单点到位 counts={[int(c) for c in counts]} Δ={deltas} "
                    f"vel={'on' if self.use_vel else 'off'} t≈{self.tfs_sec:.2f}s"
                )
        except Exception as e:
            self.get_logger().error(f"发布失败：{e}")

    # ---------------- 工具函数 ----------------
    def _to_counts(self, val: float) -> int:
        """将 rad 转为 counts"""
        if self.input_counts:
            try:
                return int(val)
            except Exception:
                return int(self.mech_zero)
        try:
            return int(val / self.factor_tpdo + self.mech_zero)
        except Exception:
            return int(self.mech_zero)

    def _set_mode(self, mode: int):
        """每次都发模式"""
        msg = Int32()
        msg.data = int(mode)
        try:
            self.mode_pub.publish(msg)
            self.get_logger().info(f"⚙️ set_mode = {mode}")
        except Exception as e:
            self.get_logger().error(f"发布模式失败：{e}")

# ---------------- 主函数 ----------------
def main():
    rclpy.init()
    node = MotorInterfaceJoyStyle()
    try:
        print("Ready. 往 /joint_target_position 发目标（rad 或 counts）即可到位。")
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("节点被中断退出。")
    finally:
        try: node.destroy_node()
        except Exception: pass
        try: rclpy.shutdown()
        except Exception: pass
        print("Motor interface stopped.")

if __name__ == '__main__':
    main()


# ros2 topic pub --once /joint_target_position sensor_msgs/JointState "{name: ['joint0','joint1','joint2','joint3','joint4','joint5','joint6','joint7'], position: [0.792, -0.59, 0.733, -0.606, 0.729, -0.607, 0.755, -0.599] }" 
# ros2 topic pub --once /joint_target_position sensor_msgs/JointState "{name: ['joint0','joint1','joint2','joint3','joint4','joint5','joint6','joint7'], position: [0.1, -1.5, 0.733, -0.606, 0.729, -0.607, 0.755, -0.599] }"