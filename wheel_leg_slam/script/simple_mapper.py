#!/usr/bin/env python3
"""
simple_mapper.py
----------------
🌍 这是一个基于 Cartographer 的建图辅助节点，用于在 ROS 2 系统中：
  1. 启动 Cartographer SLAM 进程；
  2. 订阅并监控实时地图 /map；
  3. 通过服务接口手动保存地图；
  4. 自动管理地图保存目录与文件名；
  5. 程序退出时安全终止 Cartographer 进程。

📦 运行前提：
  - 系统已安装 `cartographer_ros`
  - 已能发布 `/scan`（激光雷达）与 `/odom`（里程计或 EKF）
  - TF 树中存在 `odom -> base_link` 关系
"""

import os
import subprocess
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Empty


class SimpleMapper(Node):
    """
    SimpleMapper 类：负责建图与保存逻辑。
    """
    def __init__(self):
        # 初始化 ROS 2 节点
        super().__init__('simple_mapper')

        # ========== 1️⃣ 地图订阅 ==========
        # 订阅 Cartographer 输出的地图话题 /map（类型为 OccupancyGrid）
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)

        # ========== 2️⃣ 地图保存服务 ==========
        # 提供一个 ROS 2 服务，外部可以调用 `/save_map` 来手动触发保存地图
        self.save_map_service = self.create_service(Empty, 'save_map', self.save_map_callback)

        # ========== 3️⃣ 路径配置 ==========
        # 假设整个包位于 /home/fudan/wheel_leg_slam
        pkg_path = '/home/fudan/wheel_leg_slam'
        self.config_dir = os.path.join(pkg_path, 'config')  # Cartographer 参数文件
        self.launch_dir = os.path.join(pkg_path, 'launch')  # 启动文件目录
        self.map_save_path = os.path.join(pkg_path, 'maps')  # 地图保存路径

        # 若 maps 目录不存在，则自动创建
        os.makedirs(self.map_save_path, exist_ok=True)

        # ========== 4️⃣ 启动 Cartographer ==========
        self.get_logger().info("🛰 启动 Cartographer SLAM ...")

        # 启动 Cartographer 的 ROS 2 节点进程
        # 注意：这里假设你已经安装了 cartographer_ros 并有 launch 文件
        self.cartographer_process = subprocess.Popen([
            'ros2', 'launch', 'cartographer_ros', 'cartographer.launch.py',
            f'use_sim_time:=false',
            f'configuration_directory:={self.config_dir}',
            f'configuration_basename:=cartographer.lua'
        ])

        # 用于统计接收到的地图帧数量
        self.map_count = 0

        self.get_logger().info("✅ SimpleMapper 初始化完成，等待 /scan 与 /odom 数据输入...")

    # ========== 回调函数 ==========
    def map_callback(self, msg: OccupancyGrid):
        """
        每当收到新的地图消息时执行。
        可用于监控建图进度或动态显示地图尺寸。
        """
        self.map_count += 1
        # 每 20 帧打印一次地图状态（避免刷屏）
        if self.map_count % 20 == 0:
            self.get_logger().info(
                f"🗺 当前地图信息：分辨率={msg.info.resolution:.3f}m, 尺寸={msg.info.width}x{msg.info.height}"
            )

    # ========== 保存地图 ==========
    def save_map_callback(self, request, response):
        """
        手动触发地图保存：
        - 保存 Cartographer 的 .pbstream（全局优化信息）
        - 保存静态地图 .pgm + .yaml（可供 Nav2 使用）
        """
        # 使用时间戳生成唯一地图名
        timestamp = self.get_clock().now().to_msg().sec
        map_name = f"map_{timestamp}"

        # 目标保存目录
        map_dir = os.path.join(self.map_save_path, map_name)
        os.makedirs(map_dir, exist_ok=True)

        self.get_logger().info(f"💾 正在保存地图至: {map_dir}")

        # ---- 1️⃣ 保存 Cartographer 内部状态（pbstream 文件）----
        subprocess.run([
            'ros2', 'service', 'call',
            '/write_state', 'cartographer_ros_msgs/srv/WriteState',
            f'{{filename: "{map_dir}/{map_name}.pbstream"}}'
        ])

        # ---- 2️⃣ 保存二维占据栅格地图（pgm + yaml 文件）----
        subprocess.run([
            'ros2', 'run', 'nav2_map_server', 'map_saver_cli',
            '--ros-args', '-p', f'map:=/map',
            '-p', f'output_file:={map_dir}/{map_name}'
        ])

        self.get_logger().info("✅ 地图保存完成！可在 maps/ 目录中查看生成的文件。")
        return response

    # ========== 节点关闭时 ==========
    def destroy_node(self):
        """
        程序关闭时确保安全退出：
        终止 Cartographer 子进程，防止后台残留。
        """
        if hasattr(self, 'cartographer_process'):
            self.get_logger().warn("🛑 终止 Cartographer 进程")
            self.cartographer_process.terminate()
        super().destroy_node()


# ========== 主函数入口 ==========
def main(args=None):
    # 初始化 ROS 2
    rclpy.init(args=args)

    # 创建节点实例
    node = SimpleMapper()

    try:
        # 开始循环运行节点（持续监听 /map、服务请求）
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("🛑 SimpleMapper 被手动中断退出。")
    finally:
        # 清理资源
        node.destroy_node()
        rclpy.shutdown()


# Python 主入口
if __name__ == '__main__':
    main()
