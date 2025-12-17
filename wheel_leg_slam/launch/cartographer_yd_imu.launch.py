# 文件位置: ~/ydlidar_ws/src/yahboomcar_nav/launch/map_cartographer_X3_launch.py

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # ========================== 1. 路径配置 ==========================
    # 假设你的功能包叫 wheel_leg_slam
    package_name = 'wheel_leg_slam' 
    pkg_share = FindPackageShare(package=package_name).find(package_name)

    lidar_package_path = get_package_share_directory('ydlidar_ros2_driver')

    configuration_directory = LaunchConfiguration('configuration_directory', default=os.path.join(pkg_share, 'config'))
    configuration_basename = LaunchConfiguration('configuration_basename', default='cartographer_lidar_imu.lua')
    rviz_config_dir = os.path.join(pkg_share, 'config') + "/cartographer.rviz"

    # ========================== 2. 节点定义 ==========================

    # A. 启动雷达
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(lidar_package_path, 'launch', 'ydlidar_X3_driver.launch.py')
        ])
    )

    # 【新增】 B. 启动自定义 IMU 节点
    imu_node = Node(
        package="wheel_leg_slam", executable="imu2slam.py", name="imu_node", output="screen"
    )

    # C. 启动 Cartographer 核心节点
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': False}],
        arguments=[
            '-configuration_directory', configuration_directory,
            '-configuration_basename', configuration_basename
        ],
        # 【关键】话题重映射
        remappings=[
            ('/scan', '/scan'),
            # 左边是 Cartographer 想要的名字，右边是你 IMU 代码发布的名字
            ('/imu', '/imu/data_raw') 
        ]
        # remappings=[
        #     # 【关键】让 Cartographer 听过滤后的数据
        #     ('/scan', '/scan_filtered'), 
        #     ('/imu', '/imu/data_raw')
        # ]
    )

    # D. 启动 Cartographer 栅格地图生成节点
    cartographer_occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': False}],
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0']
    )

    # E. TF: Base_link -> Laser
    # 根据你的实际安装位置调整 x, y, z
    tf_laser_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_laser',
        arguments=['0', '-0.05', '0.11', '0', '0', '0', 'base_link', 'laser']
    )

    # 【新增】 F. TF: Base_link -> imu_link
    # 你的 IMU 代码中 frame_id 设为了 'imu_link'
    # 这里定义 IMU 安装在机器人中心的什么位置 (x y z yaw pitch roll)
    tf_imu_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_imu',
        arguments=['0', '-0.05', '0.06', '1.5708', '0', '3.14159', 'base_link', 'imu_link']
    )

    # G. RViz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_dir]
    )

    # ========================== 3. 返回启动描述 ==========================
    return LaunchDescription([
        lidar_launch,
        imu_node,       # 加入 IMU 节点
        tf_laser_node,
        tf_imu_node,    # 加入 IMU TF
        cartographer_node,
        cartographer_occupancy_grid_node,
        rviz_node
    ])