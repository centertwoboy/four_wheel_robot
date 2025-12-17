from launch import LaunchDescription
from launch_ros.actions import Node
import os
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg_share = FindPackageShare('wheel_leg_slam').find('wheel_leg_slam')

    # 1. 启动雷达节点
    lidar_node = Node(
        package="wheel_leg_slam", executable="lidar2slam.py", name="lidar_node", output="screen"
    )
    # 启动imu节点
    imu_node = Node(
        package="wheel_leg_slam", executable="imu2slam.py", name="imu_node", output="screen"
    )


    # 2. 静态TF 1: base_link -> laser_frame
    tf_base_laser = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', '0.1', '--y', '0', '--z', '0.1', '--yaw', '0', '--pitch', '0', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_frame']
    )

    # 3. 静态TF 2: base_link -> imu_link (【关键】告诉Cartographer IMU装在哪)
    tf_base_imu = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', '0.0', '--y', '0', '--z', '0', '--yaw', '0', '--pitch', '0', '--roll', '3.14159',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link'] 
                   # 注意：child-frame-id 必须和你 imu 话题 header 中的 frame_id 一致
    )

    # 4. Cartographer
    cartographer_node = Node(
        package='cartographer_ros', executable='cartographer_node',
        arguments=['-configuration_directory', os.path.join(pkg_share, 'config'),
                   '-configuration_basename', 'v2_lidar_imu.lua'],
        output='screen',
        # 【核心修复】将 Cartographer 的 'imu' 输入重映射到你真实的话题 '/imu/data_raw'
        remappings=[
            ('imu', '/imu/data_raw'),
            # ('scan', '/scan') # 如果你的雷达话题不是 /scan，也要在这里改
        ]
    )
    
    grid_node = Node(
        package='cartographer_ros', executable='cartographer_occupancy_grid_node',
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0']
    )
    
    rviz_node = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'config/cartographer.rviz')]
    )

    return LaunchDescription([lidar_node, imu_node , tf_base_laser, tf_base_imu, cartographer_node, grid_node, rviz_node])