from launch import LaunchDescription
from launch_ros.actions import Node
import os
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg_share = FindPackageShare('wheel_leg_slam').find('wheel_leg_slam')
    
    # 1. 启动雷达节点
    lidar_node = Node(
        package="wheel_leg_slam", executable="lidar2slam.py", name="lidar_node", output="screen"
    )

    # 2. 静态TF: base_link -> laser_frame (修改 --x 等参数适配你的安装)
    tf_base_laser = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', '0.1', '--y', '0', '--z', '0.1', '--yaw', '0', '--pitch', '0', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_frame']
    )

    # 3. Cartographer
    cartographer_node = Node(
        package='cartographer_ros', executable='cartographer_node',
        arguments=['-configuration_directory', os.path.join(pkg_share, 'config'),
                   '-configuration_basename', 'v1_lidar_only.lua'],
        output='screen'
    )
    
    grid_node = Node(
        package='cartographer_ros', executable='cartographer_occupancy_grid_node',
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0']
    )

    rviz_node = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'config/cartographer.rviz')]
    )

    return LaunchDescription([lidar_node, tf_base_laser, cartographer_node, grid_node, rviz_node])