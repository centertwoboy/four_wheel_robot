from launch import LaunchDescription
from launch_ros.actions import Node
import os
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg_share = FindPackageShare('wheel_leg_slam').find('wheel_leg_slam')

    # 1. 启动雷达驱动 (必须用之前修复了几何畸变的那个版本！)
    lidar_node = Node(
        package="wheel_leg_slam", executable="lidar2slam.py", name="lidar_node", output="screen"
    )
    
    # 2. 启动激光里程计 (你刚才提供的 ICP 代码)
    # 它会发布 /odom 和 odom->base_link TF
    odom_node = Node(
        package="wheel_leg_slam", executable="LaserScanMatcherOdometryv3.py", name="laser_odom_node", output="screen"
    )

    # 3. 静态TF: base_link -> laser_frame
    tf_base_laser = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', '0.1', '--y', '0', '--z', '0.1', 
                   '--yaw', '0', '--pitch', '0', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_frame']
    )

    # 4. Cartographer
    cartographer_node = Node(
        package='cartographer_ros', executable='cartographer_node',
        arguments=['-configuration_directory', os.path.join(pkg_share, 'config'),
                   '-configuration_basename', 'v3_lidar_odom.lua'],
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

    return LaunchDescription([lidar_node, odom_node, tf_base_laser, cartographer_node, grid_node, rviz_node])