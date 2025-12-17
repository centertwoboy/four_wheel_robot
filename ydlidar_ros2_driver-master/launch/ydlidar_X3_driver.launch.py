# 文件位置: ~/ydlidar_ws/src/ydlidar_ros2_driver/launch/ydlidar_X3_driver.launch.py

import os
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 获取包路径
    share_dir = get_package_share_directory('ydlidar_ros2_driver')
    
    # 指定参数文件路径 (默认使用 X3 的配置)
    parameter_file = LaunchConfiguration('params_file')
    params_declare = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(share_dir, 'params', 'ydlidar_x3 filter.yaml'),
        description='Path to the ROS2 parameters file to use.'
    )

    # 定义驱动节点 (使用 LifecycleNode)
    driver_node = LifecycleNode(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        emulate_tty=True,
        parameters=[parameter_file],
        namespace='/',
    )

    # 返回描述 (注意：这里去掉了 static_transform_publisher 和 rviz2)
    return LaunchDescription([
        params_declare,
        driver_node
    ])