from launch import LaunchDescription
from launch_ros.actions import Node
import os
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 获取环境变量 LIDAR_TYPE，如果未设置，则使用默认值 '4ros'
    LIDAR_TYPE = os.getenv('LIDAR_TYPE', 'x3')
    print("my_lidar:", LIDAR_TYPE)

    # 定义 lidar_type 参数
    lidar_type_arg = DeclareLaunchArgument(
        name='lidar_type',
        default_value=LIDAR_TYPE,
        description='The type of lidar'
    )

    # 根据 lidar_type 参数选择不同的启动文件
    lidar_x3_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ydlidar_ros2_driver'),
                'launch', 'x3_ydlidar_launch.py'
            )
        ),
        condition=LaunchConfigurationEquals('lidar_type', 'x3')
    )

    lidar_4ros_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ydlidar_ros2_driver'),
                'launch', '4ros_ydlidar_launch.py'
            )
        ),
        condition=LaunchConfigurationEquals('lidar_type', '4ros')
    )

    return LaunchDescription([
        lidar_type_arg,
        lidar_x3_launch,
        lidar_4ros_launch
    ])