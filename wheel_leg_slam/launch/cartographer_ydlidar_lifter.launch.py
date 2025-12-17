# 文件位置: ~/ydlidar_ws/src/yahboomcar_nav/launch/map_cartographer_X3_launch.py

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # ========================== 1. 路径配置 ==========================
    # 获取各个功能包的路径
    pkg_share = FindPackageShare(package='wheel_leg_slam').find('wheel_leg_slam')

    lidar_package_path = get_package_share_directory('ydlidar_ros2_driver')

    # 配置文件夹路径
    configuration_directory = LaunchConfiguration('configuration_directory',default= os.path.join(pkg_share, 'config') )
    # Cartographer 配置文件路径
    configuration_basename = LaunchConfiguration('configuration_basename', default='cartographer_lidar_only.lua')
    rviz_config_dir = os.path.join(pkg_share, 'config')+"/cartographer.rviz"
    print(f"rviz config in {rviz_config_dir}")

    # 1. 获取滤波器配置文件路径
    filter_config = os.path.join(pkg_share, 'config', 'box_filter.yaml')

    # ========================== 2. 节点定义 ==========================


    # B. 启动雷达 (使用我们在第一步创建的纯净版驱动)
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(lidar_package_path, 'launch', 'ydlidar_X3_driver.launch.py')
        ])
    )

    # 2. 启动滤波器节点
    filter_node = Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        parameters=[filter_config],
        # 输入是 /scan，输出重映射为 /scan_filtered
        remappings=[
            ('scan', '/scan'),
            ('scan_filtered', '/scan_filtered')
        ]
    )

    # C. 启动 Cartographer 核心节点
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': False}], # 真实机器人设为 False
        arguments=[
            '-configuration_directory', configuration_directory,
            '-configuration_basename', configuration_basename
        ],
        # 重新映射 scan 话题 (如果雷达发布的不是 /scan，需要在这里修改)
        remappings=[('/scan', '/scan_filtered'),]
        #remappings=[('/scan', '/scan')] 
    )

    # D. 启动 Cartographer 栅格地图生成节点
    # 它将 Cartographer 的子图转换为标准的 ROS 占用栅格地图 (/map)
    cartographer_occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': False}],
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0']
    )

    tf_laser_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_laser',
        arguments=['0', '-0.05', '0.11', '0', '0', '0', 'base_link', 'laser']
    )

    # E. 启动 RViz 可视化
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_dir]
    )

    # ========================== 3. 返回启动描述 ==========================
    return LaunchDescription([
        #bringup_launch,
        lidar_launch,
        filter_node,  # 新增
        cartographer_node,
        cartographer_occupancy_grid_node,
        tf_laser_node,
        rviz_node
    ])