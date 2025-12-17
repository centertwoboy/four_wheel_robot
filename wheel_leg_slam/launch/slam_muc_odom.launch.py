#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    # 配置文件路径
    pkg_share = FindPackageShare(package='wheel_leg_slam').find('wheel_leg_slam')

    #=====================运行节点需要的配置=======================================================================
    # 使用真实时间
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    # 地图的分辨率
    resolution = LaunchConfiguration('resolution', default='0.05')
    # 地图的发布周期
    publish_period_sec = LaunchConfiguration('publish_period_sec', default='1.0')
    # 配置文件夹路径
    configuration_directory = LaunchConfiguration('configuration_directory',default= os.path.join(pkg_share, 'config') )
    # 配置文件
    configuration_basename = LaunchConfiguration('configuration_basename', default='slam_muc_odom.lua')
    rviz_config_dir = os.path.join(pkg_share, 'config')+"/cartographer.rviz"
    print(f"rviz config in {rviz_config_dir}")

    # 激光雷达节点
    lidar_node = Node(
        package="wheel_leg_slam",
        executable="lidar2slam.py",
        name="lidar2slam",
        output="screen"
    )

    # 里程计节点
    odom_node = Node(
        package="wheel_leg_slam",
        executable="odom_publisher.py",
        name="odom_publisher",
        output="screen"
    )

    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-configuration_directory', configuration_directory,
                   '-configuration_basename', configuration_basename])

    cartographer_occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-resolution', resolution, '-publish_period_sec', publish_period_sec])

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_dir],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen')
    
        # -------------------- TF：base_link → laser --------------------
    tf_base_to_lidar = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_laser_tf",
        arguments=[
            "0.2", "0", "0.1",      # 激光雷达安装位置偏移
            "0", "0", "0",
            "base_link", "laser_link"  # 根据你的雷达 frame 改
        ]
    )


    ld = LaunchDescription()
    ld.add_action(lidar_node)
    ld.add_action(odom_node)
    ld.add_action(cartographer_node)
    ld.add_action(cartographer_occupancy_grid_node)
    #ld.add_action(tf_base_to_lidar)

    # 实机建图如果需要可视化再启动 RViz
    ld.add_action(rviz_node)

    return ld
