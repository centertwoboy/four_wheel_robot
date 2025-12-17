from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 启动 Python 节点：订阅 vx, vy, omega 并控制麦轮
        Node(
            package='four_wheeled_leg_chassis',
            executable='four_wheel_trajectory_node.py',
            name='four_wheel_trajectory_node',
            output='screen'
        ),


        Node(
            package='four_wheeled_leg_chassis',
            executable='joy_to_twist_X.py',
            name='joy_to_twist_X',
            output='screen'
        ),

        Node(
            package='joy',
            executable='joy_node',
            name='joy_driver',
            output='screen',
            parameters=[{
                'deadzone': 0.1,
                'autorepeat_rate': 20.0
            }]
        ),

        # 启动 C++ 节点：处理 EtherCAT 通信或其它逻辑
        Node(
            package='four_wheeled_leg_chassis',
            executable='four_wheeled_leg_chassis',
            name='ethercat_controller',
            output='screen'
        )
    ])



#ros2 launch four_wheeled_leg_chassis four_wheel_control.launch.py
