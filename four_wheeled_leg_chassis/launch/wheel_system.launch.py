from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    return LaunchDescription([

        # ========================
        # 手柄驱动 joy 节点（必须）
        # ========================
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

        # # C++ EtherCAT 控制节点
        # Node(
        #     package='four_wheeled_leg_chassis',
        #     executable='four_wheeled_leg_chassis',
        #     name='ethercat_controller',
        #     output='screen'
        # ),

        # # Python: 四轮速度控制
        # Node(
        #     package='four_wheeled_leg_chassis',
        #     executable='wheel_read.py',
        #     name='wheel_read',
        #     output='screen'
        # ),

        Node(
            package='four_wheeled_leg_chassis',
            executable='four_wheel_velocity_node.py',
            name='four_wheel_velocity_node',
            output='screen'
        ),

        # # Python: IMU
        # Node(
        #     package='four_wheeled_leg_chassis',
        #     executable='IMU.py',
        #     name='imu_node',
        #     output='screen'
        # ),

        # Python: 轮端 Jacobian
        Node(
            package='four_wheeled_leg_chassis',
            executable='jacobian_wheel_node.py',
            name='jacobian_wheel',
            output='screen'
        ),

        # Python: 手柄转换
        Node(
            package='four_wheeled_leg_chassis',
            executable='joy_to_jacobian_X.py',
            name='joy_to_jacobian',
            output='screen'
        ),

        # # Python: 腿部电机控制
        # Node(
        #     package='four_wheeled_leg_chassis',
        #     executable='leg_motor_converter.py',
        #     name='leg_motor_converter',
        #     output='screen'
        # )
    ])
