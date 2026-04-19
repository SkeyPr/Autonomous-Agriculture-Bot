import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    pkg = get_package_share_directory('agribot')

    joy_config = os.path.join(pkg, 'config', 'joystick.yaml')

    # ----------------------------------------------------------------
    # Joy node — reads raw PS3 controller input
    # ----------------------------------------------------------------
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{
            'device_id': 0,
            'deadzone': 0.05,
            'autorepeat_rate': 20.0,
            'use_sim_time': True,
        }],
    )

    # ----------------------------------------------------------------
    # teleop_twist_joy — converts joy messages to cmd_vel Twist
    # ----------------------------------------------------------------
    teleop_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy',
        output='screen',
        parameters=[joy_config, {'use_sim_time': True}],
        remappings=[('/cmd_vel', '/cmd_vel')],
    )

    return LaunchDescription([
        joy_node,
        teleop_node,
    ])