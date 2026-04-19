import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    pkg         = get_package_share_directory('agribot')
    nav2_params = os.path.join(pkg, 'config', 'nav2', 'nav2_params.yaml')

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': True}],
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': True}],
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': True}],
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': True}],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart':    True,
            'node_names': [
                'amcl',
                'controller_server',
                'planner_server',
                'bt_navigator',
            ],
        }],
    )

    # ----------------------------------------------------------------
    # Publish initial pose 8s after launch — gives AMCL time to
    # activate before we send the pose. Retries every 2s for 5 times
    # in case the first publish is missed.
    # ----------------------------------------------------------------
    initial_pose_cmd = (
        "ros2 topic pub --times 5 --wait-matching-subscriptions "
        "/initialpose geometry_msgs/msg/PoseWithCovarianceStamped "
        "'{header: {frame_id: map}, "
        "pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, "
        "orientation: {w: 1.0}}, "
        "covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, "
        "0,0,0,0,0,0, 0,0,0,0,0,0, "
        "0,0,0,0,0,0, 0,0,0,0,0,0.07]}}' "
        "--rate 0.5"
    )

    set_initial_pose = TimerAction(
        period=8.0,
        actions=[
            ExecuteProcess(
                cmd=['bash', '-c', initial_pose_cmd],
                output='screen',
            )
        ]
    )

    return LaunchDescription([
        amcl,
        controller_server,
        planner_server,
        bt_navigator,
        lifecycle_manager,
        set_initial_pose,
    ])