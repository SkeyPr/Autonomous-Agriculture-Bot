import os
import re
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg = get_package_share_directory('agribot')

    # ----------------------------------------------------------------
    # Launch arguments
    # ----------------------------------------------------------------
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(pkg, 'worlds', 'greenhouse.world'),
        description='Path to Gazebo world file',
    )

    # ----------------------------------------------------------------
    # URDF — run xacro, strip XML comments, store as string
    # Comments must be stripped before passing to robot_state_publisher
    # because the RCL argument parser chokes on <!-- --> in parameters.
    # ----------------------------------------------------------------
    xacro_file = os.path.join(pkg, 'urdf', 'base.urdf.xacro')
    urdf_raw = subprocess.check_output(
        ['xacro', xacro_file]
    ).decode('utf-8')
    urdf_clean = re.sub(r'<!--.*?-->', '', urdf_raw, flags=re.DOTALL)

    # ----------------------------------------------------------------
    # Gazebo Classic — launch the simulator
    # ----------------------------------------------------------------
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gazebo_ros'),
                'launch',
                'gazebo.launch.py',
            )
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'verbose': 'false',
        }.items(),
    )

    # ----------------------------------------------------------------
    # Robot State Publisher
    # Publishes TF from joint states + URDF kinematics.
    # ----------------------------------------------------------------
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': urdf_clean,
            'use_sim_time': True,
        }],
    )

    # ----------------------------------------------------------------
    # Spawn robot into Gazebo
    # Uses the URDF already on /robot_description from RSP.
    # Spawns at z=0.0 — base_footprint is ground level, the
    # base_footprint_joint lifts the chassis to ride height.
    # ----------------------------------------------------------------
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_entity',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'agribot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.0',
            '-R', '0.0',
            '-P', '0.0',
            '-Y', '0.0',
        ],
    )

    # ----------------------------------------------------------------
    # ros2_control — controller spawners
    # Spawned in sequence using OnProcessExit event handlers so each
    # one waits for the previous to finish before starting.
    # Order: joint_state_broadcaster → arm_controller → gripper_controller
    # ----------------------------------------------------------------
    spawn_jsb = Node(
        package='controller_manager',
        executable='spawner',
        name='spawner_joint_state_broadcaster',
        output='screen',
        arguments=['joint_state_broadcaster',
                   '--controller-manager', '/controller_manager'],
    )

    spawn_arm = Node(
        package='controller_manager',
        executable='spawner',
        name='spawner_arm_controller',
        output='screen',
        arguments=['arm_controller',
                   '--controller-manager', '/controller_manager'],
    )

    spawn_gripper = Node(
        package='controller_manager',
        executable='spawner',
        name='spawner_gripper_controller',
        output='screen',
        arguments=['gripper_controller',
                   '--controller-manager', '/controller_manager'],
    )

    # joint_state_broadcaster starts after robot is spawned
    jsb_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot,
            on_exit=[spawn_jsb],
        )
    )

    # arm_controller starts after joint_state_broadcaster is up
    arm_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_jsb,
            on_exit=[spawn_arm],
        )
    )

    # gripper_controller starts after arm_controller is up
    gripper_after_arm = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_arm,
            on_exit=[spawn_gripper],
        )
    )


    pc2scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        remappings=[
            ('cloud_in', '/lidar/points'),
            ('scan',     '/lidar/scan'),
        ],
        parameters=[{
            'target_frame':        'lidar_link',
            'transform_tolerance': 0.01,
            'min_height':          -0.1,
            'max_height':           0.1,
            'angle_min':           -3.14159,
            'angle_max':            3.14159,
            'angle_increment':      0.01745,
            'scan_time':            0.1,
            'range_min':            0.1,
            'range_max':            10.0,
            'use_inf':              True,
            'use_sim_time':         True,
        }],
        output='screen',
    )


    # ----------------------------------------------------------------
    # Assemble LaunchDescription
    # ----------------------------------------------------------------
    return LaunchDescription([
        world_arg,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        jsb_after_spawn,
        arm_after_jsb,
        gripper_after_arm,
        pc2scan,
    ])