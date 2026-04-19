import os
import re
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    pkg      = get_package_share_directory('agribot')
    nav2_pkg = get_package_share_directory('nav2_bringup')

    xacro_file  = os.path.join(pkg, 'urdf', 'base.urdf.xacro')
    urdf_raw    = subprocess.check_output(['xacro', xacro_file]).decode()
    urdf_clean  = re.sub(r'<!--.*?-->', '', urdf_raw, flags=re.DOTALL)
    map_file    = os.path.join(pkg, 'maps', 'greenhouse.yaml')
    nav2_params = os.path.join(pkg, 'config', 'nav2', 'nav2_params.yaml')

    # ----------------------------------------------------------------
    # Gazebo
    # ----------------------------------------------------------------
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gazebo_ros'),
                'launch', 'gazebo.launch.py'
            )
        ),
        launch_arguments={
            'world':   os.path.join(pkg, 'worlds', 'greenhouse.world'),
            'verbose': 'false',
        }.items(),
    )

    # ----------------------------------------------------------------
    # Robot state publisher
    # ----------------------------------------------------------------
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': urdf_clean,
            'use_sim_time': True,
        }],
        output='screen',
    )

    # ----------------------------------------------------------------
    # Spawn robot
    # ----------------------------------------------------------------
    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'agribot',
            '-x', '0.0', '-y', '0.0', '-z', '0.0',
        ],
        output='screen',
    )

    # ----------------------------------------------------------------
    # ros2_control controller spawners
    # ----------------------------------------------------------------
    spawn_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster',
                   '--controller-manager', '/controller_manager'],
        output='screen',
    )
    spawn_arm = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller',
                   '--controller-manager', '/controller_manager'],
        output='screen',
    )
    spawn_gripper = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller',
                   '--controller-manager', '/controller_manager'],
        output='screen',
    )

    jsb_after_spawn   = RegisterEventHandler(
        OnProcessExit(target_action=spawn,
                      on_exit=[spawn_jsb]))
    arm_after_jsb     = RegisterEventHandler(
        OnProcessExit(target_action=spawn_jsb,
                      on_exit=[spawn_arm]))
    gripper_after_arm = RegisterEventHandler(
        OnProcessExit(target_action=spawn_arm,
                      on_exit=[spawn_gripper]))

    # ----------------------------------------------------------------
    # Point cloud → LaserScan
    # ----------------------------------------------------------------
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
    # Nav2
    # ----------------------------------------------------------------
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map':         map_file,
            'params_file': nav2_params,
            'use_sim_time': 'true',
        }.items(),
    )

    # ----------------------------------------------------------------
    # Auto initial pose — fires 8s after launch to give AMCL
    # time to start before we publish the pose
    # ----------------------------------------------------------------
    set_initial_pose = Node(
        package='agribot',
        executable='set_initial_pose',
        name='initial_pose_setter',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        gazebo,
        rsp,
        spawn,
        jsb_after_spawn,
        arm_after_jsb,
        gripper_after_arm,
        pc2scan,
        nav2,
        set_initial_pose,
    ])