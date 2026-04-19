import os
import re
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    pkg = get_package_share_directory('agribot')

    # ----------------------------------------------------------------
    # URDF — xacro → strip comments → pass to RSP
    # ----------------------------------------------------------------
    xacro_file = os.path.join(pkg, 'urdf', 'base.urdf.xacro')
    urdf_raw   = subprocess.check_output(['xacro', xacro_file]).decode()
    urdf_clean = re.sub(r'<!--.*?-->', '', urdf_raw, flags=re.DOTALL)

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
            'world': os.path.join(pkg, 'worlds', 'greenhouse.world'),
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
    # Point cloud → LaserScan conversion
    # slam_toolbox needs a 2D /scan topic.
    # We slice a horizontal band out of the VLP-16 point cloud.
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
            'target_frame':    'lidar_link',
            'transform_tolerance': 0.01,
            'min_height':      -0.1,   # metres relative to lidar_link
            'max_height':       0.1,
            'angle_min':       -3.14159,
            'angle_max':        3.14159,
            'angle_increment':  0.01745,  # 1° steps
            'scan_time':        0.1,
            'range_min':        0.1,
            'range_max':        10.0,
            'use_inf':          True,
            'use_sim_time':     True,
        }],
        output='screen',
    )

    # ----------------------------------------------------------------
    # SLAM Toolbox — async mapping mode
    # ----------------------------------------------------------------
    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[
            os.path.join(pkg, 'config', 'slam', 'slam_toolbox_params.yaml'),
            {'use_sim_time': True},
        ],
        output='screen',
    )

    # ----------------------------------------------------------------
    # RViz — slam view preset
    # ----------------------------------------------------------------
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d',
            os.path.join(
                get_package_share_directory('slam_toolbox'),
                'config', 'slam_toolbox_default.rviz'
            )
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        gazebo,
        rsp,
        spawn,
        pc2scan,
        slam,
        rviz,
    ])