"""Real navigation stack on simulated hardware (see gallery_sim.py)."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

HERE = Path(__file__).resolve().parent


def generate_launch_description():
    """Start the simulator plus everything that runs on the robot."""
    share = get_package_share_directory('shbat_pkg')
    maps = LaunchConfiguration('maps_directory')
    map_id = LaunchConfiguration('map_id')
    urdf = xacro.process_file(
        os.path.join(share, 'urdf', 'sahabat_robot.urdf.xacro')).toxml()

    def config(name):
        return os.path.join(share, 'config', name)

    return LaunchDescription([
        DeclareLaunchArgument('maps_directory'),
        DeclareLaunchArgument('map_id', default_value='gallerysq4'),
        DeclareLaunchArgument('x'),
        DeclareLaunchArgument('y'),
        DeclareLaunchArgument('yaw'),
        ExecuteProcess(output='screen', cmd=[
            'python3', str(HERE / 'gallery_sim.py'), '--ros-args',
            '-p', ['map_yaml:=', maps, '/', map_id, '.yaml'],
            '-p', ['x:=', LaunchConfiguration('x')],
            '-p', ['y:=', LaunchConfiguration('y')],
            '-p', ['yaw:=', LaunchConfiguration('yaw')],
        ]),
        Node(package='robot_state_publisher',
             executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='robot_localization', executable='ekf_node',
             name='ekf_filter_node', parameters=[config('ekf.yaml')],
             remappings=[('odometry/filtered', 'odom')]),
        Node(package='shbat_pkg', executable='scan_filter',
             name='scan_filter', parameters=[config('scan_filter.yaml')]),
        Node(package='shbat_pkg', executable='command_arbiter',
             name='command_arbiter', respawn=True, respawn_delay=2.0),
        Node(package='shbat_pkg', executable='operator_backend',
             name='operator_backend', respawn=True, respawn_delay=2.0,
             parameters=[{'maps_directory': maps}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, 'launch', 'slam_nav_launch.py')),
            launch_arguments={
                'mode': 'localization', 'use_hardware': 'false',
                'map_file': [maps, '/', map_id], 'maps_directory': maps,
                'map_id': map_id, 'use_rviz': 'false',
                'use_mapping_panel': 'false', 'use_lidar': 'false',
                'use_imu': 'false', 'joy_cmd_topic': 'cmd_vel_joy',
                'smoothed_cmd_topic': 'cmd_vel_nav_smoothed',
                'use_saved_initial_pose': 'true',
                'initial_pose_x': LaunchConfiguration('x'),
                'initial_pose_y': LaunchConfiguration('y'),
                'initial_pose_yaw': LaunchConfiguration('yaw'),
            }.items()),
    ])
