from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def share(package):
    return Path(get_package_share_directory(package))


def source(package, filename):
    return PythonLaunchDescriptionSource(str(share(package) / 'launch' / filename))


def generate_launch_description():
    params = share('robot_slam') / 'config' / 'mapping.yaml'
    return LaunchDescription([
        # Default untuk robot yang sudah menjalankan robot_bringup.
        DeclareLaunchArgument('bringup', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('hardware_port', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        IncludeLaunchDescription(
            source('robot_bringup', 'robot.launch.py'),
            condition=IfCondition(LaunchConfiguration('bringup')),
            launch_arguments={
                'camera': 'false',
                'hardware_port': LaunchConfiguration('hardware_port'),
                'lidar_port': LaunchConfiguration('lidar_port'),
            }.items(),
        ),
        IncludeLaunchDescription(
            source('slam_toolbox', 'online_async_launch.py'),
            launch_arguments={
                'use_sim_time': 'false',
                'slam_params_file': str(params),
                'autostart': 'true',
                'use_lifecycle_manager': 'false',
            }.items(),
        ),
    ])
