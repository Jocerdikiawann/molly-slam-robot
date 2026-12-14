import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    def value(key):
        return LaunchConfiguration(key).perform(context)

    enabled = {key: value(key) == 'true' for key in ('hardware', 'lidar', 'camera')}
    ports = {}
    for key in ('hardware', 'lidar'):
        if enabled[key]:
            port = Path(value(key + '_port'))
            if not port.is_char_device():
                raise RuntimeError(f'Port {key} tidak ditemukan: {port}')
            if any(port.samefile(other) for other in ports.values()):
                raise RuntimeError('ESP32 dan LiDAR menunjuk perangkat yang sama')
            ports[key] = port

    description = Path(get_package_share_directory('robot_description'))
    actions = [IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(description / 'launch' / 'description.launch.py')))]

    if enabled['hardware']:
        config = Path(get_package_share_directory('robot_hardware')) / 'config' / 'robot.yaml'
        actions.append(Node(
            package='robot_hardware', executable='esp32_bridge_node',
            name='esp32_bridge_node', output='screen',
            parameters=[str(config), {'port': str(ports['hardware'])}]))

    if enabled['lidar']:
        directory = Path(get_package_prefix('rplidar_ros')) / 'lib' / 'rplidar_ros'
        driver = next((name for name in ('rplidar_node', 'rplidar_composition')
                       if os.access(directory / name, os.X_OK)), None)
        if not driver:
            raise RuntimeError(f'Driver RPLIDAR tidak ditemukan di {directory}')
        actions.append(Node(
            package='rplidar_ros', executable=driver, name='rplidar_node',
            output='screen', parameters=[{
                'channel_type': 'serial', 'serial_port': str(ports['lidar']),
                'serial_baudrate': 115200, 'frame_id': 'laser_frame',
                'inverted': False, 'angle_compensate': True}]))

    if enabled['camera']:
        lib = Path(value('camera_lib')).expanduser()
        if not (lib / 'libcamera.so.0.8').is_file():
            raise RuntimeError(f'libcamera 0.8 tidak ditemukan di {lib}. Coba camera:=false')
        paths = [str(lib), os.getenv('LD_LIBRARY_PATH', '')]
        actions.append(Node(
            package='camera_ros', executable='camera_node', name='camera',
            output='screen',
            additional_env={'LD_LIBRARY_PATH': os.pathsep.join(filter(None, paths))},
            parameters=[{'width': 640, 'height': 480, 'format': 'XRGB8888',
                         'frame_id': 'camera_optical_frame'}]))
    return actions


def generate_launch_description():
    options = [DeclareLaunchArgument(k, default_value='true', choices=['true', 'false'])
               for k in ('hardware', 'lidar', 'camera')]
    return LaunchDescription(options + [
        DeclareLaunchArgument('hardware_port', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('camera_lib', default_value='~/workspace/molly-camera/install/lib'),
        OpaqueFunction(function=start),
    ])
