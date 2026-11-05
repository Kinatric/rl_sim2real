"""Start only the IMU; this launch never opens CAN interfaces."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    config = LaunchConfiguration('config').perform(context)
    overrides = {}
    for key, cast in [('port', str), ('baud', int), ('topic', str),
                      ('frame_id', str), ('publish_rate_hz', float),
                      ('data_timeout_ms', int)]:
        value = LaunchConfiguration(key).perform(context)
        if value:
            overrides[key] = cast(value)
    return [Node(package='atom_imu', executable='atom_imu_node',
                 name='atom_imu_node', output='screen', parameters=[config, overrides])]


def generate_launch_description():
    default_config = str(Path(get_package_share_directory('atom_imu')) / 'config' / 'rk3576.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config),
        *[DeclareLaunchArgument(key, default_value='') for key in
          ['port', 'baud', 'topic', 'frame_id', 'publish_rate_hz', 'data_timeout_ms']],
        OpaqueFunction(function=start),
    ])
