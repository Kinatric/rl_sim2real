# SPDX-License-Identifier: GPL-3.0-or-later
"""Independent battery monitor; never launches the robot controller."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = str(Path(get_package_share_directory('yde_bms')) / 'config/rk3576.yaml')
    node = Node(package='yde_bms', executable='yde_bms_node', name='yde_bms_node',
                parameters=[LaunchConfiguration('config')], output='screen')

    def exited(event, context):
        if event.returncode != 0 and not context.is_shutdown:
            raise RuntimeError(f'Battery node exited with status {event.returncode}')
        return [EmitEvent(event=Shutdown(reason='Battery node stopped'))]

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config),
        RegisterEventHandler(OnProcessExit(target_action=node, on_exit=exited)), node,
    ])
