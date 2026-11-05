"""Shared D2 launch: one native control process, with its own ROS node and TTY."""
import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler, EmitEvent)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration


def start(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    enabled = lambda name: value(name) == 'true'
    if enabled('test') and enabled('simulate'):
        raise RuntimeError('test is real hardware; test and simulate cannot be combined')
    if enabled('simulate_rt') and not enabled('simulate'):
        raise RuntimeError('simulate_rt requires simulate:=true')
    duration = float(value('duration_s'))
    if not math.isfinite(duration) or duration < 0:
        raise RuntimeError('duration_s must be finite and nonnegative')
    if (value('events') or value('fault')) and not enabled('simulate'):
        raise RuntimeError('events and fault require simulate:=true')
    tty = False
    try:
        fd = os.open('/dev/tty', os.O_WRONLY | os.O_NOCTTY | os.O_CLOEXEC)
        tty = os.isatty(fd)
        os.close(fd)
    except OSError:
        pass
    if enabled('keyboard_enable') and not tty and not (enabled('check_config') or enabled('simulate')):
        raise RuntimeError('Keyboard requires a TTY: use SSH -t / tmux, or keyboard_enable:=false for joystick')
    command = [str(Path(get_package_prefix('rl_sar')) / 'lib/rl_sar/rl_real_bridge'),
               '--robot', 'd2', '--mode', value('mode'), '--ros',
               '--input', 'keyboard' if enabled('keyboard_enable') else 'joystick']
    if not enabled('keyboard_enable'):
        command += ['--headless', '--joystick-profile', value('joystick_profile')]
        if value('sys_joystick_device'):
            command += ['--joystick-device', value('sys_joystick_device')]
    for name in ('test', 'simulate', 'simulate_rt', 'check_config'):
        if enabled(name):
            command.append('--' + name.replace('_', '-'))
    for name in ('config', 'motion_config', 'mapping_config', 'policy_bundle',
                 'duration_s', 'events', 'fault'):
        if value(name):
            command += ['--' + name.replace('_', '-'), value(name)]
    if value('csv_output'):
        command += ['--output', value('csv_output')]
    report = Path(launch_config.log_dir) / 'd2-exit-report.txt'
    process = ExecuteProcess(
        cmd=command, name='rl_real_d2', output='log' if tty else 'screen',
        respawn=False, sigterm_timeout='10', sigkill_timeout='5',
        additional_env={'D2_LAUNCH_EXIT_REPORT': str(report), 'D2_LAUNCH_TTY': '1' if tty else '0',
                        'OMP_NUM_THREADS': '1', 'OPENBLAS_NUM_THREADS': '1'})

    def exited(event, context):
        detail = ''
        if report.exists():
            with report.open(errors='replace') as stream:
                detail = stream.read(32768).strip()
        if event.returncode != 0 or not detail.startswith('exit_code=0\n'):
            message = f'D2 exited ({event.returncode}). {detail or "Native cleanup report unavailable"}'
            raise RuntimeError(message)
        return [LogInfo(msg=detail), EmitEvent(event=Shutdown(reason='D2 native cleanup complete'))]

    return [RegisterEventHandler(OnProcessExit(target_action=process, on_exit=exited)), process]


def description(default_keyboard=True):
    booleans = [('keyboard_enable', default_keyboard), ('check_config', False),
                ('test', False), ('simulate', False), ('simulate_rt', False)]
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='rl', choices=['rl', 'stand']),
        *[DeclareLaunchArgument(name, default_value=str(default).lower(), choices=['true', 'false'])
          for name, default in booleans],
        DeclareLaunchArgument('joystick_profile', default_value='xbox', choices=['xbox', 'literadio4']),
        DeclareLaunchArgument('sys_joystick_device', default_value=''),
        DeclareLaunchArgument('duration_s', default_value='0'),
        *[DeclareLaunchArgument(name, default_value='') for name in
          ('config', 'motion_config', 'mapping_config', 'policy_bundle', 'csv_output', 'events', 'fault')],
        OpaqueFunction(function=start),
    ])
