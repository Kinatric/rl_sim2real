#!/usr/bin/env python3
"""ROS2/TTY acceptance. Every motion process is explicitly --simulate; no real CAN/IMU.

Run after sourcing /opt/ros/jazzy/setup.bash and the workspace install/setup.bash.
Uses an isolated ROS domain; creates no daemon, services or permanent device fixtures.
"""
import argparse
import csv
import fcntl
import json
import math
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import sys
import termios
import time


class TerminalProcess:
    def __init__(self, arguments, folder):
        assert 'simulate:=true' in arguments
        self.folder = folder
        folder.mkdir(parents=True)
        self.master, self.slave = pty.openpty()
        self.before = termios.tcgetattr(self.slave)
        self.resize(110)
        os.set_blocking(self.master, False)
        self.output = bytearray()
        launcher = ('import os,sys,fcntl,termios; fcntl.ioctl(0,termios.TIOCSCTTY,0); '
                    'os.execvpe(sys.argv[1],sys.argv[1:],os.environ)')
        self.process = subprocess.Popen([sys.executable, '-c', launcher, *arguments],
                                        stdin=self.slave, stdout=self.slave, stderr=self.slave,
                                        start_new_session=True)

    def resize(self, cols):
        fcntl.ioctl(self.master, termios.TIOCSWINSZ, struct.pack('HHHH', 30, cols, 0, 0))

    def read(self):
        try:
            for _ in range(16):
                part = os.read(self.master, 65536)
                if not part:
                    break
                self.output.extend(part)
        except (BlockingIOError, OSError):
            pass

    def key(self, text):
        os.write(self.master, text.encode())

    def close(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=3)
        self.read()
        self.restored = termios.tcgetattr(self.slave) == self.before
        os.close(self.master)
        os.close(self.slave)
        (self.folder / 'terminal.log').write_bytes(self.output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--domain', type=int, default=167)
    args = parser.parse_args()
    args.output_dir = args.output_dir.resolve()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['OMP_NUM_THREADS'] = os.environ['OPENBLAS_NUM_THREADS'] = '1'
    os.environ['TERM'] = 'xterm-256color'
    import rclpy
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from rcl_interfaces.msg import Log
    from sensor_msgs.msg import Imu, JointState

    rclpy.init()
    node = rclpy.create_node('d2_acceptance_observer')
    data = {'diag': {}, 'history': [], 'joint': [], 'imu': [], 'rosout': []}

    def diagnostic(message):
        for status in message.status:
            if 'rl_real_d2' in status.name:
                data['diag'] = {v.key: v.value for v in status.values}
                data['history'].append(dict(data['diag']))

    subscriptions = [
        node.create_subscription(DiagnosticArray, '/diagnostics', diagnostic, 10),
        node.create_subscription(JointState, '/joint_states', lambda m: data['joint'].append(m), qos_profile_sensor_data),
        node.create_subscription(Imu, '/imu/data', lambda m: data['imu'].append(m), qos_profile_sensor_data),
        node.create_subscription(Log, '/rosout', lambda m: data['rosout'].append(m.msg),
                                 QoSProfile(depth=1000, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
    ]
    publisher = node.create_publisher(Twist, '/cmd_vel', 1)
    target = [None]

    def publish():
        if target[0] is not None:
            message = Twist()
            message.linear.x = target[0]
            publisher.publish(message)

    timer = node.create_timer(.02, publish)
    active = [None]

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.01)
            if active[0]:
                active[0].read()

    def wait(predicate, timeout=8):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            pump(.02)
            if predicate():
                return
            if active[0] and active[0].process.poll() is not None:
                raise AssertionError('Controller exited: ' + active[0].output.decode(errors='replace'))
        raise AssertionError('Condition timeout; last diagnostic=' + repr(data['diag']))

    passed = []
    launch = ['ros2', 'launch', 'rl_sar', 'rl_real_d2.launch.py']
    folder = args.output_dir / 'keyboard_navigation'
    control_csv = folder / 'control.csv'
    process = TerminalProcess(launch + ['simulate:=true', 'simulate_rt:=true', 'duration_s:=45',
                                        'csv_output:=' + str(control_csv)], folder)
    active[0] = process
    try:
        wait(lambda: data['diag'].get('ready') == 'true', 12)
        assert data['diag']['fsm'] == 'Passive'
        target[0] = .3  # Receiving Twist must not stand up or enable navigation.
        pump(.5)
        assert data['diag']['fsm'] == 'Passive' and data['diag']['input_source'] == 'keyboard'
        process.key('0')
        wait(lambda: data['diag'].get('fsm') == 'Stand')
        pump(.4)
        assert data['diag']['fsm'] == 'Stand'
        process.key('1')
        wait(lambda: data['diag'].get('fsm') == 'RL')
        process.key('w')
        wait(lambda: data['diag'].get('requested_velocity', '').startswith('0.10/'))
        process.key('n')
        wait(lambda: data['diag'].get('input_source') == 'external' and
             data['diag'].get('requested_velocity', '').startswith('0.30/'))
        process.key('w')
        process.resize(30)
        pump(.3)
        process.resize(150)
        pump(1.0)
        assert data['diag']['requested_velocity'].startswith('0.30/')
        assert data['diag']['applied_velocity'].startswith('0.30/')
        target[0] = 3.0  # Saturate at the training limit, then test timeout from full speed.
        wait(lambda: data['diag'].get('requested_velocity', '').startswith('2.00/'))
        wait(lambda: data['diag'].get('applied_velocity', '').startswith('2.00/'))
        target[0] = None
        wait(lambda: data['diag'].get('navigation_timeout') == 'true')
        wait(lambda: data['diag'].get('fsm') == 'Stand', 12)
        target[0] = .2
        pump(.5)
        assert data['diag']['fsm'] == 'Stand' and data['diag']['input_source'] == 'external_timeout'
        process.key('n1')
        wait(lambda: data['diag'].get('fsm') == 'RL')
        wait(lambda: data['diag'].get('requested_velocity', '').startswith('0.20/'))
        process.key('n')
        wait(lambda: data['diag'].get('input_source') == 'keyboard')
        wait(lambda: data['diag'].get('requested_velocity', '').startswith('0.00/'))
        names = node.get_node_names()
        assert names.count('rl_real_d2') == 1, names
        topics = dict(node.get_topic_names_and_types())
        assert not any(k.startswith('/d2/keyboard') or k in ('/joy', '/d2/state') for k in topics), topics
        assert len(data['joint']) > 100 and len(data['imu']) > 100
        joint = data['joint'][-1]
        assert len(joint.name) == len(joint.position) == len(joint.velocity) == len(joint.effort) == 12
        assert all(math.isfinite(x) for x in joint.position + joint.velocity + joint.effort)
        imu = data['imu'][-1]
        assert imu.header.frame_id == 'base_link' and imu.linear_acceleration_covariance[0] == -1
        assert any('Switch from' in text for text in data['rosout']), data['rosout']
        assert any('/cmd_vel timeout' in text for text in data['rosout'])
        process.key('\x03')
        wait(lambda: process.process.poll() is not None)
    finally:
        process.close()
        active[0] = None
        target[0] = None
    assert process.process.returncode == 0 and process.restored, (process.process.returncode, process.restored)
    text = process.output.decode(errors='replace')
    assert 'stopped=1 parameters_restored=1' in text and '\x1b[' in text
    rows = list(csv.DictReader(control_csv.open()))
    assert {'Prepare', 'GetUp', 'Stand', 'Warmup', 'Blend', 'RL', 'ReturnStand'} <= {r['state'] for r in rows}
    assert max(float(r['cmd_vx']) for r in rows) >= 1.99
    assert all(abs(float(r['requested_vx'])) <= 2.000001 for r in rows)
    assert any(abs(float(r['FL_hip_joint_q']) - float(r['FL_hip_joint_sent_target'])) > .001 for r in rows)
    (folder / 'diagnostics.json').write_text(json.dumps(data['history'], indent=2))
    passed.append('keyboard_navigation_tty_feedback_rosout_cleanup')
    print('PASS', passed[-1], flush=True)

    pump(.3)
    data['diag'] = {}
    imu_count = len(data['imu'])
    folder = args.output_dir / 'stand_plain'
    folder.mkdir()
    with (folder / 'console.log').open('w') as output:
        process_plain = subprocess.Popen(launch + ['mode:=stand', 'simulate:=true', 'simulate_rt:=true',
                                                   'duration_s:=5', 'events:=1.2:0'],
                                          stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT)
        end = time.monotonic() + 15
        while process_plain.poll() is None and time.monotonic() < end:
            pump(.05)
        if process_plain.poll() is None:
            process_plain.terminate()
        assert process_plain.wait(timeout=10) == 0
    plain = (folder / 'console.log').read_text()
    assert '\x1b[' not in plain and 'stopped=1 parameters_restored=1' in plain
    assert len(data['imu']) == imu_count, 'stand-only published invented IMU data'
    assert data['diag'].get('mode') == 'stand'
    passed.append('stand_no_imu_plain_output')
    print('PASS', passed[-1], flush=True)

    for name, arguments, succeeds in [
        ('config_check', ['test:=true', 'check_config:=true'], True),
        ('incomplete_config', ['check_config:=true'], False),
        ('imu_fault', ['simulate:=true', 'simulate_rt:=true', 'fault:=imu_stale', 'duration_s:=1'], False),
        ('conflicting_backend', ['test:=true', 'simulate:=true'], False),
    ]:
        assert 'check_config:=true' in arguments or 'simulate:=true' in arguments
        result = subprocess.run(launch + arguments, stdin=subprocess.DEVNULL, text=True,
                                capture_output=True, timeout=15)
        text = result.stdout + result.stderr
        (args.output_dir / (name + '.log')).write_text(text)
        assert (result.returncode == 0) == succeeds, (name, result.returncode, text)
        if name == 'imu_fault':
            assert 'fault cleanup stopped=1 parameters_restored=1' in text
        passed.append(name)
        print('PASS', name, flush=True)
    node.destroy_timer(timer)
    for subscription in subscriptions:
        node.destroy_subscription(subscription)
    node.destroy_node()
    rclpy.shutdown()
    (args.output_dir / 'result.json').write_text(json.dumps({'passed': passed, 'hardware_opened': False}, indent=2))


if __name__ == '__main__':
    main()
