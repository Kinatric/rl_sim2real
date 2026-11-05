#!/usr/bin/env python3
"""Software backends only, isolated localhost ROS domain; never publish on the robot domain."""
import argparse
import csv
import json
import os
from pathlib import Path
import resource
import signal
import subprocess
import tempfile
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--bin-dir', type=Path, required=True)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--motion-config', type=Path)
    parser.add_argument('--policy-bundle', type=Path)
    parser.add_argument('--case', action='append', help='Run only MODE-SCENARIO (repeatable)')
    args = parser.parse_args()
    # Explicitly refuse inherited production domain. The test process and both
    # child binaries get this private domain before importing/initialising ROS.
    os.environ.update(ROS_DOMAIN_ID='188', ROS_LOCALHOST_ONLY='1',
                      ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    import rclpy
    import yaml
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import BatteryState
    from diagnostic_msgs.msg import DiagnosticArray

    source = args.source.resolve()
    config_dir = source / 'src/d2_deploy/config'
    work = args.output or Path(tempfile.mkdtemp(prefix='d2-battery-test-'))
    work.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('battery_protection_fixture')
    publisher = node.create_publisher(BatteryState, '/battery/state', QoSProfile(
        depth=5, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE))
    observed = {'state': '', 'phase': '', 'latched': False, 'diagnostics': []}

    def receive(message):
        for status in message.status:
            values = {v.key: v.value for v in status.values}
            if status.name.endswith(': control'):
                observed['state'] = values.get('fsm', '')
            elif status.name.endswith(': battery protection'):
                observed['phase'] = values.get('phase', '')
                observed['latched'] = values.get('low_battery_latched') == 'true'
                level = status.level[0] if isinstance(status.level, bytes) else int(status.level)
                observed['diagnostics'].append((level, dict(values)))
    subscription = node.create_subscription(DiagnosticArray, '/diagnostics', receive, 10)
    results = []

    def run(mode, scenario):
        tag = mode + '-' + scenario
        observed.update(state='', phase='', latched=False, diagnostics=[])
        # Use the existing qualified simulation profiles. Hardware stand-test
        # feedback tolerances intentionally cannot be used outside --test.
        filename = 'rl31500_simulation.yaml' if mode == 'rl' else 'stand_simulation.yaml'
        config = yaml.safe_load((config_dir / filename).read_text())
        hardware_file = 'hardware_rl31500.yaml' if mode == 'rl' else 'hardware_stand_test.yaml'
        config['battery_protection'] = yaml.safe_load((config_dir / hardware_file).read_text())['battery_protection']
        config.update(simulation=True, commissioned=True, require_model_qualification=False)
        config['input']['require_joystick'] = False
        config['policy_contract'] = str((config_dir / config['policy_contract']).resolve())
        config['battery_protection'].update(enabled=True)
        if scenario == 'settle_failure':
            config['battery_protection'].update(joint_error_rad=1e-9, joint_speed_rad_s=1e-9)
        motion = yaml.safe_load((args.motion_config or config_dir / 'd2_mujoco.yaml').read_text())
        if scenario == 'settle_failure' and motion.get('lie_down', {}).get('mode') == 'adaptive_ruckig':
            motion['lie_down'].update(joint_error_rad=1e-9, joint_speed_rad_s=1e-9)
        deadline_failure = scenario == 'settle_failure' and motion.get('lie_down', {}).get('mode') == 'adaptive_ruckig_simple'
        if deadline_failure:
            # Simple mode completes from the commanded trajectory and unloading,
            # without the legacy settling gate. Make that trajectory exceed its
            # unchanged 12 s deadline in this software-only fixture instead.
            motion['lie_down']['max_velocity'] = [.001] * 12
        motion_path = work / (tag + '-motion.yaml')
        motion_path.write_text(yaml.safe_dump(motion, sort_keys=False))
        config_path = work / (tag + '.yaml')
        config_path.write_text(yaml.safe_dump(config, sort_keys=False))
        report_path, csv_path = work / (tag + '.exit'), work / (tag + '.csv')
        report_path.unlink(missing_ok=True)
        csv_path.unlink(missing_ok=True)
        duration = '16' if scenario == 'data_loss' else '23'
        events = '1.1:0' + (',5:1' if mode == 'rl' else '')
        if scenario == 'already_lying':
            events += ',5:9'
        if scenario == 'passive':
            events = '20:x'
        binary = args.bin_dir / ('rl_real_d2' if mode == 'rl' else 'rl_real_d2_stand')
        command = [str(binary), '--config', str(config_path), '--motion-config', str(motion_path),
                   '--mapping-config', str(config_dir / 'd2_mapping.yaml'), '--simulate',
                   '--ros', '--events', events, '--duration-s', duration, '--output', str(csv_path)]
        rt = config['real_time']
        cpus = os.sched_getaffinity(0)
        rt_limit = resource.getrlimit(resource.RLIMIT_RTPRIO)[0]
        realtime = {rt['motor_cpu'], rt['policy_cpu']}.issubset(cpus) and (rt_limit == resource.RLIM_INFINITY or rt_limit >= rt['motor_priority'])
        if realtime:
            # Use the board's existing CPU/FIFO setup with the software backend;
            # do not relax the real 20 ms observation or 10 ms motor watchdogs.
            command += ['--simulate-rt']
        if mode == 'rl':
            command += ['--policy-bundle', str(args.policy_bundle or source / 'policy/d2_active')]
        if scenario == 'stop_failure':
            command += ['--fault', 'stop_unconfirmed']
        if scenario == 'feedback_failure':
            command += ['--fault', 'feedback_damping_persistent']
        if scenario == 'startup_without_ros':
            command.remove('--ros')
        env = os.environ.copy()
        env['D2_LAUNCH_EXIT_REPORT'] = str(report_path)
        stop_pipe = os.pipe2(os.O_NONBLOCK | os.O_CLOEXEC) if scenario == 'timeout_collision' else None
        if stop_pipe: env['D2_SELECT_STOP_FD'] = str(stop_pipe[0])
        timeout_sent = False
        started = time.monotonic()
        active_since = None
        low_since = None
        hold_since = None
        sent_signal = False
        injected = False
        next_publish = 0
        with (work / (tag + '.log')).open('w') as log:
            child = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT,
                                     env=env, start_new_session=True, pass_fds=(stop_pipe[0],) if stop_pipe else ())
            try:
                while child.poll() is None:
                    rclpy.spin_once(node, timeout_sec=.01)
                    now = time.monotonic()
                    target_state = 'Passive' if scenario == 'passive' else 'GetDown' if scenario == 'already_lying' else 'RL' if mode == 'rl' else 'Stand'
                    if observed['state'] == target_state and active_since is None:
                        active_since = now
                        if mode == 'rl' and scenario == 'normal':
                            child.stdin.write(b'ww')
                            child.stdin.flush()
                    if observed['latched'] and not injected and scenario in ('normal', 'already_lying', 'stop_failure', 'timeout_collision'):
                        child.stdin.write(b'01Nw9')
                        child.stdin.flush()
                        injected = True
                    if now - started > 32:
                        raise AssertionError(tag + ': child timeout')
                    if observed['phase'] == 'fault_hold':
                        if hold_since is None:
                            hold_since = now
                        if now - hold_since > 1 and not sent_signal:
                            child.send_signal(signal.SIGINT)
                            sent_signal = True
                    if now >= next_publish:
                        next_publish = now + .5
                        soc = .5
                        if scenario == 'startup_low':
                            soc = .05
                        elif scenario == 'startup_missing':
                            continue
                        elif scenario == 'data_loss':
                            if active_since is not None and 1 < now - active_since < 6:
                                continue
                        elif active_since is not None and now - active_since > 1:
                            if low_since is None:
                                low_since = now
                            soc = .05 if now - low_since < 2 else .8
                        message = BatteryState()
                        message.header.stamp = node.get_clock().now().to_msg()
                        message.present = True
                        message.percentage = soc
                        publisher.publish(message)
                        if stop_pipe and low_since is not None and now - low_since >= .5 and not timeout_sent:
                            os.write(stop_pipe[1], b'TT')
                            timeout_sent = True
            finally:
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
                    try:
                        child.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        child.kill()
                        child.wait()
                child.stdin.close()
                if stop_pipe:
                    os.close(stop_pipe[0]); os.close(stop_pipe[1])
        text = (work / (tag + '.log')).read_text()
        assert report_path.exists(), tag + ': missing native cleanup report'
        report = report_path.read_text()
        rows = list(csv.DictReader(csv_path.open())) if csv_path.exists() else []
        if scenario == 'startup_without_ros':
            assert child.returncode != 0 and 'Battery protection requires --ros' in text and not rows, tag
        elif scenario.startswith('startup_'):
            assert child.returncode != 0 and 'Battery start gate rejected' in text, tag
            assert not rows, tag + ': startup denial sent commands'
        elif scenario == 'data_loss':
            assert child.returncode == 0 and 'low_battery_latched=0' in report, tag
            assert 'Battery data unavailable/stale' in text and 'Battery data recovered' in text, tag
            assert any(level == 3 for level, _ in observed['diagnostics']), tag
        elif scenario in ('settle_failure', 'feedback_failure'):
            assert hold_since is not None and sent_signal and child.returncode != 0, tag
            if deadline_failure:
                assert 'deadline' in text, tag + ': planned deadline failure not exercised'
            assert 'low_battery_latched=1' in report and 'lie_completed=0' in report, tag
            held = [r for r in rows if r['battery_phase'] == 'fault_hold']
            assert held, tag + ': missing fault hold rows'
            if mode == 'rl':
                assert all(float(r[j + '_sent_kp']) == 0 for r in held for j in
                           ('FL_hip_joint', 'FR_hip_joint', 'RL_hip_joint', 'RR_hip_joint')), tag
        elif scenario == 'passive':
            assert child.returncode == 0 and 'battery_phase=passive_exit_no_lie' in report, tag
            assert 'lie_completed=0' in report and all(r['state'] == 'Passive' for r in rows), tag
        else:
            assert child.returncode == (1 if scenario == 'stop_failure' else 0), tag + '\n' + text[-3000:]
            assert 'low_battery_latched=1' in report and 'lie_completed=1' in report, tag
            assert 'stopped=' + ('0' if scenario == 'stop_failure' else '1') in report, tag
            latched = [r for r in rows if r['battery_latched'] == '1']
            assert injected, tag + ': override input was not exercised'
            assert latched and any(r['state'] == 'GetDown' for r in latched), tag
            assert not any(r['state'] in ('GetUp', 'Prepare') for r in latched), tag
            if mode == 'rl' and scenario == 'normal':
                assert any(float(r['cmd_vx']) > 0 for r in latched), tag + ': braking was not exercised'
                assert all(float(r['requested_vx']) == 0 for r in latched), tag + ': new velocity escaped latch'
        if scenario == 'timeout_collision':
            assert timeout_sent and 'controlled_exit_reason=input_timeout' in report, report
            assert 'controlled_exit_phase=lie_complete' in report, report
            assert text.count('to GetDown') == 1, 'Concurrent timeout restarted lowering'
        result = dict(case=tag, passed=True, exit_code=child.returncode, seconds=round(time.monotonic()-started, 2),
                      samples=len(rows), realtime=realtime, log=str(work / (tag + '.log')))
        results.append(result)
        print(json.dumps(result), flush=True)
        # Drain final status from the old process before observing the next one.
        until = time.monotonic() + .3
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.02)

    try:
        for mode, scenario in [('stand', 'startup_low'), ('rl', 'startup_missing'), ('stand', 'startup_without_ros'),
                               ('stand', 'normal'), ('stand', 'timeout_collision'), ('rl', 'normal'), ('stand', 'data_loss'),
                               ('stand', 'passive'), ('stand', 'already_lying'),
                               ('stand', 'settle_failure'), ('rl', 'settle_failure'),
                               ('rl', 'feedback_failure'), ('stand', 'stop_failure')]:
            if not args.case or mode + '-' + scenario in args.case:
                run(mode, scenario)
    finally:
        (work / 'results.json').write_text(json.dumps(results, indent=2) + '\n')
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
    print('BATTERY_INTEGRATION_PASS; software backends only; no hardware acceptance claimed', flush=True)


if __name__ == '__main__':
    main()
