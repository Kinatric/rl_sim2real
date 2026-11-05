#!/usr/bin/env python3
"""Selective fault-damping regression: software backend only, no CAN/IMU devices."""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    args.output_dir.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', ROS_DOMAIN_ID='169',
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    bridge = root / 'install/lib/rl_sar/rl_real_bridge'
    cases = ['recover', 'persistent', 'later_drop', 'hot', 'send_fail', 'interrupt']
    results = []
    for case in cases:
        path = args.output_dir / (case + '.csv')
        log = args.output_dir / (case + '.log')
        fault = 'feedback_damping_' + ('recover' if case == 'interrupt' else case)
        command = [str(bridge), '--robot', 'd2', '--mode', 'rl', '--simulate', '--simulate-rt',
                   '--ros', '--events', '1.1:0,5:1', '--duration-s', '18', '--fault', fault,
                   '--output', str(path)]
        assert '--simulate' in command and '--test' not in command
        with log.open('w') as output:
            process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=output,
                                       stderr=subprocess.STDOUT, env=env)
            signal_at = None
            try:
                deadline = time.monotonic() + 18
                while time.monotonic() < deadline and process.poll() is None:
                    if 'Passive fault hold: healthy motors only' in log.read_text():
                        hold = 6.5 if case in ('recover', 'persistent') else (.1 if case == 'interrupt' else .8)
                        time.sleep(hold)
                        assert process.poll() is None, (case, 'damping exited without operator request', log.read_text())
                        signal_at = time.monotonic()
                        process.send_signal(signal.SIGINT)
                        break
                    time.sleep(.02)
                assert signal_at is not None, (case, log.read_text())
                process.wait(timeout=10)
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    process.wait(timeout=10)
        text = log.read_text()
        assert process.returncode == 1, (case, text)
        assert 'fault cleanup stopped=1 parameters_restored=1' in text, (case, text)
        assert 'Switch from Blend to RL' in text, (case, 'did not exercise fault from RL')
        rows = list(csv.DictReader(path.open()))
        damping = [r for r in rows if r['state'] == 'Passive' and r['protection_reason'] and r['transmitted'] == '1']
        assert damping, (case, text)
        trigger = next(r for r in rows if 'feedback safety code 2' in r['protection_reason'])
        span = float(damping[-1]['time']) - float(trigger['time'])
        assert time.monotonic() - signal_at < 2, (case, 'slow signal cleanup')
        if case in ('recover', 'persistent'):
            assert span >= 6.3, (case, 'damping stopped at old deadline', span, text)
        elif case == 'interrupt':
            assert span < 1.5, (case, span)
        pair = (1 << 7) | (1 << 8)
        names = [k[:-2] for k in rows[0] if k.endswith('_joint_q')]
        previous_mask = 0x0fff
        for row in damping:
            mask = int(row['transmitted_mask'])
            assert not (mask & pair), (case, 'stale/recovered pair received damping')
            assert mask & ~previous_mask == 0, (case, 'excluded motor rejoined')
            previous_mask = mask
            for key in ('requested_vx', 'requested_vy', 'requested_wz', 'cmd_vx', 'cmd_vy', 'cmd_wz'):
                assert float(row[key]) == 0, (case, key)
            for i, name in enumerate(names):
                if mask & (1 << i):
                    assert float(row[name + '_sent_kp']) == 0
                    assert 0 <= float(row[name + '_sent_kd']) <= 3
                    assert 0 <= int(row[name + '_feedback_age_ns']) <= 20_000_000
        expected_last = 0x0fff & ~pair
        if case in ('later_drop', 'hot', 'send_fail'):
            expected_last &= ~1
        assert int(damping[-1]['transmitted_mask']) == expected_last, (case, damping[-1])
        first = next(i for i, r in enumerate(rows) if r['state'] == 'Passive' and r['protection_reason'])
        assert all(r['state'] == 'Passive' for r in rows[first:]), 'resumed normal motion after fault'
        results.append(dict(case=case, damping_seconds=span, final_mask=expected_last,
                            rows=len(damping), exit_code=process.returncode))
        print(json.dumps(results[-1]), flush=True)
    # Every runtime guard shares the same Passive exit, without needing ROS/IMU
    # for local damping. A total transmit failure must still end in STOP.
    guards = {'overtemperature': 1 << 2, 'motor_fault': 1 << 5, 'motor_mode': 1,
              'overspeed': 1, 'over_torque': 1, 'position_limit': 1, 'invalid_feedback': 1,
              'imu_stale': 0, 'imu_invalid': 0, 'bus_disconnect': 0, 'slow_control': 0,
              'invalid_command': 0, 'ros_worker_stop': 0, 'send_fail': 0x0fff}
    for fault, excluded in guards.items():
        path = args.output_dir / ('guard-' + fault + '.csv')
        command = [str(bridge), '--robot', 'd2', '--mode', 'rl', '--simulate', '--simulate-rt',
                   '--ros', '--duration-s', '1', '--fault', fault, '--output', str(path)]
        assert '--simulate' in command and '--test' not in command
        run = subprocess.run(command, stdin=subprocess.DEVNULL, capture_output=True,
                             text=True, env=env, timeout=10)
        text = run.stdout + run.stderr
        (args.output_dir / ('guard-' + fault + '.log')).write_text(text)
        assert run.returncode == 1 and 'Passive fault hold: healthy motors only' in text, (fault, text)
        assert 'fault cleanup stopped=1 parameters_restored=1' in text, (fault, text)
        rows = list(csv.DictReader(path.open()))
        active = [r for r in rows if r['protection_reason'] and r['transmitted'] == '1']
        if excluded == 0x0fff:
            assert not active, (fault, 'sent a command after total transmit failure')
        else:
            assert len(active) > 30, (fault, 'healthy motors lost damping', text)
            for row in active:
                assert row['state'] == 'Passive' and int(row['transmitted_mask']) == (0x0fff & ~excluded), (fault, row)
        results.append(dict(case=fault, passive_rows=len(active), exit_code=run.returncode))
        print(json.dumps(results[-1]), flush=True)
    (args.output_dir / 'summary.json').write_text(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
