#!/usr/bin/env python3
"""Native stand-only Select pipe tests; RL dynamics use adaptive_lie_regression.

The model-free software backend has no gravity or feet and cannot qualify a
trained RL policy's measured stabilization. No gate thresholds are relaxed here.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import time
import yaml


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--bin-dir', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--motion-config', type=Path)
    args = p.parse_args()
    config = args.source / 'src/d2_deploy/config'
    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    for mode, phase in [('stand', 'Stand'), ('stand', 'descending'), ('stand', 'settling'), ('stand', 'unloading')]:
        name = mode + '-' + phase
        fixture = yaml.safe_load((config / ('rl31500_simulation.yaml' if mode == 'rl' else 'stand_simulation.yaml')).read_text())
        fixture.update(simulation=True, commissioned=True, require_model_qualification=False)
        fixture['input']['require_joystick'] = False
        fixture.setdefault('battery_protection', {})['enabled'] = False
        fixture['policy_contract'] = str((config / fixture['policy_contract']).resolve())
        profile = args.output / (name + '.yaml')
        profile.write_text(yaml.safe_dump(fixture))
        table, log, report = [args.output / (name + suffix) for suffix in ('.csv', '.log', '.exit')]
        read_fd, write_fd = os.pipe2(os.O_NONBLOCK | os.O_CLOEXEC)
        env = dict(os.environ, D2_SELECT_STOP_FD=str(read_fd), D2_LAUNCH_EXIT_REPORT=str(report),
                   OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
        events = '1.1:0' + (',5:1' if mode == 'rl' else '') + (',8:9' if phase in ('descending', 'settling', 'unloading') else '')
        cmd = [str(args.bin_dir / ('rl_real_d2' if mode == 'rl' else 'rl_real_d2_stand')),
               '--simulate', '--config', str(profile), '--motion-config', str(args.motion_config or config / 'd2_mujoco.yaml'),
               '--mapping-config', str(config / 'd2_mapping.yaml'), '--events', events, '--duration-s', '25', '--output', str(table)]
        if mode == 'rl':
            cmd += ['--policy-bundle', str(args.source / 'policy/d2_active')]
        trigger = ' to ' + phase if phase in ('Stand', 'RL') else 'Adaptive lie: ' + phase
        selected = False
        began = time.monotonic()
        with log.open('w') as stream:
            child = subprocess.Popen(cmd, env=env, pass_fds=(read_fd,), stdin=subprocess.PIPE, stdout=stream, stderr=stream)
            os.close(read_fd)
            try:
                while child.poll() is None and time.monotonic() - began < 28:
                    if not selected and trigger in log.read_text():
                        os.write(write_fd, b'L')
                        selected = True
                    time.sleep(.01)
                if child.poll() is None:
                    child.terminate()
                    child.wait(timeout=5)
                    raise AssertionError(name + ': timeout')
            finally:
                os.close(write_fd)
                if child.poll() is None:
                    child.kill()
                    child.wait()
                child.stdin.close()
        text = log.read_text()
        detail = report.read_text() if report.exists() else ''
        assert selected and child.returncode == 0, name + ': ' + text[-3000:]
        assert 'select_lie_completed=1' in detail, name + ': ' + detail
        assert text.count('Adaptive lie: descending') == 1, name + ': trajectory restarted'
        rows = list(csv.DictReader(table.open()))
        assert not any(row['state'] == 'ReturnStand' for row in rows), name
        results.append(dict(case=name, passed=True, seconds=time.monotonic() - began,
                            selected_during=phase, exit_code=child.returncode, hardware_opened=False))
        print(json.dumps(results[-1]), flush=True)
        (args.output / 'results.json').write_text(json.dumps(results, indent=2) + '\n')


if __name__ == '__main__':
    main()
