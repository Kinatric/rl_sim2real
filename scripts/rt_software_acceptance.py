"""Offline 200/500 Hz and logging regression. Every launched controller is --simulate."""
import csv
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

root = Path(sys.argv[1]).resolve()
rt_options = sys.argv[2:]
assert rt_options in ([], ['--simulate-rt']), 'usage: rt_software_acceptance.py ROOT [--simulate-rt]'
out = root / 'log' / (('rt-software-profile-' if rt_options else 'rt-software-') + time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()))
out.mkdir(parents=True, exist_ok=False)
bridge = root / 'install/lib/rl_sar/rl_real_bridge'
records = []
for mode in ('stand', 'rl'):
    original = root / 'src/d2_deploy/config' / ('stand_simulation.yaml' if mode == 'stand' else 'rl31500_simulation.yaml')
    content = original.read_text().replace('command_hz: 200', 'command_hz: 500')
    content = re.sub(r'^policy_contract: (.+)$', lambda m: 'policy_contract: ' + str(original.parent / m[1]), content, flags=re.M)
    config = out / (mode + '-500.yaml')
    config.write_text(content)
    duration = 14 if mode == 'stand' else 18
    events = '1.2:0,8:9' if mode == 'stand' else '1.2:0,8:1,11:0,14:9'
    path = out / (mode + '-500.csv')
    args = [str(bridge), '--robot', 'd2', '--mode', mode, '--simulate', *rt_options, '--config', str(config), '--duration-s', str(duration), '--events', events, '--output', str(path)]
    assert '--simulate' in args and '--test' not in args
    process = subprocess.Popen(args, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, stdin=subprocess.DEVNULL)
    thread_evidence = None
    if rt_options:
        for _ in range(100):
            time.sleep(.05)
            if process.poll() is not None:
                break
            try:
                threads = []
                for task in sorted((Path('/proc') / str(process.pid) / 'task').iterdir()):
                    tid = int(task.name)
                    threads.append(dict(tid=tid, cpu=sorted(os.sched_getaffinity(tid)), scheduler=os.sched_getscheduler(tid), priority=os.sched_getparam(tid).sched_priority))
                status = (Path('/proc') / str(process.pid) / 'status').read_text()
                thread_evidence = dict(main_pid=process.pid, threads=threads, status=status)
                if any(thread['tid'] == process.pid and thread['scheduler'] == os.SCHED_FIFO for thread in threads):
                    break
            except ProcessLookupError:
                continue
            except FileNotFoundError:
                continue
        (out / (mode + '-threads.json')).write_text(json.dumps(thread_evidence, indent=2))
    stdout, stderr = process.communicate(timeout=45)
    run = subprocess.CompletedProcess(args, process.returncode, stdout, stderr)
    (out / (mode + '-500.log')).write_text(run.stdout + run.stderr)
    assert run.returncode == 0, (mode, run.returncode, out)
    if rt_options:
        assert thread_evidence, (mode, 'no live RT thread evidence', out)
        threads, status = thread_evidence['threads'], thread_evidence['status']
        main = next(thread for thread in threads if thread['tid'] == process.pid)
        assert main['cpu'] == [4] and main['scheduler'] == os.SCHED_FIFO and main['priority'] == 60, main
        assert int(re.search(r'^VmLck:\s+(\d+)', status, flags=re.M)[1]) > 0, status
        if mode == 'rl':
            assert any(thread['cpu'] == [5] and thread['scheduler'] == os.SCHED_OTHER and thread['priority'] == 0 for thread in threads), threads
    rows = list(csv.DictReader(path.open()))
    assert rows and all(int(r['motor_period_ns']) == 2_000_000 for r in rows)
    assert len(rows) > duration * 450, (mode, 'too many missing software cycles', len(rows))
    assert 'log_dropped=0' in run.stdout and 'stopped=1 parameters_restored=1' in run.stdout
    required = {'Prepare', 'GetUp', 'Stand', 'GetDown', 'Passive'} if mode == 'stand' else {'Stand', 'Warmup', 'Blend', 'RL', 'ReturnStand', 'GetDown'}
    assert required.issubset({row['state'] for row in rows}), (mode, 'incomplete normal flow', out)
    assert 'policy fault:' not in run.stdout and 'fatal:' not in run.stdout + run.stderr, (mode, out)
    result = dict(mode=mode, command_hz=500, rows=len(rows), max_wake_lateness_ns=max(int(r['wake_lateness_ns']) for r in rows))
    if mode == 'rl':
        active = [r for r in rows if r['state'] == 'RL' and not r['protection_reason']]
        assert active, '500Hz motor loop did not enter RL'
        span = float(active[-1]['time']) - float(active[0]['time'])
        sequence_delta = int(active[-1]['sequence']) - int(active[0]['sequence'])
        rate = sequence_delta / span
        assert 45 <= rate <= 55, ('policy rate changed with motor rate', rate)
        result['policy_hz_measured'] = rate
    records.append(result)

    # A failed log sink is an observable loss, never a controller STOP reason.
    args = [str(bridge), '--robot', 'd2', '--mode', mode, '--simulate', *rt_options, '--duration-s', '1', '--output', '/dev/null/no-such-directory/failed.csv']
    assert '--simulate' in args and '--test' not in args
    run = subprocess.run(args, text=True, capture_output=True, timeout=10, stdin=subprocess.DEVNULL)
    (out / (mode + '-log-failure.log')).write_text(run.stdout + run.stderr)
    assert run.returncode == 0 and 'log_ok=0' in run.stdout and 'stopped=1 parameters_restored=1' in run.stdout
    assert 'counting dropped rows, control continues' in run.stdout
    records.append(dict(mode=mode, failed_log_did_not_stop=True))

    # Skipping old slots must not hide an overlong computation in the current slot.
    args = [str(bridge), '--robot', 'd2', '--mode', mode, '--simulate', *rt_options, '--duration-s', '1', '--fault', 'slow_control']
    assert '--simulate' in args and '--test' not in args
    run = subprocess.run(args, text=True, capture_output=True, timeout=10, stdin=subprocess.DEVNULL)
    (out / (mode + '-slow-control.log')).write_text(run.stdout + run.stderr)
    assert run.returncode == 1 and 'execution missed 10 ms deadline' in run.stdout + run.stderr
    assert 'fault cleanup stopped=1 parameters_restored=1' in run.stdout + run.stderr
    records.append(dict(mode=mode, slow_control_stopped_before_transmit=True))

    args = [str(bridge), '--robot', 'd2', '--mode', mode, '--simulate', *rt_options, '--duration-s', '1', '--fault', 'stale_before_send']
    assert '--simulate' in args and '--test' not in args
    run = subprocess.run(args, text=True, capture_output=True, timeout=10, stdin=subprocess.DEVNULL)
    (out / (mode + '-stale-before-send.log')).write_text(run.stdout + run.stderr)
    assert run.returncode == 1 and 'feedback safety' in run.stdout + run.stderr
    assert 'fault cleanup stopped=1 parameters_restored=1' in run.stdout + run.stderr
    records.append(dict(mode=mode, aging_snapshot_stopped_before_transmit=True))

(out / 'summary.json').write_text(json.dumps(records, indent=2))
print(json.dumps(dict(evidence=str(out), results=records), indent=2))
