#!/usr/bin/env python3
"""No-TTY Select lifecycle, readiness and cleanup; software-only FIFO pad."""
import argparse
import csv
import json
import logging
import os
from pathlib import Path
import signal
import stat
import struct
import subprocess
import time

import select_d2_launcher as boot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--transport', choices=('native', 'legacy'), default='native')
    parser.add_argument('--mode', choices=('rl', 'stand'), default='rl')
    parser.add_argument('--stop-state', choices=('Startup', 'Passive', 'Prepare', 'GetUp', 'Stand', 'RL', 'GetDown'), default='Stand')
    parser.add_argument('--interrupt', action='store_true', help='Emergency SIGINT during Select lie-down')
    parser.add_argument('--expect-unstable-stop', action='store_true',
                        help='Negative software-only case: moving policy cannot settle; require protected rejection')
    parser.add_argument('--journal-output', action='store_true',
                        help='Inherit an actual systemd journal socket; run without systemd-run --pipe')
    args = parser.parse_args()
    if args.expect_unstable_stop and (args.stop_state != 'RL' or args.transport != 'native'):
        parser.error('--expect-unstable-stop requires native RL stop')
    invocation = os.environ.get('INVOCATION_ID')
    if args.journal_output and not invocation:
        parser.error('--journal-output requires a systemd service invocation')
    if args.journal_output and not stat.S_ISSOCK(os.fstat(1).st_mode):
        parser.error('--journal-output requires socket stdout, not --pipe or file redirection')
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    library, fifo = out / 'fixture.so', out / 'software-pad'
    subprocess.run(['g++', '-std=c++17', '-shared', '-fPIC', '-pthread',
                    str(boot.ROOT / 'src/d2_deploy/tests/gamepad_fixture.cpp'), '-ldl', '-o', str(library)], check=True)
    os.mkfifo(fifo)
    writer = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)
    env = boot.prepare_environment()
    env.update(LD_PRELOAD=str(library), D2_TEST_JOYSTICK_FIFO=str(fifo), ROS_DOMAIN_ID='178',
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
    boot.enable_subreaper()
    if args.transport == 'native':
        command = boot.native_command(device=str(fifo), simulation=True,
                                      extra=('--simulate-rt', '--duration-s', '30', '--output', str(out / 'control.csv')))
        command[command.index('--mode') + 1] = args.mode
        assert '--simulate' in command and '--test' not in command
    else:
        command = boot.ros_command(device=str(fifo), simulation=True,
                                   extra=('mode:=' + args.mode, 'simulate_rt:=true', 'duration_s:=30', 'csv_output:=' + str(out / 'control.csv')))
        assert 'simulate:=true' in command[-1] and 'test:=true' not in command[-1]
    console = None if args.journal_output else (out / 'console.log').open('w')
    child = boot.ControlChild(command, env=env, stdout=console,
                              report_dir=out / 'reports' if args.transport == 'native' else None)
    launcher = boot.Launcher(child, check=lambda: None)
    gate = boot.SelectGate(8, 11, 6)
    initial = []
    for i in range(11):initial.append((0, 0, boot.BUTTON | boot.INITIAL, i))
    for i in range(8):initial.append((0, -32767 if i in (2, 5) else 0, boot.AXIS | boot.INITIAL, i))
    for event in initial:launcher.event(gate, event)
    assert not child.running, 'Initial events launched control'
    os.write(writer, b''.join(boot.EVENT.pack(*event) for event in initial))
    launch_log = None
    owned = {}
    def text():
        if args.journal_output:
            return subprocess.check_output(['journalctl', '-q', '--no-pager', '-o', 'cat',
                                            '_SYSTEMD_INVOCATION_ID=' + invocation], text=True, timeout=5)
        return (out / 'console.log').read_text(errors='replace')
    def passive_csv_started():
        path = out / 'control.csv'
        if not path.exists():return False
        with path.open() as stream:
            reader = csv.DictReader(stream)
            return next(reader, {}).get('state') == 'Passive'
    try:
        launcher.event(gate, (0, 1, boot.BUTTON, 6))
        assert not child.running, 'Press alone launched control'
        started_at = time.monotonic()
        launcher.event(gate, (0, 0, boot.BUTTON, 6))
        assert child.running
        pid = child.process.pid
        if args.stop_state == 'Startup':
            assert args.transport == 'native'
            launcher.event(gate, (0, 1, boot.BUTTON, 6))
            launcher.event(gate, (0, 0, boot.BUTTON, 6))
            deadline = time.monotonic() + 8
            while child.running and time.monotonic() < deadline:
                child.tick();time.sleep(.02)
            assert not child.running, 'Startup cancellation timed out'
            detail = child.report_path.read_text()
            assert 'select_exit_requested=1' in detail and 'startup cancelled' in detail, detail
            assert 'select_lie_completed=0' in detail and child.last_exit_code == 1, detail
            assert not (out / 'control.csv').exists(), 'Cancellation reached motor loop'
            assert 'to Prepare' not in text() and 'to GetDown' not in text(), text()
            report = dict(stop_state='Startup', startup_cancelled=True, hardware_opened=False,
                          mode=args.mode, output='journal' if args.journal_output else 'file',
                          seconds=time.monotonic() - started_at, exit_code=child.last_exit_code)
            (out / 'result.json').write_text(json.dumps(report, indent=2))
            (out / 'launch.log').write_text(text())
            (out / 'd2-exit-report.txt').write_text(detail)
            print(json.dumps(report), flush=True)
            return
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            matches = list((Path.home() / '.ros/log').glob('*-' + str(pid) + '/launch.log'))
            if matches:launch_log = matches[-1]
            if child.tick():raise AssertionError('Software controller exited early: ' + text())
            if passive_csv_started():break
            time.sleep(.05)
        assert passive_csv_started(), text()
        passive_at = time.monotonic()
        assert '[INFO]   Ready for A:' not in text(), 'Readiness announced before settling'
        # An early A must not queue a future stand. It needs a new press after ready.
        os.write(writer, boot.EVENT.pack(0, 1, boot.BUTTON, 0) + boot.EVENT.pack(0, 0, boot.BUTTON, 0))
        deadline = time.monotonic() + 5
        while 'Ready for A: release A' not in text() and time.monotonic() < deadline:
            if child.tick():raise AssertionError('Exited before readiness: ' + text())
            time.sleep(.01)
        assert 'Ready for A: release A' in text(), text()
        ready_at = time.monotonic()
        assert 'Passive to Prepare' not in text(), 'Early A was replayed after startup'
        assert ready_at - passive_at >= .85, 'Ready message skipped 1 s settling'
        owned = {p: data[2] for p, data in child.descendants().items()}
        owned[pid] = child.root_birth
        native = None
        for process in owned:
            try:
                argv = (Path('/proc') / str(process) / 'cmdline').read_bytes().split(b'\0')
                if argv and Path(os.fsdecode(argv[0])).name == ('rl_real_d2' if args.mode == 'rl' else 'rl_real_d2_stand'):
                    native = process
                    assert b'--simulate' in argv and b'--test' not in argv
            except FileNotFoundError:
                pass
        assert native is not None, 'No live software native controller'
        assert os.sched_getscheduler(native) == os.SCHED_FIFO and os.sched_getparam(native).sched_priority == 60
        assert os.sched_getaffinity(native) == {4}
        def send(*events):
            os.write(writer, b''.join(boot.EVENT.pack(0, value, kind, number) for kind, number, value in events))
        def wait_for(marker, seconds=6):
            deadline = time.monotonic() + seconds
            while marker not in text() and time.monotonic() < deadline:
                if child.tick():raise AssertionError('Exited before ' + marker + ': ' + text())
                time.sleep(.02)
            assert marker in text(), text()
        if args.stop_state != 'Passive':
            send((boot.BUTTON, 0, 1), (boot.BUTTON, 0, 0))
            # Adaptive standing may skip preparation when already at its target.
            if args.stop_state == 'Prepare':wait_for('Passive to Prepare')
            if args.stop_state != 'Prepare':wait_for('to GetUp')
            if args.stop_state not in ('Prepare', 'GetUp'):wait_for('GetUp to Stand')
            if args.stop_state == 'RL':
                assert args.mode == 'rl'
                send((boot.BUTTON, 5, 1), (boot.AXIS, 7, -32767), (boot.AXIS, 7, 0), (boot.BUTTON, 5, 0))
                wait_for('Blend to RL')
                time.sleep(.4)  # manual neutral gate
                send((boot.AXIS, 1, -12000))
                time.sleep(.8)  # exercise braking from a nonzero command
            elif args.stop_state == 'GetDown':
                send((boot.BUTTON, 1, 1), (boot.BUTTON, 1, 0))
                wait_for('Stand to GetDown')
                time.sleep(1)
        stopped_at = time.monotonic()
        # Duplicate Select/release while stopping must not restart or interrupt.
        if args.transport == 'native':
            launcher.event(gate, (0, 1, boot.BUTTON, 6))
            launcher.event(gate, (0, 1, boot.BUTTON, 6))
            launcher.event(gate, (0, 0, boot.BUTTON, 6))
            if args.stop_state != 'Passive':
                wait_for('Select exit: motion inputs blocked')
                send((boot.BUTTON, 0, 1), (boot.BUTTON, 0, 0),
                     (boot.BUTTON, 2, 1), (boot.BUTTON, 2, 0), (boot.AXIS, 1, -20000))
                if args.expect_unstable_stop:
                    wait_for('Passive fault hold:', seconds=6)
                    assert 'Adaptive lie stabilization timeout' in text(), text()
                    after = text().split('Select exit: motion inputs blocked', 1)[1]
                    assert 'to GetDown' not in after and 'Adaptive lie: unloading' not in after, after
                    child.stop('verified unstable software feedback: manual stop')
                    deadline = time.monotonic() + 5
                    while child.running and time.monotonic() < deadline:
                        child.tick();time.sleep(.02)
                    assert not child.running and child.last_exit_code == 1, text()
                    detail=child.report_path.read_text()
                    assert 'fault cleanup stopped=1 parameters_restored=1' in detail, detail
                    assert 'select_lie_completed=0' in detail, detail
                    report=dict(expected_stability_rejection=True,hardware_opened=False,
                                select_lie_completed=False,manual_stop_confirmed=True,exit_code=1)
                    (out/'result.json').write_text(json.dumps(report,indent=2))
                    print(json.dumps(report),flush=True)
                    return
                if args.interrupt:
                    wait_for('to GetDown')
                    child.stop('software emergency interrupt')
        else:
            child.stop('legacy SIGINT baseline')
        deadline = time.monotonic() + 14
        while child.running and time.monotonic() < deadline:
            child.tick()
            time.sleep(.05)
        assert not child.running, 'Software control failed to stop'
        exit_report = (child.report_path if args.transport == 'native' else launch_log.parent / 'd2-exit-report.txt').read_text()
        assert exit_report.startswith('exit_code=0\n') and 'stopped=1 parameters_restored=1' in exit_report, exit_report
        assert '"stop_calls":' in exit_report, 'Expected software backend statistics'
        assert child.last_exit_code == 0, text()
        current = boot.process_table()
        assert all(p not in current or current[p][2] != birth for p, birth in owned.items()), 'Owned descendant remains'
        rows = list(csv.DictReader((out / 'control.csv').open()))
        states = list(dict.fromkeys(r['state'] for r in rows))
        assert rows and states[0] == 'Passive'
        if args.transport == 'native':
            assert 'select_exit_requested=1' in exit_report, exit_report
            if args.stop_state != 'Passive' and not args.interrupt:
                assert 'select_lie_completed=1' in exit_report, exit_report
                assert 'Select lie-down completed:' in text() and 'GetDown to Passive' in text(), text()
                assert 'Stand to Passive' not in text(), text()
                assert text().count('Passive to Prepare') <= 1, 'A restarted motion during exit'
                after = text().split('Select exit: motion inputs blocked', 1)[1]
                assert 'to GetUp' not in after and 'Navigation mode: ON' not in after
                assert time.monotonic() - stopped_at < 12, 'controlled exit exceeded deadline'
                if args.stop_state == 'RL':
                    assert 'RL to GetDown' in text() and 'RL to ReturnStand' not in text()
                    stopping_rows = [r for r in rows if r.get('stop_reason') == 'select_lie_exit']
                    assert any(float(r['cmd_vx']) > .01 for r in stopping_rows), 'braking not exercised'
                    assert all(float(r['requested_vx']) == 0 for r in stopping_rows), 'new velocity during exit'
            else:
                assert 'select_lie_completed=0' in exit_report
                if args.stop_state == 'Passive':assert states == ['Passive']
        assert all(r['state'] == 'Passive' for r in rows if float(r['time']) < 1.)
        assert all(int(r['motor_period_ns']) == 5_000_000 for r in rows)
        report = {'initial_events_no_start': True, 'first_release_starts': True,
                  'second_press_stops': True, 'cleanup_confirmed': True,
                  'remaining_owned_processes': 0, 'native_cpu': 4, 'native_fifo_priority': 60,
                  'states': states, 'stop_state': args.stop_state, 'emergency_interrupt': args.interrupt, 'stop_seconds': time.monotonic() - stopped_at, 'hardware_opened': False,
                  'transport': args.transport, 'mode': args.mode, 'early_A_ignored': True, 'fresh_A_accepted': args.stop_state != 'Passive',
                  'output': 'journal' if args.journal_output else 'file',
                  'passive_seconds': passive_at - started_at, 'ready_seconds': ready_at - started_at}
        (out / 'result.json').write_text(json.dumps(report, indent=2))
        (out / 'launch.log').write_text(text())
        (out / 'd2-exit-report.txt').write_text(exit_report)
        print(json.dumps(report), flush=True)
    finally:
        child.stop('software acceptance cleanup')
        deadline = time.monotonic() + 25
        while child.running and time.monotonic() < deadline:
            child.tick();time.sleep(.05)
        os.close(writer)
        if console is not None:console.close()


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(message)s')
    main()
