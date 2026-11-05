#!/usr/bin/env python3
"""SA -> real native process -> HID mapping -> FSM -> cleanup, software only.

The ioctl fixture is restricted to a named FIFO and --simulate. No CAN, IMU,
physical transmitter, or live startup service is used by these cases.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import threading
import time
import yaml
import d2_literadio4 as radio
import select_d2_launcher as boot


def run_case(source, binaries, output, mode, scenario, policy_bundle=None):
    folder = output / (mode + '-' + scenario)
    folder.mkdir(parents=True)
    fifo = folder / 'hid'; os.mkfifo(fifo)
    fd = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)
    config_dir = source / 'src/d2_deploy/config'
    config = yaml.safe_load((config_dir / ('stand_simulation.yaml' if mode == 'stand' else 'rl31500_simulation.yaml')).read_text())
    config.update(simulation=True, commissioned=True, require_model_qualification=False)
    config['policy_contract'] = str((config_dir / config['policy_contract']).resolve())
    config.setdefault('battery_protection', {})['enabled'] = False
    # Replay the currently selected calf feedback setting without overriding it.
    profile = folder / 'simulation.yaml'; profile.write_text(yaml.safe_dump(config))
    console_path, csv_path = folder / 'console.log', folder / 'control.csv'
    console = console_path.open('w')
    env = dict(os.environ, LD_PRELOAD=str(binaries / 'libjoystick_fixture.so'),
               D2_TEST_JOYSTICK_FIFO=str(fifo), D2_TEST_LITERADIO4='1',
               OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', ROS_DOMAIN_ID='187')
    command = [str(binaries / ('rl_real_d2_stand' if mode == 'stand' else 'rl_real_d2')),
               '--simulate', '--config', str(profile), '--motion-config', str(config_dir / ('d2_mujoco.yaml' if scenario == 'timeout-prepare' else 'd2_motion_v1.yaml')),
               '--mapping-config', str(config_dir / 'd2_mapping.yaml'), '--input', 'joystick',
               '--joystick-profile', 'literadio4', '--joystick-device', str(fifo), '--headless',
               '--duration-s', '60', '--output', str(csv_path)]
    if mode == 'rl': command += ['--policy-bundle', str(policy_bundle or source / 'policy/d2_active')]
    if scenario == 'folded': command += ['--fault', 'folded_feedback_pose']
    if scenario == 'timeout-feedback': command += ['--fault', 'feedback_damping_persistent']
    if scenario == 'timeout-stop-failure': command += ['--fault', 'stop_unconfirmed']
    if scenario == 'fault-stop': command += ['--fault', 'invalid_command']
    child = boot.ControlChild(command, cwd=source, env=env, stdout=console, report_dir=folder / 'reports')
    launcher = boot.Launcher(child=child, check=lambda: None)
    gate = radio.StartGate()
    axes, buttons = [16384, 16384, 32767, 16393, 32767, 16384, 32767, 0], 0
    if scenario == 'startup-deflected':
        axes[0], axes[1], axes[5] = 0, 32767, 0
    stream = True
    feeder_stop = threading.Event()

    def feed_hid():
        # Model a physical transmitter independently of launcher process-tree
        # inspection and log assertions, as the production receiver does.
        while not feeder_stop.is_set():
            if stream:
                packet = radio.PACKET.pack(3, buttons, *axes, 0)
                try: os.write(fd, packet)
                except BlockingIOError: pass
            feeder_stop.wait(.005)

    feeder = threading.Thread(target=feed_hid, name='simulated-hid-transmitter')
    feeder.start()

    def text(): return console_path.read_text(errors='replace')

    def pump(seconds, predicate=None, require_running=False):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if stream:
                packet = radio.PACKET.pack(3, buttons, *axes, 0)
                launcher.event(gate, (time.monotonic(), radio.decode(packet)))
            elif child.tick(): gate.cancel()
            if predicate and predicate(): return
            if require_running and not child.running:
                raise AssertionError('Unexpected native exit: ' + text()[-5000:])
            time.sleep(.005)
        if predicate: raise AssertionError('Timeout: ' + text()[-5000:])

    def wait(marker, seconds=15):
        pump(seconds, lambda: marker in text(), require_running=True)

    try:
        pump(.15); assert not child.running, 'Boot with SA high launched control'
        axes[2] = 0; pump(.15)
        axes[2] = 32767; pump(.05)
        assert child.running, 'Fresh SA rising edge failed to start'
        if scenario == 'fault-stop':
            wait('Passive fault hold:')
            pump(.15)
            axes[2] = 0
            pump(3, lambda: not child.running)
            assert child.last_exit_code != 0, text()
            detail = child.report_path.read_text()
            assert 'stopped=1 parameters_restored=1' in detail, detail
            result = dict(case=folder.name, passed=True, fault_stop_seconds_under=3, stopped=True, parameters_restored=True, hardware_opened=False)
            (folder / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
            print(json.dumps(result), flush=True)
            return result
        if scenario == 'timeout-startup':
            stream = False
            pump(8, lambda: not child.running)
            assert child.last_exit_code != 0 and 'report timeout' in text(), text()
            assert 'Ready for SD:' not in text(), text()
            result = dict(case=folder.name, passed=True, startup_cancelled=True, hardware_opened=False)
            (folder / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
            print(json.dumps(result), flush=True)
            return result

        def timeout_exit(expected_phase='lie_complete'):
            nonlocal stream
            began = time.monotonic()
            stream = False
            if scenario in ('timeout-recover', 'timeout-pipe'):
                if scenario == 'timeout-pipe':
                    # Supervisor timeout may race ahead of the native reader.
                    child.stop('input_timeout', graceful=True)
                pump(radio.REPORT_TIMEOUT + .096)
                stream = True; pump(.03)
                stream = False; pump(radio.REPORT_TIMEOUT + .008)
                stream = True
            pump(20, lambda: not child.running)
            detail = child.report_path.read_text()
            stop_failed = scenario == 'timeout-stop-failure'
            assert child.last_exit_code == (1 if stop_failed or scenario == 'timeout-feedback' else 0), text()[-6000:] + detail
            assert 'controlled_exit_reason=input_timeout' in detail, detail
            assert 'controlled_exit_phase=' + expected_phase in detail, detail
            assert ('stopped=0 parameters_restored=0' if stop_failed else 'stopped=1 parameters_restored=1') in detail, detail
            if scenario == 'timeout-feedback':
                assert 'feedback safety' in text(), text()
            assert 'low_battery_latched=0' in detail, 'Timeout forged a battery latch'
            assert text().count('Input timeout exit:') == 1, text()
            rows = list(csv.DictReader(csv_path.open()))
            if scenario == 'timeout-rl':
                exiting = [r for r in rows if r.get('stop_reason') == 'input_timeout']
                assert exiting, 'Missing timeout telemetry'
                for axis in ('vx', 'vy', 'wz'):
                    assert max(float(r['requested_' + axis]) for r in rows) > 0, 'Movement pulse not exercised'
                    assert all(float(r['requested_' + axis]) == 0 for r in exiting), 'Timeout retained movement target'
            stream = True
            pump(.15)
            assert not child.running, 'Recovered high SA auto-started'
            result = dict(case=folder.name, passed=True, elapsed_s=time.monotonic()-began,
                          states=sorted({r['state'] for r in rows}), exit_code=child.last_exit_code,
                          stopped=not stop_failed, parameters_restored=not stop_failed, hardware_opened=False)
            (folder / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
            print(json.dumps(result), flush=True)
            return result

        wait('Ready for SD:')
        ready_observed = time.monotonic()
        if scenario == 'startup-deflected':
            pump(.25, require_running=True)
            assert 'to GetUp' not in text() and 'to RL' not in text(), text()
            axes[2] = 0
            pump(8, lambda: not child.running)
            assert child.last_exit_code == 0, text()
            detail = child.report_path.read_text()
            assert 'stopped=1 parameters_restored=1' in detail, detail
            rows = list(csv.DictReader(csv_path.open()))
            assert rows and {r['state'] for r in rows} == {'Passive'}
            assert all(float(r[prefix + axis]) == 0 for r in rows
                       for prefix in ('requested_', 'cmd_') for axis in ('vx','vy','wz'))
            result = dict(case=folder.name, passed=True, deflected_sticks_started=True,
                          remained_passive=True, movement_commands_zero=True,
                          stopped=True, parameters_restored=True, hardware_opened=False)
            (folder / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
            print(json.dumps(result), flush=True)
            return result
        if scenario == 'timeout-passive': return timeout_exit('passive_no_lie')
        # A chord during GetUp must be consumed, never deferred until Stand.
        axes[7] = 32767; pump(.1)
        if scenario == 'timeout-prepare': return timeout_exit()
        if scenario == 'timeout-rise':
            wait('to GetUp'); pump(.3, require_running=True); return timeout_exit()
        buttons = 3; pump(.1)
        wait('to Stand', 20)
        pump(.25, require_running=True)
        assert 'to Warmup' not in text(), 'Held premature chord entered policy'
        buttons = 0; pump(.15)
        if scenario == 'timeout-feedback':
            # Existing simulator injects stale joint feedback nine seconds after enable.
            # Start lowering shortly before that, without relaxing any health guard.
            pump(max(0, 7.0 - (time.monotonic() - ready_observed)), require_running=True)
            return timeout_exit('interrupted')
        if scenario in ('silence', 'timeout-recover', 'timeout-pipe', 'timeout-stop-failure'):
            return timeout_exit()
        if scenario == 'timeout-lowering':
            axes[7] = 0; wait('Stand to GetDown'); pump(.1)
            return timeout_exit()
        if scenario in ('timeout-rl', 'timeout-rl-neutral'):
            buttons = 2; pump(.04); buttons = 3; pump(.08); buttons = 0
            wait('Blend to RL'); pump(.2)
            if scenario == 'timeout-rl-neutral':
                return timeout_exit()
            axes[1], axes[5], axes[0] = 24575, 8192, 8192
            pump(.12, require_running=True)
            return timeout_exit()
        if mode == 'rl' and scenario != 'folded':
            buttons = 2; pump(.04); buttons = 3; pump(.08); buttons = 0
            wait('Blend to RL')
            # This backend has stationary body feedback and no foot contact
            # dynamics. Exercise a short input pulse, not sustained gait;
            # feedback-boundary behavior is covered by d2_rl31500_test.
            pump(.2)  # Retain the required neutral hold after entering RL.
            axes[1], axes[5], axes[0] = 24575, 8192, 8192
            pump(.12, require_running=True)
            axes[3] = 32767; pump(.1)
            wait('RL to Passive')
            # Neither a fresh SD edge nor a chord may override level damping.
            axes[7] = 0; pump(.04); axes[7] = 32767; buttons = 3; pump(.1)
            before = text().count('to GetUp')
            axes[3] = 16393; pump(.15)
            assert text().count('to GetUp') == before, 'Damping release restored stand'
            axes[2] = 0
            pump(8, lambda: not child.running)
            assert child.last_exit_code == 0, text()
        else:
            axes[7] = 0
            wait('Stand to GetDown')
            wait('GetDown to Passive', 20)
            axes[7] = 32767
            previous = text().count('to Stand')
            pump(20, lambda: text().count('to Stand') > previous, require_running=True)
            axes[2] = 0
            pump(20, lambda: not child.running)
            assert child.last_exit_code == 0, text()
        detail = child.report_path.read_text()
        assert 'stopped=1 parameters_restored=1' in detail, detail
        if mode == 'stand' and scenario == 'lifecycle':
            assert 'select_exit_phase=lie_complete' in detail, detail
        rows = list(csv.DictReader(csv_path.open()))
        states = {row['state'] for row in rows}
        assert {'Passive', 'GetUp', 'Stand'} <= states, states
        if mode == 'rl' and scenario != 'folded':
            assert {'Warmup', 'Blend', 'RL'} <= states, states
            for field, limit in [('vx', 2), ('vy', 1), ('wz', 2)]:
                values = [float(row['requested_' + field]) for row in rows if row['state'] == 'RL']
                assert max(values) > 0 and max(values) <= limit, (field, values)
        # Keep SA high after exit: no automatic restart or old edge replay.
        stream = True; axes[2] = 32767; pump(.15)
        assert not child.running, 'Exit/reconnect replayed a start'
        result = dict(case=folder.name, passed=True, states=sorted(states), exit_code=child.last_exit_code,
                      calf_feedback_checks=config.get('safety', {}).get('check_calf_feedback_limits', True),
                      stopped=True, parameters_restored=True, hardware_opened=False, evidence=str(folder))
        (folder / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result), flush=True)
        return result
    finally:
        child.stop('test finished')
        deadline = time.monotonic() + 25
        while child.running and time.monotonic() < deadline:
            child.tick(); time.sleep(.02)
        feeder_stop.set(); feeder.join()
        os.close(fd); console.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--bin-dir', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--case', action='append', help='Only run MODE-SCENARIO')
    p.add_argument('--policy-bundle', type=Path)
    args = p.parse_args()
    boot.enable_subreaper()
    run_root = args.output.resolve() / ('run-' + str(time.time_ns()))
    run_root.mkdir(parents=True)
    results = [run_case(args.source.resolve(), args.bin_dir.resolve(), run_root, mode, scenario, args.policy_bundle)
               for mode, scenario in [('stand', 'lifecycle'), ('rl', 'damping'), ('stand', 'silence'), ('rl', 'timeout-rl'), ('rl', 'timeout-rl-neutral'), ('rl', 'startup-deflected'), ('stand', 'timeout-startup'), ('stand', 'timeout-passive'), ('stand', 'timeout-prepare'), ('stand', 'timeout-rise'), ('stand', 'timeout-lowering'), ('stand', 'timeout-recover'), ('stand', 'timeout-pipe'), ('stand', 'timeout-stop-failure'), ('stand', 'timeout-feedback'), ('rl', 'folded'), ('rl', 'fault-stop')] if not args.case or mode + '-' + scenario in args.case]
    (args.output / 'results.json').write_text(json.dumps(results, indent=2) + '\n')


if __name__ == '__main__': main()
