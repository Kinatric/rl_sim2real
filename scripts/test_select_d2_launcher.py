#!/usr/bin/env python3
"""Offline Select/ownership checks; no physical gamepad, CAN or IMU is opened."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch, MagicMock, mock_open

import select_d2_launcher as boot


def event(kind, number, value, initial=False):
    return (0, value, kind | (boot.INITIAL if initial else 0), number)


def initialized(held=False):
    gate = boot.SelectGate(8, 11, 6)
    for i in range(8):
        assert gate.feed(event(boot.AXIS, i, -32767 if i in (2, 5) else 0, True)) is None
    for i in range(11):
        assert gate.feed(event(boot.BUTTON, i, int(held and i == 6), True)) is None
    return gate


class FakeChild:
    running = False
    stopping = False
    exited = False
    starts = 0
    stops = 0
    def start(self):
        self.starts += 1
        self.running = True
    def stop(self, reason, graceful=False):
        if self.running and not self.stopping:
            self.stops += 1
            self.stopping = True
    def tick(self):
        if self.exited:
            self.running = self.stopping = self.exited = False
            return True
        return False


class SelectChecks(unittest.TestCase):
    def test_missing_or_reconnected_device_keeps_alias_and_never_starts(self):
        for disconnected in (False, True):
            handlers, attempts = {}, []
            child = MagicMock(running=False)
            child.tick.return_value = False
            good = MagicMock(name='software joystick')
            good.read.side_effect = lambda: (handlers[signal.SIGTERM](signal.SIGTERM, None) or [])
            bad = MagicMock()
            bad.read.side_effect = OSError('disconnected')
            def open_pad(path):
                attempts.append(path)
                if len(attempts) == 1:
                    if disconnected:return bad
                    raise FileNotFoundError(path)
                return good
            ticks = iter(range(0, 100, 2))
            with patch('builtins.open', mock_open()), patch.object(boot.fcntl, 'flock'), \
                 patch.object(boot, 'enable_subreaper'), patch.object(boot, 'prepare_environment', return_value={}), \
                 patch.object(boot, 'ControlChild', return_value=child), patch.object(boot, 'Joystick', side_effect=open_pad), \
                 patch.object(boot.signal, 'signal', side_effect=lambda sig, fn: handlers.__setitem__(sig, fn)), \
                 patch.object(boot.time, 'monotonic', side_effect=lambda: next(ticks)), patch.object(boot.time, 'sleep'):
                boot.run()
            self.assertEqual(attempts, ['/dev/input/d2-gamepad'] * 2)
            child.start.assert_not_called()
            good.close.assert_called_once()

    def test_init_held_release_is_not_a_start(self):
        gate = initialized(True)
        self.assertIsNone(gate.feed(event(boot.BUTTON, 6, 0)))
        self.assertIsNone(gate.feed(event(boot.BUTTON, 6, 1)))
        self.assertEqual(gate.feed(event(boot.BUTTON, 6, 0)), 'start')

    def test_start_only_on_release_and_duplicate_values_ignored(self):
        gate = initialized()
        self.assertIsNone(gate.feed(event(boot.BUTTON, 6, 1)))
        self.assertIsNone(gate.feed(event(boot.BUTTON, 6, 1)))
        self.assertEqual(gate.feed(event(boot.BUTTON, 6, 0)), 'start')
        self.assertIsNone(gate.feed(event(boot.BUTTON, 6, 0)))

    def test_incomplete_initialization_cannot_start(self):
        gate = boot.SelectGate(8, 11, 6)
        self.assertIsNone(gate.feed(event(boot.BUTTON, 6, 1)))
        self.assertIsNone(gate.feed(event(boot.BUTTON, 6, 0)))

    def test_sticks_dpad_and_other_buttons_cancel_start(self):
        for kind, index, value in [(boot.AXIS, 0, 2000), (boot.AXIS, 1, -2000),
                                   (boot.AXIS, 3, 2000), (boot.AXIS, 6, 32767),
                                   (boot.AXIS, 7, -32767), (boot.BUTTON, 0, 1)]:
            gate = initialized()
            gate.feed(event(boot.BUTTON, 6, 1))
            gate.feed(event(kind, index, value))
            gate.feed(event(kind, index, 0))
            self.assertIsNone(gate.feed(event(boot.BUTTON, 6, 0)))

    def test_stop_is_immediate_even_with_stick_or_other_button_held(self):
        gate = initialized()
        gate.feed(event(boot.AXIS, 1, 32767), running=True)
        gate.feed(event(boot.BUTTON, 0, 1), running=True)
        self.assertEqual(gate.feed(event(boot.BUTTON, 6, 1), running=True), 'stop')
        self.assertIsNone(gate.feed(event(boot.BUTTON, 6, 1), running=True))

    def test_stopping_ignores_repeated_gestures(self):
        gate = initialized()
        for value in (1, 0, 1, 0):
            self.assertIsNone(gate.feed(event(boot.BUTTON, 6, value), running=True, stopping=True))

    def test_resync_initial_events_do_not_stop_active_control(self):
        gate = initialized()
        for i in range(8):
            self.assertIsNone(gate.feed(event(boot.AXIS, i, 0, True), running=True))
        for i in range(11):
            self.assertIsNone(gate.feed(event(boot.BUTTON, i, int(i == 6), True), running=True))
        self.assertIsNone(gate.feed(event(boot.BUTTON, 6, 0), running=True))
        self.assertEqual(gate.feed(event(boot.BUTTON, 6, 1), running=True), 'stop')

    def test_launcher_single_child_and_fresh_gesture_after_exit(self):
        gate, child = initialized(), FakeChild()
        launcher = boot.Launcher(child, check=lambda: None)
        for value in (1, 0):launcher.event(gate, event(boot.BUTTON, 6, value))
        self.assertEqual(child.starts, 1)
        launcher.event(gate, event(boot.BUTTON, 6, 1))
        self.assertEqual(child.stops, 1)
        child.exited = True
        launcher.event(gate, event(boot.BUTTON, 6, 0))
        self.assertEqual(child.starts, 1)
        for value in (1, 0):launcher.event(gate, event(boot.BUTTON, 6, value))
        self.assertEqual(child.starts, 2)

    def test_preflight_rejects_start_without_stopping_foreign_control(self):
        child, gate = FakeChild(), initialized()
        def busy():raise RuntimeError('CAN already owned')
        launcher = boot.Launcher(child, check=busy)
        for value in (1, 0):launcher.event(gate, event(boot.BUTTON, 6, value))
        self.assertEqual((child.starts, child.stops), (0, 0))

    def test_service_stop_during_preflight_prevents_spawn(self):
        stopped = [False]
        child, gate = FakeChild(), initialized()
        launcher = boot.Launcher(child, check=lambda: stopped.__setitem__(0, True), shutdown=lambda: stopped[0])
        for value in (1, 0):launcher.event(gate, event(boot.BUTTON, 6, value))
        self.assertEqual(child.starts, 0)

    def test_invalid_event_is_rejected(self):
        gate = initialized()
        for malformed in [event(3, 0, 0), event(boot.BUTTON, 20, 0), event(boot.BUTTON, 6, 2)]:
            with self.assertRaises(ValueError):gate.feed(malformed)

    def test_exact_production_command_and_explicit_simulation(self):
        real = boot.ros_command()
        self.assertIn('test:=true', real[-1])
        self.assertIn('sys_joystick_device:=/dev/input/d2-gamepad', real[-1])
        self.assertIn('source /opt/ros/jazzy/setup.bash', real[-1])
        simulated = boot.ros_command(simulation=True)
        self.assertIn('simulate:=true', simulated[-1])
        self.assertNotIn('test:=true', simulated[-1])

    def test_native_entry_keeps_ros_and_explicit_backend(self):
        real = boot.native_command(root=Path('/tmp/root with spaces'), device='/tmp/pad with spaces')
        self.assertEqual(real[0], '/tmp/root with spaces/install/lib/rl_sar/rl_real_bridge')
        self.assertIn('--ros', real)
        self.assertIn('--test', real)
        self.assertNotIn('--simulate', real)
        self.assertEqual(real[real.index('--joystick-device') + 1], '/tmp/pad with spaces')
        simulated = boot.native_command(simulation=True, extra=('--duration-s', '3'))
        self.assertEqual(simulated[simulated.index('--joystick-device') + 1], '/dev/input/d2-gamepad')
        self.assertIn('--simulate', simulated)
        self.assertNotIn('--test', simulated)
        self.assertEqual(simulated[-2:], ['--duration-s', '3'])

    def test_environment_is_prepared_once_with_native_launch_settings(self):
        data = b'PATH=/test/bin\0VALUE=line1\nline2=a\0OMP_NUM_THREADS=8\0D2_LAUNCH_EXIT_REPORT=old\0'
        with patch.object(boot.subprocess, 'check_output', return_value=data) as setup:
            env = boot.prepare_environment(Path('/tmp/root with spaces'))
        setup.assert_called_once()
        self.assertIn("'/tmp/root with spaces/install/setup.bash'", setup.call_args.args[0][-1])
        self.assertEqual(env['VALUE'], 'line1\nline2=a')
        self.assertEqual(env['OMP_NUM_THREADS'], '1')
        self.assertEqual(env['OPENBLAS_NUM_THREADS'], '1')
        self.assertEqual(env['D2_LAUNCH_TTY'], '0')
        self.assertNotIn('D2_LAUNCH_EXIT_REPORT', env)
        with patch.object(boot.subprocess, 'check_output', side_effect=subprocess.CalledProcessError(1, 'setup')):
            with self.assertRaises(subprocess.CalledProcessError):boot.prepare_environment()

    def test_native_exit_requires_fresh_successful_cleanup_report(self):
        with tempfile.TemporaryDirectory() as folder:
            child = boot.ControlChild(['/bin/true'], cwd=folder, report_dir=folder)
            child.start();child.process.wait();self.assertTrue(child.tick())
            self.assertEqual(child.last_exit_code, 1, 'Zero exit without native report is not clean')
            first = child.report_path
            first.write_text('exit_code=0\n[INFO] stopped=1 parameters_restored=1\n')
            child.start();child.process.wait();self.assertTrue(child.tick())
            self.assertNotEqual(first, child.report_path)
            self.assertEqual(child.last_exit_code, 1, 'Old success must not mask missing report')
            program = 'import os,pathlib; pathlib.Path(os.environ["D2_LAUNCH_EXIT_REPORT"]).write_text("exit_code=0\\n[INFO] stopped=1 parameters_restored=1\\n")'
            child.command = [sys.executable, '-c', program]
            child.start();child.process.wait();self.assertTrue(child.tick())
            self.assertEqual(child.last_exit_code, 0)
            child.command = ['/bin/false']
            child.start();child.process.wait()
            child.report_path.write_text('exit_code=0\n[INFO] stopped=1 parameters_restored=1\n')
            self.assertTrue(child.tick());self.assertEqual(child.last_exit_code, 1)

    def test_graceful_stop_does_not_claim_success_without_completed_lie(self):
        with tempfile.TemporaryDirectory() as folder:
            child = boot.ControlChild(report_dir=folder)
            child.report_path = Path(folder) / 'exit.txt'
            child.graceful_stop = True
            base = 'exit_code=0\nstopped=1 parameters_restored=1 '
            for phase in ('lie_complete', 'passive_no_lie', 'interrupted', 'startup_or_unused'):
                child.report_path.write_text(base + 'select_exit_phase=' + phase)
                self.assertEqual(child.check_exit_report(0), 0 if phase in ('lie_complete', 'passive_no_lie') else 1)

    def test_busy_locks_prevent_can_inspection(self):
        with patch.object(boot, 'assert_no_controller'), \
             patch.object(boot, 'acquire_can_locks', side_effect=RuntimeError('occupied')), \
             patch.object(boot, 'link_state') as link:
            with self.assertRaises(RuntimeError):boot.preflight()
            link.assert_not_called()

    def test_stop_signal_and_bounded_escalation_only_once(self):
        class Process:
            pid = 987654
            code = None
            def poll(self):return self.code
        clock, sent = [0.], []
        child = boot.ControlChild(clock=lambda: clock[0], signal_group=lambda g, s: sent.append((g, s)), track=False)
        child.process = Process()
        child.stop('Select');child.stop('repeat')
        clock[0] = 15;child.tick();child.tick()
        clock[0] = 20;child.tick();child.tick()
        self.assertEqual([s for _, s in sent], [signal.SIGINT, signal.SIGTERM, signal.SIGKILL])
        child.process.code = -9
        self.assertTrue(child.tick())
        self.assertFalse(child.running)

    def test_select_pipe_is_buffered_and_disconnect_overrides_graceful_exit(self):
        class Process:
            pid = 987654
            def poll(self):return None
        sent = []
        child = boot.ControlChild(signal_group=lambda g, s: sent.append(s), track=False)
        read_fd, child.stop_fd = os.pipe2(os.O_NONBLOCK)
        child.process = Process()
        try:
            child.stop('Select', graceful=True)
            child.stop('duplicate', graceful=True)
            self.assertEqual(os.read(read_fd, 16), b'L')
            self.assertEqual(sent, [])
            child.stop('joystick disconnected')
            child.stop('duplicate emergency')
            self.assertEqual(sent, [signal.SIGINT])
        finally:
            os.close(read_fd);os.close(child.stop_fd)

    def test_request_before_child_exec_is_not_lost(self):
        with tempfile.TemporaryDirectory() as folder:
            ready = Path(folder) / 'request'
            code = ('import os,time,pathlib,sys;time.sleep(.2);'
                    'pathlib.Path(sys.argv[1]).write_bytes(os.read(int(os.environ["D2_SELECT_STOP_FD"]),1))')
            child = boot.ControlChild([sys.executable, '-c', code, str(ready)], cwd=folder)
            child.start();child.stop('immediate Select', graceful=True)
            wait(lambda: child.tick())
            self.assertEqual(ready.read_bytes(), b'L')
            self.assertEqual(child.last_exit_code, 0)
            self.assertIsNone(child.stop_fd)

    def test_reused_root_pid_does_not_claim_foreign_descendants(self):
        class Process:
            pid = 987654
            returncode = 0
            def poll(self):return self.returncode
        child = boot.ControlChild()
        child.process, child.root_birth = Process(), 100
        table = {987654: (1, 987654, 200, 'S'), 987655: (987654, 987655, 201, 'S')}
        with patch.object(boot, 'process_table', return_value=table):
            self.assertEqual(child.descendants(), {})
            self.assertTrue(child.tick())

    def test_real_child_sigint_cleanup_preserves_unrelated_process(self):
        boot.enable_subreaper()
        unrelated = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'])
        with tempfile.TemporaryDirectory() as folder:
            ready = Path(folder) / 'ready'
            code = 'import signal,time,sys,pathlib; signal.signal(signal.SIGINT,lambda *a:sys.exit(0)); pathlib.Path(sys.argv[1]).touch(); time.sleep(30)'
            child = boot.ControlChild([sys.executable, '-c', code, str(ready)], cwd=folder)
            try:
                child.start()
                wait(lambda: ready.exists())
                child.stop('fixture Select')
                wait(lambda: child.tick())
                self.assertIsNone(unrelated.poll())
            finally:
                if child.running:child.stop('fixture cleanup');wait(lambda: child.tick())
                unrelated.terminate();unrelated.wait()

    def test_separately_grouped_orphan_is_stopped_and_reaped(self):
        boot.enable_subreaper()
        with tempfile.TemporaryDirectory() as folder:
            ready, pidfile = Path(folder) / 'leaf-ready', Path(folder) / 'leaf-pid'
            leaf = 'import signal,time,pathlib,sys; signal.signal(signal.SIGINT,signal.SIG_IGN); signal.signal(signal.SIGTERM,signal.SIG_IGN); pathlib.Path(sys.argv[1]).touch(); time.sleep(30)'
            parent = ('import subprocess,sys,pathlib,time; p=subprocess.Popen([sys.executable,"-c",sys.argv[1],sys.argv[2]],start_new_session=True); '
                      'pathlib.Path(sys.argv[3]).write_text(str(p.pid)); '
                      'time.sleep(.3); sys.exit(1)')
            clock = [0.]
            child = boot.ControlChild([sys.executable, '-c', parent, leaf, str(ready), str(pidfile)], cwd=folder, clock=lambda: clock[0])
            try:
                child.start();wait(lambda: ready.exists())
                wait(lambda: child.tick() is False and child.process.poll() is not None)
                self.assertTrue(child.running)
                clock[0] = 15;child.tick()
                clock[0] = 20;child.tick()
                wait(lambda: child.tick())
                with self.assertRaises(ProcessLookupError):os.kill(int(pidfile.read_text()), 0)
            finally:
                if child.running:
                    clock[0] = 100;child.stop('fixture cleanup');child.tick();wait(lambda: child.tick())


def wait(predicate, timeout=5):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():return
        time.sleep(.02)
    raise AssertionError('Fixture timeout')


if __name__ == '__main__':
    unittest.main(verbosity=2)
