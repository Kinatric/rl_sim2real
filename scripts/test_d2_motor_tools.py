"""Offline port regression tests: fake motors/sysfs/processes and temporary locks only."""
import contextlib
import copy
import io
import json
import os
from pathlib import Path
import signal
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import d2_motor_tools_common as common
import set_d2_can_ids as ids
import set_rs06_zero as zero
import set_d2_fl_zero as fl
import set_d2_fr_zero as fr
import set_d2_rear_zero as rear
from test_rs06_zero import Clock, FakeBus
from test_d2_can_ids import MemoryAudit


class MappingTests(unittest.TestCase):
    def test_fixed_legs_follow_target_configuration(self):
        self.assertEqual(fr.TARGETS, (('can0', 1), ('can0', 2), ('can0', 3)))
        self.assertEqual(fl.TARGETS, (('can1', 1), ('can1', 2), ('can1', 3)))
        self.assertEqual(rear.TARGETS, tuple((b, i) for b in ('can2', 'can3') for i in (1, 2, 3)))
        self.assertEqual(ids.BUSES, ('can0', 'can1', 'can2', 'can3'))

    def test_all_zero_entrypoints_dry_run_without_any_hardware_or_logs(self):
        for targets in (None, fl.TARGETS, fr.TARGETS, rear.TARGETS):
            with self.subTest(targets=targets), \
                    patch.object(zero, 'CANBus', side_effect=AssertionError('CAN')), \
                    patch.object(zero, 'Audit', side_effect=AssertionError('log')), \
                    patch.object(zero, 'inspect_adapter', side_effect=AssertionError('sysfs')), \
                    patch.object(zero, 'acquire_can_locks', side_effect=AssertionError('locks')), \
                    patch.object(zero, 'privileged', side_effect=AssertionError('network')), \
                    contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(zero.main(['--dry-run', '--apply', '--bring-up'], fixed_targets=targets), 0)
                self.assertNotIn('can4', output.getvalue())

    def test_leg_interface_override_and_old_board_interface_rejected(self):
        with contextlib.redirect_stderr(io.StringIO()):
            for args, targets in ((['--interfaces', 'can0', '--dry-run'], fl.TARGETS),
                                  (['--interfaces', 'can4', '--dry-run'], None),
                                  (['--interfaces', 'can0', 'can0', '--dry-run'], None)):
                with self.subTest(args=args), self.assertRaises(SystemExit):
                    zero.main(args, fixed_targets=targets)

    def test_each_leg_zeros_only_selected_motors_once(self):
        for targets in (fl.TARGETS, fr.TARGETS, rear.TARGETS):
            with self.subTest(targets=targets), tempfile.TemporaryDirectory() as directory, \
                    patch.object(zero, 'time', Clock()), contextlib.redirect_stdout(io.StringIO()):
                audit = zero.Audit(Path(directory) / 'run')
                try:
                    bus = FakeBus(audit)
                    bus.motors = {k: v for k, v in bus.motors.items() if k in targets}
                    engine = zero.Zero12(bus, sorted({b for b, _ in targets}), 0, audit, targets)
                    motors = engine.discover()
                    audit.report['motors'] = [dict(**zero.asdict(m), status='identified') for m in motors]
                    engine.apply()
                    engine.cleanup()
                    self.assertEqual({(b, i) for b, typ, i, _ in bus.sent if typ == 6}, set(targets))
                    self.assertTrue(all(m['zeros'] == 1 and m['mode'] == 0 for m in bus.motors.values()))
                    self.assertTrue(audit.report['final_stop_confirmed'])
                finally:
                    audit.close()

    def test_wrong_leg_targets_never_send_zero(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(zero, 'time', Clock()):
            audit = zero.Audit(Path(directory) / 'run')
            try:
                bus = FakeBus(audit)
                bus.motors = {k: v for k, v in bus.motors.items() if k in fr.TARGETS}
                engine = zero.Zero12(bus, ['can0'], 0, audit, fl.TARGETS)
                with self.assertRaisesRegex(RuntimeError, 'fixed leg targets'):
                    engine.discover()
                self.assertFalse(any(typ == 6 for _, typ, _, _ in bus.sent))
            finally:
                audit.close()


class ProcessTests(unittest.TestCase):
    def test_controllers_and_python_script_tokens_block_both_tools(self):
        self.assertIs(zero.assert_no_controller, ids.assert_no_controller)
        for command in (['/opt/bin/rl_real_d2'], ['/opt/bin/rl_real_d2_stand'],
                        ['/opt/bin/rl_real_bridge', '--robot', 'd2'],
                        ['/usr/bin/python3', '/project/scripts/set_d2_fl_zero.py'],
                        ['/usr/bin/python3', '-B', '/project/scripts/set_d2_can_ids.py']):
            with self.subTest(command=command), tempfile.TemporaryDirectory() as directory:
                proc = Path(directory)
                entry = proc / str(os.getpid() + 10000)
                entry.mkdir()
                (entry / 'cmdline').write_bytes(b'\0'.join(os.fsencode(a) for a in command))
                with self.assertRaisesRegex(RuntimeError, 'PID='):
                    common.assert_no_controller(proc)

    def test_own_process_and_shell_text_are_not_false_positives(self):
        with tempfile.TemporaryDirectory() as directory:
            proc = Path(directory)
            for pid, args in ((os.getpid(), b'python3\0set_rs06_zero.py'),
                              (os.getpid() + 10000, b'bash\0-c\0cat rl_real_d2_stand')):
                entry = proc / str(pid)
                entry.mkdir()
                (entry / 'cmdline').write_bytes(args)
            common.assert_no_controller(proc)


@unittest.skipUnless(sys.platform == 'linux', 'Linux symlinks and file locks')
class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.usb = self.root / 'devices/usb1/1-1'
        self.device = self.usb / '1-1:1.0'
        self.device.mkdir(parents=True)
        (self.usb / 'idVendor').write_text('34b7\n')
        (self.usb / 'idProduct').write_text('5321\n')
        self.driver = self.root / 'bus/usb/drivers/gs_usb'
        self.driver.mkdir(parents=True)
        (self.device / 'driver').symlink_to(self.driver, target_is_directory=True)
        for name in common.BUSES:
            net = self.root / 'class/net' / name
            net.mkdir(parents=True)
            (net / 'device').symlink_to(self.device, target_is_directory=True)

    def test_supported_adapter_and_front_right_can0(self):
        found = common.inspect_adapter(['can0'], self.root)
        self.assertEqual(found['usb_id'], '34b7:5321')
        self.assertEqual(found['selected_interfaces'], ['can0'])

    def test_wrong_driver_or_usb_identity_rejected(self):
        old = self.driver.with_name('kcan')
        old.mkdir()
        (self.device / 'driver').unlink()
        (self.device / 'driver').symlink_to(old, target_is_directory=True)
        with self.assertRaisesRegex(RuntimeError, 'gs_usb'):
            common.inspect_adapter(common.BUSES, self.root)
        (self.device / 'driver').unlink()
        (self.device / 'driver').symlink_to(self.driver, target_is_directory=True)
        (self.usb / 'idProduct').write_text('0000')
        with self.assertRaisesRegex(RuntimeError, '34b7:5321'):
            common.inspect_adapter(common.BUSES, self.root)

    def test_mixed_usb_devices_rejected(self):
        other = self.usb.with_name('1-2')
        other_device = other / '1-2:1.0'
        other_device.mkdir(parents=True)
        (other / 'idVendor').write_text('34b7')
        (other / 'idProduct').write_text('5321')
        (other_device / 'driver').symlink_to(self.driver, target_is_directory=True)
        interface = self.root / 'class/net/can3/device'
        interface.unlink()
        interface.symlink_to(other_device, target_is_directory=True)
        with self.assertRaisesRegex(RuntimeError, 'same USB adapter'):
            common.inspect_adapter(common.BUSES, self.root)

    def test_missing_and_extra_channels_rejected(self):
        interface = self.root / 'class/net/can3/device'
        interface.unlink()
        with self.assertRaisesRegex(RuntimeError, 'unavailable'):
            common.inspect_adapter(common.BUSES, self.root)
        interface.symlink_to(self.device, target_is_directory=True)
        extra = self.root / 'class/net/can4'
        extra.mkdir()
        (extra / 'device').symlink_to(self.device, target_is_directory=True)
        with self.assertRaisesRegex(RuntimeError, 'exactly can0..can3'):
            common.inspect_adapter(common.BUSES, self.root)


@unittest.skipUnless(sys.platform == 'linux', 'Linux lock and CLI lifecycle')
class LockAndCleanupTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(patch.object(common, 'CONTROLLER_LOCK_DIR', self.root))
        self.stack.enter_context(patch.object(common, 'lock_directories', return_value=[self.root / 'runtime', self.root / 'fallback']))

    def test_controller_lock_blocks_both_tools_before_any_interface_access(self):
        import fcntl
        with (self.root / 'd2-can-can3.lock').open('a+') as owner:
            fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
            for tool in (ids, zero):
                with self.subTest(tool=tool.__name__), \
                        patch.object(tool, 'assert_no_controller'), \
                        patch.object(tool, 'inspect_adapter') as inspect, \
                        patch.object(tool, 'link_state') as link, \
                        patch.object(tool, 'privileged') as ip, \
                        patch.object(tool, 'CANBus') as bus:
                    if tool is ids:
                        hardware = ids.Hardware(MemoryAudit())
                        with self.assertRaisesRegex(RuntimeError, 'CAN lock'):
                            hardware.prepare()
                        hardware.close()
                    else:
                        with patch.object(zero.os, 'geteuid', return_value=1000), \
                                contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                            self.assertEqual(zero.main(['--apply', '--bring-up', '--output', str(self.root / 'blocked')],
                                                      fixed_targets=rear.TARGETS), 1)
                    inspect.assert_not_called()
                    link.assert_not_called()
                    ip.assert_not_called()
                    bus.assert_not_called()
            # Failed acquisition released earlier locks even when later can3 was busy.
            with (self.root / 'd2-can-can2.lock').open('a+') as check:
                fcntl.flock(check, fcntl.LOCK_EX | fcntl.LOCK_NB)

    def test_legacy_lock_in_another_runtime_directory_blocks_and_releases(self):
        import fcntl
        fallback = self.root / 'fallback'
        fallback.mkdir()
        with (fallback / 'rs06-can2.lock').open('a+') as owner:
            fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with self.assertRaisesRegex(RuntimeError, 'CAN lock'):
                common.acquire_can_locks(['can2', 'can3'])
        streams = common.acquire_can_locks(['can2', 'can3'])
        try:
            self.assertEqual(len(streams), 6)
        finally:
            for stream in streams:
                stream.close()

    def test_symlink_lock_rejected_without_modifying_target(self):
        target = self.root / 'unrelated'
        target.write_text('preserved')
        (self.root / 'd2-can-can0.lock').symlink_to(target)
        with self.assertRaises(OSError):
            common.acquire_can_locks(['can0'])
        self.assertEqual(target.read_text(), 'preserved')

    def test_zero_socket_close_failure_restores_network_locks_and_signals(self):
        states = {name: {'flags': [], 'mtu': 16, 'linkinfo': {'info_data': {
            'state': 'ERROR-ACTIVE', 'bittiming': {'bitrate': 1000000}}}} for name in ('can2', 'can3')}
        commands = []

        def configure(*args):
            commands.append(args)
            if args[-1] == 'up':
                states[args[3]]['flags'] = ['UP']
            elif args[-1] == 'down':
                states[args[3]]['flags'] = []

        bus = Mock()
        bus.close.side_effect = OSError('close failed')
        engine = Mock(started=False)
        engine.discover.return_value = []
        before = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        with patch.object(zero.os, 'geteuid', return_value=1000), \
                patch.object(zero, 'assert_no_controller'), patch.object(zero, 'inspect_adapter', return_value={}), \
                patch.object(zero, 'link_state', side_effect=lambda n: copy.deepcopy(states[n])), \
                patch.object(zero, 'privileged', side_effect=configure), \
                patch.object(zero, 'CANBus', return_value=bus), patch.object(zero, 'Zero12', return_value=engine), \
                contextlib.redirect_stdout(io.StringIO()):
            output = self.root / 'close-failure'
            self.assertEqual(zero.main(['--bring-up', '--output', str(output)], fixed_targets=rear.TARGETS), 1)
        report = json.loads((output / 'result.json').read_text())
        self.assertFalse(report['passed'])
        self.assertIn('close failed', report['network_errors'])
        self.assertEqual([x[3] for x in commands if x[-1] == 'down'], ['can2', 'can3'])
        self.assertEqual(before, {sig: signal.getsignal(sig) for sig in before})
        streams = common.acquire_can_locks(['can2', 'can3'])
        for stream in streams:
            stream.close()

    def test_zero_closes_other_sockets_after_one_close_fails(self):
        bus = zero.CANBus.__new__(zero.CANBus)
        bad, good = Mock(), Mock()
        bad.close.side_effect = OSError('close failed')
        bus.sockets = {'can2': bad, 'can3': good}
        with self.assertRaisesRegex(RuntimeError, 'close failed'):
            bus.close()
        good.close.assert_called_once()


if __name__ == '__main__':
    unittest.main(verbosity=2)
