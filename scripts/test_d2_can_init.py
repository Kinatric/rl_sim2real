#!/usr/bin/env python3
"""Offline CAN startup checks: fake ip responses and real temporary flock files."""
import copy
import fcntl
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('d2_can_init', Path(__file__).with_name('d2_can_init.py'))
init = importlib.util.module_from_spec(spec)
spec.loader.exec_module(init)


class StartupChecks(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        root = Path(self.directory.name)
        self.net = root / 'net'
        self.locks = root / 'locks'
        self.net.mkdir()
        self.locks.mkdir()
        for bus in init.BUSES:
            (self.net / bus).mkdir()
        self.links = {bus: {'ifname': bus, 'flags': ['UP'], 'mtu': 16,
                           'linkinfo': {'info_kind': 'can', 'info_data': {
                               'bittiming': {'bitrate': 1_000_000}, 'restart_ms': 0,
                               'state': 'ERROR-ACTIVE', 'ctrlmode_supported': ['FD', 'LISTEN-ONLY']}}}
                      for bus in init.BUSES}
        self.calls = []
        for name, value in [('NET_DIR', self.net), ('LOCK_DIR', self.locks), ('run_ip', self.fake_ip)]:
            handle = patch.object(init, name, value)
            handle.start()
            self.addCleanup(handle.stop)

    def fake_ip(self, arguments, deadline):
        self.calls.append(arguments)
        if arguments[0] == '-j':
            return json.dumps(list(self.links.values()))
        self.assertEqual(arguments[:2], ['link', 'set'])
        link = self.links[arguments[2]]
        if arguments[3] == 'down':
            link['flags'] = []
        elif arguments[3] == 'up':
            link['flags'] = ['UP']
        else:
            self.assertEqual(arguments[3:], ['type', 'can', 'bitrate', '1000000',
                                            'fd', 'off', 'listen-only', 'off', 'restart-ms', '0'])
            link['mtu'] = 16
            link['linkinfo']['info_data'].update(bittiming={'bitrate': 1_000_000}, ctrlmode=[], restart_ms=0)
        return ''

    def writes(self):
        return [call for call in self.calls if call[0] != '-j']

    def test_already_ready_is_idempotent(self):
        before = copy.deepcopy(self.links)
        init.initialize()
        init.initialize()
        self.assertEqual(self.writes(), [])
        self.assertEqual(self.links, before)
        for bus in init.BUSES:
            self.assertEqual((self.locks / f'd2-can-{bus}.lock').stat().st_mode & 0o777, 0o600)

    def test_only_wrong_interface_is_changed(self):
        self.links['can2']['linkinfo']['info_data']['bittiming']['bitrate'] = 500_000
        init.initialize()
        self.assertEqual(len(self.writes()), 3)
        self.assertTrue(all(call[2] == 'can2' for call in self.writes()))
        self.assertTrue(all(init.configured(link) for link in self.links.values()))

    def test_fd_listen_only_and_restart_are_normalized(self):
        self.links['can0']['mtu'] = 72
        self.links['can0']['linkinfo']['info_data'].update(ctrlmode=['FD', 'LISTEN-ONLY'], restart_ms=100)
        init.initialize()
        self.assertEqual(len(self.writes()), 3)
        self.assertTrue(init.configured(self.links['can0']))

    def test_busy_backend_lock_prevents_all_ip_operations(self):
        descriptor = os.open(self.locks / 'd2-can-can1.lock', os.O_RDWR | os.O_CREAT, 0o600)
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with self.assertRaisesRegex(RuntimeError, 'can1: CAN is owned'):
                init.initialize()
            self.assertEqual(self.calls, [])
        finally:
            os.close(descriptor)
        # Locks taken before encountering the busy one must have been released.
        init.initialize()
        self.assertEqual(self.writes(), [])

    def test_missing_interface_times_out_without_ip_or_locks(self):
        (self.net / 'can3').rmdir()
        elapsed = [0]
        with patch.object(init.time, 'monotonic', lambda: elapsed[0]), \
             patch.object(init.time, 'sleep', lambda seconds: elapsed.__setitem__(0, elapsed[0] + seconds)):
            with self.assertRaisesRegex(RuntimeError, 'missing after 60 s: can3'):
                init.initialize()
        self.assertEqual(elapsed[0], 60)
        self.assertEqual(self.calls, [])
        self.assertEqual(list(self.locks.iterdir()), [])

    def test_non_can_interface_is_rejected_without_writes(self):
        del self.links['can1']
        with self.assertRaisesRegex(RuntimeError, 'can1: not a SocketCAN'):
            init.initialize()
        self.assertEqual(self.writes(), [])

    def test_configuration_failure_is_not_reported_as_success(self):
        self.links['can0']['flags'] = []
        with patch.object(init, 'run_ip', side_effect=RuntimeError('ip link set can0: driver failure')):
            with self.assertRaisesRegex(RuntimeError, 'can0: driver failure'):
                init.initialize()

    def test_bus_off_does_not_reset_an_already_configured_bus(self):
        self.links['can2']['linkinfo']['info_data']['state'] = 'BUS-OFF'
        with self.assertRaisesRegex(RuntimeError, 'can2: BUS-OFF'):
            init.initialize()
        self.assertEqual(self.writes(), [])


if __name__ == '__main__':
    unittest.main(verbosity=2)
