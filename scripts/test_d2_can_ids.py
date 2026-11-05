#!/usr/bin/env python3
"""Offline protocol/state-machine tests. Never opens a real CAN interface."""
import contextlib
import copy
import io
import json
from pathlib import Path
import socket
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch, Mock

import set_d2_can_ids as tool
import d2_motor_tools_common as common


class Clock:
    def __init__(self):
        self.now = 0.

    def __call__(self):
        return self.now


class MemoryAudit:
    def __init__(self):
        self.report = dict(passed=False, stages=[], changes=[])
        self.snapshots = []

    def event(self, **kwargs):
        pass

    def save(self):
        self.snapshots.append(copy.deepcopy(self.report))


class FakeBus:
    """In-memory motor emulator below the production Programmer's wire interface."""
    def __init__(self, clock, host=0):
        self.clock, self.host = clock, host
        self.armed, self.motors, self.rx, self.tx = None, {}, [], []
        self.no_ack, self.stop_mode, self.stop_faults = set(), 0, 0
        self.stop_reply, self.change_hook, self.query_hook = True, None, None
        self.send_error = None

    def add_batch(self, stage):
        for index, bus in enumerate(tool.BUSES, 1):
            self.motors[bus, 127] = [(stage * 10 + index).to_bytes(8, 'little').hex()]

    def reply_identity(self, bus, ident, uid):
        self.rx.append((bus, (ident << 8) | 0xfe, bytes.fromhex(uid)))

    def send(self, bus, cid, data=tool.ZERO):
        tool.validate_tx(bus, cid, data, self.host, self.armed)
        kind, ident = cid >> 24, cid & 255
        self.tx.append((bus, cid, data))
        if kind == 0:
            if self.query_hook:
                self.query_hook(bus, ident)
            for uid in self.motors.get((bus, ident), []):
                self.reply_identity(bus, ident, uid)
        elif kind == 4 and self.stop_reply:
            self.rx.append((bus, (2 << 24) | (self.stop_mode << 22)
                            | (self.stop_faults << 16) | (ident << 8) | self.host,
                            struct.pack('>HHHH', 32768, 32768, 32768, 250)))
        elif kind == 7:
            self.armed = None
            new = (cid >> 16) & 255
            self.motors[bus, new] = self.motors.pop((bus, ident))
            if self.change_hook:
                self.change_hook(bus, new)
            if self.send_error:
                raise self.send_error
            if bus not in self.no_ack:
                for uid in self.motors[bus, new]:
                    self.reply_identity(bus, new, uid)

    def receive(self, timeout):
        if self.rx:
            self.clock.now += .00001
            return [self.rx.pop(0)]
        self.clock.now += max(0.00001, timeout)
        return []

    @property
    def changes(self):
        return [(b, c) for b, c, _ in self.tx if c >> 24 == 7]


class ProgrammingTests(unittest.TestCase):
    def setUp(self):
        self.stdout = contextlib.redirect_stdout(io.StringIO())
        self.stdout.__enter__()
        self.addCleanup(self.stdout.__exit__, None, None, None)
        self.clock, self.audit = Clock(), MemoryAudit()
        self.bus = FakeBus(self.clock)
        self.engine = tool.Programmer(self.bus, self.audit, clock=self.clock)
        self.bus.add_batch(1)

    def advance(self):
        self.engine.stage(1)
        self.bus.add_batch(2)

    def test_complete_three_stages_preserve_all_previous_uids(self):
        for stage in (1, 2, 3):
            if stage > 1:
                self.bus.add_batch(stage)
            previous = dict(self.engine.completed)
            self.engine.stage(stage)
            for key, uid in previous.items():
                self.assertEqual(self.bus.motors[key], [uid])
            self.assertEqual(len(self.engine.completed), stage * 4)
        self.assertEqual(len(self.bus.changes), 12)
        self.assertEqual(len(set(self.engine.completed.values())), 12)
        self.assertTrue(all(r['status'] == 'id_verified' for r in self.audit.report['changes']))
        self.assertEqual({c >> 24 for _, c, _ in self.bus.tx}, {0, 4, 7})
        for _, cid, data in self.bus.tx:
            self.assertEqual(data, tool.ZERO)
            if cid >> 24 in (4, 7):
                self.assertEqual(cid & 255, 127)

    def test_missing_motor_aborts_before_any_stop_or_change(self):
        del self.bus.motors['can3', 127]
        with self.assertRaisesRegex(RuntimeError, 'missing'):
            self.engine.stage(1)
        self.assertEqual({c >> 24 for _, c, _ in self.bus.tx}, {0})

    def test_extra_id_aborts(self):
        self.bus.motors['can0', 20] = ['9999999999999999']
        with self.assertRaisesRegex(RuntimeError, 'extra'):
            self.engine.stage(1)
        self.assertFalse(self.bus.changes)

    def test_target_id_already_occupied_aborts(self):
        self.bus.motors['can0', 1] = ['9999999999999999']
        with self.assertRaises(RuntimeError):
            self.engine.stage(1)
        self.assertFalse(self.bus.changes)

    def test_two_new_motors_at_same_id_aborts_on_observable_duplicate(self):
        self.bus.motors['can0', 127].append('9999999999999999')
        with self.assertRaisesRegex(RuntimeError, 'same ID'):
            self.engine.stage(1)
        self.assertFalse(self.bus.changes)

    def test_uid_duplicated_on_different_buses_aborts(self):
        self.bus.motors['can1', 127] = self.bus.motors['can0', 127][:]
        with self.assertRaisesRegex(RuntimeError, 'Duplicate UID'):
            self.engine.stage(1)
        self.assertFalse(self.bus.changes)

    def test_replaced_protected_motor_aborts_before_second_batch(self):
        self.advance()
        self.bus.motors['can1', 1] = ['9999999999999999']
        with self.assertRaisesRegex(RuntimeError, 'Bus identity changed'):
            self.engine.stage(2)
        self.assertEqual(len(self.bus.changes), 4)

    def test_two_scan_disagreement_aborts(self):
        calls = []
        def change_on_second_round(bus, ident):
            if (bus, ident) == ('can0', 0):
                calls.append(1)
                if len(calls) == 2:
                    self.bus.motors['can0', 127] = ['9999999999999999']
        self.bus.query_hook = change_on_second_round
        with self.assertRaisesRegex(RuntimeError, 'Bus identity changed'):
            self.engine.stage(1)
        self.assertFalse(self.bus.changes)

    def test_missing_stop_ack_aborts_without_change(self):
        self.bus.stop_reply = False
        with self.assertRaises(TimeoutError):
            self.engine.stage(1)
        self.assertFalse(self.bus.changes)
        self.assertEqual(self.audit.report['changes'][0]['status'], 'not_attempted')

    def test_running_feedback_rejected(self):
        self.bus.stop_mode = 2
        with self.assertRaisesRegex(RuntimeError, 'STOP failed'):
            self.engine.stage(1)
        self.assertFalse(self.bus.changes)

    def test_fault_feedback_rejected(self):
        self.bus.stop_faults = 1
        with self.assertRaisesRegex(RuntimeError, 'STOP failed'):
            self.engine.stage(1)
        self.assertFalse(self.bus.changes)

    def test_missing_change_ack_retains_partial_result_and_never_retries(self):
        self.bus.no_ack.add('can1')
        with self.assertRaises(TimeoutError):
            self.engine.stage(1)
        self.assertEqual(len(self.bus.changes), 2)
        self.assertEqual([r['status'] for r in self.audit.report['changes']],
                         ['id_verified', 'change_pending_or_uncertain', 'not_attempted', 'not_attempted'])
        self.assertIn(('can1', 1), self.bus.motors)  # Write succeeded despite lost acknowledgement.
        self.assertIsNone(self.bus.armed)

    def test_wrong_uid_in_change_response_aborts(self):
        self.bus.change_hook = lambda b, i: self.bus.motors.__setitem__((b, i), ['9999999999999999'])
        with self.assertRaisesRegex(RuntimeError, 'UID mismatch'):
            self.engine.stage(1)
        self.assertEqual(len(self.bus.changes), 1)

    def test_old_127_still_present_fails_verification(self):
        self.bus.change_hook = lambda b, i: self.bus.motors.__setitem__((b, 127), ['9999999999999999'])
        with self.assertRaisesRegex(RuntimeError, 'Bus identity changed'):
            self.engine.stage(1)
        self.assertEqual(len(self.bus.changes), 1)

    def test_protected_uid_change_during_write_aborts(self):
        self.advance()
        self.bus.change_hook = lambda b, i: self.bus.motors.__setitem__(('can3', 1), ['9999999999999999'])
        with self.assertRaisesRegex(RuntimeError, 'Bus identity changed'):
            self.engine.stage(2)
        self.assertEqual(len(self.bus.changes), 5)

    def test_interrupt_after_send_has_durable_uncertain_record(self):
        self.bus.send_error = KeyboardInterrupt('interrupted after delivery')
        with self.assertRaises(KeyboardInterrupt):
            self.engine.stage(1)
        self.assertEqual(len(self.bus.changes), 1)
        self.assertEqual(self.audit.snapshots[-1]['changes'][0]['status'], 'change_pending_or_uncertain')
        self.assertIsNone(self.bus.armed)

    def test_failed_prewrite_journal_prevents_write(self):
        original = self.audit.save
        def fail_pending():
            if any(r['status'] == 'change_pending_or_uncertain' for r in self.audit.report['changes']):
                raise OSError('disk full')
            original()
        self.audit.save = fail_pending
        with self.assertRaises(OSError):
            self.engine.stage(1)
        self.assertFalse(self.bus.changes)

    def test_stage_order_and_repeat_rejected(self):
        with self.assertRaises(ValueError):
            self.engine.stage(2)
        self.engine.stage(1)
        with self.assertRaises(ValueError):
            self.engine.stage(1)
        self.assertEqual(len(self.bus.changes), 4)

    def test_health_error_aborts_before_next_write(self):
        def health():
            if self.bus.changes:
                raise RuntimeError('CAN counters increased')
        self.engine.health_check = health
        with self.assertRaisesRegex(RuntimeError, 'counters'):
            self.engine.stage(1)
        self.assertEqual(len(self.bus.changes), 1)

    def test_nonzero_host_id(self):
        self.bus.host = self.engine.host = 0xfd
        self.engine.stage(1)
        self.assertEqual(self.bus.changes[0][1], 0x0701fd7f)


class TransportTests(unittest.TestCase):
    def test_manual_frame_example(self):
        self.assertEqual(tool.command(7, 127, 0xfd, 1), 0x0701fd7f)
        tool.validate_tx('can0', 0x0701fd7f, bytes(8), 0xfd, ('can0', 127, 1, '0100000000000000'))

    def test_allowlist_rejects_unrelated_or_unarmed_mutations(self):
        cases = [tool.command(k, 127) for k in (1, 3, 6, 18, 22, 23, 25)]
        cases += [tool.command(7, 1, new_id=2), tool.command(7, 127, new_id=4),
                  tool.command(7, 127, host=1, new_id=1), tool.command(4, 1),
                  tool.command(0, 128), tool.command(0, 1, new_id=1)]
        for cid in cases:
            with self.subTest(cid=hex(cid)), self.assertRaises(ValueError):
                tool.validate_tx('can0', cid, tool.ZERO, 0, ('can0', 127, 1, '0100000000000000'))
        for armed in (None, ('can1', 127, 1, '0100000000000000'), ('can0', 127, 2, '0100000000000000')):
            with self.subTest(armed=armed), self.assertRaises(ValueError):
                tool.validate_tx('can0', tool.command(7, 127, new_id=1), tool.ZERO, 0, armed)
        with self.assertRaises(ValueError):
            tool.validate_tx('can0', tool.command(4, 127), b'\x01' + bytes(7), 0, None)

    def test_real_sender_one_shot_and_wire_format(self):
        bus = tool.CANBus.__new__(tool.CANBus)
        sock = Mock()
        sock.send.return_value = 16
        bus.sockets, bus.audit, bus.host, bus.armed = {'can0': sock}, MemoryAudit(), 0, ('can0', 127, 1, '0100000000000000')
        bus.send('can0', 0x0701007f)
        self.assertEqual(sock.send.call_args.args[0], tool.WIRE.pack(tool.EFF | 0x0701007f, 8, bytes(8)))
        with self.assertRaises(ValueError):
            bus.send('can0', 0x0701007f)
        self.assertEqual(sock.send.call_count, 1)

    def test_real_receive_error_conflict_and_drop_detection(self):
        bus = tool.CANBus.__new__(tool.CANBus)
        sock = Mock()
        bus.sockets, bus.audit = {'can0': sock}, MemoryAudit()
        samples = [
            (tool.WIRE.pack(tool.ERR | 4, 8, bytes(8)), [], 0, None),
            (tool.WIRE.pack(tool.EFF | tool.command(3, 1), 8, bytes(8)), [], 0, None),
            (tool.WIRE.pack(tool.EFF | 0x7ffe, 8, bytes(8)),
             [(socket.SOL_SOCKET, getattr(socket, 'SO_RXQ_OVFL', 40), struct.pack('=I', 1))], 0, None),
        ]
        for sample in samples:
            sock.recvmsg.return_value = sample
            with patch.object(tool.select, 'select', return_value=([sock], [], [])):
                with self.assertRaises(RuntimeError):
                    bus.receive(.1)


class LifecycleTests(unittest.TestCase):
    def test_default_and_dry_run_never_touch_hardware_or_files(self):
        with patch.object(tool, 'CANBus', side_effect=AssertionError('opened CAN')), \
                patch.object(tool, 'Hardware', side_effect=AssertionError('network')), \
                patch.object(tool, 'Audit', side_effect=AssertionError('wrote log')), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(tool.main([]), 0)
            self.assertEqual(tool.main(['--dry-run']), 0)
            self.assertEqual(tool.main(['--dry-run', '--apply']), 0)

    def test_atomic_journal_written_and_read_back(self):
        with tempfile.TemporaryDirectory() as directory:
            audit = tool.Audit(Path(directory) / 'run')
            try:
                audit.report['changes'] = [dict(bus='can0', old_id=127, new_id=1,
                                                uid='0100000000000000', status='change_pending_or_uncertain')]
                audit.save()
                report = json.loads((audit.directory / 'result.json').read_text(encoding='utf-8'))
                self.assertEqual(report['changes'], audit.report['changes'])
                self.assertFalse(report['passed'])
                self.assertFalse((audit.directory / 'result.tmp').exists())
            finally:
                audit.close()

    def test_cleanup_restores_only_interfaces_enabled_by_us(self):
        audit = MemoryAudit()
        hardware = tool.Hardware(audit)
        hardware.configured = ['can1', 'can3']
        hardware.before = {n: {'flags': ['UP'] if n in ('can0', 'can2') else []} for n in tool.BUSES}
        streams = [Mock(), Mock()]
        hardware.locks = streams
        with patch.object(tool, 'privileged') as ip, patch.object(tool, 'link_state', return_value={'flags': []}):
            self.assertEqual(hardware.close(), [])
        self.assertEqual([c.args for c in ip.call_args_list], [
            ('link', 'set', 'dev', 'can1', 'down'), ('link', 'set', 'dev', 'can3', 'down')])
        for stream in streams:
            stream.close.assert_called_once()

    def test_cleanup_attempts_other_interfaces_after_failure_and_releases_locks(self):
        hardware = tool.Hardware(MemoryAudit())
        hardware.configured, hardware.locks = ['can0', 'can1'], [Mock()]
        with patch.object(tool, 'privileged', side_effect=[OSError('sudo expired'), None]) as ip, \
                patch.object(tool, 'link_state', return_value={'flags': []}):
            errors = hardware.close()
        self.assertEqual(ip.call_count, 2)
        self.assertEqual(len(errors), 1)
        hardware.locks[0].close.assert_called_once()

    def test_invalid_up_link_and_error_counters(self):
        good = {'flags': ['UP'], 'mtu': 16, 'linkinfo': {'info_data': {
            'state': 'ERROR-ACTIVE', 'bittiming': {'bitrate': 1000000}, 'ctrlmode': []}}}
        tool.validate_link('can0', good)
        for field, value in [('mtu', 72), ('flags', [])]:
            bad = copy.deepcopy(good)
            bad[field] = value
            with self.assertRaises(RuntimeError):
                tool.validate_link('can0', bad)
        with self.assertRaisesRegex(RuntimeError, 'rx.errors'):
            tool.check_counters('can0', {}, {'stats64': {'rx': {'errors': 1}}})

    def test_prompt_requires_empty_enter_and_can_quit(self):
        with patch('builtins.input', side_effect=['yes', '']), contextlib.redirect_stdout(io.StringIO()):
            tool.prompt_stage(1)
        with patch('builtins.input', return_value='q'), contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(KeyboardInterrupt):
                tool.prompt_stage(2)


class BatchMonitoringTests(unittest.TestCase):
    def setUp(self):
        self.audit = MemoryAudit()
        self.hardware = tool.Hardware(self.audit)
        self.states = {bus: {'flags': ['UP'], 'mtu': 16,
                            'stats64': {'rx': {'errors': 2}},
                            'linkinfo': {'info_data': {'state': 'ERROR-ACTIVE',
                                         'bittiming': {'bitrate': 1000000}, 'ctrlmode': []}}}
                       for bus in tool.BUSES}
        self.hardware.before = copy.deepcopy(self.states)
        for state in self.hardware.before.values():
            state['stats64']['rx']['errors'] = 0
        self.link_patch = patch.object(tool, 'link_state', side_effect=lambda n: copy.deepcopy(self.states[n]))
        self.controller_patch = patch.object(tool, 'assert_no_controller')
        self.link_patch.start()
        self.controller_patch.start()
        self.addCleanup(self.link_patch.stop)
        self.addCleanup(self.controller_patch.stop)

    def test_old_idle_errors_allow_next_batch_and_do_not_fail_cleanup(self):
        self.hardware.begin_stage(1, settle=lambda _: None)
        self.hardware.check()
        self.hardware.end_stage()
        self.states['can0']['stats64']['rx']['errors'] += 1  # User rewiring, no active batch.
        self.hardware.begin_stage(2, settle=lambda _: None)
        self.hardware.check()
        self.hardware.end_stage()
        self.assertEqual(self.hardware.close(), [])
        self.assertEqual(self.audit.report['batch_monitoring'][1]['baseline']['can0']['stats64']['rx']['errors'], 3)

    def test_continuing_errors_during_settle_window_abort(self):
        def unstable(_):
            self.states['can0']['stats64']['rx']['errors'] += 1
        with self.assertRaisesRegex(RuntimeError, 'rx.errors'):
            self.hardware.begin_stage(3, settle=unstable)
        self.assertIsNotNone(self.hardware.active_baseline)

    def test_errors_during_active_batch_remain_fatal_and_cannot_rebase(self):
        self.hardware.begin_stage(3, settle=lambda _: None)
        self.states['can1']['stats64']['rx']['errors'] += 1
        with self.assertRaisesRegex(RuntimeError, 'rx.errors'):
            self.hardware.check()
        with self.assertRaisesRegex(RuntimeError, 'cannot reset'):
            self.hardware.begin_stage(3, settle=lambda _: None)
        self.assertTrue(any('rx.errors' in e for e in self.hardware.close()))

    def test_bus_off_is_never_accepted_as_a_new_baseline(self):
        self.states['can0']['linkinfo']['info_data']['state'] = 'BUS-OFF'
        with self.assertRaisesRegex(RuntimeError, 'ERROR-ACTIVE'):
            self.hardware.begin_stage(3, settle=lambda _: None)
        self.assertIsNone(self.hardware.active_baseline)


class ResumeTests(unittest.TestCase):
    def setUp(self):
        self.clock, self.audit = Clock(), MemoryAudit()
        self.bus = FakeBus(self.clock)
        self.engine = tool.Programmer(self.bus, self.audit, clock=self.clock)
        self.audit.report.update(interfaces=list(tool.BUSES), host_id=0)
        with contextlib.redirect_stdout(io.StringIO()):
            for stage in (1, 2):
                self.bus.add_batch(stage)
                self.engine.stage(stage)
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / 'result.json'

    def load(self, report=None):
        self.path.write_text(json.dumps(self.audit.report if report is None else report), encoding='utf-8')
        return tool.load_resume(self.path)

    def test_resume_only_changes_four_new_motors_and_revalidates_old_eight(self):
        resume = self.load()
        self.assertEqual(resume['next_stage'], 3)
        self.assertEqual(len(resume['completed']), 8)
        self.bus.add_batch(3)
        audit = MemoryAudit()
        engine = tool.Programmer(self.bus, audit, clock=self.clock)
        engine.completed, engine.next_stage = resume['completed'], resume['next_stage']
        prior = list(self.bus.changes)
        with contextlib.redirect_stdout(io.StringIO()):
            engine.stage(3)
        added = self.bus.changes[len(prior):]
        self.assertEqual(len(added), 4)
        self.assertTrue(all(cid == 0x0703007f for _, cid in added))
        self.assertEqual(len(engine.completed), 12)

    def test_resume_rejects_changed_old_motor_before_any_new_write(self):
        resume = self.load()
        self.bus.add_batch(3)
        self.bus.motors['can0', 1] = ['9999999999999999']
        engine = tool.Programmer(self.bus, MemoryAudit(), clock=self.clock)
        engine.completed, engine.next_stage = resume['completed'], resume['next_stage']
        with self.assertRaisesRegex(RuntimeError, 'Bus identity changed'):
            engine.stage(3)
        self.assertEqual(len(self.bus.changes), 8)

    def test_resume_rejects_uncertain_writes(self):
        self.audit.report['changes'].append(dict(bus='can0', old_id=127, new_id=3,
                                                uid='9999999999999999', status='change_pending_or_uncertain'))
        with self.assertRaisesRegex(ValueError, 'unconfirmed'):
            self.load()

    def test_resume_rejects_partial_batch(self):
        self.audit.report['verified_motors'].append(dict(bus='can0', motor_id=3, uid='9999999999999999'))
        with self.assertRaisesRegex(ValueError, 'Partially completed'):
            self.load()

    def test_resume_rejects_inconsistent_change_identity(self):
        self.audit.report['changes'][0]['uid'] = '9999999999999999'
        with self.assertRaisesRegex(RuntimeError, 'Bus identity changed'):
            self.load()

    def test_resume_rejects_noncontiguous_stage_and_wrong_interfaces(self):
        invalid = copy.deepcopy(self.audit.report)
        invalid['stages'][1]['target_id'] = 3
        with self.assertRaisesRegex(ValueError, 'not consecutive'):
            self.load(invalid)
        invalid = copy.deepcopy(self.audit.report)
        invalid['interfaces'][0] = 'can4'
        with self.assertRaisesRegex(ValueError, 'interface'):
            self.load(invalid)
        invalid['interfaces'] = ['can1', 'can2', 'can3', 'can4']
        with self.assertRaisesRegex(ValueError, 'interface'):
            self.load(invalid)

    def test_resume_dry_run_shows_only_third_batch_and_opens_no_hardware(self):
        self.load()
        output = io.StringIO()
        with patch.object(tool, 'CANBus', side_effect=AssertionError('hardware opened')), \
                patch.object(tool, 'Audit', side_effect=AssertionError('log written')), \
                contextlib.redirect_stdout(output):
            self.assertEqual(tool.main(['--dry-run', '--resume-from', str(self.path)]), 0)
        self.assertIn('Batch 3', output.getvalue())
        self.assertNotIn('0701007F', output.getvalue())
        self.assertNotIn('0702007F', output.getvalue())
        self.assertEqual(output.getvalue().count('Original ID=scanned value'), 4)
        self.assertIn('exclude previous-batch UIDs', output.getvalue())


@unittest.skipUnless(sys.platform == 'linux', 'Linux terminal/lock lifecycle')
class LinuxLifecycleTests(unittest.TestCase):
    def run_cli(self, interrupted=False, close_error=False, resume_third=False):
        clock = Clock()
        bus = FakeBus(clock)
        bus.add_batch(1)
        bus.close = Mock(side_effect=OSError('close failed') if close_error else None)
        hardware = Mock()
        hardware.close.return_value = []
        real_programmer = tool.Programmer
        count = []

        def prompt(_):
            count.append(1)
            self.assertEqual(bus.close.call_count, len(count) - 1)
            if interrupted and len(count) == 2:
                raise KeyboardInterrupt('test interrupt between stages')
            if len(count) > 1:
                bus.add_batch(len(count))
            return ''

        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'run'
            args = ['--apply', '--output', str(output)]
            if resume_third:
                parent = MemoryAudit()
                parent.report.update(interfaces=list(tool.BUSES), host_id=0)
                engine = real_programmer(bus, parent, clock=clock)
                with contextlib.redirect_stdout(io.StringIO()):
                    engine.stage(1)
                    bus.add_batch(2)
                    engine.stage(2)
                bus.add_batch(3)
                source = Path(directory) / 'parent.json'
                source.write_text(json.dumps(parent.report), encoding='utf-8')
                args += ['--resume-from', str(source)]
            with patch.object(tool, 'Hardware', return_value=hardware), \
                    patch.object(tool, 'CANBus', return_value=bus) as bus_factory, \
                    patch.object(tool, 'Programmer', side_effect=lambda b, a, h, **kw:
                                 real_programmer(b, a, h, clock=clock, **kw)), \
                    patch.object(sys.stdin, 'isatty', return_value=True), \
                    patch.object(tool.os, 'geteuid', return_value=1000), \
                    patch('builtins.input', side_effect=prompt), \
                    contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                result = tool.main(args)
            report = json.loads((output / 'result.json').read_text(encoding='utf-8'))
        self.assertEqual(bus_factory.call_count, 1 if (interrupted or close_error or resume_third) else 3)
        self.assertEqual(bus.close.call_count, 2 if close_error else bus_factory.call_count)
        hardware.close.assert_called_once()
        return result, report, bus

    def test_cli_complete_with_fake_motors_and_real_journal(self):
        result, report, bus = self.run_cli()
        self.assertEqual(result, 0)
        self.assertTrue(report['passed'])
        self.assertEqual(len(report['final_motors']), 12)
        self.assertEqual(len(bus.changes), 12)

    def test_cli_interrupt_preserves_first_batch_and_releases_resources(self):
        result, report, bus = self.run_cli(interrupted=True)
        self.assertEqual(result, 1)
        self.assertFalse(report['passed'])
        self.assertEqual(len(report['verified_motors']), 4)
        self.assertEqual(len(bus.changes), 4)

    def test_cli_resume_third_batch_inherits_history_and_finishes(self):
        result, report, bus = self.run_cli(resume_third=True)
        self.assertEqual(result, 0)
        self.assertTrue(report['passed'])
        self.assertEqual(len(report['final_motors']), 12)
        self.assertEqual(len(report['changes']), 12)
        self.assertEqual([s['target_id'] for s in report['stages']], [1, 2, 3])
        self.assertEqual(len(report['resume_sha256']), 64)
        self.assertEqual(len(bus.changes), 12)

    def test_cli_socket_close_error_still_restores_network_and_fails(self):
        result, report, _ = self.run_cli(close_error=True)
        self.assertEqual(result, 1)
        self.assertFalse(report['passed'])
        self.assertIn('close failed', report['cleanup_errors'][0])

    def test_apply_from_pipe_rejected_before_opening_anything(self):
        with patch.object(tool.os, 'geteuid', return_value=1000), \
                patch.object(sys.stdin, 'isatty', return_value=False), \
                patch.object(tool, 'Hardware') as hardware, patch.object(tool, 'Audit') as audit, \
                contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit) as raised:
                tool.main(['--apply'])
        self.assertEqual(raised.exception.code, 2)
        hardware.assert_not_called()
        audit.assert_not_called()

    def test_existing_can_lock_blocks_before_interface_access(self):
        import fcntl
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with (root / 'rs06-can1.lock').open('a+') as owner:
                fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
                hardware = tool.Hardware(MemoryAudit())
                with patch.object(common, 'lock_directories', return_value=[root]), \
                        patch.object(common, 'CONTROLLER_LOCK_DIR', root), \
                        patch.object(tool, 'assert_no_controller'), \
                        patch.object(tool, 'link_state') as link, patch.object(tool, 'privileged') as ip:
                    with self.assertRaisesRegex(RuntimeError, 'CAN lock'):
                        hardware.prepare()
                    hardware.close()
                link.assert_not_called()
                ip.assert_not_called()
                with (root / 'rs06-can0.lock').open('a+') as check:
                    fcntl.flock(check, fcntl.LOCK_EX | fcntl.LOCK_NB)
                with (root / 'rs06-can1.lock').open('a+') as check:
                    with self.assertRaises(BlockingIOError):
                        fcntl.flock(check, fcntl.LOCK_EX | fcntl.LOCK_NB)


if __name__ == '__main__':
    unittest.main(verbosity=2)
