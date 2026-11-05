"""Arbitrary-ID, UID selection and isolated-reconnect regressions; no real CAN."""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import set_d2_can_ids as tool
import test_d2_can_ids as fixtures


class UIDTests(unittest.TestCase):
    def setUp(self):
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
        self.clock, self.audit = fixtures.Clock(), fixtures.MemoryAudit()
        self.audit.report.update(interfaces=list(tool.BUSES), host_id=0)
        self.bus = fixtures.FakeBus(self.clock)
        self.engine = tool.Programmer(self.bus, self.audit, clock=self.clock)

    def add(self, target, ids):
        for n, (bus, ident) in enumerate(zip(tool.BUSES, ids), 1):
            uid = (target * 10 + n).to_bytes(8, 'little').hex()
            self.bus.motors.setdefault((bus, ident), []).append(uid)

    def first(self):
        self.add(1, [0, 7, 65, 127])
        self.engine.stage(1)
        return copy.deepcopy(self.bus.motors)

    def load(self, report=None):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'result.json'
            path.write_text(json.dumps(self.audit.report if report is None else report))
            original = path.read_bytes()
            result = tool.load_resume(path)
            self.assertEqual(path.read_bytes(), original)
            return result

    def restore_engine(self, resumed):
        audit = fixtures.MemoryAudit()
        audit.report.update(interfaces=list(tool.BUSES), host_id=0, stages=resumed['stages'],
                            changes=resumed['changes'], verified_motors=tool.rows(resumed['completed']))
        engine = tool.Programmer(self.bus, audit, clock=self.clock)
        engine.completed, engine.next_stage = resumed['completed'], resumed['next_stage']
        return engine, audit

    def test_three_batches_with_arbitrary_ids_and_already_correct_motors(self):
        originals = ([0, 12, 66, 127], [2, 3, 17, 90], [3, 44, 55, 111])
        expected_writes = []
        for target, ids in enumerate(originals, 1):
            self.add(target, ids)
            self.engine.stage(target)
            expected_writes.extend((bus, tool.command(7, ident, new_id=target))
                                   for bus, ident in zip(tool.BUSES, ids) if ident != target)
            self.assertEqual(len(self.engine.completed), target * 4)
        self.assertEqual(self.bus.changes, expected_writes)
        self.assertEqual(len(self.bus.changes), 10)
        stops = [(b, c & 255) for b, c, _ in self.bus.tx if c >> 24 == 4]
        self.assertEqual(stops, [(b, c & 255) for b, c in expected_writes])
        self.assertEqual(set(self.engine.completed), {(b, i) for b in tool.BUSES for i in (1, 2, 3)})

    def test_already_correct_first_batch_is_registered_and_excluded_later(self):
        self.add(1, [1] * 4)
        self.engine.stage(1)
        self.assertEqual({c >> 24 for _, c, _ in self.bus.tx}, {0})
        self.assertEqual(len(self.engine.completed), 4)
        self.add(2, [2] * 4)
        self.engine.stage(2)
        self.assertFalse(self.bus.changes)
        self.assertTrue(all(r['already_correct'] for r in self.audit.report['changes']))
        self.assertEqual(len(self.load()['completed']), 8)

    def test_missing_new_uid_is_not_assumed_to_be_an_old_id_127(self):
        self.first()
        with self.assertRaisesRegex(RuntimeError, 'missing motors in this batch'):
            self.engine.stage(2)
        self.assertEqual(len(self.bus.changes), 4)

    def test_duplicate_id_with_old_uid_aborts_before_writes(self):
        self.first()
        self.add(2, [1] * 4)
        with self.assertRaisesRegex(RuntimeError, 'same ID'):
            self.engine.stage(2)
        self.assertEqual(len(self.bus.changes), 4)

    def test_hidden_duplicate_response_missing_uid_also_aborts(self):
        self.first()
        # Duplicate IDs may hide a motor entirely, rather than reveal two UIDs.
        with self.assertRaisesRegex(RuntimeError, 'missing motors in this batch'):
            self.engine.stage(2)
        self.assertFalse(self.audit.report['stages'][-1]['target_id'] == 2)

    def test_isolation_handles_ids_matching_disconnected_old_ids(self):
        previous = self.first()
        self.bus.motors.clear()
        self.add(2, [1] * 4)
        self.assertEqual(self.engine.stage(2, retry=True, wiring='isolated'), 'awaiting_reconnect')
        self.assertEqual(self.engine.next_stage, 2)
        self.assertEqual(len(self.engine.completed), 8)
        self.assertEqual(self.load()['phase'], 'awaiting_reconnect')
        self.bus.motors.update(previous)
        sent = len(self.bus.changes)
        self.assertEqual(self.engine.stage(2, retry=True), 'verified')
        self.assertEqual(self.engine.next_stage, 3)
        self.assertEqual(len(self.bus.changes), sent)

    def test_isolation_rejects_even_one_old_uid_left_connected(self):
        previous = self.first()
        self.bus.motors.clear()
        self.add(2, [31, 32, 33, 34])
        self.bus.motors['can0', 1] = previous['can0', 1]
        with self.assertRaisesRegex(RuntimeError, 'Previous-batch UIDs'):
            self.engine.stage(2, retry=True, wiring='isolated')
        self.assertEqual(len(self.bus.changes), 4)

    def test_reconnection_missing_old_uid_cannot_advance_or_rewrite(self):
        previous = self.first()
        self.bus.motors.clear()
        self.add(2, [51, 52, 53, 54])
        self.engine.stage(2, retry=True, wiring='isolated')
        self.bus.motors.update(previous)
        self.bus.motors.pop(('can3', 1))
        with self.assertRaisesRegex(RuntimeError, 'Bus identity changed'):
            self.engine.stage(2, retry=True)
        self.assertEqual(self.engine.next_stage, 2)
        self.assertEqual(len(self.bus.changes), 8)
        with self.assertRaises(ValueError):
            self.engine.stage(3)

    def test_restart_waiting_reconnect_performs_no_writes(self):
        previous = self.first()
        self.bus.motors.clear()
        self.add(2, [0, 40, 41, 127])
        self.engine.stage(2, retry=True, wiring='isolated')
        resumed = self.load()
        self.assertEqual(resumed['next_stage'], 2)
        engine, audit = self.restore_engine(resumed)
        self.bus.motors.update(previous)
        sent = len(self.bus.changes)
        engine.stage(2, retry=True)
        self.assertEqual(engine.next_stage, 3)
        self.assertEqual(audit.report['stages'][-1]['status'], 'verified')
        self.assertEqual(len(self.bus.changes), sent)

    def test_partial_cumulative_batch_can_switch_to_isolation_then_reconnect(self):
        previous = self.first()
        self.add(2, [27, 28, 29, 30])
        self.bus.no_ack.add('can1')
        with self.assertRaises(TimeoutError):
            self.engine.stage(2)
        for key in previous:
            self.bus.motors.pop(key)
        self.bus.no_ack.clear()
        self.engine.stage(2, retry=True, wiring='isolated')
        self.assertEqual(len(self.bus.changes), 8)
        resumed = self.load()
        self.assertEqual(resumed['phase'], 'awaiting_reconnect')
        self.assertEqual(resumed['stages'][-1]['before_wiring'], 'cumulative')
        self.bus.motors.update(previous)
        self.engine.stage(2, retry=True)
        self.assertEqual(self.engine.next_stage, 3)

    def test_replaced_pinned_uid_during_isolation_is_rejected(self):
        previous = self.first()
        self.add(2, [27, 28, 29, 30])
        self.bus.stop_reply = False
        with self.assertRaises(TimeoutError):
            self.engine.stage(2)
        self.bus.stop_reply = True
        for key in previous:
            self.bus.motors.pop(key)
        self.bus.motors['can2', 29] = ['9999999999999999']
        with self.assertRaisesRegex(RuntimeError, 'Missing motor, changed UID'):
            self.engine.stage(2, retry=True, wiring='isolated')
        self.assertEqual(len(self.bus.changes), 4)

    def test_lost_ack_at_arbitrary_original_id_is_reconciled_by_uid(self):
        self.add(1, [0, 40, 66, 127])
        self.bus.no_ack.add('can1')
        with self.assertRaises(TimeoutError):
            self.engine.stage(1)
        resumed = self.load()
        self.assertEqual(resumed['changes'][1]['old_id'], 40)
        self.bus.no_ack.clear()
        engine, _ = self.restore_engine(resumed)
        engine.stage(1, retry=True)
        self.assertEqual(len(self.bus.changes), 4)
        self.assertEqual(self.bus.changes[-2:], [('can2', tool.command(7, 66, new_id=1)),
                                               ('can3', tool.command(7, 127, new_id=1))])

    def test_no_delivery_retries_only_after_rescan_of_same_uid_at_original_id(self):
        self.add(1, [0, 40, 66, 127])
        self.bus.change_hook = lambda b, i: self.bus.motors.__setitem__((b, 0), self.bus.motors.pop((b, i)))
        self.bus.no_ack.add('can0')
        with self.assertRaises(TimeoutError):
            self.engine.stage(1)
        self.bus.change_hook, self.bus.no_ack = None, set()
        self.engine.stage(1, retry=True)
        self.assertEqual(len(self.bus.changes), 5)
        self.assertEqual(self.bus.changes[:2], [('can0', tool.command(7, 0, new_id=1))] * 2)

    def test_unexpected_id_for_same_uid_refuses_recovery(self):
        self.add(1, [0, 40, 66, 127])
        self.bus.stop_reply = False
        with self.assertRaises(TimeoutError):
            self.engine.stage(1)
        self.bus.motors['can2', 77] = self.bus.motors.pop(('can2', 66))
        with self.assertRaisesRegex(RuntimeError, 'does not match the recorded'):
            self.engine.stage(1, retry=True)
        self.assertFalse(self.bus.changes)

    def test_same_uid_moved_to_different_bus_refuses_recovery(self):
        self.add(1, [0, 40, 66, 127])
        self.bus.stop_reply = False
        with self.assertRaises(TimeoutError):
            self.engine.stage(1)
        self.bus.motors['can0', 66] = self.bus.motors.pop(('can2', 66))
        with self.assertRaisesRegex(RuntimeError, 'changed bus'):
            self.engine.stage(1, retry=True)
        self.assertFalse(self.bus.changes)

    def test_version2_malformed_journals_are_rejected(self):
        self.first()
        for mutate in (
            lambda r: r.update(schema_version=True),
            lambda r: r.update(schema_version=99),
            lambda r: r.update(host_id=True),
            lambda r: r.update(passed=True),
            lambda r: r['stages'][0].update(wiring_mode='unknown'),
            lambda r: r['stages'][0]['before'].pop(),
            lambda r: r['changes'][0].update(old_id=128),
            lambda r: r['changes'][0].update(already_correct=True),
            lambda r: r['changes'][0].update(status='not_attempted'),
        ):
            r = copy.deepcopy(self.audit.report)
            mutate(r)
            with self.subTest(mutate=mutate), self.assertRaises((ValueError, RuntimeError)):
                self.load(r)

    def test_invalid_waiting_reconnect_journal_is_rejected(self):
        self.first()
        self.bus.motors.clear()
        self.add(2, [27, 28, 29, 30])
        self.engine.stage(2, retry=True, wiring='isolated')
        for mutate in (
            lambda r: r['stages'][-1].update(wiring_mode='cumulative'),
            lambda r: r['stages'][-1]['isolated_after'].pop(),
            lambda r: r['changes'][-1].update(status='not_attempted'),
        ):
            r = copy.deepcopy(self.audit.report)
            mutate(r)
            with self.assertRaises((ValueError, RuntimeError)):
                self.load(r)

    def test_legacy_full_and_partial_journals_upgrade_without_modifying_original(self):
        for partial in (False, True):
            audit, bus = fixtures.MemoryAudit(), fixtures.FakeBus(self.clock)
            audit.report.update(interfaces=list(tool.BUSES), host_id=0)
            engine = tool.Programmer(bus, audit, clock=self.clock)
            bus.add_batch(1)
            engine.stage(1)
            bus.add_batch(2)
            if partial:
                bus.no_ack.add('can1')
                with self.assertRaises(TimeoutError):
                    engine.stage(2)
            else:
                engine.stage(2)
            legacy = copy.deepcopy(audit.report)
            del legacy['schema_version']
            for stage in legacy['stages']:
                for key in ('protected', 'before_wiring', 'wiring_mode'):
                    del stage[key]
            for change in legacy['changes']:
                del change['already_correct']
            resumed = self.load(legacy)
            self.assertEqual(resumed['next_stage'], 2 if partial else 3)
            self.assertEqual(len(resumed['completed']), 5 if partial else 8)
            self.assertTrue(all('protected' in s for s in resumed['stages']))

    def test_resume_preview_has_actual_original_id_and_no_hardware_side_effects(self):
        self.add(1, [0, 40, 66, 127])
        self.bus.stop_reply = False
        with self.assertRaises(TimeoutError):
            self.engine.stage(1)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'result.json'
            path.write_text(json.dumps(self.audit.report))
            output = io.StringIO()
            with patch.object(tool, 'Hardware', side_effect=AssertionError('network')), \
                    patch.object(tool, 'CANBus', side_effect=AssertionError('CAN')), \
                    patch.object(tool, 'Audit', side_effect=AssertionError('write log')), \
                    contextlib.redirect_stdout(output):
                self.assertEqual(tool.main(['--dry-run', '--apply', '--resume-from', str(path)]), 0)
            self.assertIn('07010000', output.getvalue())
            self.assertIn('07010028', output.getvalue())


class UIDTransportTests(unittest.TestCase):
    def test_frame_log_failure_is_fatal_instead_of_a_retryable_can_error(self):
        with tempfile.TemporaryDirectory() as directory:
            audit = tool.Audit(Path(directory) / 'run')
            try:
                for failed_method in ('write', 'flush'):
                    with self.subTest(failed_method=failed_method), patch.object(audit, 'frames') as stream:
                        getattr(stream, failed_method).side_effect = OSError('disk full')
                        with self.assertRaises(tool.JournalError):
                            audit.event(direction='tx', bus='can0', can_id='07010000')
            finally:
                audit.close()

    def test_write_permission_is_bound_to_actual_bus_original_id_target_and_uid(self):
        armed = ('can2', 40, 3, '0100000000000000')
        tool.validate_tx('can2', tool.command(4, 40), tool.ZERO, 0, armed)
        tool.validate_tx('can2', tool.command(7, 40, new_id=3), tool.ZERO, 0, armed)
        for bus, cid, permission in (
            ('can1', tool.command(7, 40, new_id=3), armed),
            ('can2', tool.command(7, 127, new_id=3), armed),
            ('can2', tool.command(7, 40, new_id=2), armed),
            ('can2', tool.command(4, 1), armed),
            ('can2', tool.command(7, 40, new_id=3), (*armed[:3], '00' * 8)),
            ('can2', tool.command(7, 40, new_id=3), ('can2', 3)),
        ):
            with self.assertRaises(ValueError):
                tool.validate_tx(bus, cid, tool.ZERO, 0, permission)

    def test_zero_original_id_write_is_one_shot_even_if_send_fails(self):
        bus = tool.CANBus.__new__(tool.CANBus)
        sock = Mock()
        sock.send.side_effect = OSError('delivery unknown')
        bus.sockets, bus.audit, bus.host = {'can0': sock}, fixtures.MemoryAudit(), 0
        bus.armed = ('can0', 0, 1, '0100000000000000')
        with self.assertRaises(OSError):
            bus.send('can0', tool.command(7, 0, new_id=1))
        self.assertIsNone(bus.armed)
        with self.assertRaises(ValueError):
            bus.send('can0', tool.command(7, 0, new_id=1))
        self.assertEqual(sock.send.call_count, 1)

    def test_isolation_and_reconnect_prompts_require_empty_confirmation(self):
        with contextlib.redirect_stdout(io.StringIO()), patch('builtins.input', return_value='i'):
            self.assertEqual(tool.prompt_retry(2), 'isolated')
        for prompt in (tool.prompt_isolation, tool.prompt_reconnect):
            with contextlib.redirect_stdout(io.StringIO()), patch('builtins.input', side_effect=['bad', '']) as user:
                prompt(2)
                self.assertEqual(user.call_count, 2)
            with contextlib.redirect_stdout(io.StringIO()), patch('builtins.input', return_value='q'):
                with self.assertRaises(KeyboardInterrupt):
                    prompt(2)


@unittest.skipUnless(sys.platform == 'linux', 'Linux CLI lifecycle')
class IsolationCLITests(unittest.TestCase):
    def test_journal_failure_before_write_is_fatal_without_retry_prompt(self):
        clock, bus = fixtures.Clock(), fixtures.FakeBus(fixtures.Clock())
        bus.clock, bus.close = clock, Mock()
        bus.add_batch(1)
        hardware = Mock()
        hardware.close.return_value = []
        original_programmer, original_save = tool.Programmer, tool.Audit._save
        failures = []

        def persistence(audit):
            if not failures and any(r['status'] == 'change_pending_or_uncertain' for r in audit.report['changes']):
                failures.append(True)
                raise OSError('disk full')
            return original_save(audit)

        with tempfile.TemporaryDirectory() as directory:
            with patch.object(tool, 'CANBus', return_value=bus), \
                    patch.object(tool, 'Hardware', return_value=hardware), \
                    patch.object(tool, 'Programmer', side_effect=lambda b, a, h, **kw: original_programmer(b, a, h, clock=clock, **kw)), \
                    patch.object(tool.Audit, '_save', persistence), \
                    patch.object(tool, 'prompt_stage'), patch.object(tool, 'prompt_retry') as retry, \
                    patch.object(tool.os, 'geteuid', return_value=1000), \
                    patch.object(sys.stdin, 'isatty', return_value=True), \
                    contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                result = tool.main(['--apply', '--output', str(Path(directory) / 'run')])
        self.assertEqual(result, 1)
        self.assertFalse(bus.changes)
        retry.assert_not_called()
        bus.close.assert_called_once()
        hardware.close.assert_called_once()

    def test_collision_isolation_reconnect_and_next_batch_use_separate_closed_sockets(self):
        clock, bus = fixtures.Clock(), fixtures.FakeBus(fixtures.Clock())
        bus.clock, bus.close = clock, Mock()
        hardware = Mock()
        hardware.close.return_value = []
        real = tool.Programmer
        previous, confirmations = {}, []

        def stage_prompt(target):
            if target == 2:
                previous.update(copy.deepcopy(bus.motors))
                for n, name in enumerate(tool.BUSES, 1):
                    bus.motors[name, 1].append((20 + n).to_bytes(8, 'little').hex())
            else:
                bus.add_batch(target)

        def isolate(target):
            self.assertEqual(target, 2)
            self.assertEqual(bus.close.call_count, 2)
            for name in tool.BUSES:
                bus.motors[name, 1] = bus.motors[name, 1][1:]
            confirmations.append('isolate')

        def reconnect(target):
            self.assertEqual(target, 2)
            self.assertEqual(bus.close.call_count, 3)
            bus.motors.update(previous)
            confirmations.append('reconnect')

        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / 'run'
            with patch.object(tool, 'CANBus', return_value=bus) as factory, \
                    patch.object(tool, 'Hardware', return_value=hardware), \
                    patch.object(tool, 'Programmer', side_effect=lambda b, a, h, **kw: real(b, a, h, clock=clock, **kw)), \
                    patch.object(tool, 'prompt_stage', side_effect=stage_prompt), \
                    patch.object(tool, 'prompt_retry', return_value='isolated'), \
                    patch.object(tool, 'prompt_isolation', side_effect=isolate), \
                    patch.object(tool, 'prompt_reconnect', side_effect=reconnect), \
                    patch.object(tool.os, 'geteuid', return_value=1000), \
                    patch.object(sys.stdin, 'isatty', return_value=True), \
                    contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                result = tool.main(['--apply', '--output', str(out)])
            report = json.loads((out / 'result.json').read_text())
        self.assertEqual(result, 0)
        self.assertEqual(confirmations, ['isolate', 'reconnect'])
        self.assertEqual(factory.call_count, 5)
        self.assertEqual(len(bus.changes), 12)
        self.assertTrue(report['passed'])
        self.assertEqual(report['stages'][1]['before_wiring'], 'isolated')
        self.assertEqual(len(report['stages'][1]['after']), 8)


if __name__ == '__main__':
    unittest.main()
