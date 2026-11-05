"""Reset-first simulation tests: never opens CAN or changes network state."""
import contextlib
import copy
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import set_d2_can_ids as tool
import d2_can_id_reset as reset
from test_d2_can_ids import Clock, MemoryAudit, FakeBus


class ResetBus(FakeBus):
    def send(self, bus, cid, data=tool.ZERO):
        if cid >> 24 != 7 or (cid >> 16) & 255 != 127:
            return super().send(bus, cid, data)
        tool.validate_tx(bus, cid, data, self.host, self.armed)
        self.armed = None
        self.tx.append((bus, cid, data))
        if self.send_error:
            raise self.send_error
        # Broadcast by numeric ID: absent IDs are silent, duplicates all move.
        moved = self.motors.pop((bus, cid & 255), [])
        self.motors.setdefault((bus, 127), []).extend(moved)
        for uid in moved:
            self.reply_identity(bus, 127, uid)


class ResetTests(unittest.TestCase):
    def setUp(self):
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
        self.clock, self.audit = Clock(), MemoryAudit()
        self.audit.report.update(schema_version=3, interfaces=list(tool.BUSES), host_id=0,
                                 reset_first=True, reset=reset.new_reset_log())
        self.bus = ResetBus(self.clock)
        self.engine = tool.Programmer(self.bus, self.audit, clock=self.clock)

    def full(self, ids=(127, 127, 127)):
        for n, bus in enumerate(tool.BUSES):
            for j, ident in enumerate(ids):
                self.bus.motors.setdefault((bus, ident), []).append(f'{n * 3 + j + 1:016x}')

    def load(self, report=None):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'result.json'
            path.write_text(json.dumps(report or self.audit.report))
            return tool.load_resume(path)

    def ready(self):
        self.audit.report['reset']['status'] = 'awaiting_batches'

    def test_all_twelve_duplicate_127_replies_skip_without_writes(self):
        self.full()
        chooser = Mock(side_effect=AssertionError('must not prompt'))
        self.engine.reset_phase(choose=chooser)
        self.assertEqual(self.audit.report['reset']['choices'], ['skip'])
        self.assertEqual(len(self.audit.report['reset']['scans'][0]), 12)
        self.assertFalse(self.bus.changes)

    def test_partial_127_requires_explicit_choice(self):
        self.bus.add_batch(1)
        chooser = Mock(return_value='skip')
        self.engine.reset_phase(choose=chooser)
        chooser.assert_called_once_with(False)
        self.assertFalse(self.bus.changes)

    def test_one_non127_does_not_require_twelve_uids(self):
        self.bus.motors['can0', 20] = ['0000000000000001']
        self.assertEqual(self.engine.scan_reset(), 'reset')

    def test_no_response_and_excess_count_block(self):
        with self.assertRaisesRegex(RuntimeError, 'No identity replies at all'):
            self.engine.scan_reset()
        self.full()
        self.bus.motors['can0', 127].append('ffffffffffffffff')
        with self.assertRaisesRegex(RuntimeError, 'exceeds'):
            self.engine.scan_reset()
        self.assertFalse(self.bus.changes)

    def test_uid_location_change_blocks(self):
        self.full()
        self.bus.motors['can1', 126] = [self.bus.motors['can0', 127][0]]
        with self.assertRaisesRegex(RuntimeError, 'unstable'):
            self.engine.scan_reset()

    def test_unstable_all127_count_is_uncertain(self):
        self.full()
        self.engine.scan_reset()
        scans = copy.deepcopy(self.audit.report['reset']['scans'])
        scans[1].pop()
        self.assertEqual(reset.classify_scans(scans), 'uncertain')

    def test_reset_range_pacing_no_queries_and_preserve_existing127(self):
        self.full((0, 31, 127))
        before = sorted(u for v in self.bus.motors.values() for u in v)
        self.engine.reset_all()
        expected = [(b, reset.reset_command(7, i, 0)) for i in range(127) for b in tool.BUSES]
        self.assertEqual(self.bus.changes, expected)
        self.assertEqual(len(self.bus.tx), 1016)
        self.assertEqual({c >> 24 for _, c, _ in self.bus.tx}, {4, 7})
        self.assertTrue(all((c & 255) != 127 and d == tool.ZERO for _, c, d in self.bus.tx))
        self.assertEqual(sorted(u for v in self.bus.motors.values() for u in v), before)
        self.assertTrue(all(len(self.bus.motors[b, 127]) == 3 for b in tool.BUSES))
        self.assertTrue(all(r['status'] == 'sent' for r in self.audit.report['reset']['attempts'][0]))
        self.assertGreater(self.clock.now, 10)

    def test_send_failure_is_pending_and_disarmed_no_retry(self):
        self.bus.send_error = OSError('send failed')
        with self.assertRaises(OSError):
            self.engine.reset_all()
        self.assertEqual(len(self.bus.changes), 1)
        self.assertIsNone(self.bus.armed)
        self.assertEqual(self.audit.report['reset']['attempts'][0][0]['status'], 'pending_or_uncertain')
        self.assertEqual(self.load()['reset']['status'], 'writing')

    def test_journal_failure_prevents_first_stop_and_write(self):
        original = self.audit.save
        def save():
            if self.audit.report['reset']['attempts'] and self.audit.report['reset']['attempts'][0]:
                raise tool.JournalError('disk full')
            original()
        self.audit.save = save
        with self.assertRaises(tool.JournalError):
            self.engine.reset_all()
        self.assertFalse(self.bus.tx)

    def test_receive_error_aborts_before_next_write(self):
        original = self.bus.receive
        def receive(timeout):
            if self.bus.changes:
                raise RuntimeError('BUS-OFF / overflow')
            return original(timeout)
        self.bus.receive = receive
        with self.assertRaisesRegex(RuntimeError, 'BUS-OFF'):
            self.engine.reset_all()
        self.assertEqual(len(self.bus.changes), 1)

    def test_interrupted_resume_batches_requires_choice_no_replay(self):
        self.audit.report['reset']['status'] = 'writing'
        chooser = Mock(return_value='resume_batches')
        self.engine.reset_phase(resuming=True, choose=chooser)
        chooser.assert_called_once_with(True)
        self.assertFalse(self.bus.tx)
        self.assertEqual(self.load()['reset']['choices'], ['resume_batches'])

    def test_explicit_resume_reset_records_new_attempt(self):
        self.audit.report['reset']['status'] = 'writing'
        self.audit.report['reset']['attempts'] = [[]]
        self.engine.reset_phase(resuming=True, choose=lambda _: 'resume_reset')
        self.assertEqual(len(self.audit.report['reset']['attempts']), 2)
        self.assertEqual(len(self.bus.changes), 508)
        self.assertEqual(self.load()['reset']['status'], 'awaiting_batches')

    def test_ready_resume_never_restarts_reset(self):
        self.ready()
        self.engine.reset_phase(resuming=True, choose=Mock(side_effect=AssertionError))
        self.assertFalse(self.bus.tx)

    def test_prompts_no_default_and_quit(self):
        with patch('builtins.input', side_effect=['', 'bad', 's']):
            self.assertEqual(reset.choose_reset(), 'skip')
        with patch('builtins.input', return_value='q'):
            with self.assertRaises(KeyboardInterrupt):
                reset.choose_reset(True)

    def test_three_cumulative_batches_and_final_unique_uids(self):
        self.ready()
        for stage in (1, 2, 3):
            self.bus.add_batch(stage)
            self.engine.stage(stage)
            self.assertEqual(len(self.engine.completed), stage * 4)
        self.assertEqual(len(set(self.engine.completed.values())), 12)
        self.assertEqual(len(self.bus.changes), 12)
        self.assertEqual(len(self.load()['completed']), 12)

    def test_new_batch_non127_rejected_before_stop(self):
        self.ready()
        self.bus.add_batch(1)
        self.bus.motors['can0', 4] = self.bus.motors.pop(('can0', 127))
        with self.assertRaisesRegex(RuntimeError, 'must have ID127'):
            self.engine.stage(1)
        self.assertEqual({c >> 24 for _, c, _ in self.bus.tx}, {0})

    def test_partial_batch_resume_skips_already_changed_uid(self):
        self.ready()
        self.bus.add_batch(1)
        self.bus.no_ack.add('can1')
        with self.assertRaises(TimeoutError):
            self.engine.stage(1)
        resumed = self.load()
        self.assertEqual(resumed['changes'][1]['status'], 'change_pending_or_uncertain')
        self.bus.no_ack.clear()
        self.engine.stage(1, retry=True)
        self.assertEqual(len(self.bus.changes), 4)

    def test_changed_uid_and_missing_previous_batch_block(self):
        self.ready()
        self.bus.add_batch(1)
        self.engine.stage(1)
        self.bus.add_batch(2)
        self.bus.motors['can0', 1] = ['ffffffffffffffff']
        with self.assertRaises(RuntimeError):
            self.engine.stage(2)
        self.assertEqual(len(self.bus.changes), 4)

    def test_isolated_mode_and_early_batches_rejected(self):
        self.bus.add_batch(1)
        with self.assertRaises(ValueError):
            self.engine.stage(1)
        self.ready()
        with self.assertRaises(ValueError):
            self.engine.stage(1, wiring='isolated')

    def test_reset_allowlist_cannot_enable_zero_or_change127(self):
        for kind in (1, 3, 6, 18, 22, 23, 25):
            with self.assertRaises(ValueError):
                tool.validate_tx('can0', kind << 24, tool.ZERO, 0, reset.ResetArm('can0', 0))
        for arm in (None, reset.ResetArm('can0', 127), reset.ResetArm('can1', 0)):
            with self.assertRaises(ValueError):
                tool.validate_tx('can0', reset.reset_command(7, 0, 0), tool.ZERO, 0, arm)

    def test_dry_run_no_hardware_or_logs(self):
        with patch.object(tool, 'CANBus', side_effect=AssertionError), patch.object(tool, 'Audit', side_effect=AssertionError):
            self.assertEqual(tool.main(['--reset-first', '--dry-run', '--apply']), 0)

    def test_corrupt_reset_journal_rejected(self):
        self.audit.report['reset']['attempts'] = [[dict(bus='can0', old_id=127, new_id=127, status='sent')]]
        with self.assertRaises(ValueError):
            self.load()

    def test_v2_log_still_loads_as_original_mode(self):
        self.audit.report.pop('reset_first')
        self.audit.report.pop('reset')
        self.audit.report['schema_version'] = 2
        self.assertFalse(self.load()['reset_first'])


    def test_failed_preflight_log_can_resume_but_must_scan_again(self):
        with self.assertRaises(RuntimeError):
            self.engine.scan_reset()
        self.assertEqual(self.load()['reset']['status'], 'scanning')
        self.full()
        self.engine.reset_phase(resuming=True, choose=Mock(side_effect=AssertionError))
        self.assertEqual(self.audit.report['reset']['choices'], ['skip'])

    @unittest.skipUnless(tool.sys.platform == 'linux', 'Linux CLI lifecycle')
    def test_cli_full_reset_then_cumulative_batches_and_cleanup_failure(self):
        for cleanup_errors in ([], ['cleanup failed']):
            with self.subTest(cleanup_errors=cleanup_errors), tempfile.TemporaryDirectory() as directory:
                self.bus.motors.clear()
                self.bus.tx.clear()
                self.full((1, 2, 127))
                self.bus.close = Mock()
                hardware = Mock()
                hardware.close.return_value = cleanup_errors
                real_engine = tool.Programmer
                def prompt(target, reset_first):
                    self.assertTrue(reset_first)
                    self.assertEqual(self.bus.close.call_count, target)
                    if target == 1:
                        self.bus.motors.clear()
                    self.bus.add_batch(target)
                output = Path(directory) / 'run'
                with patch.object(tool, 'Hardware', return_value=hardware), \
                        patch.object(tool, 'CANBus', return_value=self.bus), \
                        patch.object(tool, 'Programmer', side_effect=lambda b,a,h,**kw:
                                     real_engine(b,a,h,clock=self.clock,**kw)), \
                        patch.object(tool, 'prompt_stage', side_effect=prompt), \
                        patch.object(tool.os, 'geteuid', return_value=1000), \
                        patch.object(tool.sys.stdin, 'isatty', return_value=True), \
                        contextlib.redirect_stderr(io.StringIO()):
                    result = tool.main(['--apply','--reset-first','--output',str(output)])
                report = json.loads((output/'result.json').read_text())
                self.assertEqual(result, 1 if cleanup_errors else 0)
                self.assertEqual(report['passed'], not cleanup_errors)
                self.assertEqual(len(report['final_motors']),12)
                self.assertEqual(len(self.bus.changes),520)
                self.assertEqual(report['reset']['status'],'awaiting_batches')
                self.assertEqual(self.bus.close.call_count,4)

    @unittest.skipUnless(tool.sys.platform == 'linux', 'Linux CLI lifecycle')
    def test_cli_reset_failure_saves_uncertain_and_never_starts_batch(self):
        self.full((1,2,127))
        self.bus.send_error = OSError('send failure')
        self.bus.close = Mock()
        hardware = Mock()
        hardware.close.return_value = []
        real_engine = tool.Programmer
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)/'run'
            with patch.object(tool,'Hardware',return_value=hardware), \
                    patch.object(tool,'CANBus',return_value=self.bus), \
                    patch.object(tool,'Programmer',side_effect=lambda b,a,h,**kw:
                                 real_engine(b,a,h,clock=self.clock,**kw)), \
                    patch.object(tool,'prompt_stage',side_effect=AssertionError), \
                    patch.object(tool.os,'geteuid',return_value=1000), \
                    patch.object(tool.sys.stdin,'isatty',return_value=True), \
                    contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(tool.main(['--apply','--reset-first','--output',str(output)]),1)
            resumed = tool.load_resume(output/'result.json')
            self.assertEqual(resumed['reset']['status'],'writing')
            self.assertEqual(resumed['stages'],[])
            self.assertEqual(len(self.bus.changes),1)
            self.bus.close.assert_called_once()


if __name__ == '__main__':
    unittest.main()
