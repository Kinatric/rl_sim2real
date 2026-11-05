"""Retry/resume regressions using only in-memory motors and temporary journals."""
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


class RetryTests(unittest.TestCase):
    def setUp(self):
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
        self.clock, self.audit = fixtures.Clock(), fixtures.MemoryAudit()
        self.audit.report.update(interfaces=list(tool.BUSES), host_id=0)
        self.bus = fixtures.FakeBus(self.clock)
        self.engine = tool.Programmer(self.bus, self.audit, clock=self.clock)
        for stage in (1, 2):
            self.bus.add_batch(stage)
            self.engine.stage(stage)
        self.old = dict(self.engine.completed)
        self.bus.add_batch(3)

    def partial(self):
        self.bus.no_ack.add('can1')
        with self.assertRaises(TimeoutError):
            self.engine.stage(3)
        self.assertEqual(len(self.bus.changes), 10)

    def load(self, report=None):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'result.json'
            path.write_text(json.dumps(self.audit.report if report is None else report))
            original = path.read_bytes()
            loaded = tool.load_resume(path)
            self.assertEqual(path.read_bytes(), original)
            return loaded

    def continue_from(self, resume):
        audit = fixtures.MemoryAudit()
        audit.report.update(stages=resume['stages'], changes=resume['changes'],
                            verified_motors=tool.rows(resume['completed']))
        engine = tool.Programmer(self.bus, audit, clock=self.clock)
        engine.completed, engine.next_stage = resume['completed'], resume['next_stage']
        engine.stage(resume['next_stage'], retry=resume['retry_stage'])
        return engine, audit

    def test_third_batch_missing_motor_can_retry_without_repeating_first_two(self):
        missing = self.bus.motors.pop(('can3', 127))
        with self.assertRaisesRegex(RuntimeError, 'missing'):
            self.engine.stage(3)
        self.assertEqual(len(self.bus.changes), 8)
        self.bus.motors['can3', 127] = missing
        self.engine.stage(3, retry=True)
        self.assertEqual(len(self.bus.changes), 12)
        self.assertTrue(all(c == 0x0703007f for _, c in self.bus.changes[8:]))
        self.assertEqual({k: self.engine.completed[k] for k in self.old}, self.old)

    def test_lost_ack_reconciles_actual_new_id_and_skips_it(self):
        self.partial()
        self.bus.no_ack.clear()
        self.engine.stage(3, retry=True)
        self.assertEqual(self.bus.changes[10:], [('can2', 0x0703007f), ('can3', 0x0703007f)])
        self.assertEqual(len(self.audit.report['changes']), 12)
        self.assertEqual(len(self.audit.report['stages']), 3)
        recovered = self.audit.report['changes'][9]
        self.assertEqual(recovered['recovery_observations'][0]['previous_status'], 'change_pending_or_uncertain')
        self.assertEqual(recovered['recovery_observations'][0]['observed_id'], 3)

    def test_confirmed_same_uid_at_127_can_receive_new_attempt(self):
        def ignored(bus, ident):
            self.bus.motors[bus, 127] = self.bus.motors.pop((bus, ident))
        self.bus.change_hook = ignored
        self.bus.no_ack.add('can0')
        with self.assertRaises(TimeoutError):
            self.engine.stage(3)
        self.assertEqual(len(self.bus.changes), 9)
        self.bus.change_hook = None
        self.bus.no_ack.clear()
        self.engine.stage(3, retry=True)
        self.assertEqual(len(self.bus.changes), 13)
        self.assertEqual(self.audit.report['changes'][8]['recovery_observations'][0]['observed_id'], 127)
        self.assertTrue(all(c == 0x0703007f for _, c in self.bus.changes[8:]))

    def test_partial_third_batch_survives_restart(self):
        self.partial()
        resume = self.load()
        self.assertEqual(resume['next_stage'], 3)
        self.assertTrue(resume['retry_stage'])
        self.assertEqual(len(resume['completed']), 9)
        self.bus.no_ack.clear()
        engine, audit = self.continue_from(resume)
        self.assertEqual(len(engine.completed), 12)
        self.assertEqual(len(self.bus.changes), 12)
        self.assertTrue(all(r['status'] == 'id_verified' for r in audit.report['changes']))

    def test_partial_first_batch_can_resume(self):
        audit, bus = fixtures.MemoryAudit(), fixtures.FakeBus(self.clock)
        audit.report.update(interfaces=list(tool.BUSES), host_id=0)
        engine = tool.Programmer(bus, audit, clock=self.clock)
        bus.add_batch(1)
        bus.no_ack.add('can0')
        with self.assertRaises(TimeoutError):
            engine.stage(1)
        resume = self.load(audit.report)
        self.assertEqual(resume['next_stage'], 1)
        self.assertTrue(resume['retry_stage'])
        self.assertEqual(resume['completed'], {})

    def test_stop_failure_can_retry_without_duplicate_journal_entries(self):
        self.bus.stop_reply = False
        with self.assertRaises(TimeoutError):
            self.engine.stage(3)
        self.bus.stop_reply = True
        self.engine.stage(3, retry=True)
        self.assertEqual(len(self.audit.report['changes']), 12)
        self.assertEqual(len(self.bus.changes), 12)

    def test_recovery_refuses_changed_uid_missing_and_extra_motor(self):
        self.partial()
        baseline = copy.deepcopy(self.bus.motors)
        alterations = (
            lambda m: m.__setitem__(('can0', 1), ['9999999999999999']),
            lambda m: m.__setitem__(('can1', 3), ['9999999999999999']),
            lambda m: m.__setitem__(('can2', 127), ['9999999999999999']),
            lambda m: m.__setitem__(('can1', 127), ['9999999999999999']),
            lambda m: m.pop(('can1', 3)),
            lambda m: m.__setitem__(('can2', 20), ['9999999999999999']),
        )
        for change in alterations:
            self.bus.motors = copy.deepcopy(baseline)
            change(self.bus.motors)
            with self.assertRaises(RuntimeError):
                self.engine.stage(3, retry=True)
            self.assertEqual(len(self.bus.changes), 10)

    def test_verified_id_reverting_to_127_is_not_automatically_reprogrammed(self):
        self.partial()
        self.bus.motors['can0', 127] = self.bus.motors.pop(('can0', 3))
        with self.assertRaisesRegex(RuntimeError, 'was not retained'):
            self.engine.stage(3, retry=True)
        self.assertEqual(len(self.bus.changes), 10)

    def test_failed_final_health_check_can_reverify_without_writes(self):
        self.engine.stage(3)
        self.engine.stage(3, retry=True)
        self.assertEqual(len(self.bus.changes), 12)
        resume = self.load()
        self.assertEqual(resume['next_stage'], 3)
        self.continue_from(resume)
        self.assertEqual(len(self.bus.changes), 12)
        self.audit.report['passed'] = True
        with self.assertRaisesRegex(ValueError, 'All three batches have succeeded'):
            self.load()

    def test_malformed_partial_journal_refused(self):
        self.partial()
        for mutate in (
            lambda r: r['changes'].pop(),
            lambda r: r['stages'][-1]['before'].pop(),
            lambda r: r['changes'][-1].update(status='unknown'),
            lambda r: r['stages'][-1].update(status='verified'),
        ):
            report = copy.deepcopy(self.audit.report)
            mutate(report)
            with self.assertRaises((ValueError, RuntimeError)):
                self.load(report)

    def test_partial_resume_dry_run_never_opens_hardware(self):
        self.partial()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'result.json'
            path.write_text(json.dumps(self.audit.report))
            with patch.object(tool, 'CANBus', side_effect=AssertionError('hardware')), \
                    patch.object(tool, 'Hardware', side_effect=AssertionError('hardware')), \
                    patch.object(tool, 'Audit', side_effect=AssertionError('journal')):
                self.assertEqual(tool.main(['--dry-run', '--apply', '--resume-from', str(path)]), 0)


class MonitoringRetryTests(unittest.TestCase):
    def test_failed_window_is_saved_before_new_baseline(self):
        audit = fixtures.MemoryAudit()
        hardware = tool.Hardware(audit)
        state = {'flags': ['UP'], 'mtu': 16, 'stats64': {'rx': {'errors': 0}},
                 'linkinfo': {'info_data': {'state': 'ERROR-ACTIVE', 'bittiming': {'bitrate': 1000000}}}}
        with patch.object(tool, 'assert_no_controller'), \
                patch.object(tool, 'link_state', side_effect=lambda _: copy.deepcopy(state)):
            hardware.begin_stage(3, settle=lambda _: None)
            state['stats64']['rx']['errors'] = 1
            with self.assertRaises(RuntimeError):
                hardware.check()
            hardware.fail_stage(3, 'communication failure')
            self.assertIsNone(hardware.active_baseline)
            hardware.begin_stage(3, settle=lambda _: None)
            hardware.end_stage()
        self.assertEqual([r['status'] for r in audit.report['batch_monitoring']], ['failed', 'verified'])
        self.assertEqual(len(audit.report['attempt_errors']), 1)

    def test_retry_prompt_requires_human_and_can_save_exit(self):
        with contextlib.redirect_stdout(io.StringIO()), patch('builtins.input', side_effect=['bad', 'r']):
            tool.prompt_retry(3)
        with contextlib.redirect_stdout(io.StringIO()), patch('builtins.input', return_value='q'):
            with self.assertRaises(KeyboardInterrupt):
                tool.prompt_retry(3)


@unittest.skipUnless(sys.platform == 'linux', 'Linux CLI lifecycle')
class InteractiveRetryTests(unittest.TestCase):
    def run_cli(self, quit_after_error=False, fail_end=False, failure_stage=3):
        clock, bus = fixtures.Clock(), fixtures.FakeBus(fixtures.Clock())
        bus.clock = clock
        bus.close = Mock()
        hardware = Mock()
        hardware.close.return_value = []
        real_programmer = tool.Programmer
        prompted, retry_count = [], []

        def prompt(target):
            prompted.append(target)
            bus.add_batch(target)
            if target == failure_stage and not fail_end:
                bus.no_ack.add('can1')

        def retry(target):
            self.assertEqual(target, failure_stage)
            retry_count.append(target)
            self.assertEqual(bus.close.call_count, failure_stage)
            self.assertEqual(len(bus.changes), failure_stage * 4 if fail_end else (failure_stage - 1) * 4 + 2)
            if quit_after_error:
                raise KeyboardInterrupt('save and quit')
            bus.no_ack.clear()

        if fail_end:
            hardware.end_stage.side_effect = ([None] * (failure_stage - 1)
                                              + [RuntimeError('post-scan failure')]
                                              + [None] * (4 - failure_stage))
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'run'
            with patch.object(tool, 'Hardware', return_value=hardware), \
                    patch.object(tool, 'CANBus', return_value=bus) as factory, \
                    patch.object(tool, 'Programmer', side_effect=lambda b, a, h, **kw:
                                 real_programmer(b, a, h, clock=clock, **kw)), \
                    patch.object(tool, 'prompt_stage', side_effect=prompt), \
                    patch.object(tool, 'prompt_retry', side_effect=retry), \
                    patch.object(tool.os, 'geteuid', return_value=1000), \
                    patch.object(sys.stdin, 'isatty', return_value=True), \
                    contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                result = tool.main(['--apply', '--output', str(output)])
            report = json.loads((output / 'result.json').read_text())
            if quit_after_error:
                resume = tool.load_resume(output / 'result.json')
                self.assertTrue(resume['retry_stage'])
                self.assertEqual(resume['next_stage'], failure_stage)
        self.assertEqual(prompted, list(range(1, failure_stage + 1)) if quit_after_error else [1, 2, 3])
        self.assertEqual(retry_count, [failure_stage])
        self.assertEqual(factory.call_count, failure_stage if quit_after_error else 4)
        hardware.fail_stage.assert_called_once()
        hardware.close.assert_called_once()
        return result, report, bus

    def test_third_stage_failure_stays_in_program_and_completes_on_enter(self):
        result, report, bus = self.run_cli()
        self.assertEqual(result, 0)
        self.assertTrue(report['passed'])
        self.assertEqual(len(bus.changes), 12)
        self.assertEqual(bus.changes[10:], [('can2', 0x0703007f), ('can3', 0x0703007f)])

    def test_user_can_quit_with_partial_progress_for_later_resume(self):
        result, report, bus = self.run_cli(quit_after_error=True)
        self.assertEqual(result, 1)
        self.assertFalse(report['passed'])
        self.assertEqual(len(bus.changes), 10)

    def test_final_health_failure_retries_verification_only(self):
        result, report, bus = self.run_cli(fail_end=True)
        self.assertEqual(result, 0)
        self.assertTrue(report['passed'])
        self.assertEqual(len(bus.changes), 12)

    def test_first_stage_failure_continues_then_finishes_second_and_third(self):
        result, report, bus = self.run_cli(failure_stage=1)
        self.assertEqual(result, 0)
        self.assertTrue(report['passed'])
        self.assertEqual(bus.changes[:4], [(b, 0x0701007f) for b in tool.BUSES])
        self.assertEqual(len(bus.changes), 12)

    def test_second_stage_failure_preserves_first_stage_and_continues(self):
        result, report, bus = self.run_cli(failure_stage=2)
        self.assertEqual(result, 0)
        self.assertTrue(report['passed'])
        self.assertEqual(bus.changes[4:8], [(b, 0x0702007f) for b in tool.BUSES])
        self.assertEqual(len(bus.changes), 12)

    def test_first_stage_can_save_and_quit_after_partial_failure(self):
        result, report, bus = self.run_cli(failure_stage=1, quit_after_error=True)
        self.assertEqual(result, 1)
        self.assertFalse(report['passed'])
        self.assertEqual(len(bus.changes), 2)

    def test_second_stage_can_save_and_quit_after_partial_failure(self):
        result, report, bus = self.run_cli(failure_stage=2, quit_after_error=True)
        self.assertEqual(result, 1)
        self.assertFalse(report['passed'])
        self.assertEqual(len(bus.changes), 6)

    def run_resume(self, failure_stage):
        clock, audit = fixtures.Clock(), fixtures.MemoryAudit()
        audit.report.update(interfaces=list(tool.BUSES), host_id=0)
        bus = fixtures.FakeBus(clock)
        engine = tool.Programmer(bus, audit, clock=clock)
        with contextlib.redirect_stdout(io.StringIO()):
            for target in range(1, failure_stage):
                bus.add_batch(target)
                engine.stage(target)
            previous = dict(engine.completed)
            bus.add_batch(failure_stage)
            bus.no_ack.add('can1')
            with self.assertRaises(TimeoutError):
                engine.stage(failure_stage)
        sent_before_resume = len(bus.changes)
        bus.no_ack.clear()
        bus.close = Mock()
        hardware = Mock()
        hardware.close.return_value = []
        real_programmer = tool.Programmer
        prompted, recovered = [], []

        def prompt(target):
            prompted.append(target)
            bus.add_batch(target)

        with tempfile.TemporaryDirectory() as directory:
            source, output = Path(directory) / 'partial.json', Path(directory) / 'continued'
            source.write_text(json.dumps(audit.report))
            original = source.read_bytes()
            with patch.object(tool, 'Hardware', return_value=hardware), \
                    patch.object(tool, 'CANBus', return_value=bus), \
                    patch.object(tool, 'Programmer', side_effect=lambda b, a, h, **kw:
                                 real_programmer(b, a, h, clock=clock, **kw)), \
                    patch.object(tool, 'prompt_stage', side_effect=prompt), \
                    patch.object(tool, 'prompt_retry', side_effect=lambda target: recovered.append(target)), \
                    patch.object(tool.os, 'geteuid', return_value=1000), \
                    patch.object(sys.stdin, 'isatty', return_value=True), \
                    contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                result = tool.main(['--apply', '--resume-from', str(source), '--output', str(output)])
            report = json.loads((output / 'result.json').read_text())
            self.assertEqual(source.read_bytes(), original)
        self.assertEqual(result, 0)
        self.assertTrue(report['passed'])
        self.assertEqual(recovered, [failure_stage])
        self.assertEqual(prompted, list(range(failure_stage + 1, 4)))
        self.assertEqual(len(bus.changes), 12)
        self.assertEqual(bus.changes[sent_before_resume:sent_before_resume + 2],
                         [(b, tool.command(7, 127, new_id=failure_stage)) for b in ('can2', 'can3')])
        for key, uid in previous.items():
            self.assertEqual(bus.motors[key], [uid])

    def test_restart_resumes_partial_first_stage_without_rewriting_successes(self):
        self.run_resume(1)

    def test_restart_resumes_partial_second_stage_without_repeating_first(self):
        self.run_resume(2)


if __name__ == '__main__':
    unittest.main(verbosity=2)
