#!/usr/bin/env python3
"""Dual-input software replay. No physical input, CAN, IMU or motor is opened."""
import io
import signal
import unittest
from unittest.mock import patch, mock_open

import select_d2_launcher as boot


class Clock:
    now = 10.
    def __call__(self):
        return self.now
    def advance(self, seconds=.02):
        self.now += seconds


def usb_event(kind, number, value, initial=False):
    return (0, value, kind | (boot.INITIAL if initial else 0), number)


class USB:
    name = 'software TGZ'
    def __init__(self, held=False, initialized=True):
        self.gate = boot.SelectGate(8, 11, 6)
        self.events, self.error, self.closed = [], None, False
        if initialized:
            self.initialize(held)
    def initialize(self, held=False):
        self.events += [usb_event(boot.AXIS, i, -32767 if i in (2, 5) else 0, True) for i in range(8)]
        self.events += [usb_event(boot.BUTTON, i, int(held and i == 6), True) for i in range(11)]
    def select(self, value):
        self.events.append(usb_event(boot.BUTTON, 6, value))
    def read(self, timeout_ms=0):
        if self.error:
            raise self.error
        events, self.events = self.events, []
        return events
    def close(self):
        self.closed = True


class Radio:
    name = 'software LiteRadio 4'
    def __init__(self, clock):
        self.clock, self.gate = clock, boot.d2_literadio4.StartGate()
        self.events, self.latest = [], None
        self.accept_after = clock()
        self.error, self.closed, self.discards = None, False, 0
    def frame(self, sa=0, **kwargs):
        axes = [16384, 16384, sa, 16393, 32767, 16384, 32767, kwargs.get('sd', 0)]
        self.latest = (self.clock(), boot.d2_literadio4.Report(tuple(axes), kwargs.get('buttons', 0)))
        self.events.append(self.latest)
    def read(self, timeout_ms=0):
        if self.error:
            error, self.error = self.error, None
            if isinstance(error, boot.d2_literadio4.ReportTimeout):
                self.discard_pending()
            raise error
        events, self.events = self.events, []
        return events
    def discard_pending(self):
        self.events.clear()
        self.accept_after = self.clock()
        self.gate.cancel()
        self.discards += 1
    def can_start(self):
        return bool(self.latest and self.latest[0] > self.accept_after and
                    self.clock() - self.latest[0] <= boot.d2_literadio4.REPORT_TIMEOUT and
                    self.latest[1].sa and self.latest[1].startup_safe())
    def close(self):
        self.closed = True


class Child:
    def __init__(self):
        self.running = self.stopping = self.exited = False
        self.command, self.starts, self.stops = None, [], []
    def start(self):
        assert not self.running
        self.starts.append(list(self.command))
        self.running = True
    def stop(self, reason, graceful=False):
        if self.running:
            self.stopping = True
            self.stops.append((reason, graceful))
    def tick(self):
        if self.exited:
            self.running = self.stopping = self.exited = False
            return True
        return False


class AutoChecks(unittest.TestCase):
    def setUp(self):
        self.clock, self.child = Clock(), Child()
        self.devices = {}
        self.attempts = []
        def factory(name):
            def create(path):
                self.attempts.append((name, path, self.clock()))
                if name not in self.devices:
                    raise FileNotFoundError(path)
                return self.devices[name]
            return create
        self.auto = boot.AutoLauncher(self.child, check=lambda: None, clock=self.clock,
                                     factories={name: factory(name) for name in ('xbox', 'literadio4')})
    def tick(self, seconds=.02, sa=None):
        self.clock.advance(seconds)
        if sa is not None:
            self.devices['literadio4'].frame(sa)
        self.auto.step()
    def add_usb(self, **kwargs):
        self.devices['xbox'] = USB(**kwargs)
        return self.devices['xbox']
    def add_radio(self):
        self.devices['literadio4'] = Radio(self.clock)
        return self.devices['literadio4']
    def radio_start(self):
        self.tick(sa=0)  # device selected; this report cannot arm it
        self.tick(sa=0)
        self.tick(.12, sa=0)
        self.tick(sa=32767)
        self.assertEqual(self.auto.owner, 'literadio4')
    def usb_start(self):
        pad = self.devices['xbox']
        pad.select(1); self.tick()
        pad.select(0); self.tick()
        self.assertEqual(self.auto.owner, 'xbox')

    def test_no_devices_retry_once_per_second(self):
        self.tick()
        for _ in range(10): self.tick()
        self.assertEqual(len(self.attempts), 2)
        self.tick(1.)
        self.assertEqual(len(self.attempts), 4)
        self.assertIsNone(self.auto.selected)
        self.assertFalse(self.child.starts)

    def test_usb_only_and_explicit_native_arguments(self):
        self.add_usb(); self.tick(); self.usb_start()
        command = self.child.starts[0]
        self.assertEqual(command[command.index('--joystick-profile') + 1], 'xbox')
        self.assertEqual(command[command.index('--joystick-device') + 1], boot.DEVICE)

    def test_radio_only_and_explicit_native_arguments(self):
        self.add_radio(); self.radio_start()
        command = self.child.starts[0]
        self.assertEqual(command[command.index('--joystick-profile') + 1], 'literadio4')
        self.assertEqual(command[command.index('--joystick-device') + 1], boot.d2_literadio4.DEVICE)

    def test_both_present_usb_priority_even_non_neutral(self):
        pad = self.add_usb(); self.add_radio()
        pad.events.append(usb_event(boot.AXIS, 1, 12000))
        self.tick(sa=0)
        self.assertEqual(self.auto.selected, 'xbox')
        self.tick(.12, sa=32767)
        self.assertFalse(self.child.starts)
        pad.select(1); pad.select(0); self.tick()
        self.assertFalse(self.child.starts)  # original Xbox neutral gate retained

    def test_uninitialized_usb_does_not_block_radio(self):
        self.add_usb(initialized=False); self.add_radio(); self.radio_start()
        self.assertEqual(len(self.child.starts), 1)

    def test_idle_usb_arrival_wins_before_radio_start_batch(self):
        self.add_radio(); self.tick(sa=0); self.tick(sa=0); self.tick(.12, sa=0)
        self.add_usb(); self.tick(1., sa=32767)
        self.assertEqual(self.auto.selected, 'xbox')
        self.assertFalse(self.child.starts)

    def test_usb_arrives_during_preflight_cancels_radio_start(self):
        self.add_radio(); self.tick(sa=0); self.tick(sa=0); self.tick(.12, sa=0)
        def preflight():
            self.add_usb(); self.clock.advance(1.)
        self.auto.launcher.check = preflight
        self.tick(sa=32767)
        self.assertFalse(self.child.starts)
        self.tick()
        self.assertEqual(self.auto.selected, 'xbox')

    def test_running_radio_ignores_usb_buttons_arrival_and_disconnect(self):
        self.add_radio(); self.radio_start()
        pad = self.add_usb(); self.tick(1., sa=32767)
        pad.select(1); pad.select(0); self.tick(sa=32767)
        self.assertEqual(self.auto.owner, 'literadio4')
        self.assertEqual(len(self.child.starts), 1)
        self.assertFalse(self.child.stops)
        pad.error = OSError('USB removed'); self.tick(sa=32767)
        self.assertFalse(self.child.stops)

    def test_running_usb_ignores_radio_sa_timeout_and_disconnect(self):
        self.add_usb(); radio = self.add_radio(); self.tick(sa=0); self.usb_start()
        self.tick(sa=32767); self.tick(sa=0)
        radio.error = boot.d2_literadio4.ReportTimeout(1); self.tick()
        self.assertFalse(radio.closed)
        radio.error = OSError('Bluetooth gone'); self.tick()
        self.assertFalse(self.child.stops)
        self.assertEqual(self.auto.owner, 'xbox')

    def test_radio_report_timeout_keeps_receiver_and_owner_until_cleanup(self):
        radio = self.add_radio(); self.radio_start()
        self.add_usb()
        radio.error = boot.d2_literadio4.ReportTimeout(1); self.tick(1.)
        self.assertIn(('input_timeout', True), self.child.stops)
        self.assertFalse(radio.closed)
        self.assertEqual(self.auto.owner, 'literadio4')
        self.assertEqual(self.auto.selected, 'literadio4')
        self.tick(sa=32767)
        self.assertEqual(len(self.child.starts), 1)
        self.child.exited = True; self.tick(sa=32767)
        self.assertEqual(self.auto.selected, 'xbox')
        self.assertIsNone(self.auto.owner)
        self.usb_start()
        self.assertEqual(len(self.child.starts), 2)

    def test_active_usb_disconnect_finishes_before_radio_selection(self):
        pad = self.add_usb(); self.add_radio(); self.tick(sa=0); self.usb_start()
        pad.error = OSError('USB removed'); self.tick(sa=0)
        self.assertEqual(self.child.stops, [('joystick disconnected/read failed', False)])
        self.assertEqual(self.auto.selected, 'xbox')
        del self.devices['xbox']
        self.child.exited = True; self.tick(sa=32767)
        self.assertEqual(self.auto.selected, 'literadio4')
        self.tick(.2, sa=32767)
        self.assertEqual(len(self.child.starts), 1)
        self.tick(sa=0); self.tick(.12, sa=0); self.tick(sa=32767)
        self.assertEqual(len(self.child.starts), 2)

    def test_queued_usb_gesture_at_cleanup_does_not_restart(self):
        self.add_radio(); self.radio_start()
        pad = self.add_usb(); self.tick(1., sa=32767)
        pad.select(1); pad.select(0)
        self.child.exited = True; self.tick()
        self.assertEqual(self.auto.selected, 'xbox')
        self.assertEqual(len(self.child.starts), 1)
        self.usb_start()
        self.assertEqual(len(self.child.starts), 2)

    def test_held_usb_select_at_selection_requires_new_press(self):
        pad = self.add_usb(held=True); self.tick()
        pad.select(0); self.tick()
        self.assertFalse(self.child.starts)
        self.usb_start()

    def test_held_sa_at_selection_requires_off_then_on(self):
        self.add_radio(); self.tick(sa=32767); self.tick(.2, sa=32767)
        self.assertFalse(self.child.starts)
        self.tick(sa=0); self.tick(.12, sa=0); self.tick(sa=32767)
        self.assertEqual(len(self.child.starts), 1)

    def test_idle_usb_removal_selects_radio_but_discards_queued_sa(self):
        pad = self.add_usb(); self.add_radio(); self.tick(sa=0)
        self.tick(.12, sa=0)
        pad.error = OSError('removed'); self.tick(sa=32767)
        self.assertEqual(self.auto.selected, 'literadio4')
        self.tick(sa=32767)
        self.assertFalse(self.child.starts)

    def test_selected_start_and_stop_preserve_existing_gestures(self):
        pad = self.add_usb(); self.tick(); self.usb_start()
        pad.select(1); self.tick()
        self.assertEqual(self.child.stops, [('remote stop gesture', True)])

    def test_radio_stop_uses_its_sa(self):
        self.add_radio(); self.radio_start(); self.tick(sa=0)
        self.assertEqual(self.child.stops, [('remote stop gesture', True)])

    def test_reselection_does_not_reuse_old_radio_gesture(self):
        pad = self.add_usb(); self.add_radio(); self.tick(sa=0)
        self.tick(.12, sa=32767)  # inactive SA edge
        pad.error = OSError('removed'); self.tick(sa=32767)
        self.tick(.2, sa=32767)
        self.assertFalse(self.child.starts)
        self.tick(sa=0); self.tick(.12, sa=0); self.tick(sa=32767)
        self.assertEqual(len(self.child.starts), 1)

    def test_cli_fixed_defaults_and_auto_rejects_single_device(self):
        self.assertEqual(boot.parse_args([]).joystick_profile, 'xbox')
        self.assertEqual(boot.parse_args(['--joystick-profile', 'literadio4']).joystick_profile, 'literadio4')
        self.assertEqual(boot.parse_args(['--joystick-profile', 'auto']).joystick_profile, 'auto')
        with patch('sys.stderr', new=io.StringIO()), self.assertRaises(SystemExit):
            boot.parse_args(['--joystick-profile', 'auto', '--joystick-device', '/tmp/a'])
        with patch.object(boot.os, 'open') as opened, self.assertRaises(ValueError):
            boot.run('/tmp/a', 'auto')
        opened.assert_not_called()

    def test_service_auto_dispatch_preserves_common_lock_and_environment(self):
        with patch('builtins.open', mock_open()), patch.object(boot.fcntl, 'flock'), \
             patch.object(boot, 'enable_subreaper'), patch.object(boot, 'prepare_environment', return_value={'A': 'B'}), \
             patch.object(boot.signal, 'signal'), patch.object(boot, '_run_auto') as run_auto:
            boot._run(None, 'auto')
        run_auto.assert_called_once_with({'A': 'B'}, [False])

    def test_close_both_readers(self):
        pad = self.add_usb(); radio = self.add_radio(); self.tick(sa=0)
        self.auto.close()
        self.assertTrue(pad.closed and radio.closed)


if __name__ == '__main__':
    unittest.main()
