#!/usr/bin/env python3
"""Offline protocol, SA supervisor and report-watchdog regression tests."""
import struct
import os
import time
import unittest
import tempfile
from pathlib import Path
from unittest.mock import patch, MagicMock
import d2_literadio4 as radio
import select_d2_launcher as boot
from test_select_d2_launcher import FakeChild


def report(sa=0, sd=0, damping=16393, buttons=0, moving=False, throttle=32767):
    return radio.Report((16384, 24000 if moving else 16384, sa, damping, throttle, 16384, 32767, sd), buttons)


class LiteRadioChecks(unittest.TestCase):
    def test_slow_preflight_does_not_stop_continuous_receiver(self):
        class Stream:
            name, gate = 'test', radio.StartGate()
            count = 0
            def __init__(self, device): pass
            def read(self):
                time.sleep(.005)
                self.count += 1
                return [(time.monotonic(), report(sa=32767))]
            def close(self): pass
        with patch.object(radio, 'Joystick', Stream):
            reader = radio.BufferedJoystick('fixture')
        try:
            time.sleep(.02)
            reader.read()
            child, gate = FakeChild(), radio.StartGate()
            launcher = boot.Launcher(child, check=lambda: time.sleep(.25), start_guard=reader.can_start)
            launcher.event(gate, (1., report()))
            launcher.event(gate, (1.2, report(sa=32767)))
            self.assertEqual(child.starts, 1)
            self.assertGreater(reader.transport.count, 10)
            self.assertLessEqual(len(reader.read()), 2)
        finally:
            reader.close()

    def test_slow_supervisor_preserves_sa_and_unsafe_edges_without_packet_backlog(self):
        states = [report(), report(sa=32767), report(sa=32767, sd=32767), report(sa=32767), report()]
        class Stream:
            name, gate = 'test', radio.StartGate()
            count = 0
            def __init__(self, device): pass
            def read(self):
                time.sleep(.001)
                state = states[min(self.count // 10, len(states)-1)]
                self.count += 1
                return [(time.monotonic(), state)]
            def close(self): pass
        with patch.object(radio, 'Joystick', Stream):
            reader = radio.BufferedJoystick('fixture')
        try:
            time.sleep(.2)
            events = reader.read()
            signatures = [radio.BufferedJoystick._signature(event) for event in events]
            self.assertEqual(signatures[:5], [(False, True), (True, True), (True, False), (True, True), (False, True)])
            self.assertLessEqual(len(events), 6)
            self.assertLess(time.monotonic()-events[-1][0], .05)
        finally:
            reader.close()

    def test_preflight_rechecks_live_switches_and_latched_disconnect(self):
        for fault in (False, True):
            class Stream:
                name, gate = 'test', radio.StartGate()
                changed = False
                def __init__(self, device): pass
                def read(self):
                    time.sleep(.005)
                    if self.changed and fault:
                        raise OSError('disconnected')
                    return [(time.monotonic(), report(sa=0 if self.changed else 32767))]
                def close(self): pass
            with patch.object(radio, 'Joystick', Stream):
                reader = radio.BufferedJoystick('fixture')
            try:
                time.sleep(.02)
                def check():
                    reader.transport.changed = True
                    time.sleep(.15)
                child, gate = FakeChild(), radio.StartGate()
                launcher = boot.Launcher(child, check=check, start_guard=reader.can_start)
                launcher.event(gate, (1., report()))
                launcher.event(gate, (1.2, report(sa=32767)))
                self.assertEqual(child.starts, 0)
                if fault:
                    with self.assertRaisesRegex(OSError, 'disconnected'): reader.read()
            finally:
                reader.close()

    def test_full_packet_and_sd_survive(self):
        expected = report(sa=32767, sd=32767, buttons=3)
        packet = radio.PACKET.pack(3, expected.buttons, *expected.axes, 0)
        self.assertEqual(radio.decode(packet), expected)
        self.assertEqual(len(packet), 20)
        for bad in (packet[:-1], bytes([2]) + packet[1:], packet[:3] + b'\xff\xff' + packet[5:]):
            with self.assertRaises(ValueError):
                radio.decode(bad)
        for axis in (2, 7):
            values = list(expected.axes); values[axis] = 16384
            with self.assertRaises(ValueError):
                radio.decode(radio.PACKET.pack(3, 0, *values, 0))

    def test_initial_high_or_reconnect_cannot_start(self):
        for _ in range(2):
            gate = radio.StartGate()
            for t in (1., 1.2, 1.4):
                self.assertIsNone(gate.feed((t, report(sa=32767))))
            self.assertIsNone(gate.feed((2., report())))
            self.assertEqual(gate.feed((2.2, report(sa=32767))), 'start')

    def test_switch_hold_and_fresh_edge_required(self):
        gate = radio.StartGate()
        gate.feed((1., report()))
        self.assertIsNone(gate.feed((1.05, report(sa=32767))))
        self.assertIsNone(gate.feed((2., report(sa=32767))))
        gate.feed((2.1, report()))
        self.assertEqual(gate.feed((2.2, report(sa=32767))), 'start')
        self.assertIsNone(gate.feed((2.4, report(sa=32767))))

    def test_unsafe_start_and_no_deferred_start(self):
        for unsafe in ({'sd': 32767}, {'damping': 32767}, {'buttons': 1}, {'buttons': 2}):
            gate = radio.StartGate()
            gate.feed((1., report(**unsafe)))
            self.assertIsNone(gate.feed((1.2, report(sa=32767, **unsafe))))
            self.assertIsNone(gate.feed((2., report(sa=32767))))
            self.assertIsNone(gate.feed((2.2, report(sa=32767))))
            gate.feed((3., report()))
            self.assertEqual(gate.feed((3.2, report(sa=32767))), 'start')

    def test_deflected_sticks_allow_start_with_fresh_sa(self):
        for axis in (0, 1, 5):
            for value in (0, 17832, 32767):
                axes = list(report().axes); axes[axis] = value
                off = radio.Report(tuple(axes), 0)
                axes[2] = 32767
                on = radio.Report(tuple(axes), 0)
                self.assertTrue(off.startup_safe())
                child, gate = FakeChild(), radio.StartGate()
                launcher = boot.Launcher(child, check=lambda: None)
                launcher.event(gate, (1., off))
                launcher.event(gate, (1.2, on))
                self.assertEqual(child.starts, 1)

    def test_throttle_not_part_of_neutral(self):
        gate = radio.StartGate()
        gate.feed((1., report(throttle=0)))
        self.assertEqual(gate.feed((1.2, report(sa=32767, throttle=32767))), 'start')

    def test_sa_off_stops_even_with_other_controls_held(self):
        gate = radio.StartGate()
        gate.feed((1., report(sa=32767)), running=True)
        self.assertEqual(gate.feed((1.1, report(sd=32767, damping=32767, moving=True, buttons=3)), running=True), 'stop')
        self.assertIsNone(gate.feed((1.2, report()), running=True, stopping=True))

    def test_owned_exit_cancels_previous_arm(self):
        gate = radio.StartGate()
        gate.feed((1., report()))
        gate.cancel()
        self.assertIsNone(gate.feed((2., report(sa=32767))))

    def test_launcher_reuses_existing_graceful_stop_and_preflight(self):
        child, gate = FakeChild(), radio.StartGate()
        check = MagicMock()
        launcher = boot.Launcher(child, check=check)
        launcher.event(gate, (1., report()))
        launcher.event(gate, (1.2, report(sa=32767)))
        self.assertEqual(child.starts, 1)
        check.assert_called_once()
        with patch.object(child, 'stop') as stop:
            launcher.event(gate, (1.3, report()))
            stop.assert_called_once_with('remote stop gesture', graceful=True)

    def test_busy_controller_is_not_interrupted(self):
        child, gate = FakeChild(), radio.StartGate()
        launcher = boot.Launcher(child, check=MagicMock(side_effect=RuntimeError('busy')))
        launcher.event(gate, (1., report()))
        launcher.event(gate, (1.2, report(sa=32767)))
        self.assertEqual((child.starts, child.stops), (0, 0))
        self.assertIsNone(gate.feed((2., report(sa=32767))))

    def test_report_watchdog_including_resumed_stream(self):
        for resumed in (False, True):
            reader = radio.Joystick.__new__(radio.Joystick)
            reader.fd, reader.last_report = 123, 1.
            reader.health = radio.ReportHealth(1.)
            reader.poller = MagicMock()
            reader.poller.poll.return_value = [(123, radio.select.POLLIN)] if resumed else []
            packet = radio.PACKET.pack(3, 0, *report().axes, 0)
            with patch.object(radio.time, 'monotonic', return_value=1. + radio.REPORT_TIMEOUT + .001), patch.object(radio.os, 'read', side_effect=[packet, BlockingIOError()]):
                events = reader.read()
            self.assertEqual(reader.health.sequence, 1)
            self.assertEqual(reader.health.stale, not resumed)
            self.assertEqual(len(events), int(resumed))

    def test_exact_timeout_boundaries_and_clusters(self):
        for gap_ms in (99, 100, 101, 196, 200, 299, 300, 301, 365, 396, 499, 500, 501, 596, 799, 800, 801, 896, 1000):
            for origin in (0., 1., 123456.):
                health = radio.ReportHealth(origin)
                sequence, stale = health.update(origin + gap_ms / 1000)
                self.assertEqual((sequence, stale), (int(gap_ms > 800), gap_ms > 800))
                health.update(origin + gap_ms / 1000, valid=True)
                self.assertFalse(health.stale)
                self.assertEqual(health.sequence, sequence)
        health = radio.ReportHealth(0.)
        now = 0.
        for gap in (.804, .896, .808):
            now += gap
            health.update(now, valid=True)
        self.assertEqual(health.sequence, 3)
        health.update(now + 1)
        health.update(now + 2)
        self.assertEqual(health.sequence, 4, 'One fault per uninterrupted gap')

    def test_timeout_is_latched_even_if_stream_recovers_before_consumer(self):
        class Stream:
            def __init__(self, device):
                self.name, self.gate = 'test', radio.StartGate()
                self.health = radio.ReportHealth()
                self.paused = False
                self.closed = False
            def read(self):
                time.sleep(.005)
                now = time.monotonic()
                self.health.update(now, valid=not self.paused)
                return [] if self.paused else [(now, report(sa=32767))]
            def close(self): self.closed = True
        with patch.object(radio, 'Joystick', Stream):
            reader = radio.BufferedJoystick('fixture')
        try:
            time.sleep(.03)
            reader.read()
            transport = reader.transport
            transport.paused = True
            time.sleep(radio.REPORT_TIMEOUT + .05)
            transport.paused = False
            time.sleep(.03)
            with self.assertRaises(radio.ReportTimeout): reader.read()
            self.assertIs(reader.transport, transport)
            self.assertTrue(reader.thread.is_alive())
            self.assertFalse(transport.closed)
            time.sleep(.02)
            events = reader.read()
            self.assertTrue(events)
            for event in events: self.assertIsNone(reader.gate.feed(event))
            reader.discard_pending()
            self.assertEqual(reader.read(0), [])
        finally: reader.close()

    def test_timeout_request_uses_pipe_once_without_interrupt(self):
        read_fd, write_fd = os.pipe()
        child = boot.ControlChild(track=False)
        child.process = MagicMock()
        child.stop_fd = write_fd
        try:
            with patch.object(child, 'send') as send:
                child.stop('input_timeout', graceful=True)
                child.stop('input_timeout', graceful=True)
                self.assertEqual(os.read(read_fd, 1), b'T')
                send.assert_not_called()
                self.assertTrue(child.graceful_stop)
                child.stop('real disconnect')
                send.assert_called_once_with(boot.signal.SIGINT)
        finally:
            os.close(read_fd); os.close(write_fd)

    def test_native_detected_timeout_requires_verified_exit_report(self):
        with tempfile.TemporaryDirectory() as folder:
            child = boot.ControlChild(report_dir=folder)
            child.report_path = Path(folder) / 'exit.txt'
            for phase in ('interrupted', 'lie_complete', 'passive_no_lie'):
                child.report_path.write_text('exit_code=0\nstopped=1 parameters_restored=1 '
                                             'controlled_exit_reason=input_timeout controlled_exit_phase=' + phase)
                self.assertEqual(child.check_exit_report(0), 1 if phase == 'interrupted' else 0)

    def test_constant_packets_are_healthy(self):
        reader = radio.Joystick.__new__(radio.Joystick)
        reader.fd, reader.last_report = 123, 1.
        reader.health = radio.ReportHealth(1.)
        reader.poller = MagicMock()
        reader.poller.poll.return_value = [(123, radio.select.POLLIN)]
        packet = radio.PACKET.pack(3, 0, *report().axes, 0)
        with patch.object(radio.time, 'monotonic', return_value=1.02), patch.object(radio.os, 'read', side_effect=[packet, BlockingIOError()]):
            self.assertEqual(reader.read(), [(1.02, report())])

    def test_identity_and_descriptor_are_checked(self):
        for wrong in ('none', 'address', 'descriptor', 'vendor'):
            def ioctl(fd, request, buffer, mutate):
                if request == 0x80084803:
                    buffer[:] = struct.pack('<IHH', 5, 0xe501 if wrong == 'vendor' else 0xe502, 0xbbab)
                elif request == 0x80804804:
                    buffer[:17] = b'BETAFPV Joystick\0'
                elif request == 0x80804808:
                    value = ('00:00:00:00:00:00' if wrong == 'address' else radio.ADDRESS).encode() + b'\0'
                    buffer[:len(value)] = value
                elif request == 0x80044801:
                    buffer[:] = struct.pack('<I', len(radio.DESCRIPTOR))
                elif request == 0x90044802:
                    buffer[4:4 + len(radio.DESCRIPTOR)] = radio.DESCRIPTOR
                    if wrong == 'descriptor': buffer[4] ^= 1
            with patch.object(radio.fcntl, 'ioctl', side_effect=ioctl):
                if wrong == 'none': radio.validate_device(123)
                else:
                    with self.assertRaises(ValueError): radio.validate_device(123)

    def test_profile_forwarded_through_launcher(self):
        cmd = boot.native_command(device=radio.DEVICE, profile='literadio4')
        self.assertEqual(cmd[cmd.index('--joystick-profile') + 1], 'literadio4')
        self.assertEqual(cmd[cmd.index('--joystick-device') + 1], radio.DEVICE)
        self.assertIn('joystick_profile:=literadio4', boot.ros_command(profile='literadio4')[-1])

    def test_preview_lock_blocks_launcher_before_hardware_or_environment(self):
        fd = os.open('/tmp/d2-joystick-use.lock', os.O_RDWR | os.O_CREAT | os.O_CLOEXEC | os.O_NOFOLLOW, 0o660)
        try:
            boot.fcntl.flock(fd, boot.fcntl.LOCK_EX | boot.fcntl.LOCK_NB)
            with patch.object(boot, '_run') as run:
                with self.assertRaises(BlockingIOError): boot.run(profile='literadio4')
                run.assert_not_called()
        finally:
            os.close(fd)


if __name__ == '__main__':
    unittest.main()
