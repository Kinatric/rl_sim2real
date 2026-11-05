"""Read-only LiteRadio 4 HID transport and the SA process-start gate."""
import fcntl
import os
import select
import struct
import time
import threading
from collections import deque
from dataclasses import dataclass

DEVICE = '/dev/input/d2-literadio4'
ADDRESS = '28:05:a5:cd:24:d6'
REPORT_TIMEOUT = .8
DESCRIPTOR = bytes.fromhex('''
05 01 09 04 a1 01 85 03 05 09 15 00 25 01 75 01 19 01
29 10 95 10 81 02 05 01 09 01 16 00 00 26 ff 7f 75 10
95 08 a1 00 09 30 09 31 09 32 09 35 09 33 09 34 09 36
09 36 81 02 c0 a1 00 05 01 09 39 15 01 25 08 35 00
46 3b 01 65 12 75 08 95 01 81 42 c0 c0''')
PACKET = struct.Struct('<BH8HB')


class ReportTimeout(RuntimeError):
    """A latched input fault, not a request to close a healthy HID descriptor."""
    def __init__(self, sequence):
        super().__init__(f'LiteRadio 4 report timeout ({REPORT_TIMEOUT * 1000:g} ms)')
        self.sequence = sequence


class ReportHealth:
    def __init__(self, now=None):
        self.lock = threading.Lock()
        self.last_report = time.monotonic() if now is None else now
        self.sequence = 0
        self.stale = False

    def update(self, now, valid=False):
        with self.lock:
            if round((now - self.last_report) * 1e9) > round(REPORT_TIMEOUT * 1e9) and not self.stale:
                self.sequence += 1
                self.stale = True
            if valid:
                self.last_report = now
                self.stale = False
            return self.sequence, self.stale


@dataclass(frozen=True)
class Report:
    axes: tuple
    buttons: int

    @property
    def sa(self):
        return self.axes[2] == 32767

    def startup_safe(self):
        # Startup is independent of stick position; RL retains its own neutral gate.
        return self.axes[7] == 0 and self.axes[3] != 32767 and not self.buttons & 3


def decode(data):
    if len(data) != PACKET.size or data[0] != 3:
        raise ValueError('Invalid LiteRadio 4 report length/ID')
    _, buttons, *values = PACKET.unpack(data)
    axes = tuple(values[:8])
    if any(value > 32767 for value in axes):
        raise ValueError('LiteRadio 4 axis out of range')
    if any(axes[i] not in (0, 32767) for i in (2, 7)):
        raise ValueError('Invalid LiteRadio 4 SA/SD switch position')
    return Report(axes, buttons)


def validate_device(fd):
    info, name, uniq, size = bytearray(8), bytearray(128), bytearray(128), bytearray(4)
    for request, buf in ((0x80084803, info), (0x80804804, name), (0x80804808, uniq), (0x80044801, size)):
        fcntl.ioctl(fd, request, buf, True)
    if (struct.unpack('<IHH', info) != (5, 0xe502, 0xbbab)
            or name.split(b'\0')[0] != b'BETAFPV Joystick'
            or uniq.split(b'\0')[0].decode().lower() != ADDRESS
            or struct.unpack('<I', size)[0] != len(DESCRIPTOR)):
        raise ValueError('Raw HID is not the paired LiteRadio 4')
    descriptor = bytearray(4100)
    descriptor[:4] = size
    fcntl.ioctl(fd, 0x90044802, descriptor, True)
    if descriptor[:4] != size or descriptor[4:4 + len(DESCRIPTOR)] != DESCRIPTOR:
        raise ValueError('LiteRadio 4 HID descriptor changed')


class StartGate:
    select_index = 'SA / raw axis[2]'

    def __init__(self):
        self.cancel()

    def cancel(self):
        self.previous_sa = None
        self.observed_off = False
        self.neutral_since = None

    def feed(self, event, running=False, stopping=False):
        now, report = event
        previous = self.previous_sa
        self.previous_sa = report.sa
        if running or stopping:
            self.observed_off = False
            self.neutral_since = None
            return 'stop' if running and not stopping and not report.sa else None
        if report.startup_safe():
            if self.neutral_since is None:
                self.neutral_since = now
        else:
            self.neutral_since = None
        if not report.sa:
            self.observed_off = True
        if report.sa and previous is False:
            start = (self.observed_off and self.neutral_since is not None
                     and now - self.neutral_since >= .1)
            self.observed_off = False
            return 'start' if start else None
        return None


class Joystick:
    def __init__(self, device=DEVICE):
        self.fd = os.open(device, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
        try:
            validate_device(self.fd)
            self.name = 'BETAFPV Joystick (LiteRadio 4 raw HID)'
            self.gate = StartGate()
            self.last_report = time.monotonic()
            self.health = ReportHealth(self.last_report)
            self.poller = select.poll()
            self.poller.register(self.fd, select.POLLIN | select.POLLERR | select.POLLHUP)
        except BaseException:
            os.close(self.fd)
            raise

    def close(self):
        os.close(self.fd)

    def read(self, timeout_ms=20):
        events = []
        for _, flags in self.poller.poll(min(timeout_ms, 20)):
            if flags & (select.POLLERR | select.POLLHUP | select.POLLNVAL):
                raise OSError('LiteRadio 4 disconnected')
            for _ in range(256):
                try:
                    data = os.read(self.fd, 64)
                except BlockingIOError:
                    break
                now = time.monotonic()
                if not data:
                    raise OSError('LiteRadio 4 disconnected (EOF)')
                report = decode(data)
                self.health.update(now, valid=True)
                self.last_report = now
                events.append((now, report))
        self.health.update(time.monotonic())
        return events


class BufferedJoystick:
    """Keep receiving during CAN preflight, child launch and /proc inspection.

    Packet timeouts are measured by the receiver, never by consumer activity.
    Errors latch and the bounded queue preserves switch edges during preflight.
    """
    def __init__(self, device=DEVICE):
        self.transport = Joystick(device)
        self.name, self.gate = self.transport.name, self.transport.gate
        self.condition = threading.Condition()
        self.stopped = threading.Event()
        self.events = deque()
        self.error = None
        self.latest = None
        self.started = time.monotonic()
        self.health = getattr(self.transport, 'health', ReportHealth(self.started))
        self.handled_sequence = 0
        self.accept_after = self.started
        self.thread = threading.Thread(target=self._receive, name='literadio4-input', daemon=True)
        try:
            self.thread.start()
        except BaseException:
            self.transport.close()
            raise

    def _receive(self):
        try:
            while not self.stopped.is_set():
                events = self.transport.read()
                with self.condition:
                    # Test transports and alternate producers share the same watchdog.
                    if getattr(self.transport, 'health', None) is not self.health:
                        for stamp, _ in events:
                            self.health.update(stamp, valid=True)
                        self.health.update(time.monotonic())
                    if events:
                        self.latest = events[-1]
                        for event in events:
                            # The supervisor consumes SA and the startup gate,
                            # not every 250 Hz stick sample. Retain the FIRST
                            # timestamp of each state, plus the newest sample.
                            if not self.events or self._signature(event) != self._signature(self.events[-1]):
                                if len(self.events) >= 512:
                                    raise OSError('LiteRadio 4 supervisor input queue overflow')
                                self.events.append(event)
                        self.condition.notify_all()
        except Exception as error:
            with self.condition:
                self.error = error
                self.condition.notify_all()

    @staticmethod
    def _signature(event):
        return event[1].sa, event[1].startup_safe()

    def _health(self):
        if self.error is not None:
            raise OSError(str(self.error))
        sequence, stale = self.health.update(time.monotonic())
        if sequence != self.handled_sequence:
            self.handled_sequence = sequence
            self.events.clear()
            self.gate.cancel()
            self.accept_after = time.monotonic()
            raise ReportTimeout(sequence)
        return not stale

    def discard_pending(self):
        """Only reports received after completed child cleanup can arm SA."""
        with self.condition:
            self.events.clear()
            self.accept_after = time.monotonic()
            self.gate.cancel()

    def can_start(self):
        with self.condition:
            if not self._health():
                return False
            return bool(self.latest and self.latest[0] > self.accept_after and
                        time.monotonic()-self.latest[0] <= REPORT_TIMEOUT and
                        self.latest[1].sa and self.latest[1].startup_safe())

    def read(self, timeout_ms=20):
        with self.condition:
            if not self.events and self.error is None:
                self.condition.wait(min(timeout_ms, 20) / 1000)
            if not self._health():
                self.events.clear()
                return []
            events = [event for event in self.events if event[0] > self.accept_after]
            if self.latest and self.latest[0] > self.accept_after and (not events or self.latest[0] != events[-1][0]):
                events.append(self.latest)
            self.events.clear()
            return events

    def close(self):
        self.stopped.set()
        self.thread.join()
        self.transport.close()
