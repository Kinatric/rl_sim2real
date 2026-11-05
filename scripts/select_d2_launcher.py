#!/usr/bin/python3
"""Boot-time Select gate supervising the existing native D2 ROS controller."""
import argparse
import array
import contextlib
import ctypes
import fcntl
import logging
import os
from pathlib import Path
import select
import shlex
import signal
import struct
import subprocess
import tempfile
import time
import d2_literadio4

from d2_motor_tools_common import (BUSES, acquire_can_locks, assert_no_controller,
                                   inspect_adapter, link_state, validate_link)

ROOT = Path(__file__).resolve().parents[1]
DEVICE = '/dev/input/d2-gamepad'
EVENT = struct.Struct('<IhBB')
BUTTON, AXIS, INITIAL = 1, 2, 128
SELECT_CODE = 0x13a
AXIS_CODES = (0, 1, 2, 3, 4, 5, 16, 17)
BUTTON_CODES = (0x130, 0x131, 0x133, 0x134, 0x136, 0x137)
LOG = logging.getLogger('d2-select-launcher')


def enable_subreaper():
    # Adopt descendants if ROS launch exits before its separately grouped node.
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.prctl(36, 1, 0, 0, 0) != 0:  # PR_SET_CHILD_SUBREAPER
        raise OSError(ctypes.get_errno(), 'Cannot supervise orphaned control descendants')


def process_table():
    result = {}
    for entry in Path('/proc').glob('[0-9]*'):
        try:
            fields = (entry / 'stat').read_text().rsplit(')', 1)[1].split()
            result[int(entry.name)] = (int(fields[1]), int(fields[2]), int(fields[19]), fields[0])
        except (OSError, ValueError, IndexError):
            pass
    return result


class SelectGate:
    def __init__(self, axes, buttons, select_index):
        self.axes = [0] * axes
        self.buttons = [False] * buttons
        self.select_index = select_index
        self.seen_axes = [False] * axes
        self.seen_buttons = [False] * buttons
        self.initializing = False
        self.initialized = False
        self.candidate = False

    def cancel(self):
        self.candidate = False

    def neutral(self):
        return (all(not pressed for i, pressed in enumerate(self.buttons) if i != self.select_index)
                and all(abs(self.axes[i] / 32767.) < .05 for i in (0, 1, 3))
                and self.axes[6] == self.axes[7] == 0)

    def feed(self, event, running=False, stopping=False):
        _, value, raw_kind, number = event
        kind, initial = raw_kind & 127, bool(raw_kind & INITIAL)
        if initial and not self.initializing:
            self.seen_axes = [False] * len(self.axes)
            self.seen_buttons = [False] * len(self.buttons)
            self.initialized = False
            self.initializing = True
            self.cancel()
        previous = self.buttons[self.select_index]
        if kind == BUTTON and number < len(self.buttons) and value in (0, 1):
            self.buttons[number] = bool(value)
            self.seen_buttons[number] = True
        elif kind == AXIS and number < len(self.axes):
            self.axes[number] = value
            self.seen_axes[number] = True
        else:
            raise ValueError('Invalid joystick event')
        self.initialized = all(self.seen_axes) and all(self.seen_buttons)
        if self.initialized:
            self.initializing = False
        if initial or not self.initialized or stopping:
            self.cancel()
            return None
        selected = self.buttons[self.select_index]
        is_select = kind == BUTTON and number == self.select_index
        pressed, released = is_select and selected and not previous, is_select and previous and not selected
        if running:
            self.cancel()
            return 'stop' if pressed else None
        if pressed:
            self.candidate = self.neutral()
        if self.candidate and not self.neutral():
            self.cancel()
        if released:
            start = self.candidate and self.neutral()
            self.cancel()
            return 'start' if start else None
        return None


class Joystick:
    def __init__(self, device):
        self.fd = os.open(device, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
        try:
            axes, buttons = array.array('B', [0]), array.array('B', [0])
            axis_map, button_map = array.array('B', [0] * 64), array.array('H', [0] * 512)
            name = bytearray(128)
            for request, buffer in ((0x80016a11, axes), (0x80016a12, buttons),
                                    (0x80406a32, axis_map), (0x84006a34, button_map), (0x80806a13, name)):
                fcntl.ioctl(self.fd, request, buffer, True)
            if not (8 <= axes[0] <= 64 and 7 <= buttons[0] <= 64):
                raise ValueError('Unsupported joystick axis/button count')
            if tuple(axis_map[:8]) != AXIS_CODES or tuple(button_map[:6]) != BUTTON_CODES:
                raise ValueError('Joystick is not the existing D2 Xbox layout')
            indices = [i for i, code in enumerate(button_map[:buttons[0]]) if code == SELECT_CODE]
            if len(indices) != 1:
                raise ValueError('Joystick has no unique BTN_SELECT')
            self.gate = SelectGate(axes[0], buttons[0], indices[0])
            self.name = name.split(b'\0')[0].decode(errors='replace')
            self.poller = select.poll()
            self.poller.register(self.fd, select.POLLIN | select.POLLERR | select.POLLHUP)
        except BaseException:
            os.close(self.fd)
            raise

    def close(self):
        os.close(self.fd)

    def read(self, timeout_ms=100):
        events = []
        for _, flags in self.poller.poll(timeout_ms):
            if flags & (select.POLLERR | select.POLLHUP | select.POLLNVAL):
                raise OSError('Joystick disconnected')
            while True:
                try:
                    data = os.read(self.fd, EVENT.size * 128)
                except BlockingIOError:
                    break
                if not data or len(data) % EVENT.size:
                    raise OSError('Invalid or closed joystick stream')
                events.extend(EVENT.iter_unpack(data))
        return events


def ros_command(root=ROOT, device=DEVICE, simulation=False, extra=(), profile="xbox"):
    arguments = ['ros2', 'launch', 'rl_sar', 'rl_real_d2_headless.launch.py',
                 'simulate:=true' if simulation else 'test:=true',
                 'sys_joystick_device:=' + device, 'joystick_profile:=' + profile, *extra]
    shell = ('source /opt/ros/jazzy/setup.bash && source '
             + shlex.quote(str(root / 'install/setup.bash')) + ' && exec ' + shlex.join(arguments))
    return ['/bin/bash', '-c', shell]


def native_command(root=ROOT, device=DEVICE, simulation=False, extra=(), profile="xbox"):
    """Same ROS-enabled native entry as the launch file, without Python launch."""
    return [str(root / 'install/lib/rl_sar/rl_real_bridge'),
            '--robot', 'd2', '--mode', 'rl', '--ros', '--input', 'joystick',
            '--headless', '--joystick-device', str(device), '--joystick-profile', profile,
            '--simulate' if simulation else '--test', '--duration-s', '0', *extra]


def prepare_environment(root=ROOT):
    """Source once before listening for Select; never open robot hardware here."""
    shell = ('source /opt/ros/jazzy/setup.bash >&2 && source '
             + shlex.quote(str(root / 'install/setup.bash')) + ' >&2 && exec /usr/bin/env -0')
    data = subprocess.check_output(['/bin/bash', '-c', shell], timeout=30)
    env = dict(os.fsdecode(item).split('=', 1) for item in data.split(b'\0') if item)
    env.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', D2_LAUNCH_TTY='0')
    env.pop('D2_LAUNCH_EXIT_REPORT', None)
    env.pop('D2_SELECT_STOP_FD', None)
    return env


def preflight():
    assert_no_controller()
    with contextlib.ExitStack() as stack:
        for lock in acquire_can_locks(BUSES):
            stack.enter_context(lock)
        assert_no_controller()
        inspect_adapter(BUSES)
        for bus in BUSES:
            state = link_state(bus)
            validate_link(bus, state)
            if set(state['linkinfo']['info_data'].get('ctrlmode', [])) & {'LISTEN-ONLY', 'LOOPBACK'}:
                raise RuntimeError(f'{bus}: normal CAN mode required')
    # The native controller acquires the same locks again; it is the final arbiter.


class ControlChild:
    def __init__(self, command=None, cwd=ROOT, env=None, stdout=None, clock=time.monotonic, signal_group=os.killpg, track=True, report_dir=None):
        self.command = command if command is not None else native_command()
        self.cwd, self.env, self.stdout = cwd, env, stdout
        self.clock, self.signal_group = clock, signal_group
        self.process = None
        self.stop_at = None
        self.escalation = 0
        self.track = track
        self.owned, self.baseline = {}, set()
        self.orphan_signaled = False
        self.root_birth = None
        self.report_dir = Path(report_dir) if report_dir is not None else None
        self.report_path = None
        self.last_exit_code = None
        self.stop_fd = None
        self.graceful_stop = False
        self.stop_reason = None

    @property
    def running(self):
        return self.process is not None

    @property
    def stopping(self):
        return self.stop_at is not None

    def start(self):
        if self.running:
            raise RuntimeError('An owned control process already exists')
        self.baseline = {pid for pid, data in process_table().items() if data[0] == os.getpid()} if self.track else set()
        env = dict(os.environ if self.env is None else self.env)
        if self.report_dir is not None:
            self.report_dir.mkdir(parents=True, exist_ok=True)
            fd, name = tempfile.mkstemp(prefix='exit-', suffix='.txt', dir=self.report_dir)
            os.close(fd)
            self.report_path = Path(name)
            env['D2_LAUNCH_EXIT_REPORT'] = str(self.report_path)
        self.last_exit_code = None
        read_fd, self.stop_fd = os.pipe2(os.O_NONBLOCK | os.O_CLOEXEC)
        env['D2_SELECT_STOP_FD'] = str(read_fd)
        try:
            self.process = subprocess.Popen(self.command, cwd=self.cwd, env=env,
                                            stdin=subprocess.DEVNULL, stdout=self.stdout,
                                            stderr=subprocess.STDOUT, start_new_session=True,
                                            pass_fds=(read_fd,))
        except BaseException:
            os.close(self.stop_fd)
            self.stop_fd = None
            raise
        finally:
            os.close(read_fd)
        self.graceful_stop = False
        self.stop_reason = None
        self.stop_at, self.escalation = None, 0
        self.owned, self.orphan_signaled = {}, False
        self.root_birth = process_table().get(self.process.pid, (0, 0, None, ''))[2] if self.track else None
        LOG.info('Control process started pid=%s; wait for Ready for SD (LiteRadio 4) / Ready for A (Xbox); use SA off / Select to exit', self.process.pid)

    def check_exit_report(self, code):
        if self.report_dir is None:
            return code
        try:
            with self.report_path.open(errors='replace') as stream:
                detail = stream.read(32768)
        except OSError as error:
            detail = str(error)
        lie_ok = not self.graceful_stop or any(phase in detail for phase in
            ('select_exit_phase=lie_complete', 'select_exit_phase=passive_no_lie'))
        if self.stop_reason == 'input_timeout' or 'controlled_exit_reason=input_timeout' in detail:
            lie_ok = ('controlled_exit_reason=input_timeout' in detail and any(phase in detail for phase in
                      ('controlled_exit_phase=lie_complete', 'controlled_exit_phase=passive_no_lie')))
        if code == 0 and lie_ok and detail.startswith('exit_code=0\n') and 'stopped=1 parameters_restored=1' in detail:
            LOG.info('Native cleanup confirmed; report=%s', self.report_path)
            return 0
        LOG.error('Control cleanup not confirmed as successful: code=%s report=%s; %s', code, self.report_path, detail.strip() or 'empty report')
        return code if code else 1

    def descendants(self):
        if not self.track:
            return {}
        table = process_table()
        root = table.get(self.process.pid)
        if root and self.root_birth is None and self.process.returncode is None:
            self.root_birth = root[2]
        parents = {self.process.pid} if root and root[2] == self.root_birth else set()
        while True:
            found = {pid for pid, data in table.items() if data[0] in parents}
            if found <= parents:
                break
            parents |= found
        parents |= {pid for pid, data in table.items()
                    if data[0] == os.getpid() and pid not in self.baseline}
        for pid in parents:
            if pid != self.process.pid and pid in table:
                self.owned.setdefault(pid, table[pid][2])
        for pid in tuple(self.owned):
            if pid in table and table[pid][2] == self.owned[pid] and table[pid][3] == 'Z':
                try:
                    os.waitpid(pid, os.WNOHANG)
                except ChildProcessError:
                    pass
            if pid not in table or table[pid][2] != self.owned[pid] or table[pid][3] == 'Z':
                self.owned.pop(pid, None)
        return {pid: table[pid] for pid in self.owned}

    def send(self, sig, descendants=False):
        groups = {self.process.pid} if self.process.poll() is None else set()
        if descendants:
            groups |= {data[1] for data in self.descendants().values()}
        groups.discard(os.getpgrp())
        for group in groups:
            try:
                self.signal_group(group, sig)
            except ProcessLookupError:
                pass

    def stop(self, reason, graceful=False):
        if not self.running:
            return
        if self.stopping:
            if self.graceful_stop and not graceful:
                LOG.warning('Interrupting controlled exit: %s', reason)
                self.graceful_stop = False
                self.send(signal.SIGINT)
            return
        self.stop_at = self.clock()
        self.stop_reason = reason
        if graceful and self.stop_fd is not None:
            try:
                os.write(self.stop_fd, b'T' if reason == 'input_timeout' else b'L')
                self.graceful_stop = True
                LOG.info('Remote requested controlled lie-down/exit pid=%s: %s', self.process.pid, reason)
                return
            except OSError as error:
                LOG.error('Controlled exit channel failed: %s; interrupting', error)
        LOG.info('Stopping owned control process pid=%s: %s', self.process.pid, reason)
        self.send(signal.SIGINT)

    def tick(self):
        if not self.running:
            return False
        descendants = self.descendants()
        code = self.process.poll()
        if code is not None and descendants and not self.orphan_signaled:
            LOG.warning('Control entry exited; stopping its remaining owned descendants')
            if not self.stopping:
                self.stop_at = self.clock()
            self.send(signal.SIGINT, descendants=True)
            self.orphan_signaled = True
        if code is not None and not descendants:
            code = self.check_exit_report(code)
            self.last_exit_code = code
            LOG.info('Control process exited code=%s; waiting for a NEW SA off/on or Select press/release', code)
            self.process = None
            self.stop_at = None
            if self.stop_fd is not None:
                os.close(self.stop_fd)
                self.stop_fd = None
            self.graceful_stop = False
            return True
        if self.stopping:
            elapsed = self.clock() - self.stop_at
            if elapsed >= 20 and self.escalation < 2:
                LOG.error('Control cleanup exceeded 20 s; sending SIGKILL, cleanup unconfirmed')
                self.send(signal.SIGKILL, descendants=True)
                self.escalation = 2
            elif elapsed >= 15 and self.escalation < 1:
                LOG.error('Control cleanup exceeded 15 s; sending SIGTERM')
                self.send(signal.SIGTERM, descendants=True)
                self.escalation = 1
        return False


class Launcher:
    def __init__(self, child=None, check=preflight, shutdown=lambda: False, start_guard=lambda: True):
        self.child = child if child is not None else ControlChild()
        self.check = check
        self.shutdown = shutdown
        self.start_guard = start_guard

    def event(self, gate, event, poll_child=True):
        if poll_child and self.child.tick():
            gate.cancel()
        action = gate.feed(event, self.child.running, self.child.stopping)
        if action == 'stop':
            self.child.stop('remote stop gesture', graceful=True)
        elif action == 'start':
            try:
                if self.shutdown():
                    return
                self.check()
                if not self.shutdown() and self.start_guard():
                    self.child.start()
                else:
                    LOG.info('Start cancelled: input changed during preflight; use a NEW remote start gesture')
            except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
                LOG.error('Start rejected: %s; release controls and use a NEW remote start gesture', error)


class AutoInput:
    def __init__(self, device, factory):
        self.device, self.factory = device, factory
        self.joystick = None
        self.ready = False
        self.last_report = None
        self.retry_at = 0.
        self.last_error = None


class AutoLauncher:
    """Choose at rest; retain one owner through startup and complete cleanup.

    Availability uses the existing readers and initialization, not a new radio
    handshake. Inactive input updates its baseline but never controls the child.
    """
    def __init__(self, child, shutdown=lambda: False, check=preflight,
                 clock=time.monotonic, factories=None):
        factories = factories or {'xbox': Joystick, 'literadio4': d2_literadio4.BufferedJoystick}
        self.inputs = {
            'xbox': AutoInput(DEVICE, factories['xbox']),
            'literadio4': AutoInput(d2_literadio4.DEVICE, factories['literadio4']),
        }
        self.child, self.clock = child, clock
        self.selected = self.owner = None
        self.launcher = Launcher(child, check, shutdown, self._start_guard)

    def preferred(self):
        return next((name for name, slot in self.inputs.items() if slot.ready), None)

    def _poll(self, name, consume=False):
        slot = self.inputs[name]
        if slot.joystick is None:
            if self.clock() < slot.retry_at:
                return []
            try:
                slot.joystick = slot.factory(slot.device)
                slot.last_error = None
                LOG.info('Auto input connected: profile=%s device=%s name=%s',
                         name, slot.device, slot.joystick.name)
            except (OSError, ValueError) as error:
                if str(error) != slot.last_error:
                    LOG.info('Auto input unavailable: profile=%s reason=%s', name, error)
                    slot.last_error = str(error)
                slot.retry_at = self.clock() + 1.
                return []
        try:
            events = slot.joystick.read(timeout_ms=0)
            if name == 'literadio4':
                events = [event for event in events if event[0] > slot.joystick.accept_after]
                if events:
                    slot.last_report = events[-1][0]
                slot.ready = (slot.last_report is not None and
                              self.clock() - slot.last_report <= d2_literadio4.REPORT_TIMEOUT)
            # Prime initialization and held-button state without accepting a
            # start/stop gesture from an unselected or newly connected device.
            if consume or name != self.selected or not slot.ready:
                for event in events:
                    slot.joystick.gate.feed(event, stopping=True)
                if name == 'xbox':
                    slot.ready = slot.joystick.gate.initialized
                return []
            return events
        except d2_literadio4.ReportTimeout as error:
            slot.ready = False
            LOG.warning('Auto input timeout: profile=%s sequence=%s owner=%s; HID receiver retained',
                        name, error.sequence, self.owner)
            if name == self.owner:
                self.child.stop('input_timeout', graceful=True)
        except (OSError, ValueError) as error:
            LOG.warning('Auto input unavailable: profile=%s reason=%s owner=%s', name, error, self.owner)
            if name == self.owner:
                self.child.stop('joystick disconnected/read failed')
            slot.joystick.close()
            slot.joystick = None
            slot.ready = False
            slot.last_report = None
            slot.retry_at = self.clock() + 1.
        return []

    def _select(self, name):
        previous, self.selected = self.selected, name
        for slot in self.inputs.values():
            if slot.joystick:
                slot.joystick.gate.cancel()
        if name is None:
            LOG.info('Auto input selection: %s -> none; waiting for a usable controller', previous)
            return
        slot = self.inputs[name]
        if name == 'literadio4':
            slot.joystick.discard_pending()
        self.child.command = native_command(device=slot.device, profile=name)
        LOG.info('Auto input selection: %s -> %s (%s); waiting for NEW %s', previous, name,
                 slot.device, 'Select press/release' if name == 'xbox' else 'SA off/on')

    def _start_guard(self):
        # CAN preflight can take time. A newly initialized Xbox must win before
        # starting a Bluetooth child, but cannot preempt a child already started.
        if self.selected == 'literadio4':
            self._poll('xbox', consume=True)
        if self.selected is None or self.preferred() != self.selected:
            return False
        slot = self.inputs[self.selected]
        return (slot.joystick is not None and slot.ready and
                (self.selected != 'literadio4' or slot.joystick.can_start()))

    def step(self):
        if self.child.tick():
            LOG.info('Auto control owner released: %s; selecting again after cleanup', self.owner)
            self.owner = self.selected = None
            for name, slot in self.inputs.items():
                if slot.joystick:
                    if name == 'literadio4':
                        slot.joystick.discard_pending()
                    else:
                        slot.joystick.gate.cancel()
        batches = {name: self._poll(name) for name in self.inputs}
        wanted = self.owner if self.child.running else self.preferred()
        if wanted != self.selected:
            self._select(wanted)
            # Every sample in this iteration predates the new selection.
            return
        if self.selected is None:
            return
        slot = self.inputs[self.selected]
        if slot.joystick is None:
            return
        for event in batches[self.selected]:
            if self.launcher.shutdown():
                break
            self.launcher.event(slot.joystick.gate, event, poll_child=False)
            if self.child.running and self.owner is None:
                self.owner = self.selected
                LOG.info('Auto control owner fixed for this run: %s', self.owner)
        if self.selected == 'xbox':
            slot.ready = slot.joystick.gate.initialized

    def close(self):
        for slot in self.inputs.values():
            if slot.joystick:
                slot.joystick.close()
                slot.joystick = None


def _run_auto(env, shutdown):
    child = ControlChild(env=env, report_dir=Path.home() / 'deployment-logs/d2-select-launcher')
    selector = AutoLauncher(child, shutdown=lambda: shutdown[0])
    LOG.info('Auto input enabled: Xbox/TGZ first, LiteRadio 4 fallback; owner fixed until cleanup')
    try:
        while not shutdown[0]:
            selector.step()
            time.sleep(.02)
    finally:
        selector.close()
        child.stop('listener stopping')
        while child.running:
            child.tick()
            time.sleep(.05)


def run(device=None, profile="xbox"):
    if profile not in ('xbox', 'literadio4', 'auto'):
        raise ValueError('Unknown joystick profile')
    if profile == 'auto' and device is not None:
        raise ValueError('--joystick-device cannot be combined with --joystick-profile auto')
    if profile != 'auto':
        device = device or (d2_literadio4.DEVICE if profile == 'literadio4' else DEVICE)
    # Native readers share the same lock; a read-only preview is exclusive.
    fd = os.open('/tmp/d2-joystick-use.lock', os.O_RDWR | os.O_CREAT | os.O_CLOEXEC | os.O_NOFOLLOW, 0o660)
    try:
        fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
        _run(device, profile)
    finally:
        os.close(fd)


def _run(device=DEVICE, profile="xbox"):
    if profile not in ("xbox", "literadio4", "auto"):
        raise ValueError("Unknown joystick profile")
    enable_subreaper()
    # RuntimeDirectory is created by systemd as navbot, before ExecStart.
    lock = open('/run/d2-select-launcher/launcher.lock', 'a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    shutdown = [False]
    joystick = None
    def stop_service(signum, frame):
        shutdown[0] = True
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop_service)
    prepared_at = time.monotonic()
    env = prepare_environment()
    if shutdown[0]:
        lock.close()
        return
    LOG.info('ROS environment prepared once in %.3f s; native ROS control starts only on a fresh remote start gesture', time.monotonic() - prepared_at)
    if profile == 'auto':
        try:
            _run_auto(env, shutdown)
        finally:
            lock.close()
        return
    child = ControlChild(native_command(device=device, profile=profile), env=env,
                         report_dir=Path.home() / 'deployment-logs/d2-select-launcher')
    launcher = Launcher(child=child, shutdown=lambda: shutdown[0],
                        start_guard=lambda: profile != 'literadio4' or (joystick is not None and joystick.can_start()))
    retry_at, last_error = 0., None
    LOG.info('Waiting for %s on %s; no controller started', 'SA 0->32767' if profile == 'literadio4' else 'Select press/release', device)
    try:
        while not shutdown[0]:
            if launcher.child.tick() and joystick:
                if profile == 'literadio4':
                    joystick.discard_pending()
                else:
                    joystick.gate.cancel()
            if joystick is None:
                if time.monotonic() < retry_at:
                    time.sleep(.1)
                    continue
                try:
                    joystick = d2_literadio4.BufferedJoystick(device) if profile == "literadio4" else Joystick(device)
                    last_error = None
                    LOG.info('Joystick connected: %s; Select index=%s; initialization is ignored', joystick.name, joystick.gate.select_index)
                except (OSError, ValueError) as error:
                    if str(error) != last_error:
                        LOG.warning('Waiting for usable joystick: %s', error)
                        last_error = str(error)
                    retry_at = time.monotonic() + 1
                    continue
            try:
                for event in joystick.read():
                    if shutdown[0]:
                        break
                    if profile == 'literadio4' and event[0] <= joystick.accept_after:
                        continue
                    launcher.event(joystick.gate, event, poll_child=False)
            except d2_literadio4.ReportTimeout as error:
                LOG.warning('Input timeout sequence=%s; controlled lie-down/exit; HID receiver retained', error.sequence)
                launcher.child.stop('input_timeout', graceful=True)
            except (OSError, ValueError) as error:
                LOG.warning('Joystick unavailable: %s', error)
                launcher.child.stop('joystick disconnected/read failed')
                joystick.close()
                joystick = None
                retry_at = time.monotonic() + 1
    finally:
        if joystick:
            joystick.close()
        launcher.child.stop('listener stopping')
        while launcher.child.running:
            launcher.child.tick()
            time.sleep(.05)
        lock.close()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--joystick-profile', choices=('xbox', 'literadio4', 'auto'), default='xbox')
    parser.add_argument('--joystick-device')
    args = parser.parse_args(argv)
    if args.joystick_profile == 'auto' and args.joystick_device is not None:
        parser.error('--joystick-device cannot be combined with --joystick-profile auto')
    return args


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    args = parse_args()
    run(args.joystick_device, args.joystick_profile)
