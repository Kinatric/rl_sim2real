#!/usr/bin/env python3
"""Set CURRENT physical positions of selected RS06 motors (default: exactly 12) to zero; never enable.

Python 3.10+, Linux SocketCAN, standard library only. Without --apply only
identity queries are transmitted. --dry-run opens no CAN sockets at all.
"""
import argparse
from dataclasses import dataclass, asdict
import datetime as dt
import json
import math
import os
from pathlib import Path
import re
import select
import signal
import socket
import struct
import sys
import time

from d2_motor_tools_common import (
    BUSES, LEGS, acquire_can_locks, assert_no_controller, inspect_adapter,
    link_state, privileged, validate_link, check_counters,
)

EFF, RTR, ERR = 0x80000000, 0x40000000, 0x20000000
WIRE = struct.Struct('=IB3x8s')
ZERO_DATA = bytes.fromhex('01 00 00 00 00 00 00 00')
EXPECTED = 12
MANUALS = {
    'cn_sha256': '28972fe4ddb6e2731856536e16cd95d0d5b1f4556c9cd3389fa0bef5e6c53497',
    'en_sha256': 'f2790b989d7aa3f1ecee321b0ca773db18f07a7b1da647b38cb714d361d32b2f',
    'cn_pages_printed': [34, 39], 'en_pages_printed': [44, 53],
}


@dataclass(frozen=True, order=True)
class Motor:
    bus: str
    motor_id: int
    uid: str


def frame_id(kind, motor_id, host):
    if not 0 <= motor_id <= 127 or not 0 <= host <= 253:
        raise ValueError('CAN motor ID must be 0..127, host must be 0..253')
    return (kind << 24) | (host << 8) | motor_id


def validate_tx(canid, data, apply):
    """This tool cannot emit enable, control, ID changes or parameter-save frames."""
    if not 0 <= canid <= 0x1fffffff or len(data) != 8:
        raise ValueError('Expected 29-bit extended ID and 8 data bytes')
    typ = canid >> 24
    valid = ((typ == 0 and data == bytes(8)) or
             (typ == 4 and data in (bytes(8), bytes.fromhex('00 C4 00 00 00 00 00 00'))) or
             (typ == 17 and data[2:] == bytes(6) and int.from_bytes(data[:2], 'little') in (0x7005, 0x7019, 0x701C, 0x7029)) or
             (typ == 6 and apply and data == ZERO_DATA))
    if not valid:
        raise ValueError('Transmission outside zero-setting command allowlist')


def parse_feedback(canid, data, motor, host):
    if canid >> 24 != 2 or len(data) != 8 or (canid >> 8) & 255 != motor or canid & 255 != host:
        return None
    if data[:3] == bytes.fromhex('00 C4 56'):
        return None  # Version response is not a stopped/zero acknowledgement.
    q, v, torque, temp = struct.unpack('>HHHH', data)
    return dict(mode=(canid >> 22) & 3, faults=(canid >> 16) & 63,
                position=q * 25.14 / 65535 - 12.57, velocity=v * 100 / 65535 - 50,
                torque=torque * 72 / 65535 - 36, temperature=temp / 10)


def require_stopped(f):
    if not f or f['mode'] != 0 or f['faults'] or f['temperature'] >= 60:
        raise RuntimeError(f'Expected fault-free STOP/Reset feedback below 60 C: {f}')


def zero_error(position, zero_sta):
    # With the 0..2*pi convention, tiny negative displacement may read near 2*pi.
    if not math.isfinite(position):
        return math.inf
    return min(abs(position), abs(position - 2 * math.pi)) if zero_sta == 0 else abs(position)


class Audit:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.log = (self.directory / 'frames.jsonl').open('w', encoding='utf-8')
        self.report = dict(started=dt.datetime.now(dt.timezone.utc).isoformat(), manuals=MANUALS,
                           passed=False, motors=[], power_cycle_persistence='not_verified')

    def event(self, **kwargs):
        self.log.write(json.dumps(dict(monotonic_ns=time.monotonic_ns(), **kwargs)) + '\n')
        self.log.flush()

    def save(self):
        path = self.directory / 'result.tmp'
        with path.open('w', encoding='utf-8') as f:
            json.dump(self.report, f, ensure_ascii=False, indent=2, allow_nan=False)
            f.flush(); os.fsync(f.fileno())
        path.replace(self.directory / 'result.json')

    def close(self):
        self.log.close()


class CANBus:
    def __init__(self, names, audit, apply):
        self.audit, self.apply, self.sockets = audit, apply, {}
        try:
            for name in names:
                s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                self.sockets[name] = s
                s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
                s.setsockopt(socket.SOL_SOCKET, getattr(socket, 'SO_RXQ_OVFL', 40), 1)
                s.setsockopt(socket.SOL_CAN_RAW, getattr(socket, 'CAN_RAW_ERR_FILTER', 2), struct.pack('=I', 0x1fffffff))
                s.bind((name,)); s.setblocking(False)
        except BaseException:
            self.close(); raise

    def send(self, bus, canid, data):
        validate_tx(canid, data, self.apply)
        raw = WIRE.pack(canid | EFF, 8, data)
        if self.sockets[bus].send(raw) != len(raw):
            raise RuntimeError('Incomplete CAN transmission')
        self.audit.event(direction='tx', bus=bus, can_id=f'{canid:08X}', data=data.hex())

    def receive(self, timeout):
        ready, _, _ = select.select(list(self.sockets.values()), [], [], max(0, timeout))
        result = []
        for s in ready:
            name = next(k for k, value in self.sockets.items() if value is s)
            raw, ancillary, flags, _ = s.recvmsg(72, 256)
            if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
                raise RuntimeError('CAN receive truncated')
            for level, typ, data in ancillary:
                if level == socket.SOL_SOCKET and typ == getattr(socket, 'SO_RXQ_OVFL', 40) and struct.unpack('=I', data[:4])[0]:
                    raise RuntimeError('CAN receive queue dropped frames')
            if len(raw) != 16:
                raise RuntimeError('Unexpected CAN FD or malformed frame')
            wire_id, dlc, data = WIRE.unpack(raw)
            self.audit.event(direction='rx', bus=name, can_id=f'{wire_id:08X}', data=data[:dlc].hex())
            if wire_id & ERR:
                raise RuntimeError(f'CAN error frame on {name}: {wire_id:08X}')
            if not wire_id & EFF or wire_id & RTR or dlc != 8:
                continue
            canid = wire_id & 0x1fffffff
            # Own TX loopback is disabled by default; these are other transmitters.
            if canid >> 24 in (1, 3, 4, 6, 7, 18, 22, 25):
                raise RuntimeError(f'Other command sender on {name}; stop the controller first')
            result.append((name, canid, data))
        return result

    def drain(self):
        # Bounded drain, still checking conflicts/errors instead of discarding them.
        for _ in range(4096):
            if not self.receive(0):
                return
        raise RuntimeError('Excessive unsolicited CAN traffic')

    def close(self):
        errors = []
        for s in self.sockets.values():
            try: s.close()
            except Exception as exc: errors.append(str(exc))
        if errors:
            raise RuntimeError('CAN socket cleanup failed: ' + '; '.join(errors))


class Zero12:
    def __init__(self, bus, names, host, audit, expected_targets=None):
        self.bus, self.names, self.host, self.audit = bus, names, host, audit
        self.expected_targets = None if expected_targets is None else set(expected_targets)
        self.expected_count = EXPECTED if self.expected_targets is None else len(self.expected_targets)
        self.targets = []
        self.started = False

    def request(self, m, kind, data, match, timeout=.4):
        self.bus.drain()
        self.bus.send(m.bus, frame_id(kind, m.motor_id, self.host), data)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for name, cid, payload in self.bus.receive(min(.02, end - time.monotonic())):
                if name == m.bus:
                    value = match(cid, payload)
                    if value is not None:
                        return value
        raise TimeoutError(f'{m.bus} ID {m.motor_id}: no reply for type {kind}')

    def discover(self):
        scans = []
        for _ in range(2):
            seen = {}
            for ident in range(128):
                for name in self.names:
                    self.bus.send(name, frame_id(0, ident, self.host), bytes(8))
                self.collect_ids(seen, .004)
            self.collect_ids(seen, .15)
            scans.append(seen)
        if scans[0] != scans[1]:
            raise RuntimeError('Two identity scans disagree; no zero commands sent')
        motors = []
        for (name, ident), uids in sorted(scans[0].items()):
            if len(uids) != 1:
                raise RuntimeError(f'Duplicate motor ID on {name}: {ident}, UIDs={uids}')
            motors.append(Motor(name, ident, next(iter(uids))))
        self.audit.report['observed_motors'] = [asdict(m) for m in motors]
        self.audit.save()
        if len(motors) != self.expected_count or len({m.uid for m in motors}) != self.expected_count:
            raise RuntimeError(f'Need exactly {self.expected_count} unique motors; observed {len(motors)} IDs, {len({m.uid for m in motors})} UIDs. No zero commands sent.')
        if self.expected_targets is not None and {(m.bus, m.motor_id) for m in motors} != self.expected_targets:
            raise RuntimeError('Detected CAN/ID pairs differ from fixed leg targets; no zero commands sent')
        self.targets = motors
        return motors

    def collect_ids(self, seen, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for name, cid, data in self.bus.receive(min(.002, end - time.monotonic())):
                ident = (cid >> 8) & 255
                if cid >> 24 == 0 and cid & 255 == 0xfe and ident <= 127:
                    uid = data.hex()
                    if not any(data):
                        raise RuntimeError('Zero UID response')
                    seen.setdefault((name, ident), set()).add(uid)

    def read(self, m, index):
        def match(cid, data):
            if cid >> 24 != 17 or (cid >> 8) & 255 != m.motor_id or cid & 255 != self.host or int.from_bytes(data[:2], 'little') != index:
                return None
            if (cid >> 16) & 255:
                raise RuntimeError(f'Parameter {index:#x} rejected on {m.bus}/{m.motor_id}')
            return int.from_bytes(data[4:], 'little')
        return self.request(m, 17, struct.pack('<H', index) + bytes(6), match)

    def read_float(self, m, index):
        value = struct.unpack('<f', struct.pack('<I', self.read(m, index)))[0]
        if not math.isfinite(value):
            raise RuntimeError('Non-finite motor parameter')
        return value

    def stop(self, m):
        f = self.request(m, 4, bytes(8), lambda c, d: parse_feedback(c, d, m.motor_id, self.host))
        require_stopped(f)
        return f

    def stable_positions(self, motors):
        samples = {m: [] for m in motors}
        for _ in range(6):
            for m in motors:
                samples[m].append(self.read_float(m, 0x7019))
            time.sleep(.05)
        if any(max(v) - min(v) > .002 for v in samples.values()):
            raise RuntimeError('Mechanical position is moving (>0.002 rad span); hold the zero pose stationary')
        return {m: v[-1] for m, v in samples.items()}

    def apply(self):
        records = self.audit.report['motors']
        self.started = True
        # STOP everyone first, before checking any individual acknowledgement.
        for m in self.targets:
            self.bus.send(m.bus, frame_id(4, m.motor_id, self.host), bytes(8))
        for m in self.targets:
            self.stop(m)
        for m, record in zip(self.targets, records):
            mode = self.read(m, 0x7005)
            if mode not in (0, 5):
                raise RuntimeError(f'{m.bus}/{m.motor_id}: run_mode={mode}; zero supported here only in 0 or 5. No mode changes are made.')
            voltage = self.read_float(m, 0x701C)
            if not 15 <= voltage <= 58:
                raise RuntimeError('Voltage outside 15..58 V')
            record.update(run_mode=mode, voltage=voltage, zero_sta=self.read(m, 0x7029))
            if record['zero_sta'] not in (0, 1):
                raise RuntimeError('Unknown zero_sta convention')
        positions = self.stable_positions(self.targets)
        for m, r in zip(self.targets, records):
            r.update(position_before=positions[m], status='preflight_ok')
        self.audit.save()  # Durable record of all selected motors BEFORE any zero writes.
        for m, record in zip(self.targets, records):
            self.stop(m)
            before = self.stable_positions([m])[m]
            if abs(before - record['position_before']) > .002:
                raise RuntimeError(f'{m.bus}/{m.motor_id}: pose changed since preflight')
            record['status'] = 'zero_send_pending_or_uncertain'
            self.audit.save()
            # Exactly one attempt: acknowledgement loss must not cause another
            # zero at a potentially different physical position.
            f = self.request(m, 6, ZERO_DATA, lambda c, d: parse_feedback(c, d, m.motor_id, self.host))
            require_stopped(f)
            record['zero_reply'] = f
            values = []
            for _ in range(3):
                values.append(self.read_float(m, 0x7019)); time.sleep(.03)
            record['position_after_samples'] = values
            if zero_error(f['position'], record['zero_sta']) > .01 or any(zero_error(q, record['zero_sta']) > .01 for q in values):
                raise RuntimeError(f'{m.bus}/{m.motor_id}: zero readback outside 0.01 rad tolerance')
            self.stop(m)
            record['status'] = 'zero_verified'
            self.audit.save()
            print(f"ZERO OK {m.bus} id={m.motor_id} uid={m.uid} {before:.6f} -> {values[-1]:.6f} rad", flush=True)

    def cleanup(self):
        errors = []
        for m in self.targets:
            try: self.bus.send(m.bus, frame_id(4, m.motor_id, self.host), bytes(8))
            except Exception as exc: errors.append(str(exc))
        for m in self.targets:
            try: self.stop(m)
            except Exception as exc: errors.append(str(exc))
        self.audit.report['final_stop_confirmed'] = not errors
        self.audit.report['stop_errors'] = errors


def main(argv=None, *, fixed_targets=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--interfaces', nargs='+', default=None)
    p.add_argument('--host-id', type=lambda s: int(s, 0), default=0)
    p.add_argument('--apply', action='store_true', help='Set CURRENT positions of the selected discovered motors to zero')
    p.add_argument('--bring-up', action='store_true', help='Configure selected DOWN USB CAN interfaces to classical 1 Mbps temporarily')
    p.add_argument('--manifest', type=Path, help='Optional previously probed JSON identity manifest; all bindings must match')
    p.add_argument('--output', type=Path)
    p.add_argument('--dry-run', action='store_true', help='No sockets, no network changes, no hardware commands')
    args = p.parse_args(argv)
    fixed_targets = None if fixed_targets is None else frozenset(fixed_targets)
    if fixed_targets is not None:
        if not fixed_targets or any(bus not in BUSES or ident not in (1, 2, 3) for bus, ident in fixed_targets):
            p.error('Invalid fixed D2 leg targets')
        selected_buses = sorted({bus for bus, _ in fixed_targets})
        if args.interfaces is not None and sorted(args.interfaces) != selected_buses:
            p.error('This leg script cannot change its fixed CAN interfaces')
        args.interfaces = selected_buses
    elif args.interfaces is None:
        args.interfaces = list(BUSES)
    expected_count = EXPECTED if fixed_targets is None else len(fixed_targets)
    if len(set(args.interfaces)) != len(args.interfaces) or any(n not in BUSES for n in args.interfaces):
        p.error('Use distinct D2 USB CAN interfaces from can0, can1, can2, can3')
    frame_id(6, 127, args.host_id)
    pinned = None
    if args.manifest:
        manifest = json.loads(args.manifest.read_text(encoding='utf-8'))
        pinned = [Motor(**m) for m in manifest['motors']]
        if len(pinned) != expected_count or len({(m.bus, m.motor_id) for m in pinned}) != expected_count or len({m.uid for m in pinned}) != expected_count:
            p.error(f'Manifest must contain exactly {expected_count} distinct bus/ID pairs and UIDs')
        if fixed_targets is not None and {(m.bus, m.motor_id) for m in pinned} != fixed_targets:
            p.error('Manifest does not match fixed leg targets')
        for m in pinned:
            frame_id(6, m.motor_id, args.host_id)
            if m.bus not in args.interfaces or not re.fullmatch('[0-9a-f]{16}', m.uid) or int(m.uid, 16) == 0:
                p.error('Manifest has invalid bus or UID')
    if args.dry_run:
        print('Interfaces: ' + ', '.join(args.interfaces))
        print(f'DRY RUN: no sockets opened. Two identity scans must find exactly {expected_count} unique motors.')
        if fixed_targets is not None:
            print('Fixed targets: ' + ', '.join(f'{bus}/ID{ident}' for bus, ident in sorted(fixed_targets)))
        print('APPLY: STOP all -> check supported mode and stationary pose -> type 6 once each -> verify zero -> remain STOPPED' if args.apply else 'PROBE: identity queries only; no STOP or ZERO')
        if pinned:
            for m in pinned: print(f'{m.bus} {frame_id(6,m.motor_id,args.host_id):08X}#{ZERO_DATA.hex().upper()} UID={m.uid}')
        return 0
    if sys.platform != 'linux' or os.geteuid() == 0:
        p.error('Run on Linux as navbot (not sudo python); use sudo -v for --bring-up')
    assert_no_controller()
    output = args.output or Path.home() / 'deployment-logs/d2-rs06' / (f'zero{expected_count}-' + dt.datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    audit = Audit(output)
    audit.report.update(apply_requested=args.apply, interfaces=args.interfaces, host_id=args.host_id, fixed_targets=sorted(fixed_targets) if fixed_targets is not None else None)
    configured, before, locks, bus, engine = [], {}, [], None, None
    result = 1
    def interrupt(signum, _):
        raise KeyboardInterrupt(f'Signal {signum}')
    signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
    old_handlers = {sig: signal.getsignal(sig) for sig in signals}
    for sig in signals: signal.signal(sig, interrupt)
    try:
        locks = acquire_can_locks(args.interfaces)
        audit.report['adapter'] = inspect_adapter(args.interfaces)
        for n in sorted(args.interfaces):
            before[n] = link_state(n)
        audit.report['interfaces_before'] = before; audit.save()
        for n, state in before.items():
            if 'UP' not in state['flags']:
                if not args.bring_up: raise RuntimeError(f'{n} is DOWN; use --bring-up after sudo -v')
                configured.append(n)
                privileged('link', 'set', 'dev', n, 'type', 'can', 'bitrate', '1000000', 'fd', 'off', 'restart-ms', '0')
                privileged('link', 'set', 'dev', n, 'up')
            validate_link(n, link_state(n))
        bus = CANBus(args.interfaces, audit, args.apply)
        engine = Zero12(bus, args.interfaces, args.host_id, audit, fixed_targets)
        motors = engine.discover()
        if pinned is not None and sorted(motors) != sorted(pinned):
            raise RuntimeError('Detected bus/ID/UID bindings differ from manifest')
        audit.report['motors'] = [dict(**asdict(m), status='identified') for m in motors]
        (audit.directory / 'manifest.json').write_text(json.dumps({'motors': [asdict(m) for m in motors]}, indent=2), encoding='utf-8')
        audit.save()
        for m in motors: print(f'FOUND {m.bus} id={m.motor_id} uid={m.uid}', flush=True)
        if args.apply: engine.apply()
        audit.report['passed'] = True; result = 0
    except (Exception, KeyboardInterrupt) as exc:
        audit.report['error'] = str(exc); print(f'ABORT: {exc}', file=sys.stderr)
    finally:
        # Do not let repeated Ctrl+C interrupt STOP and the partial-result journal.
        for sig in signals: signal.signal(sig, signal.SIG_IGN)
        after, network_errors = {}, []
        if args.apply and engine and engine.started:
            try: engine.cleanup()
            except Exception as exc:
                audit.report['final_stop_confirmed'] = False
                network_errors.append(f'STOP cleanup failed: {exc}')
        if bus:
            try: bus.close()
            except Exception as exc: network_errors.append(str(exc))
        for n in before:
            try:
                after[n] = link_state(n)
                check_counters(n, before[n], after[n])
            except Exception as exc: network_errors.append(str(exc))
        for n in configured:
            try: privileged('link', 'set', 'dev', n, 'down')
            except Exception as exc: network_errors.append(str(exc))
        audit.report.update(interfaces_after=after, network_errors=network_errors, finished=dt.datetime.now(dt.timezone.utc).isoformat())
        if network_errors or (args.apply and engine and engine.started and not audit.report.get('final_stop_confirmed')):
            audit.report['passed'] = False; result = 1
        try:
            audit.save()
        finally:
            try:
                audit.close()
            finally:
                for f in locks: f.close()
                for sig, handler in old_handlers.items(): signal.signal(sig, handler)
        print(f'Result: {audit.directory / "result.json"}')
        if args.apply: print('Motor zero changes are not transactional. Check each motor status; no automatic rollback or re-enable.')
    return result


if __name__ == '__main__':
    sys.exit(main())
