#!/usr/bin/env python3
"""D2: assign four new UIDs per stage from any current ID 0..127 to IDs 1, 2, 3.

Python 3.10+, standard library only. No arguments show help. --dry-run is offline.
--apply requires a terminal and Enter before each batch. Never enables or zeros.
On batch errors, Enter retries after fresh UID scans; q saves progress for --resume-from.
Choose i after a failure to isolate the current four motors; reconnect verification is mandatory.
"""
import argparse
import copy
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import select
import signal
import socket
import struct
import sys
import time


from d2_can_id_reset import ResetFirstMixin, reset_allowed, new_reset_log, validate_reset_log

from d2_motor_tools_common import (
    BUSES, LEGS, acquire_can_locks, assert_no_controller, inspect_adapter,
    link_state, privileged, validate_link, check_counters,
)

EFF, RTR, ERR = 0x80000000, 0x40000000, 0x20000000
WIRE = struct.Struct('=IB3x8s')
ZERO = bytes(8)
SCHEMA_VERSION = 3
MANUAL = {'file': 'RS06使用说明书260713.pdf', 'printed_page': 34,
          'sha256': '28972fe4ddb6e2731856536e16cd95d0d5b1f4556c9cd3389fa0bef5e6c53497'}


def command(kind, motor, host=0, new_id=0):
    return (kind << 24) | (new_id << 16) | (host << 8) | motor


def validate_tx(bus, canid, data, host, armed):
    """Independent allowlist: identity, ordinary STOP, one explicitly armed ID change."""
    if bus not in BUSES or not 0 <= canid <= 0x1fffffff or data != ZERO:
        raise ValueError('Transmission forbidden: interface, CAN ID or data is not on the allowlist')
    if reset_allowed(bus, canid, host, armed):
        return
    kind, motor = canid >> 24, canid & 255
    if kind == 0 and motor <= 127 and canid == command(0, motor, host):
        return
    if (isinstance(armed, tuple) and len(armed) == 4 and armed[0] == bus
            and type(armed[1]) is int and 0 <= armed[1] <= 127
            and type(armed[2]) is int and armed[2] in (1, 2, 3) and armed[1] != armed[2]
            and valid_uid(armed[3])):
        if kind == 4 and canid == command(4, armed[1], host):
            return
        if kind == 7 and canid == command(7, armed[1], host, armed[2]):
            return
    raise ValueError('Transmission forbidden: only identity queries, STOP at the original ID authorized for this UID, and a single ID change are allowed')


def valid_uid(uid):
    return (isinstance(uid, str) and len(uid) == 16
            and all(c in '0123456789abcdef' for c in uid) and int(uid, 16) != 0)


class JournalError(OSError):
    """Persistence failures are fatal; never offer another write after these."""


def can_error_details(wire_id, data):
    classes = wire_id & 0x1fffffff
    descriptions = []
    for mask, label in ((1, 'Transmission timeout'), (0x40, 'BUS-OFF'), (0x20, 'No ACK')):
        if classes & mask:
            descriptions.append(label)
    if classes & 4:
        for mask, label in ((1, 'RX overflow'), (2, 'TX overflow'), (4, 'RX_WARNING'),
                            (8, 'TX_WARNING'), (0x10, 'RX_PASSIVE'),
                            (0x20, 'TX_PASSIVE'), (0x40, 'ERROR_ACTIVE')):
            if data[1] & mask:
                descriptions.append(label)
    if classes & 8:
        for mask, label in ((2, 'Form error'), (4, 'Stuff error'), (8, 'Sent 0 but read 1'),
                            (0x10, 'Sent 1 but read 0')):
            if data[2] & mask:
                descriptions.append(label)
        if data[3] == 8:
            descriptions.append('CRC error')
    if classes & 0x204:
        descriptions.append(f'TEC={data[6]} REC={data[7]}')
    return ', '.join(descriptions) or f'Unknown error class 0x{classes:X}'


def is_state_notice(wire_id, data):
    # State transitions can coexist with the standard LEC/counter details.
    # Overflow, bus-off, timeout, unknown classes and malformed flags stay fatal.
    classes = wire_id & 0x1fffffff
    return (not (wire_id & (EFF | RTR)) and bool(classes & 4)
            and not classes & ~(4 | 8 | 0x20 | 0x200)
            and bool(data[1] & 0x7c) and not data[1] & ~0x7c)


def identity(cid, data):
    if cid >> 24 != 0 or cid & 255 != 0xfe:
        return None
    motor = (cid >> 8) & 255
    if cid >> 16 or motor > 127 or len(data) != 8 or not any(data):
        raise RuntimeError(f'Invalid identity reply {cid:08X}#{data.hex()}')
    return motor, data.hex()


def rows(bindings):
    return [dict(bus=b, motor_id=i, uid=u) for (b, i), u in sorted(bindings.items())]


def require_bindings(actual, expected):
    if actual != expected:
        differences = [f'{b}/ID{i}: expected {expected.get((b, i), "none")}, '
                       f'observed {actual.get((b, i), "none")}'
                       for b, i in sorted(actual.keys() | expected.keys())
                       if actual.get((b, i)) != expected.get((b, i))]
        raise RuntimeError('Bus identity changed; stopping writes: ' + '; '.join(differences))


def bindings_from_rows(records, allowed_ids=(1, 2, 3)):
    bindings = {}
    for record in records:
        bus, motor, uid = record['bus'], record['motor_id'], record['uid']
        if (bus not in BUSES or type(motor) is not int or motor not in allowed_ids
                or not valid_uid(uid)
                or (bus, motor) in bindings):
            raise ValueError('Invalid or duplicate CAN/ID/UID in resume journal')
        bindings[bus, motor] = uid
    if len(set(bindings.values())) != len(bindings):
        raise ValueError('UIDs in resume journal are not unique')
    return bindings


def _load_legacy_resume(path, raw=None):
    """Validate the complete journal; uncertain writes require live UID reconciliation."""
    raw = path.read_bytes() if raw is None else raw
    report = json.loads(raw)
    if (report['interfaces'] != list(BUSES) or type(report['host_id']) is not int
            or not 0 <= report['host_id'] <= 253):
        raise ValueError('The interface or host ID in resume journal does not match this tool')
    stages, changes = report['stages'], report['changes']
    if len(stages) > 3:
        raise ValueError('Inconsistent phase order in resume journal')
    previous, verified, consumed = {}, {}, 0
    for target, stage in enumerate(stages, 1):
        if type(stage['target_id']) is not int or stage['target_id'] != target:
            raise ValueError('Completed phases in resume journal are not consecutive')
        if stage['status'] not in ('validated', 'verified') or (
                stage['status'] == 'validated' and target != len(stages)):
            raise ValueError('The incomplete phase in resume journal must be the last batch')
        before = bindings_from_rows(stage['before'], (*range(1, target), 127))
        expected_keys = {(b, i) for b in BUSES for i in (*range(1, target), 127)}
        if before.keys() != expected_keys:
            raise ValueError('Resume journal is missing complete original CAN/ID/UID records for this batch')
        require_bindings({k: u for k, u in before.items() if k[1] != 127}, previous)
        batch = [r for r in changes if type(r['new_id']) is int and r['new_id'] == target]
        if len(batch) != 4 or {r['bus'] for r in batch} != set(BUSES):
            raise ValueError('Partially completed journal is missing per-motor write records for all four buses')
        recorded = bindings_from_rows([dict(bus=r['bus'], motor_id=target, uid=r['uid']) for r in batch])
        expected_new = {(b, target): before[b, 127] for b in BUSES}
        require_bindings(recorded, expected_new)
        for record in batch:
            if record['old_id'] != 127 or record['status'] not in (
                    'not_attempted', 'change_pending_or_uncertain', 'id_verified'):
                raise ValueError('Resume journal contains an invalid per-motor write state')
            if record['status'] == 'id_verified':
                verified[record['bus'], target] = record['uid']
        consumed += len(batch)
        if stage['status'] == 'verified':
            if any(r['status'] != 'id_verified' for r in batch):
                raise ValueError('A completed batch still contains unconfirmed writes')
            previous.update(expected_new)
            require_bindings(bindings_from_rows(stage['after']), previous)
    if consumed != len(changes):
        raise ValueError('Writes are unconfirmed or do not belong to a recorded batch')
    completed = bindings_from_rows(report.get('verified_motors', []))
    if completed.keys() != verified.keys():
        raise ValueError('Partially completed progress is inconsistent with per-motor records')
    require_bindings(completed, verified)
    if len(stages) == 3 and stages[-1]['status'] == 'verified' and report.get('passed'):
        raise ValueError('All three batches have succeeded; no further ID changes are needed')
    retry_stage = bool(stages and (stages[-1]['status'] == 'validated' or len(stages) == 3))
    next_stage = len(stages) if retry_stage else len(stages) + 1
    return dict(host_id=report['host_id'], next_stage=next_stage, completed=completed,
                retry_stage=retry_stage, stages=stages, changes=changes, path=str(path.resolve()),
                sha256=hashlib.sha256(raw).hexdigest())


def load_resume(path):
    """Validate a versioned journal, or strictly validate then upgrade the old 127 journal."""
    raw = path.read_bytes()
    report = json.loads(raw)
    if not isinstance(report, dict):
        raise ValueError('Resume journal must be an object')
    version = report.get('schema_version', 1)
    if type(version) is not int or version not in (1, 2, SCHEMA_VERSION):
        raise ValueError('Unsupported resume journal version')
    if version == 1:
        _load_legacy_resume(path, raw)
        report = copy.deepcopy(report)
        protected = {}
        for stage in report['stages']:
            stage.update(protected=rows(protected), before_wiring='cumulative',
                         wiring_mode='cumulative')
            for r in report['changes']:
                if r['new_id'] == stage['target_id']:
                    r['already_correct'] = False
            if stage['status'] == 'verified':
                protected = bindings_from_rows(stage['after'])
        report['schema_version'] = SCHEMA_VERSION
    if (report['interfaces'] != list(BUSES) or type(report['host_id']) is not int
            or not 0 <= report['host_id'] <= 253):
        raise ValueError('The interface or host ID in resume journal does not match this tool')
    if type(report['passed']) is not bool:
        raise ValueError('Resume journal passed must be a boolean')
    validate_reset_log(report)
    stages, changes = report['stages'], report['changes']
    if not isinstance(stages, list) or not isinstance(changes, list) or len(stages) > 3:
        raise ValueError('Invalid batch records in resume journal')
    previous, verified, consumed = {}, {}, 0
    for target, stage in enumerate(stages, 1):
        if type(stage['target_id']) is not int or stage['target_id'] != target:
            raise ValueError('Completed phases in resume journal are not consecutive')
        status = stage['status']
        if status not in ('validated', 'awaiting_reconnect', 'verified') or (
                status != 'verified' and target != len(stages)):
            raise ValueError('The incomplete batch must be the last batch')
        for field in ('before_wiring', 'wiring_mode'):
            if stage[field] not in ('cumulative', 'isolated'):
                raise ValueError('Invalid wiring mode in resume journal')
        require_bindings(bindings_from_rows(stage['protected']), previous)
        before = bindings_from_rows(stage['before'], range(128))
        batch = [r for r in changes if type(r['new_id']) is int and r['new_id'] == target]
        if len(batch) != 4 or {r['bus'] for r in batch} != set(BUSES):
            raise ValueError('Partially completed journal is missing per-motor write records for all four buses')
        batch_bindings = bindings_from_rows(
            [dict(bus=r['bus'], motor_id=target, uid=r['uid']) for r in batch])
        if set(batch_bindings.values()) & set(previous.values()):
            raise ValueError('UIDs in this batch duplicate those in previous batches')
        expected_before = dict(previous) if stage['before_wiring'] == 'cumulative' else {}
        for r in batch:
            if (type(r['old_id']) is not int or not 0 <= r['old_id'] <= 127
                    or r['status'] not in ('not_attempted', 'change_pending_or_uncertain', 'id_verified')
                    or type(r['already_correct']) is not bool
                    or r['already_correct'] != (r['old_id'] == target)):
                raise ValueError('Resume journal contains an invalid per-motor write state or original ID')
            key = r['bus'], r['old_id']
            if key in expected_before:
                raise ValueError('Original IDs in this batch conflict with protected motors')
            expected_before[key] = r['uid']
            if r['already_correct'] and r['status'] != 'id_verified':
                raise ValueError('Motors whose original IDs are already correct must be in the verified state')
            if r['status'] == 'id_verified':
                verified[r['bus'], target] = r['uid']
        require_bindings(before, expected_before)
        consumed += len(batch)
        cumulative_after = dict(previous)
        cumulative_after.update(batch_bindings)
        if status in ('verified', 'awaiting_reconnect'):
            if any(r['status'] != 'id_verified' for r in batch):
                raise ValueError('A batch with completed writes still has unconfirmed motors')
            if status == 'awaiting_reconnect':
                if stage['wiring_mode'] != 'isolated':
                    raise ValueError('The awaiting-reconnection state is only valid for isolated batches')
                require_bindings(bindings_from_rows(stage['isolated_after']), batch_bindings)
            else:
                require_bindings(bindings_from_rows(stage['after']), cumulative_after)
                previous = cumulative_after
    if consumed != len(changes):
        raise ValueError('Writes are unconfirmed or do not belong to a recorded batch')
    completed = bindings_from_rows(report.get('verified_motors', []))
    if completed.keys() != verified.keys():
        raise ValueError('Partially completed progress is inconsistent with per-motor records')
    require_bindings(completed, verified)
    if report['passed'] and (len(stages) != 3 or stages[-1]['status'] != 'verified'):
        raise ValueError('Batch records in a successful journal are incomplete')
    if len(stages) == 3 and stages[-1]['status'] == 'verified' and report['passed']:
        raise ValueError('All three batches have succeeded; no further ID changes are needed')
    retry_stage = bool(stages and (stages[-1]['status'] != 'verified' or len(stages) == 3))
    next_stage = len(stages) if retry_stage else len(stages) + 1
    return dict(host_id=report['host_id'], next_stage=next_stage, completed=completed,
                retry_stage=retry_stage, stages=stages, changes=changes,
                reset_first=report.get('reset_first', False), reset=report.get('reset'),
                phase=stages[-1]['status'] if retry_stage else 'new',
                wiring_mode=stages[-1]['wiring_mode'] if retry_stage else 'cumulative',
                path=str(path.resolve()), sha256=hashlib.sha256(raw).hexdigest())


class Audit:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.frames = (self.directory / 'frames.jsonl').open('w', encoding='utf-8')
        self.report = dict(schema_version=SCHEMA_VERSION,
                           started=dt.datetime.now(dt.timezone.utc).isoformat(),
                           passed=False, manual=MANUAL, stages=[], changes=[],
                           power_cycle_persistence='not_verified')

    def event(self, **values):
        try:
            self.frames.write(json.dumps(dict(monotonic_ns=time.monotonic_ns(), **values)) + '\n')
            self.frames.flush()
        except OSError as exc:
            raise JournalError(f'Cannot write the transmit/receive journal; stopping writes: {exc}') from exc

    def save(self):
        try:
            self._save()
        except OSError as exc:
            raise JournalError(f'Cannot persist the journal; stopping writes: {exc}') from exc

    def _save(self):
        temporary = self.directory / 'result.tmp'
        with temporary.open('w', encoding='utf-8') as stream:
            json.dump(self.report, stream, indent=2, ensure_ascii=False, allow_nan=False)
            stream.write('\n')
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(self.directory / 'result.json')
        if sys.platform == 'linux':
            fd = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)

    def close(self):
        self.frames.close()


class CANBus:
    def __init__(self, audit, host):
        self.audit, self.host, self.armed = audit, host, None
        self.sockets = {}
        try:
            for name in BUSES:
                sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                self.sockets[name] = sock
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
                sock.setsockopt(socket.SOL_SOCKET, getattr(socket, 'SO_RXQ_OVFL', 40), 1)
                sock.setsockopt(socket.SOL_CAN_RAW, getattr(socket, 'CAN_RAW_ERR_FILTER', 2),
                                struct.pack('=I', 0x1fffffff))
                sock.bind((name,))
                sock.setblocking(False)
        except BaseException:
            self.close()
            raise

    def send(self, bus, cid, data=ZERO):
        validate_tx(bus, cid, data, self.host, self.armed)
        if cid >> 24 == 7:
            self.armed = None  # Consume before send; another attempt requires fresh UID scans.
        raw = WIRE.pack(cid | EFF, 8, data)
        if self.sockets[bus].send(raw) != len(raw):
            raise RuntimeError(f'{bus}: Incomplete CAN transmission')
        self.audit.event(direction='tx', bus=bus, can_id=f'{cid:08X}', data=data.hex())

    def receive(self, timeout):
        ready, _, _ = select.select(list(self.sockets.values()), [], [], max(0, timeout))
        replies = []
        for sock in ready:
            name = next(n for n, s in self.sockets.items() if s is sock)
            raw, ancillary, flags, _ = sock.recvmsg(72, 256)
            if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC) or len(raw) != WIRE.size:
                raise RuntimeError(f'{name}: Truncated or malformed CAN frame')
            for level, kind, data in ancillary:
                if (level == socket.SOL_SOCKET and kind == getattr(socket, 'SO_RXQ_OVFL', 40)
                        and struct.unpack('=I', data[:4])[0]):
                    raise RuntimeError(f'{name}: CAN receive queue dropped frames')
            wire_id, dlc, data = WIRE.unpack(raw)
            self.audit.event(direction='rx', bus=name, can_id=f'{wire_id:08X}',
                             data=data[:dlc].hex())
            if wire_id & ERR:
                if dlc != 8:
                    raise RuntimeError(f'{name}: CAN error frame DLC must be 8')
                detail = can_error_details(wire_id, data)
                if is_state_notice(wire_id, data):
                    self.audit.event(event='can_state_notice', bus=name, detail=detail)
                    print(f'{name}: {detail}; continuing queries', flush=True)
                    continue
                raise RuntimeError(f'{name}: CAN error frame {wire_id:08X} ({detail})')
            if not wire_id & EFF or wire_id & RTR or dlc != 8:
                raise RuntimeError(f'{name}: Received an unexpected standard frame, remote frame or DLC')
            cid = wire_id & 0x1fffffff
            # Own sends are not received on this socket (CAN_RAW_RECV_OWN_MSGS defaults off).
            if cid >> 24 in (1, 3, 4, 6, 7, 18, 22, 23, 25):
                raise RuntimeError(f'{name}: Another control sender was detected; exit the control program first')
            replies.append((name, cid, data))
        return replies

    def close(self):
        self.armed = None
        errors = []
        for name, sock in self.sockets.items():
            try:
                sock.close()
            except OSError as exc:
                errors.append(f'{name}: {exc}')
        self.sockets.clear()
        if errors:
            raise OSError('; '.join(errors))


class Programmer(ResetFirstMixin):
    def __init__(self, bus, audit, host=0, clock=time.monotonic, health_check=lambda: None):
        self.bus, self.audit, self.host, self.clock = bus, audit, host, clock
        self.health_check = health_check
        self.completed = {}
        self.next_stage = 1
        self.audit.report.setdefault('schema_version', SCHEMA_VERSION)

    def drain(self):
        for _ in range(4096):
            if not self.bus.receive(0):
                return
        raise RuntimeError('Excessive unsolicited traffic on CAN')

    def collect(self, seen, duration):
        end = self.clock() + duration
        while self.clock() < end:
            for bus, cid, data in self.bus.receive(min(.004, end - self.clock())):
                found = identity(cid, data)
                if found:
                    motor, uid = found
                    key = (bus, motor)
                    if key in seen and seen[key] != uid:
                        raise RuntimeError(f'{bus}/ID{motor}: Different UIDs share the same ID; writes cannot target a UID, so isolate the motors in this batch')
                    seen[key] = uid

    def scan(self):
        scans = []
        self.drain()
        for _ in range(2):
            seen = {}
            for motor in range(128):
                for bus in BUSES:
                    self.bus.send(bus, command(0, motor, self.host))
                self.collect(seen, .004)
            self.collect(seen, .15)
            scans.append(seen)
        self.audit.event(event='identity_scan', first=rows(scans[0]), second=rows(scans[1]))
        require_bindings(scans[1], scans[0])
        if len(set(scans[0].values())) != len(scans[0]):
            raise RuntimeError('Duplicate UID across different CAN/ID pairs')
        return scans[0]

    def stop(self, bus, old_id):
        self.drain()
        self.bus.send(bus, command(4, old_id, self.host))
        end = self.clock() + .5
        while self.clock() < end:
            for name, cid, data in self.bus.receive(min(.01, end - self.clock())):
                if (name != bus or cid >> 24 != 2 or (cid >> 8) & 255 != old_id
                        or cid & 255 != self.host or data[:3] == bytes.fromhex('00c456')):
                    continue
                mode, faults = (cid >> 22) & 3, (cid >> 16) & 63
                if mode != 0 or faults:
                    raise RuntimeError(f'{bus}/ID{old_id}: STOP failed, mode={mode}, faults={faults}')
                return
        raise TimeoutError(f'{bus}/ID{old_id}: No Reset acknowledgement received for ordinary STOP')

    def wait_changed_identity(self, bus, old_id, new_id, uid):
        end = self.clock() + .5
        while self.clock() < end:
            for name, cid, data in self.bus.receive(min(.01, end - self.clock())):
                found = identity(cid, data)
                if name == bus and found and found[0] == new_id:
                    if found[1] != uid:
                        raise RuntimeError(f'{bus}/ID{new_id}: UID mismatch in ID-change reply')
                    return
        raise TimeoutError(f'{bus}: {old_id}→{new_id} Reply timed out; the change may already have taken effect. Do not resend blindly')

    def require_protected(self, observed, protected, wiring):
        uids = set(protected.values())
        present = {k: u for k, u in observed.items() if u in uids or k in protected}
        if wiring == 'isolated':
            # A new motor may have the same numeric ID as a disconnected old motor.
            if set(observed.values()) & uids:
                raise RuntimeError('Previous-batch UIDs are still present in isolated mode; connect only the four motors in this batch')
        else:
            require_bindings(present, protected)

    def register(self, target, observed, wiring):
        protected = {k: u for k, u in self.completed.items() if k[1] < target}
        self.require_protected(observed, protected, wiring)
        old_uids = set(protected.values())
        new = {k: u for k, u in observed.items() if u not in old_uids}
        for bus in BUSES:
            candidates = [(ident, uid) for (name, ident), uid in new.items() if name == bus]
            if len(candidates) != 1:
                word = 'missing ' if not candidates else 'extra '
                raise RuntimeError(f'Batch {target} {bus}: {word}motors in this batch; found {len(candidates)} new UIDs. Check wiring/power/communication; isolate the batch if IDs conflict')
        batch = [dict(bus=bus, uid=uid, old_id=ident, new_id=target,
                      already_correct=ident == target,
                      status='id_verified' if ident == target else 'not_attempted')
                 for (bus, ident), uid in sorted(new.items())]
        if self.audit.report.get('reset_first') and any(r['old_id'] != 127 for r in batch):
            raise RuntimeError('In reset mode, each new motor per bus must have ID127; check wiring or reset-phase results')
        for r in batch:
            if (r['bus'], target) in observed and observed[r['bus'], target] != r['uid']:
                raise RuntimeError(f"{r['bus']}: Target ID{target} is occupied by another UID")
        stage = dict(target_id=target, before=rows(observed), protected=rows(protected),
                     before_wiring=wiring, wiring_mode=wiring, status='validated')
        self.audit.report['stages'].append(stage)
        self.audit.report['changes'].extend(batch)
        for r in batch:
            if r['status'] == 'id_verified':
                self.completed[r['bus'], target] = r['uid']
                print(f"  {r['bus']} UID={r['uid']}: Already ID{target}; record it and skip writing", flush=True)
        self.audit.report['verified_motors'] = rows(self.completed)
        self.audit.save()
        return stage, batch

    def reconcile(self, target, stage, observed, batch, wiring):
        protected = bindings_from_rows(stage['protected'])
        self.require_protected(observed, protected, wiring)
        expected = dict(protected) if wiring == 'cumulative' else {}
        by_uid = {u: k for k, u in observed.items()}
        decisions = []
        for r in batch:
            actual = by_uid.get(r['uid'])
            if actual is None or actual[0] != r['bus']:
                raise RuntimeError(f"{r['bus']} UID={r['uid']}: Missing motor, changed UID or changed bus; stopping writes")
            ident = actual[1]
            if r['status'] == 'id_verified' and ident != target:
                raise RuntimeError(f"{r['bus']}/ID{target}: Verified ID was not retained; stopping further writes")
            if ident not in (r['old_id'], target):
                raise RuntimeError(f"{r['bus']} UID={r['uid']}: Actual ID{ident} does not match the recorded original/target ID")
            if actual in expected:
                raise RuntimeError('Motor IDs in this batch conflict with previous batches')
            expected[actual] = r['uid']
            if (r['bus'], target) in observed and observed[r['bus'], target] != r['uid']:
                raise RuntimeError(f"{r['bus']}: Target ID{target} is occupied by another UID")
            decisions.append((r, ident))
        require_bindings(observed, expected)
        self.health_check()
        self.completed = dict(protected)
        for r, ident in decisions:
            r.setdefault('recovery_observations', []).append(
                dict(previous_status=r['status'], observed_id=ident, uid=r['uid']))
            r['status'] = 'id_verified' if ident == target else 'not_attempted'
            if ident == target:
                self.completed[r['bus'], target] = r['uid']
            print(f"  {r['bus']} UID={r['uid']}: " + (
                f'Already ID{target}; skipping the write' if ident == target else f'Still at original ID{ident}; verify before continuing'), flush=True)
        stage['wiring_mode'] = wiring
        self.audit.report['verified_motors'] = rows(self.completed)
        self.audit.save()

    def verify_reconnected(self, target, stage, observed, batch):
        expected = bindings_from_rows(stage['protected'])
        expected.update({(r['bus'], target): r['uid'] for r in batch})
        require_bindings(observed, expected)
        self.health_check()
        stage.update(status='verified', after=rows(observed))
        self.completed = expected
        self.next_stage = target + 1
        self.audit.report['verified_motors'] = rows(expected)
        self.audit.save()
        return 'verified'

    def stage(self, target, *, retry=False, wiring='cumulative'):
        completed_retry = retry and target + 1 == self.next_stage
        if (target != self.next_stage and not completed_retry) or target not in (1, 2, 3):
            raise ValueError('Stages must run in order 1, 2, 3; do not repeat or skip stages')
        if wiring not in ('cumulative', 'isolated'):
            raise ValueError('Invalid wiring mode')
        if self.audit.report.get('reset_first') and (wiring != 'cumulative' or
                self.audit.report['reset']['status'] != 'awaiting_batches'):
            raise ValueError('After reset-to-127, batches must be verified with cumulative wiring')
        observed = self.scan()
        existing = [s for s in self.audit.report['stages'] if s['target_id'] == target]
        if existing:
            if not retry:
                raise ValueError('A failed batch requires manual retry confirmation followed by fresh identity verification')
            stage = existing[0]
            batch = [r for r in self.audit.report['changes'] if r['new_id'] == target]
            if stage['status'] in ('awaiting_reconnect', 'verified'):
                return self.verify_reconnected(target, stage, observed, batch)
            self.reconcile(target, stage, observed, batch, wiring)
        else:
            stage, batch = self.register(target, observed, wiring)
        expected = dict(observed)
        for r in batch:
            if r['status'] == 'id_verified':
                continue
            bus, old, uid = r['bus'], r['old_id'], r['uid']
            self.health_check()
            require_bindings(self.scan(), expected)
            self.bus.armed = (bus, old, target, uid)
            try:
                self.stop(bus, old)
                self.health_check()
                # Durable journal must precede the single type-7 transmission.
                r['status'] = 'change_pending_or_uncertain'
                self.audit.save()
                self.bus.send(bus, command(7, old, self.host, target))
            finally:
                self.bus.armed = None
            self.wait_changed_identity(bus, old, target, uid)
            expected[bus, target] = expected.pop((bus, old))
            require_bindings(self.scan(), expected)
            self.health_check()
            self.completed[bus, target] = uid
            r['status'] = 'id_verified'
            self.audit.report['verified_motors'] = rows(self.completed)
            self.audit.save()
            print(f'  Verified {bus} ({LEGS[bus]}) {old} → {target} UID={uid}', flush=True)
        require_bindings(self.scan(), expected)  # Also verifies all already-correct motors.
        self.health_check()
        if wiring == 'isolated' and target > 1:
            stage.update(status='awaiting_reconnect', isolated_after=rows(expected))
            self.audit.save()
            return 'awaiting_reconnect'
        return self.verify_reconnected(target, stage, expected, batch)


class Hardware:
    """Acquire all locks before bringing up any link; always restore owned UP changes."""
    def __init__(self, audit):
        self.audit = audit
        self.locks, self.configured, self.before = [], [], {}
        self.active_baseline = None

    def prepare(self):
        assert_no_controller()
        self.locks = acquire_can_locks(BUSES)
        self.audit.report['adapter'] = inspect_adapter(BUSES)
        for name in BUSES:
            self.before[name] = link_state(name)
        self.audit.report['interfaces_before'] = self.before
        self.audit.save()
        for name, state in self.before.items():
            if 'UP' not in state.get('flags', []):
                self.configured.append(name)
                privileged('link', 'set', 'dev', name, 'type', 'can', 'bitrate', '1000000',
                           'fd', 'off', 'restart-ms', '0')
                privileged('link', 'set', 'dev', name, 'up')
            validate_link(name, link_state(name), allow_state_notices=True)

    def begin_stage(self, target, settle=time.sleep):
        if self.active_baseline is not None:
            raise RuntimeError('Previous-batch monitoring has not ended; cannot reset the counter baseline')
        assert_no_controller()
        baseline = {name: link_state(name) for name in BUSES}
        for name, state in baseline.items():
            validate_link(name, state, allow_state_notices=True)
        # Waiting/rewiring counts remain in the audit, but do not poison later batches.
        self.active_baseline = baseline
        self.audit.report.setdefault('batch_monitoring', []).append(
            dict(target_id=target, baseline=baseline, stable_window_seconds=.3, status='checking'))
        self.audit.save()
        settle(.3)
        self.check()  # New errors during this window must still abort before any transmission.
        self.audit.report['batch_monitoring'][-1]['status'] = 'active'
        self.audit.save()

    def check(self):
        if self.active_baseline is None:
            raise RuntimeError('The CAN counter baseline for this batch has not been established')
        assert_no_controller()
        for name in BUSES:
            state = link_state(name)
            validate_link(name, state, allow_state_notices=True)
            check_counters(name, self.active_baseline[name], state)

    def end_stage(self):
        self.check()
        after = {name: link_state(name) for name in BUSES}
        for name, state in after.items():
            validate_link(name, state, allow_state_notices=True)
            check_counters(name, self.active_baseline[name], state)
        self.audit.report['batch_monitoring'][-1].update(status='verified', after=after)
        self.audit.save()
        self.active_baseline = None

    def fail_stage(self, target, error):
        after = {}
        for name in BUSES:
            try:
                after[name] = link_state(name)
            except Exception as exc:
                after[name] = {'read_error': str(exc)}
        self.audit.report.setdefault('attempt_errors', []).append(
            dict(target_id=target, error=error, after=after,
                 time=dt.datetime.now(dt.timezone.utc).isoformat()))
        if self.active_baseline is not None:
            self.audit.report['batch_monitoring'][-1].update(status='failed', error=error, after=after)
        # Persist the failure before a human may start a new monitoring window.
        self.audit.save()
        self.active_baseline = None

    def close(self):
        errors, after, restored = [], {}, {}
        try:
            for name in self.before:
                try:
                    after[name] = link_state(name)
                    if self.active_baseline is not None:
                        check_counters(name, self.active_baseline[name], after[name])
                except Exception as exc:
                    errors.append(str(exc))
            for name in self.configured:
                try:
                    privileged('link', 'set', 'dev', name, 'down')
                    restored[name] = link_state(name)
                    if 'UP' in restored[name].get('flags', []):
                        raise RuntimeError(f'{name}: Failed to restore DOWN state')
                except Exception as exc:
                    errors.append(f'{name}: {exc}; run sudo ip link set dev {name} down')
        finally:
            for stream in self.locks:
                stream.close()
        self.audit.report.update(interfaces_after=after, interfaces_restored=restored,
                                 cleanup_errors=errors)
        return errors


def prompt_stage(target, reset_first=False):
    print(f'\nBatch {target}/3: add one motor per bus on can0-can3.')
    if not reset_first:
        print('Original IDs may be 0-127.')
    if reset_first:
        joint = ('hip', 'thigh', 'calf')[target - 1]
        print(f'Reset-to-127 mode: {joint} batch; add one motor with ID127 per bus.')
        if target == 1:
            print('Power off, connect only the four hip motors, disconnect thigh/calf motors, then power on.')
    if target > 1:
        print(f'Keep motors from previous batches connected, {target * 4} in total; exclude previous-batch UIDs using recorded identities and verify them.')
    print('Add only one motor per bus in this batch; power off for wiring as required by the equipment, then power on after connecting.')
    while True:
        answer = input(f'Confirm this batch is connected and powered on. Press Enter to start setting ID {target} (q to exit): ')
        if answer.lower().strip() == 'q':
            raise KeyboardInterrupt('User exited')
        if answer == '':
            return
        print('Press Enter with no text to continue, or q to exit.')


def prompt_retry(target, reset_first=False):
    print(f'\nBatch {target} paused; completed progress is retained. Resolve wiring, power or communication problems.')
    print('Keep previous batches and the original motors in this batch connected; retries verify UIDs first and do not rewrite completed changes.')
    while True:
        prompt = ('Enter/r: retry cumulative wiring; q: save and exit: ' if reset_first else
                  'Enter/r: retry; i: isolate the four motors in this batch; q: save and exit: ')
        answer = input(prompt).strip().lower()
        if answer == 'q':
            raise KeyboardInterrupt('User saved current progress and exited')
        if answer in ('', 'r'):
            return
        if answer == 'i' and not reset_first:
            return 'isolated'
        print('Enter an empty line, r or q.' if reset_first else 'Enter an empty line, r, i or q.')


def prompt_isolation(target):
    print(f'Isolating batch {target}: power off as required by the equipment; connect only the four motors in this batch, one per bus on can0-can3.')
    print('All previous-batch UIDs must be offline; do not replace registered UIDs in this batch. Reconnect all motors and verify them after the changes.')
    while True:
        answer = input('Confirm isolation and power-on, then press Enter to scan (q to save and exit): ').strip().lower()
        if answer == 'q':
            raise KeyboardInterrupt('User exited during isolated wiring')
        if answer == '':
            return


def prompt_reconnect(target):
    print(f'Batch {target} writes completed; awaiting reconnection verification. No further ID-change commands will be sent.')
    print(f'Power off as required by the equipment, reconnect previous batches for a total of {target * 4} motors, then power on.')
    while True:
        answer = input('After reconnecting, press Enter to verify all UIDs/IDs (q to save and exit): ').strip().lower()
        if answer == 'q':
            raise KeyboardInterrupt('User exited while awaiting reconnection verification')
        if answer == '':
            return


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reset-first', action='store_true', help='Reset all IDs to 127 if needed, then use cumulative wiring to assign 1/2/3')
    parser.add_argument('--apply', action='store_true', help='Apply ID changes interactively; press Enter for each batch')
    parser.add_argument('--dry-run', action='store_true', help='Show the three-batch flow offline without opening CAN or creating logs')
    parser.add_argument('--host-id', type=lambda value: int(value, 0), default=None)
    parser.add_argument('--resume-from', type=Path, help='Resume from result.json; verify actual IDs by UID first for partially completed batches')
    parser.add_argument('--output', type=Path, help='New log directory; default: ~/deployment-logs/d2-rs06/can-id-TIMESTAMP')
    args = parser.parse_args(argv)
    if not args.apply and not args.dry_run:
        parser.print_help()
        return 0
    resume = None
    if args.resume_from:
        try:
            resume = load_resume(args.resume_from)
        except (OSError, ValueError, KeyError, TypeError, RuntimeError) as exc:
            parser.error(f'Resume journal is unavailable: {exc}')
    if resume:
        if args.reset_first and not resume.get('reset_first', False):
            parser.error('Cannot switch an existing batch journal to reset-to-127 mode')
        args.reset_first = resume.get('reset_first', False)
    if args.host_id is None:
        args.host_id = resume['host_id'] if resume else 0
    if not 0 <= args.host_id <= 253:
        parser.error('--host-id must be in 0..253')
    if resume and args.host_id != resume['host_id']:
        parser.error('--host-id must match the resume journal')
    first_stage = resume['next_stage'] if resume else 1
    if args.dry_run:
        print('Offline demonstration: no CAN access, network changes, log creation or motor commands.')
        if args.reset_first:
            print('Reset-to-127: scan UIDs twice; skip if all 12 motors have ID127; reset if any ID differs; require a manual choice if only ID127 is found but fewer motors are identified.')
            print('Reset scope: original IDs 0-126 on all four buses; ordinary STOP followed by ID127. Do not write to original ID127. Record transmissions only; never retry automatically.')
            print('After an interrupted reset, explicitly choose to repeat the reset or proceed to batch verification; no further resets occur once batching starts.')
            print('Power off for wiring: connect only hip motors for ID1, keep hips connected and add thighs for ID2, then calves for ID3; each new batch must have ID127.')
        if resume:
            print(f'Resume progress for {len(resume["completed"])} motor UIDs; run only batches {first_stage}-3.')
            if resume['retry_stage']:
                print(f'Current phase={resume["phase"]}, wiring mode={resume["wiring_mode"]}; first scan original/target IDs for the same UID.')
        for target in range(first_stage, 4):
            print(f'Batch {target}: {target * 4} motors total, exclude previous-batch UIDs; add one motor per bus -> ID{target}')
            if resume and target == first_stage and resume['phase'] == 'awaiting_reconnect':
                print('  Awaiting reconnection of all cumulative motors; verify UIDs/IDs only, without sending any write commands.')
                continue
            for bus in BUSES:
                if resume and (bus, target) in resume['completed']:
                    print(f'  {bus}: ID{target} Verified; recheck UID only, without rewriting')
                    continue
                known = next((r for r in resume['changes'] if r['bus'] == bus and r['new_id'] == target), None) if resume else None
                if known:
                    old, uid = known['old_id'], known['uid']
                    cid = command(7, old, args.host_id, target)
                    validate_tx(bus, cid, ZERO, args.host_id, (bus, old, target, uid))
                    print(f'  {bus}: {cid:08X}#0000000000000000 (candidate; a new attempt after manual confirmation is allowed only if UID={uid} is still at original ID{old})')
                elif args.reset_first:
                    print(f'  {bus}: New batch must have ID127; verify UID, STOP, then change once to {target}')
                else:
                    print(f'  {bus}: Original ID=scanned value(0-127); verify UID, STOP, then change once to {target}; skip if already correct')
        if not args.reset_first:
            print('If IDs conflict on a bus, pause and choose i to isolate the four motors in this batch; reconnect and verify all motors before proceeding to the next batch.')
        return 0
    if sys.platform != 'linux' or os.geteuid() == 0:
        parser.error('Run as navbot on the robot Linux system; run sudo -v first, not sudo python3')
    if not sys.stdin.isatty():
        parser.error('--apply requires an interactive terminal and a person pressing Enter for each batch; piped automatic confirmation is forbidden')
    output = args.output or Path.home() / 'deployment-logs/d2-rs06' / (
        'can-id-' + dt.datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    audit = Audit(output)
    audit.report.update(interfaces=list(BUSES), host_id=args.host_id, reset_first=args.reset_first)
    if args.reset_first:
        audit.report['reset'] = copy.deepcopy(resume['reset']) if resume else new_reset_log()
    if resume:
        audit.report.update(resume_from=resume['path'], resume_sha256=resume['sha256'],
                            stages=resume['stages'], changes=resume['changes'],
                            verified_motors=rows(resume['completed']))
    hardware, bus, success = Hardware(audit), None, False
    signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
    old_handlers = {s: signal.getsignal(s) for s in signals}

    def interrupted(signum, _):
        raise KeyboardInterrupt(f'Received signal {signum}')

    for sig in signals:
        signal.signal(sig, interrupted)
    try:
        print(f'Logs: {output}\nThis tool only changes CAN IDs; it does not enable motors or set mechanical zero positions.', flush=True)
        print('Batches 1, 2 and 3 pause on errors: after troubleshooting, press Enter to continue or q to save progress and exit.', flush=True)
        audit.save()
        hardware.prepare()
        engine = Programmer(None, audit, args.host_id, health_check=hardware.check)
        if resume:
            engine.completed = dict(resume['completed'])
            engine.next_stage = first_stage
            print(f'Resuming batch {first_stage}; first recheck CAN/ID/UID for the previous {len(engine.completed)} motors.')
        if args.reset_first and audit.report['reset']['status'] != 'awaiting_batches':
            hardware.begin_stage(0)
            bus = CANBus(audit, args.host_id)
            engine.bus = bus
            engine.reset_phase(resuming=bool(resume))
            bus.close()
            bus = engine.bus = None
            hardware.end_stage()
        for target in range(first_stage, 4):
            retrying = bool(resume and target == first_stage and resume['retry_stage'])
            wiring = resume['wiring_mode'] if retrying else 'cumulative'
            if retrying and resume['phase'] == 'awaiting_reconnect':
                prompt_reconnect(target)
                wiring = 'cumulative'
            elif retrying:
                chosen = prompt_retry(target, True) if args.reset_first else prompt_retry(target)
                if chosen == 'isolated':
                    wiring = chosen
                if wiring == 'isolated':
                    prompt_isolation(target)
            else:
                prompt_stage(target, True) if args.reset_first else prompt_stage(target)
            while True:
                error = None
                try:
                    hardware.begin_stage(target)
                    # A fresh socket excludes stale errors accumulated during repair/rewiring.
                    bus = CANBus(audit, args.host_id)
                    engine.bus = bus
                    hardware.check()
                    phase = engine.stage(target, retry=retrying, wiring=wiring)
                    hardware.check()
                except JournalError:
                    raise  # No new attempt may follow a persistence failure.
                except Exception as exc:
                    error = f'{type(exc).__name__}: {exc}'
                # Failure to close is fatal: do not create another socket with uncertain ownership.
                if bus:
                    bus.close()
                    bus = None
                    engine.bus = None
                if error is None:
                    try:
                        hardware.end_stage()
                    except Exception as exc:
                        error = f'{type(exc).__name__}: {exc}'
                if error is None:
                    if phase == 'awaiting_reconnect':
                        prompt_reconnect(target)
                        wiring, retrying = 'cumulative', True
                        continue
                    break
                hardware.fail_stage(target, error)
                print(f'Batch {target} incomplete: {error}', file=sys.stderr, flush=True)
                for record in audit.report['changes']:
                    if record['new_id'] == target:
                        print(f"  {record['bus']} UID={record['uid']} {record['status']}", flush=True)
                stage = next((s for s in audit.report['stages'] if s['target_id'] == target), None)
                if stage and stage['status'] == 'awaiting_reconnect':
                    prompt_reconnect(target)
                    wiring = 'cumulative'
                else:
                    chosen = prompt_retry(target, True) if args.reset_first else prompt_retry(target)
                    if chosen == 'isolated':
                        wiring = chosen
                    if wiring == 'isolated':
                        prompt_isolation(target)
                retrying = True
            print(f'All four buses in batch {target} have been verified.', flush=True)
        audit.report['final_motors'] = rows(engine.completed)
        success = True
    except (Exception, KeyboardInterrupt) as exc:
        audit.report['error'] = f'{type(exc).__name__}: {exc}'
        print(f'Stopped: {exc}\nProgress is retained without automatic rollback. Resume from the result journal and recheck UIDs.', file=sys.stderr)
    finally:
        for sig in signals:
            signal.signal(sig, signal.SIG_IGN)
        try:
            close_errors = []
            try:
                if bus:
                    bus.close()
            except Exception as exc:
                close_errors.append(f'CAN socket close error: {exc}')
            cleanup_errors = close_errors + hardware.close()
            audit.report.update(passed=success and not cleanup_errors,
                                cleanup_errors=cleanup_errors,
                                finished=dt.datetime.now(dt.timezone.utc).isoformat())
            for error in cleanup_errors:
                print(f'Cleanup error: {error}', file=sys.stderr)
            audit.save()
        finally:
            audit.close()
            for sig, handler in old_handlers.items():
                signal.signal(sig, handler)
        print(f'Result: {output / "result.json"}', flush=True)
        if not audit.report['passed']:
            import shlex
            print('To resume next time: sudo -v && python3 -B ' + shlex.quote(str(Path(__file__).resolve()))
                  + ' --apply --resume-from ' + shlex.quote(str(output / 'result.json')), flush=True)
    if audit.report['passed']:
        print('\nCAN ID assignment and readback verification passed for all 12 motors in this run: ')
        for motor in audit.report['final_motors']:
            print(f'  {motor["bus"]} ID {motor["motor_id"]} UID {motor["uid"]} Verified')
        print('Persistence across power cycles has not been verified; query identities separately after powering on again.')
        return 0
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
