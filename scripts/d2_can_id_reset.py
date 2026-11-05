"""Explicit reset-to-127 maintenance phase; no automatic retries or motion commands."""
from dataclasses import dataclass
from d2_motor_tools_common import BUSES


@dataclass(frozen=True)
class ResetArm:
    bus: str
    old_id: int


def reset_command(kind, old_id, host):
    return (kind << 24) | ((127 if kind == 7 else 0) << 16) | (host << 8) | old_id


def reset_allowed(bus, cid, host, armed):
    return (isinstance(armed, ResetArm) and armed.bus == bus
            and type(armed.old_id) is int and 0 <= armed.old_id < 127
            and cid in (reset_command(4, armed.old_id, host),
                        reset_command(7, armed.old_id, host)))


def new_reset_log():
    return dict(status='not_started', scans=[], choices=[], attempts=[])


def classify_scans(scans):
    """Count distinct UIDs, allowing multiple identity replies at the same numeric ID."""
    if len(scans) != 2:
        raise ValueError('Two identity scan rounds are required')
    rounds = []
    locations = {}
    for records in scans:
        found = set()
        for r in records:
            bus, ident, uid = r['bus'], r['motor_id'], r['uid']
            if (bus not in BUSES or type(ident) is not int or not 0 <= ident <= 127
                    or not isinstance(uid, str) or len(uid) != 16
                    or any(c not in '0123456789abcdef' for c in uid) or int(uid, 16) == 0):
                raise ValueError('Invalid identity record before reset')
            if uid in locations and locations[uid] != (bus, ident):
                raise RuntimeError('The bus or ID for the same UID is unstable')
            locations[uid] = (bus, ident)
            found.add((bus, ident, uid))
        rounds.append(found)
    if not locations:
        raise RuntimeError('No identity replies at all; pause and check power, wiring and communication')
    if len(locations) > 12 or any(sum(b == bus for b, _ in locations.values()) > 3 for bus in BUSES):
        raise RuntimeError('Motor count exceeds the expected count')
    if any(ident != 127 for _, ident in locations.values()):
        return 'reset'
    if rounds[0] == rounds[1] and len(locations) == 12:
        return 'skip'
    return 'uncertain'


def validate_reset_log(report):
    enabled = report.get('reset_first', False)
    if type(enabled) is not bool:
        raise ValueError('reset_first must be a boolean')
    reset = report.get('reset')
    if not enabled:
        if reset is not None:
            raise ValueError('Normal mode must not contain a reset-to-127 journal')
        return
    if not isinstance(reset, dict) or reset.get('status') not in (
            'not_started', 'scanning', 'uncertain', 'writing', 'awaiting_batches'):
        raise ValueError('Invalid reset-to-127 phase')
    if not all(isinstance(reset.get(k), list) for k in ('scans', 'choices', 'attempts')):
        raise ValueError('Invalid reset-to-127 journal fields')
    if reset['scans']:
        try:
            classify_scans(reset['scans'])
        except RuntimeError:
            if reset['status'] != 'scanning' or reset['attempts'] or report['stages']:
                raise
            # Failed preflight evidence is resumable, but must be scanned again.
    for choice in reset['choices']:
        if choice not in ('reset', 'skip', 'resume_reset', 'resume_batches'):
            raise ValueError('Invalid reset-to-127 choice')
    expected = [(b, i) for i in range(127) for b in BUSES]
    for attempt in reset['attempts']:
        if not isinstance(attempt, list) or len(attempt) > len(expected):
            raise ValueError('Invalid reset-to-127 transmission record')
        for n, r in enumerate(attempt):
            if ((r['bus'], r['old_id']) != expected[n] or r['new_id'] != 127
                    or r['status'] not in ('pending_or_uncertain', 'sent')
                    or (r['status'] != 'sent' and n != len(attempt) - 1)):
                raise ValueError('Invalid reset-to-127 transmission order or state')
    if report['stages']:
        if reset['status'] != 'awaiting_batches':
            raise ValueError('Batch records exist before reset-to-127 has finished')
        if any(r['old_id'] != 127 for r in report['changes']):
            raise ValueError('In reset mode, original IDs in new batches must be 127')
        if any(s['wiring_mode'] != 'cumulative' or s['before_wiring'] != 'cumulative'
               for s in report['stages']):
            raise ValueError('Reset mode only allows cumulative wiring')


def choose_reset(resuming=False):
    if resuming:
        print('The reset-to-127 phase is incomplete and transmission results may be uncertain; commands will not be replayed automatically.')
        prompt = 'r: repeat reset-to-127; b: proceed to batch wiring verification; q: save and exit: '
        choices = {'r': 'resume_reset', 'b': 'resume_batches'}
    else:
        print('Only ID 127 was found, but the count is unknown; this does not confirm that all 12 motors have ID 127.')
        prompt = 's: skip reset; r: reset to 127; q: save and exit: '
        choices = {'s': 'skip', 'r': 'reset'}
    while True:
        answer = input(prompt).strip().lower()
        if answer == 'q':
            raise KeyboardInterrupt('User saved and exited')
        if answer in choices:
            return choices[answer]
        print('An explicit choice is required; there is no default.')


class ResetFirstMixin:
    def scan_reset(self):
        reset = self.audit.report['reset']
        reset['status'] = 'scanning'
        self.audit.save()
        scans = []
        self.drain()
        for _ in range(2):
            seen = set()
            for ident in range(128):
                self.health_check()
                for bus in BUSES:
                    self.bus.send(bus, (self.host << 8) | ident)
                self.collect_reset(seen, .004)
            self.collect_reset(seen, .15)
            scans.append([dict(bus=b, motor_id=i, uid=u) for b, i, u in sorted(seen)])
        reset['scans'] = scans
        self.audit.save()
        self.health_check()
        return classify_scans(scans)

    def collect_reset(self, seen, duration):
        # Import at call time to share the exact production protocol decoder.
        from set_d2_can_ids import identity
        end = self.clock() + duration
        while self.clock() < end:
            for bus, cid, data in self.bus.receive(min(.004, end - self.clock())):
                found = identity(cid, data)
                if found:
                    seen.add((bus, found[0], found[1]))

    def reset_all(self):
        reset = self.audit.report['reset']
        reset['status'] = 'writing'
        attempt = []
        reset['attempts'].append(attempt)
        self.audit.save()
        for ident in range(127):
            for bus in BUSES:
                self.health_check()
                self.drain()  # Consume replies only; never query colliding ID127.
                record = dict(bus=bus, old_id=ident, new_id=127, status='pending_or_uncertain')
                attempt.append(record)
                self.audit.save()  # Failure here prevents BOTH STOP and ID writes.
                self.bus.armed = ResetArm(bus, ident)
                try:
                    self.bus.send(bus, reset_command(4, ident, self.host))
                    self.collect_reset(set(), .01)  # Bounded pacing, not an acknowledgement gate.
                    self.health_check()
                    self.bus.send(bus, reset_command(7, ident, self.host))
                finally:
                    self.bus.armed = None
                record['status'] = 'sent'
                self.audit.save()
                self.collect_reset(set(), .01)
                self.health_check()
        print('Reset commands sent; awaiting batch verification. This does not confirm all 12 motors.', flush=True)

    def reset_phase(self, resuming=False, choose=choose_reset):
        reset = self.audit.report['reset']
        if reset['status'] == 'awaiting_batches':
            return
        if resuming and reset['status'] in ('writing', 'uncertain'):
            choice = choose(True)
        else:
            choice = self.scan_reset()
            if choice == 'uncertain':
                reset['status'] = 'uncertain'
                self.audit.save()
                choice = choose(False)
        reset['choices'].append(choice)
        self.audit.save()
        if choice in ('reset', 'resume_reset'):
            self.reset_all()
        elif choice not in ('skip', 'resume_batches'):
            raise ValueError('Invalid reset-to-127 choice')
        self.health_check()
        reset['status'] = 'awaiting_batches'
        self.audit.save()
