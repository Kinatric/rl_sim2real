"""RK3576 D2 calibration helpers; importing this module never accesses hardware."""
import json
import os
from pathlib import Path
import stat
import subprocess

BUSES = ('can0', 'can1', 'can2', 'can3')
CONTROLLER_LOCK_DIR = Path('/tmp')
LEGS = dict(zip(BUSES, ('Front right FR', 'Front left FL', 'Rear left RL', 'Rear right RR')))
LEG_BUSES = {'fr': ('can0',), 'fl': ('can1',), 'rear': ('can2', 'can3')}
LEG_TARGETS = {leg: tuple((bus, ident) for bus in names for ident in (1, 2, 3))
               for leg, names in LEG_BUSES.items()}
CONTROLLERS = {
    'rs06_bench', 'd2_motor_service', 'rl_real_d1', 'motor_service',
    'rl_real2mujoco', 'rl_real_d2', 'rl_real_d2_stand', 'rl_real_bridge',
    'real_d2.sh', 'real_d2_stand.sh', 'set_rs06_zero.py',
    'set_d2_fl_zero.py', 'set_d2_fr_zero.py', 'set_d2_rear_zero.py',
    'set_d2_can_ids.py', 'navbot_can_rt_run.py', 'navbot_can_readonly_probe.py',
    'navbot_can_internal_loopback.py', 'navbot_can_recover.py',
}


def validate_interfaces(names):
    if not names or len(set(names)) != len(names) or any(n not in BUSES for n in names):
        raise ValueError('Use distinct D2 USB CAN interfaces from can0, can1, can2, can3')


def assert_no_controller(proc=Path('/proc')):
    for entry in proc.glob('[0-9]*'):
        if entry.name == str(os.getpid()):
            continue
        try:
            args = (entry / 'cmdline').read_bytes().split(b'\0')
            # Match executable/script tokens, never substrings of a shell command.
            if any(Path(os.fsdecode(arg)).name in CONTROLLERS for arg in args[:3] if arg):
                raise RuntimeError(f'A motor-related program is running with PID={entry.name}; exit it first')
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def lock_directories():
    directories = {Path(f'/tmp/navbot-{os.getuid()}')}
    runtime = os.environ.get('XDG_RUNTIME_DIR')
    if runtime:
        directories.add(Path(runtime))
    user_runtime = Path(f'/run/user/{os.getuid()}')
    if user_runtime.is_dir():
        directories.add(user_runtime)
    return sorted({directory.resolve() for directory in directories})


def acquire_can_locks(names):
    """Take every controller/legacy lock before inspecting or changing interfaces."""
    import fcntl
    validate_interfaces(names)
    paths = {CONTROLLER_LOCK_DIR / f'd2-can-{name}.lock' for name in names}
    for directory in lock_directories():
        directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        paths.update(directory / f'rs06-{name}.lock' for name in names)
    streams = []
    try:
        for path in sorted(paths):
            fd = os.open(path, os.O_CREAT | os.O_RDWR | os.O_CLOEXEC | os.O_NOFOLLOW, 0o600)
            stream = os.fdopen(fd, 'r+')
            streams.append(stream)
            if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
                raise RuntimeError(f'CAN lock is not a regular file: {path}')
            try:
                fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError(f'CAN lock is held by another program: {path}') from exc
        return streams
    except BaseException:
        for stream in streams:
            stream.close()
        raise


def inspect_adapter(names, sysfs=Path('/sys')):
    """Require the existing four-channel 34b7:5321 gs_usb adapter, including for one leg."""
    validate_interfaces(names)
    devices = set()
    for name in BUSES:
        interface = sysfs / 'class/net' / name / 'device'
        try:
            device = interface.resolve(strict=True)
            driver = (interface / 'driver').resolve(strict=True).name
        except (FileNotFoundError, RuntimeError) as exc:
            raise RuntimeError(f'{name}: USB CAN device or driver is unavailable') from exc
        if driver != 'gs_usb':
            raise RuntimeError(f'{name}: expected gs_usb USB driver, found {driver}')
        for parent in (device, *device.parents):
            if (parent / 'idVendor').is_file() and (parent / 'idProduct').is_file():
                identity = ((parent / 'idVendor').read_text().strip().lower(),
                            (parent / 'idProduct').read_text().strip().lower())
                if identity != ('34b7', '5321'):
                    raise RuntimeError(f'{name}: expected USB 34b7:5321, found {identity}')
                devices.add(parent)
                break
        else:
            raise RuntimeError(f'{name}: no USB parent')
    if len(devices) != 1:
        raise RuntimeError('can0..can3 must belong to the same USB adapter')
    parent = devices.pop()
    actual = {entry.name for entry in (sysfs / 'class/net').glob('can*')
              if (entry / 'device').exists() and parent in (entry / 'device').resolve().parents}
    if actual != set(BUSES):
        raise RuntimeError(f'Expected exactly can0..can3 on USB adapter; found {sorted(actual)}')
    return dict(driver='gs_usb', usb_id='34b7:5321', sysfs=str(parent),
                interfaces=list(BUSES), selected_interfaces=list(names))


def link_state(name):
    return json.loads(subprocess.check_output(
        ['ip', '-j', '-details', '-statistics', 'link', 'show', 'dev', name],
        text=True, timeout=5))[0]


def privileged(*args):
    subprocess.run(['sudo', '-n', 'ip', *args], check=True, timeout=5)


def validate_link(name, state, *, allow_state_notices=False):
    data = state.get('linkinfo', {}).get('info_data', {})
    allowed_states = ('ERROR-ACTIVE', 'ERROR-WARNING', 'ERROR-PASSIVE') if allow_state_notices else ('ERROR-ACTIVE',)
    if ('UP' not in state.get('flags', []) or state.get('mtu') != 16
            or data.get('bittiming', {}).get('bitrate') != 1000000
            or 'FD' in data.get('ctrlmode', []) or data.get('state') not in allowed_states):
        raise RuntimeError(f'{name}: Required: UP, {"/".join(allowed_states)}, Classical CAN at 1 Mbps; actual state={data.get("state")}')


def check_counters(name, before, after):
    for direction in ('rx', 'tx'):
        for key in ('errors', 'dropped', 'over_errors'):
            old = before.get('stats64', before.get('stats', {})).get(direction, {}).get(key, 0)
            new = after.get('stats64', after.get('stats', {})).get(direction, {}).get(key, 0)
            if new > old:
                raise RuntimeError(f'{name}: {direction}.{key} increased from {old} to {new}')
