#!/usr/bin/python3
"""Prepare D2 SocketCAN links only. Never send motor frames or start ROS."""
import fcntl
import json
import os
from pathlib import Path
import pwd
import stat
import subprocess
import sys
import time

BUSES = ('can0', 'can1', 'can2', 'can3')
NET_DIR = Path('/sys/class/net')
LOCK_DIR = Path('/tmp')
IP = '/usr/sbin/ip'


def run_ip(arguments, deadline):
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise RuntimeError('CAN initialization deadline reached')
    result = subprocess.run([IP, *arguments], capture_output=True, text=True,
                            timeout=min(3, remaining))
    if result.returncode:
        raise RuntimeError(f'ip {" ".join(arguments)}: {result.stderr.strip()}')
    return result.stdout


def read_links(deadline):
    return {link['ifname']: link for link in json.loads(
        run_ip(['-j', '-details', 'link', 'show', 'type', 'can'], deadline))}


def configured(link):
    data = link.get('linkinfo', {}).get('info_data', {})
    modes = data.get('ctrlmode', [])
    return (link.get('linkinfo', {}).get('info_kind') == 'can'
            and data.get('bittiming', {}).get('bitrate') == 1_000_000
            and link.get('mtu') == 16 and 'UP' in link.get('flags', [])
            and not any(mode in modes for mode in ('FD', 'LISTEN-ONLY'))
            and data.get('restart_ms') == 0)


def initialize():
    began = time.monotonic()
    wait_until, deadline = began + 60, began + 63
    while True:
        missing = [bus for bus in BUSES if not (NET_DIR / bus).exists()]
        if not missing:
            break
        remaining = wait_until - time.monotonic()
        if remaining <= 0:
            raise RuntimeError('CAN interfaces missing after 60 s: ' + ', '.join(missing))
        time.sleep(min(1, remaining))

    account = pwd.getpwnam('navbot')
    locks = []
    try:
        # Hold the SAME locks as the D2 backend, all four before any link write.
        for bus in BUSES:
            path = LOCK_DIR / f'd2-can-{bus}.lock'
            flags = os.O_RDWR | os.O_NOFOLLOW | os.O_CLOEXEC
            try:
                fd = os.open(path, flags)
            except FileNotFoundError:
                try:
                    fd = os.open(path, flags | os.O_CREAT | os.O_EXCL, 0o600)
                except FileExistsError:
                    fd = os.open(path, flags)
            locks.append(fd)
            info = os.fstat(fd)
            if not stat.S_ISREG(info.st_mode):
                raise RuntimeError(f'{bus}: invalid CAN lock file')
            if (info.st_uid, info.st_gid) != (account.pw_uid, account.pw_gid):
                os.fchown(fd, account.pw_uid, account.pw_gid)
            if stat.S_IMODE(info.st_mode) != 0o600:
                os.fchmod(fd, 0o600)
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError(f'{bus}: CAN is owned by another process; no links changed') from None

        links = read_links(deadline)
        for bus in BUSES:
            if bus not in links:
                raise RuntimeError(f'{bus}: not a SocketCAN interface')
            if configured(links[bus]):
                print(f'{bus}: already configured; skipping down/up', flush=True)
                continue
            print(f'{bus}: configuring 1 Mbps, classic CAN, listen-only off, restart-ms 0, UP', flush=True)
            run_ip(['link', 'set', bus, 'down'], deadline)
            run_ip(['link', 'set', bus, 'type', 'can', 'bitrate', '1000000',
                    'fd', 'off', 'listen-only', 'off', 'restart-ms', '0'], deadline)
            run_ip(['link', 'set', bus, 'up'], deadline)
        links = read_links(deadline)
        for bus in BUSES:
            if bus not in links or not configured(links[bus]):
                raise RuntimeError(f'{bus}: CAN configuration verification failed')
            if links[bus]['linkinfo']['info_data'].get('state') == 'BUS-OFF':
                raise RuntimeError(f'{bus}: BUS-OFF; inspect the CAN wiring before retrying')
        print('D2 CAN ready: can0-can3; no motor frames sent', flush=True)
    finally:
        for fd in reversed(locks):
            os.close(fd)


if __name__ == '__main__':
    try:
        if os.geteuid() != 0:
            raise RuntimeError('Run as root, normally through d2-can.service')
        initialize()
    except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as error:
        print(f'[ERROR] {error}', file=sys.stderr, flush=True)
        sys.exit(1)
