#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Real libmodbus + ROS node against a controllable PTY BMS; no real hardware."""
import errno
import os
os.environ['ROS_DOMAIN_ID'] = '88'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import pty
import select
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
import rclpy
from sensor_msgs.msg import BatteryState
from diagnostic_msgs.msg import DiagnosticArray


def crc(data):
    value = 0xffff
    for b in data:
        value ^= b
        for _ in range(8):
            value = (value >> 1) ^ (0xa001 if value & 1 else 0)
    return struct.pack('<H', value)


class Bms:
    def __init__(self):
        self.master, self.slave = pty.openpty()
        self.path = os.ttyname(self.slave)
        self.mode = 'fragment'
        self.requests = []
        self.errors = []
        self.done = threading.Event()
        self.registers = dict(enumerate([1613, 65496, 3858, 4, 30, 29, 5, 73, 65535, 2, 1, 1, 0, 0, 0, 0]))
        self.registers.update({0x10 + i: 3215 for i in range(12)})
        self.registers.update({0x50: 65486, 0x60: 383, 0x61: 1, 0x62: 0, 0x63: 12,
                               0x64: 1, 0x65: 5, 0x66: 1, 0x67: 12, 0x68: 30})
        self.registers.update({0x17a + i: 0 for i in range(9)})
        self.registers[0x182] = 1000
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        pending = b''
        try:
            while not self.done.is_set():
                if not select.select([self.master], [], [], .02)[0]:
                    continue
                pending += os.read(self.master, 4096)
                while len(pending) >= 8:
                    request, pending = pending[:8], pending[8:]
                    assert crc(request[:-2]) == request[-2:], request.hex()
                    slave, function, address, count = struct.unpack('>BBHH', request[:-2])
                    assert function in (3, 4), f'WRITE function sent: {function}'
                    assert slave == 1
                    self.requests.append((function, address, count, time.monotonic()))
                    mode = self.mode
                    if mode == 'silent':
                        continue
                    if address == 0x17b:
                        body = bytes([slave, function | 0x80, 2])
                    elif mode == 'exception':
                        body = bytes([slave, function | 0x80, 4])
                    else:
                        words = [self.registers.get(address + i, 0) for i in range(count)]
                        body = bytes([2 if mode == 'address' else slave, function, count * 2])
                        body += struct.pack('>' + 'H' * count, *words)
                    response = body + crc(body)
                    if mode == 'crc':
                        response = response[:-1] + bytes([response[-1] ^ 0xff])
                    if mode == 'truncated':
                        response = response[:4]
                    if mode == 'fragment':
                        for i in range(0, len(response), 2):
                            os.write(self.master, response[i:i+2])
                            time.sleep(.001)
                    else:
                        os.write(self.master, response)
        except OSError as exc:
            if not self.done.is_set() and exc.errno != errno.EIO:
                self.errors.append(repr(exc))
        except Exception as exc:
            self.errors.append(repr(exc))

    def close(self):
        self.done.set()
        self.thread.join(1)
        os.close(self.master)
        os.close(self.slave)


def main():
    assert crc(bytes.fromhex('010400000002')).hex() == '71cb'  # Vendor example.
    rclpy.init()
    observer = rclpy.create_node('bms_test_observer')
    samples, diagnostics, other_samples = [], [], []
    observer.create_subscription(BatteryState, '/bms_test/state', lambda m: samples.append((time.monotonic(), m)), 10)
    observer.create_subscription(DiagnosticArray, '/bms_test/diagnostics', lambda m: diagnostics.append((time.monotonic(), m)), 10)
    observer.create_subscription(BatteryState, '/bms_test/other', lambda m: other_samples.append(m), 10)

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(observer, timeout_sec=.01)

    def until(predicate, timeout=10, label='condition'):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return
            pump(.03)
        raise AssertionError(f'Timeout: {label}')

    def fields():
        if not diagnostics:
            return {}
        return {kv.key: kv.value for kv in diagnostics[-1][1].status[0].values}

    processes = []
    boards = []
    with tempfile.TemporaryDirectory() as temp:
        link = Path(temp) / 'battery'
        board = Bms(); boards.append(board); link.symlink_to(board.path)
        log = open(Path(temp) / 'node.log', 'w+')

        def start(extra=(), topic='/bms_test/state', diagnostic_topic='/bms_test/diagnostics'):
            args = [sys.argv[1], '--ros-args', '-p', f'port:={link}', '-p', 'poll_hz:=4.0',
                    '-p', 'extended_period_s:=1.0', '-p', 'response_timeout_ms:=200',
                    '-r', f'battery/state:={topic}', '-r', f'diagnostics:={diagnostic_topic}']
            p = subprocess.Popen(args + list(extra), stdout=log, stderr=log)
            processes.append(p)
            return p

        def stop(p):
            if p.poll() is None:
                begin = time.monotonic(); p.send_signal(signal.SIGINT); p.wait(timeout=3)
                assert time.monotonic() - begin < 2, 'Slow shutdown'
            assert p.returncode == 0, p.returncode

        try:
            process = start()
            until(lambda: len(samples) >= 8, label='initial fragmented data')
            m = samples[-1][1]
            assert abs(m.percentage - .1613) < 1e-5 and abs(m.current + .4) < 1e-5
            assert abs(m.temperature + 5) < 1e-5
            assert len(m.cell_voltage) == 12 and len(m.cell_temperature) == 0
            assert m.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
            assert m.header.frame_id == 'battery_link'
            assert sum(a == 0x17b for _, a, _, _ in board.requests) == 1, 'Unsupported register repeatedly probed'
            extension_times = [t for _, a, _, t in board.requests if a == 0x17a]
            assert len(extension_times) >= 2
            assert all(.95 <= b-a < 1.2 for a, b in zip(extension_times, extension_times[1:])), \
                f'Extension period accumulates transaction latency: {extension_times}'
            bms = diagnostics[-1][1].status[1]
            assert {v.key: v.value for v in bms.values}['register_0x017b'] == 'unsupported'
            stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for _, m in samples]
            assert all(b > a for a, b in zip(stamps, stamps[1:])), 'Repeated old timestamp'
            print('PASS fragmented frames, field conversion, unsupported extension, increasing stamps', flush=True)

            # Duplicate process cannot change serial configuration or disturb the owner.
            count = len(samples)
            duplicate = start(['-r', '__node:=yde_duplicate', '-p', 'baud:=19200'],
                              topic='/bms_test/other', diagnostic_topic='/bms_test/duplicate_diagnostics')
            pump(1.2)
            assert not other_samples
            assert len(samples) > count + 2
            stop(duplicate)
            print('PASS duplicate serial ownership isolation', flush=True)

            for mode in ('crc', 'address', 'truncated', 'exception'):
                base_errors = int(fields()['communication_errors'])
                board.mode = mode
                until(lambda: int(fields().get('communication_errors', 0)) > base_errors, timeout=4, label=mode)
                count = len(samples); pump(.35)
                assert len(samples) == count, f'Published during {mode}'
                if mode == 'crc':
                    assert int(fields()['crc_errors']) > 0
                if mode == 'truncated':
                    assert int(fields()['timeouts']) > 0
                board.mode = 'fragment'
                until(lambda: len(samples) > count, label=f'recovery after {mode}')
                print('PASS rejection and recovery:', mode, flush=True)

            board.mode = 'silent'
            until(lambda: fields().get('connected') == 'false', timeout=4, label='silent disconnected')
            # DiagnosticStatus.level is an IDL byte, represented as bytes by rclpy.
            until(lambda: diagnostics[-1][1].status[0].level in (3, b'\x03'), timeout=4, label='STALE')
            assert float(fields()['data_age_s']) < 3.3, fields()
            count = len(samples); previous_diags = len(diagnostics); pump(1.2)
            assert len(samples) == count and len(diagnostics) > previous_diags
            resumed = time.monotonic(); board.mode = 'fragment'
            until(lambda: len(samples) > count, timeout=10, label='silence recovery')
            assert time.monotonic() - resumed < 10
            print('PASS independent diagnostics, <=3.3 s stale detection, silence recovery', flush=True)

            board.close(); boards.remove(board); link.unlink()
            count = len(samples); pump(1)
            board = Bms(); boards.append(board); link.symlink_to(board.path)
            until(lambda: len(samples) > count, timeout=10, label='replacement device')
            assert not board.errors, board.errors
            stop(process)
            print('PASS device replacement and descriptor release', flush=True)

            count = len(samples)
            process = start(['-p', 'read_function:=3'])
            until(lambda: len(samples) > count + 3, label='function 03')
            assert any(f == 3 for f, _, _, _ in board.requests)
            stop(process)
            print('PASS function 03 and clean restart', flush=True)

            invalid = start(['-p', 'read_function:=6'])
            invalid.wait(timeout=5)
            assert invalid.returncode != 0
            assert not board.errors, board.errors
            assert all(f in (3, 4) for f, _, _, _ in board.requests)
            print('PASS write-function configuration rejected; all emitted frames read-only', flush=True)
        except Exception:
            log.flush(); log.seek(0); print(log.read(), file=sys.stderr)
            raise
        finally:
            for p in processes:
                if p.poll() is None:
                    p.send_signal(signal.SIGINT)
                    try: p.wait(timeout=3)
                    except subprocess.TimeoutExpired: p.kill(); p.wait()
            for b in boards:
                b.close()
            log.close()
    observer.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
