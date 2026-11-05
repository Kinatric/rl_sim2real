#!/usr/bin/env python3
"""Exercise the real C++ node with PTYs; no physical device or CAN access."""
import os
os.environ['ROS_DOMAIN_ID'] = '87'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import math
import pty
import signal
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path
import rclpy
from sensor_msgs.msg import Imu


def packet(t):
    data = bytearray(b'\xa5' + int(t).to_bytes(5, 'little') + bytes(5))
    data.extend(struct.pack('<13f', 1, 0, 0, 0, .1, .2, .3, 0, 0, 1, 0, 0, 0))
    crc = 255
    for v in data:
        crc ^= v
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8c if crc & 1 else 0)
    return bytes(data + bytes([crc]))


def main():
    rclpy.init()
    observer = rclpy.create_node('atom_integration_observer')
    samples = []
    observer.create_subscription(Imu, '/atom_test/data', lambda m: samples.append((time.monotonic(), m)), 10)
    with tempfile.TemporaryDirectory() as temp:
        link = Path(temp) / 'imu'
        master, slave = pty.openpty()
        link.symlink_to(os.ttyname(slave))
        log = open(Path(temp) / 'node.log', 'w+')
        process = subprocess.Popen([sys.argv[1], '--ros-args', '-p', f'port:={link}',
                                    '-p', 'topic:=/atom_test/data'], stdout=log, stderr=log)
        stamp = 1000000
        clock_started = time.monotonic()
        stamp_started = stamp
        def pump(seconds, output=True, batch=1, frozen_clock=False):
            nonlocal stamp
            end = time.monotonic() + seconds
            # Wait a full batch period at entry too, so switching from single
            # frames to batches cannot send timestamps older than the last frame.
            next_send = time.monotonic() + .001 * batch
            while time.monotonic() < end:
                send_now = time.monotonic()
                if output and send_now >= next_send:
                    # The IMU clock keeps running during a transport gap. Only
                    # the explicit backlog case below freezes it behind host time.
                    if frozen_clock:
                        stamp = (stamp + 1000 * batch) % (1 << 40)
                    else:
                        stamp = (stamp_started + int((send_now-clock_started)*1e6)) % (1 << 40)
                    data = b''.join(packet(stamp - (batch-1-i)*1000) for i in range(batch))
                    os.write(master, data)
                    # Never catch up missed sends: the fake device clock is
                    # elapsed time, not a counter advanced by host write count.
                    next_send = send_now + .001 * batch
                rclpy.spin_once(observer, timeout_sec=.0003)
        try:
            pump(3)
            assert len(samples) > 150, f'No sustained output: {len(samples)}'
            measurement_start = time.monotonic()
            first = len(samples)
            pump(2, batch=8)  # Many input frames per write; publish latest only.
            hz = (len(samples)-first)/(time.monotonic()-measurement_start)
            # Eight frames arrive every 8 ms; publishing once per batch is
            # correct. Never repeat samples simply to reach the timer rate.
            assert 90 < hz < 210, hz
            for _, msg in samples:
                assert abs(msg.orientation.w-1) < 1e-6
                assert abs(msg.linear_acceleration.z-9.80665) < 1e-5
                assert msg.header.frame_id == 'base_link'
            stamps = [m.header.stamp.sec*10**9+m.header.stamp.nanosec for _,m in samples]
            assert all(b>a for a,b in zip(stamps,stamps[1:])), 'Non-increasing stamps'
            pump(.3, False)
            frozen = len(samples)
            pump(.3, False)
            assert len(samples) == frozen, 'Repeated stale samples during silence'
            pump(.5)
            assert len(samples) > frozen, 'Did not resume after silence'
            # A late packet must not be re-anchored to now after silence.
            pump(.3, False)
            frozen = len(samples)
            pump(.3, frozen_clock=True)
            assert len(samples) == frozen, 'Backlogged device time was made fresh'
            pump(.5)
            assert len(samples) > frozen, 'Live device clock did not recover after backlog'
            os.close(master); os.close(slave)
            pump(.3, False)
            frozen = len(samples)
            pump(.3, False)
            assert len(samples)==frozen, 'Samples after disconnect'
            link.unlink()
            master, slave = pty.openpty()
            link.symlink_to(os.ttyname(slave))
            stamp = 10000  # Device reset on reconnect.
            stamp_started = stamp
            clock_started = time.monotonic()
            pump(2.5)
            assert len(samples)>frozen+100, 'Reconnect failed'
            assert process.poll() is None
            print(f'PASS: {len(samples)} messages; batched-input publish rate {hz:.1f} Hz; silence/reconnect passed')
        finally:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=5)
            log.seek(0); print(log.read()); log.close()
            os.close(master); os.close(slave)
    observer.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
