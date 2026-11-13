# Atom IMU (RK3576 / ROS 2 Jazzy)

A standalone C++17 data driver publishing `sensor_msgs/msg/Imu`; it does not open CAN or send configuration commands to the IMU.
The protocol source remains https://github.com/xrobot-org/atom-sdk/tree/3947db65e1e00c85283c780c74f01425143bb9e2 .

The onboard parameter file is `config/rk3576.yaml`, using Atom's stable by-id data port if00,
2,000,000 baud, a 200 Hz publication rate, and a default data timeout of 20 ms. The publication rate is not the device's raw output rate; this implementation sends no device configuration commands.
if02 is the command port and is not used by this driver. The runtime user needs dialout permissions.

```bash
cd /home/navbot/project/rl_sim2real
source scripts/env_d2.sh
# Display launch parameters only; do not open the serial port
ros2 launch atom_imu atom_imu.launch.py --show-args
# Explicitly start the standalone read-only IMU node; it cannot share the data port with D2 control
ros2 launch atom_imu atom_imu.launch.py
```

Parameters include port, baud, topic, frame_id, publish_rate_hz, data_timeout_ms, and mount_rpy.
The launch file supports config:=<parameter-file> and scalar parameter overrides. Angular velocity is in rad/s and acceleration in m/s².
The mounting rotation uses Rz(yaw)Ry(pitch)Rx(roll); zero covariance means unknown. The node does not publish TF.
`data_timeout_ms` limits both receive age and estimated sample age. Both the node default and onboard configuration use 20 ms. Standalone diagnostics may explicitly override this parameter; D2 control retains its existing fixed 20 ms deadline.

The ROS node and D2 serial backend both call `atom_imu::Reader::read_once()`. The shared `atom_protocol` library provides protocol parsing, serial access, and reader implementation. `Reader` owns no fd, thread, or lock; the caller must supply a raw, nonblocking serial port. Each cycle allows at most 16 reads and a 1 ms processing budget, committing the latest valid sample only after draining input. When the budget is exceeded, incomplete frames are retained, the health timestamp is not refreshed, and execution blocks for 1 ms to yield the CPU. Fixed-capacity parsing does not construct a sample vector on the normal receive path.

Snapshots include the device's 40-bit counter, monotonic receive time, estimated monotonic sample time, and an increasing sequence number. Counter wraparound is unwrapped normally. Duplicates, CRC errors, non-finite values, and invalid quaternions are discarded and counted. Time-mapping drift correction is limited to 2000 ppm based on actual elapsed time. Correction toward a fresher timestamp is allowed only after draining input, with a receive interval below 20 ms and a residual no greater than 2 ms. Backlogs and interrupted streams cannot make old data appear fresh by re-anchoring to "now". This timestamp is a host estimate; the device and host are not hardware-synchronized.

Internal health checks use only `CLOCK_MONOTONIC`; timestamps are converted at the ROS publication boundary. Cached samples are not republished during serial silence. After a hard disconnect, reconnection is attempted once per second. Device clock resets are explicitly counted and invalidate cached data; the standalone ROS node can explicitly resynchronize. D2 ends the current control session on a reset or hard I/O fault and does not automatically resume motion. Motion control cannot start before the first valid frame. No additional multi-stage watchdogs or abrupt-orientation filters are introduced.

Diagnostics published every second include receive, CRC, invalid, discarded, duplicate, drain-budget overrun, clock-reset, and I/O-error counts, plus maximum receive age and estimated sample age. ROS messages, topics, mounting transforms, units, and QoS retain the original interface.

Protocol unit tests, Reader budget/time-mapping tests, and ROS pseudo-terminal tests are retained. `test/observe.py` is a standalone IMU data statistics tool,
and `scripts/imu_readonly.py` provides an explicit 60-second read-only check.
Neither read-only device checks nor software tests establish acceptance of motor communication or real motion.

## Automatic device selection

The shipped ROS `port` and D2 `imu.device` settings use `auto`. The shared
serial layer selects the only live character device matching
`/dev/serial/by-id/usb-XRobot_Atom_Dual_IMU_*-if00`; it never selects the
`if02` command interface or relies on ttyACM numbering. No candidate or
multiple candidates is an explicit error. An explicit port remains supported
and is never silently replaced. Each successful open logs the resolved path.
The standalone ROS node rediscovers on reconnect; D2 still ends its control
session on disconnect and does not resume motion automatically.
`imu_readonly_probe --device auto` uses the same selection logic.
Device replacement does not change mounting, calibration, baud or timeouts.

## Receive Evidence Logs

D2 IMU statistics now include a `receive` object. The mapping program prints
`IMU diagnostics periodic/terminal/final` through its existing non-real-time status output. `imu_readonly_probe` also writes
`receive_diagnostics.jsonl` approximately every 100 ms, including the 1-second warmup. On exit, it stops the receiver,
closes the fd, and then saves final diagnostics through a SCHED_OTHER writer. The existing steady-state samples.csv still excludes warmup.
The receive thread only updates fixed-size counters/snapshots; it does not format JSON or print directly.

- `session_id` is a process-local session number; use it with the log's process/boot ID and `open_started_ns`.
  A new fd calls `begin_session()`, clearing old buffers, clocks, sample sequence numbers, and diagnostics. The compatibility interface `reset()`
  resets only stream state and retains accumulated counters.
- `open_started_ns` is recorded before attempting to open the serial port. `first_byte_ns` is the host time after the first successful `read()`
  returns. `first_valid_frame_ns` is when the parser first accepts a complete valid frame.
  `first_sample_ns` is when Reader first returns a sample after draining input and applying time mapping.
  Duplicate device timestamps can advance `last_valid_frame_ns` but do not refresh `last_sample_ns`.
  All times are CLOCK_MONOTONIC nanoseconds; 0 means the event has not occurred. These are not device sampling times.
- `raw_bytes` counts only bytes returned by successful `read()` calls, not USB completion bytes or data discarded by
  `tcflush` during opening. `empty_reads`, `would_block`, `poll_timeouts`, and read/poll interruptions are counted separately.
  With VMIN=VTIME=0, zero-byte reads after draining input are normal; increasing empty_reads alone does not indicate a fault.
- `pending_frame_bytes` counts incomplete frame bytes in the parser; `pending_read_bytes` counts bytes in the read buffer
  not yet passed to the parser. The fixed protocol frame length is `expected_frame_bytes=64`. CRC, invalid, discarded, duplicate,
  and budget-overrun counts remain in the outer reader_stats and must be considered together.
- `error_reason`, `last_errno`, `last_poll_revents`, and `last_status` preserve explicit failure reasons.
  `startup_state` only describes progress toward receiving the first sample; `sample_received` does not mean it is still fresh.
  The runtime 20 ms health check is unchanged. After stopping, `stopped_ns` and the final error are saved, and old samples are invalidated.

This diagnostics update does not add startup waits, automatic reconnection, or USB resets. Production `Serial::close()` clears ECHO/ECHONL when restoring the original settings to avoid echoing input back to the IMU.
Other terminal flags, baud rate, and HUPCL policy are unchanged; echo remains disabled after closing. Diagnostics and echo verification alone cannot establish
that the historical intermittent no-data issue has been resolved.

## Kinatric licensing

Kinatric-owned software contributions are GPL-3.0-or-later; Kinatric-owned hardware designs are CERN-OHL-W-2.0. Original third-party terms remain applicable. See [repository coverage](../../LICENSING.md), [full license texts](../../LICENSES/) and [third-party notices](../../THIRD_PARTY_NOTICES.md).
