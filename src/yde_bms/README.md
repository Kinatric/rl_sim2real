# Yundier RS485 Battery Monitoring

ROS 2 Jazzy / C++17 / libmodbus. The `yde_bms_node` runs independently and sends only Modbus
`03/04` read requests. It does not modify the BMS, charge/discharge MOSFETs, or motion-control state.

## Installation and Startup

```bash
sudo apt-get install libmodbus-dev
cd /home/navbot/project/rl_sim2real
source scripts/env_d2.sh
colcon build --base-paths src/yde_bms --merge-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
ros2 launch yde_bms battery.launch.py
```

Defaults are `/dev/ttyS8`, 9600 baud, 8N1, address 1, and function code 04. RK3576 has
`uart8m1` enabled. The onboard SP3485 automatically switches between transmit and receive through its TX circuitry; no RTS/CTS, GPIO, or kernel RS485 mode is configured.
The runtime account needs `dialout` permissions. The serial port uses flock + TIOCEXCL, preventing a second instance from claiming it.

Install the startup service with `sudo bash scripts/install_battery_startup.sh`. This only installs and enables
`d2-battery.service`; it does not start or stop CAN or motion services. The service uses CPU0–3, normal scheduling, and nice 5,
and restarts 2 seconds after an abnormal exit. The node handles communication recovery; communication failures alone do not terminate the process.

```bash
systemctl status d2-battery.service
journalctl -u d2-battery.service -f
ros2 topic echo /battery/state
ros2 topic echo /diagnostics
# Release the serial port before manual debugging
sudo systemctl stop d2-battery.service
ros2 launch yde_bms battery.launch.py config:=/absolute/path/custom.yaml
# Restore the background service
sudo systemctl start d2-battery.service
# Roll back
sudo systemctl disable --now d2-battery.service
```

Service and manual startup use the same launch file, node, and configuration. For a custom ROS domain,
set `ROS_DOMAIN_ID=...` in `/etc/default/d2-battery` and use the same value in terminals viewing the data.
By default, the project's ROS environment is inherited without additional changes to RMW or network scope. Restart the node after configuration changes.

## Data Interfaces

Publishes `/battery/state` (`sensor_msgs/msg/BatteryState`) and `/diagnostics`
(`diagnostic_msgs/msg/DiagnosticArray`), both with reliable / volatile / depth 5 QoS.
Relative topic names can be relocated using ROS remapping or namespaces.

- Charge level is 0–1, voltage is in V, current in A (positive for charging, negative for discharging), capacity in Ah, and temperature in degrees Celsius.
- Total current uses `0001`, with a range of -327.68 to 327.67 A. There is no automatic switch to a high-current range.
- Series-cell count and design capacity come from the physical device's registers; 3–64 cells in series are supported. Design capacity 0 (automatic learning) or 0xFFFF is displayed as NaN.
- Battery temperature is the highest valid NTC temperature. Individual probe and MOS temperatures are reported separately in diagnostics. NTC probes are not per-cell sensors;
  no per-cell temperature data is available, so `cell_temperature` is left empty (`[]`) rather than filled with per-cell NaN placeholders.
  The standard message still retains this field; measured `temperature` and diagnostic NTC/MOS temperatures are published normally.
- SOC outside 0–100%, zero/invalid full-charge capacity, invalid cell voltages, or sensor readings outside -100 to 200 °C are represented as NaN.
  Temperature and current are parsed as signed 16-bit values; 0xFFFF is not universally treated as an invalid negative value.
- Charging/discharging status is derived from the current's sign. Zero current with 100% SOC means FULL; other zero-current conditions mean NOT_CHARGING.
- `power_supply_health` maps basic protection states. Complete protection bits, extended alerts, lock states, and SOH are retained in diagnostics.
  bit15 is the user-switch state and is not treated as a battery fault. There is no application-level low-battery shutdown or voltage threshold.
- Temperature is unknown when the NTC count is zero. If the model has no matching chemistry enumeration, UNKNOWN is returned.
  `present=true` is published only with valid samples; communication loss does not establish that the physical battery has been removed.
- The timestamp is the host system time when the basic-register response completes. This node targets real hardware and does not use simulation time.
  Registers are queried sequentially; the data is not claimed to be a simultaneous hardware snapshot.

Diagnostic names are `battery/communication` and `battery/bms`; they do not overwrite the motion node's own diagnostics.
They include communication errors, CRC errors, timeouts, connection counts, data age, remaining time, capacity-learning state, cycle count,
four groups of balancing bits, NTC/MOS temperatures, bit-by-bit basic protection explanations, and raw `017A–0182` data.
Extended level-one alerts are WARN, levels two and three are ERROR, protection bits are ERROR, and lock states are WARN.
The protocol defines extended-alert bit11 twice. bit11/12 are retained as raw values without guessing temperature-difference or voltage-difference meanings.

Battery samples are not published after core acquisition fails. Diagnostics continue every second and are also published immediately on state changes.
The state becomes STALE when the last valid basic measurement is older than 3 seconds. Old values remain in diagnostics with their age explicitly marked.
If no data has ever been received, the state also becomes STALE after 3 seconds. Extended data has its own age and fresh flag.
Only Modbus exception code 02 (illegal address) disables the corresponding extended register until reconnection.
Other exceptions, CRC failures, and timeouts are communication faults and are not interpreted as zero alerts.

## Configuration and Acquisition

The default configuration is `config/rk3576.yaml`. All parameters are read-only startup parameters:

| Parameter | Default | Meaning |
|---|---|---|
| port | /dev/ttyS8 | Absolute serial-port path |
| baud | 9600 | 300/600/1200/2400/4800/9600/19200/38400/57600/115200 |
| address | 1 | Standard Modbus unicast address, 1–247 |
| read_function | 4 | Only 3 or 4 |
| poll_hz | 1.0 | Main sampling rate, 0–10 Hz, limited by actual line transaction time |
| extended_period_s | 5.0 | Extended-alert and SOH update interval, minimum 1 second |
| response_timeout_ms | 500 | Full-response timeout, 10–5000 ms; per-byte timeout renewal disabled |
| stale_timeout_s | 3.0 | Staleness threshold, no shorter than the sampling period |
| frame_id | battery_link | Battery message frame identifier; does not create TF |

Metadata `0063–0068` is read on connection. Each cycle reads `0000–000F` and `0060–0062`, then
`0010...` according to the actual series-cell count and `0050...` according to the valid probe count. Extended registers are read individually so that
one unsupported item cannot hide other data. Metadata and extended capabilities are rediscovered after reconnection.
Before each request, at least 3.5 character times of silence are maintained, with a minimum of 5 ms. Serial operations run only in the acquisition thread.
After failure, reopening uses 1, 2, 4, and 5-second backoff; libmodbus's unlimited automatic retry is not used.
If acquisition exceeds the sampling period, no backlog of requests is sent to catch up. Low baud rates or high sampling rates require suitably larger timeout and staleness thresholds.

## Validation

```bash
source scripts/env_d2.sh
colcon test --base-paths src/yde_bms --merge-install --return-code-on-test-failure \
  --event-handlers console_direct+ --ctest-args --output-on-failure
colcon test-result --test-result-base build/yde_bms --verbose
# With the background service running, run a separate 30-minute subscription acceptance check; no serial port is opened
python3 -B scripts/battery_monitor.py --duration-s 1800 --output log/reports/battery-1800s.json
```

Unit tests verify protocol units, signed boundaries, actual 12-cell samples, invalid data, and message/diagnostic semantics.
Integration tests use only PTYs and isolated ROS domain 88 while running the actual C++/libmodbus node. They cover fragmented frames,
CRC errors, wrong addresses, truncated frames, exception responses, unsupported extended items, timeouts, device replacement, duplicate processes, and function code 03.
They also assert that every serial request is read-only and that the device is promptly released on exit.

Protocol source: the user-provided Yundier serial-protocol PDF (V1.2 in the filename, V1.1 in the body).
The schematic in the RAR archive and the separate screenshot label 485+/485- oppositely; use the transceiver's A/B pins and actual communication as the reference.
The initial read-only probe on 2026-10-07 confirmed communication at 9600/8N1/address 1/04. The physical device reported 12 cells in series,
design/full-charge capacity of 3 Ah, and one NTC channel, and supported all nine extended registers. The 16-cell requirement in the documentation
must not be used as the configuration for this device. Measurements vary with battery state; see the
[Implementation and Acceptance Record](ACCEPTANCE.md).

## Kinatric licensing

Kinatric-owned software contributions are GPL-3.0-or-later; Kinatric-owned hardware designs are CERN-OHL-W-2.0. Original third-party terms remain applicable. See [repository coverage](../../LICENSING.md), [full license texts](../../licenses/) and [third-party notices](../../THIRD_PARTY_NOTICES.md).
