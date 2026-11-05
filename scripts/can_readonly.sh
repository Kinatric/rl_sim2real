#!/usr/bin/env bash
set -euo pipefail
[[ $(id -u) == 0 ]]
root=/home/navbot/project/rl_sim2real
logs="$root/log/can-readonly"
mkdir -p "$logs"
ip -details -json link show type can > "$logs/before.json"
python3 - "$logs/before.json" <<'PY'
import json,sys
links=json.load(open(sys.argv[1])); wanted={'can0','can1','can2','can3'}
assert {link['ifname'] for link in links}==wanted
assert all('UP' not in link['flags'] for link in links), 'Expected all CAN links DOWN'
PY
configured=()
cleanup() {
  local status=$?
  trap - EXIT INT TERM
  for bus in "${configured[@]}"; do
    ip link set dev "$bus" down || status=1
    ip link set dev "$bus" type can listen-only off || status=1
  done
  ip -details -json link show type can > "$logs/after.json"
  chown -R navbot:navbot "$logs"
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
for bus in can0 can1 can2 can3; do
  configured+=("$bus")
  cat "/sys/class/net/$bus/statistics/tx_packets" > "$logs/$bus-tx-before.txt"
  ip link set dev "$bus" type can bitrate 1000000 fd off listen-only on
  ip link set dev "$bus" up
  ip -details link show dev "$bus" > "$logs/$bus-link.txt"
  [[ $(< "$logs/$bus-link.txt") == *LISTEN-ONLY* ]]
  code=0
  started=$SECONDS
  timeout 10 candump -L "$bus" > "$logs/$bus-frames.log" 2> "$logs/$bus-stderr.log" || code=$?
  elapsed=$((SECONDS-started))
  printf '%s\n' "$elapsed" > "$logs/$bus-elapsed-seconds.txt"
  [[ "$code" == 124 && "$elapsed" -ge 9 ]]
  ip link set dev "$bus" down
  ip link set dev "$bus" type can listen-only off
  cat "/sys/class/net/$bus/statistics/tx_packets" > "$logs/$bus-tx-after.txt"
done
python3 - "$logs" <<'PY'
import json,pathlib,sys
p=pathlib.Path(sys.argv[1]); rows=[]
for bus in ['can0','can1','can2','can3']:
    transmitted=int((p/(bus+'-tx-after.txt')).read_text())-int((p/(bus+'-tx-before.txt')).read_text())
    assert transmitted==0,(bus,transmitted)
    frames=(p/(bus+'-frames.log')).read_text().splitlines()
    rows.append(dict(bus=bus,listen_seconds=int((p/(bus+'-elapsed-seconds.txt')).read_text()),transmitted_packets=transmitted,received_lines=len(frames),motor_communication_verified=False))
(p/'summary.json').write_text(json.dumps(rows,indent=2));print(json.dumps(rows,indent=2))
PY
