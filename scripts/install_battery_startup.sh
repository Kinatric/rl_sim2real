#!/usr/bin/env bash
# Installs only battery monitoring. Does not start or stop motor/CAN services.
set -euo pipefail
[[ $EUID == 0 ]] || { echo 'Run with sudo.' >&2; exit 1; }
_battery_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
[[ $_battery_root == /home/navbot/project/rl_sim2real ]] || {
  echo 'This service targets /home/navbot/project/rl_sim2real.' >&2; exit 1;
}
[[ -x $_battery_root/install/lib/yde_bms/yde_bms_node ]] || {
  echo 'Build yde_bms before installing its service.' >&2; exit 1;
}
bash -n "$_battery_root/scripts/run_battery.sh"
systemd-analyze verify "$_battery_root/scripts/d2-battery.service"
install -o root -g root -m 0644 "$_battery_root/scripts/d2-battery.service" /etc/systemd/system/d2-battery.service
systemctl daemon-reload
systemctl enable --now d2-battery.service
systemctl --no-pager --full status d2-battery.service
