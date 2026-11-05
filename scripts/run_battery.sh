#!/usr/bin/env bash
set -eo pipefail
_battery_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source "$_battery_root/scripts/env_d2.sh"
exec ros2 launch yde_bms battery.launch.py "$@"
