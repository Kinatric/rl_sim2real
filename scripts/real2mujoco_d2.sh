#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
binary="$root/install_sim/bin/rl_real2mujoco_d2"
[[ -x "$binary" ]] || { echo 'Build first: ./build.sh -mj' >&2; exit 2; }
exec "$binary" --scene "$root/src/d2_sim/models/scene_flat.xml" \
  --mapping-config "$root/src/d2_deploy/config/d2_mapping.yaml" \
  --imu-config "$root/src/d2_deploy/config/d2_mapping_imu.yaml" "$@"
