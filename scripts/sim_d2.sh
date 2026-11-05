#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
binary="$root/install_sim/bin/rl_sim_mujoco_d2"
[[ -x "$binary" ]] || { echo 'Build first: ./build.sh -mj' >&2; exit 2; }
# Defaults resolve from this project, never from the historical D1 checkout.
exec "$binary" --config "$root/src/d2_deploy/config/d2_mujoco.yaml" \
  --terrain course --policy-bundle "$root/policy/d2_active" \
  --motor-config "$root/src/d2_sim/config/motor.yaml" "$@"
