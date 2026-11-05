#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
case "${1:-}" in
  -mj|--mujoco)
    shift
    exec bash "$root/scripts/build_sim.sh" "$@"
    ;;
  -h|--help)
    printf 'Usage: ./build.sh [-mj|--mujoco]\n  no options: existing ARM64 hardware build\n  -mj: native Linux MuJoCo + CPU ONNX simulation (no ROS)\n'
    exit 0
    ;;
esac
exec sudo bash "$root/scripts/build_with_swap_d2.sh" "$@"
