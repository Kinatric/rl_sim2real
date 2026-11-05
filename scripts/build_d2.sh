#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
[[ $(id -u) != 0 && $(uname -m) == aarch64 ]] || { echo 'Build as navbot on ARM64.' >&2; exit 2; }
python3 -B "$root/scripts/prepare_d2_deps.py"
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
mkdir -p "$root/log/reports"
exec > >(tee "$root/log/reports/build-d2-$(date -u +%Y%m%dT%H%M%SZ).log") 2>&1
cd "$root"
colcon --log-base log build --base-paths src/robot_core src/robstride_can src/atom_imu src/yde_bms src/d2_deploy src/rl_sar \
  --build-base build --install-base install --merge-install --executor sequential \
  --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
