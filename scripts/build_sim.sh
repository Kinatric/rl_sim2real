#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
[[ $# == 0 ]] || { echo 'Usage: ./build.sh -mj' >&2; exit 2; }
for tool in cmake g++ pkg-config python3; do
  command -v "$tool" >/dev/null || { echo "Missing $tool. Install: sudo apt install build-essential cmake pkg-config python3" >&2; exit 2; }
done
for package in glfw3 gl yaml-cpp openssl; do
  pkg-config --exists "$package" || { echo "Missing $package. Install: sudo apt install libglfw3-dev libgl1-mesa-dev libyaml-cpp-dev libssl-dev" >&2; exit 2; }
done
bash "$root/scripts/download_sim_deps.sh"
case "$(uname -m)" in x86_64|amd64) arch=x86_64;; aarch64|arm64) arch=aarch64;; *) exit 2;; esac
base="$root/library/sim_deps/linux-$arch"
cmake -S "$root/src/d2_sim" -B "$root/build_sim" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$root/install_sim" \
  -DMUJOCO_ROOT="$base/mujoco-3.3.7" -DONNXRUNTIME_ROOT="$base/onnxruntime-1.22.0" -DBUILD_TESTING=ON
cmake --build "$root/build_sim" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
cmake --install "$root/build_sim"
echo 'Build complete. Run ./scripts/sim_d2.sh or ctest --test-dir build_sim --output-on-failure'
