#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cmake -S "$root/src/rl_sar" -B "$root/cmake_build" -DUSE_CMAKE=ON -DUSE_MUJOCO=ON
cmake --build "$root/cmake_build" --parallel "${JOBS:-2}"
ctest --test-dir "$root/cmake_build" --output-on-failure
