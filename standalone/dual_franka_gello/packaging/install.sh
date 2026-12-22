#!/usr/bin/env bash
# Copyright 2026 The RPent Authors. SPDX-License-Identifier: Apache-2.0
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
MODE="${1:-}"
# Build against Ubuntu dependencies even when launched from an activated conda shell.
export PATH="/usr/sbin:/usr/bin:/sbin:/bin:$PATH"
export PYTHONNOUSERSITE=1
unset CMAKE_PREFIX_PATH CMAKE_MODULE_PATH PYTHONPATH LD_LIBRARY_PATH
if [[ "$MODE" == --help ]]; then
  echo 'Usage: ./install.sh [--simulation|--skip-apt|--help]'
  echo 'Build locally without starting hardware. Requires internet for apt/pip.'
  exit 0
fi
if [[ -n "$MODE" && "$MODE" != --simulation && "$MODE" != --skip-apt ]]; then
  echo "Unknown option: $MODE" >&2; exit 2
fi
if [[ $EUID -eq 0 ]]; then
  echo 'Run as the operator account, not sudo; apt alone requests sudo.' >&2; exit 1
fi
if [[ "$MODE" != --skip-apt ]]; then
  sudo apt-get update
  sudo apt-get install -y build-essential cmake pkg-config libpoco-dev libeigen3-dev \
    nlohmann-json3-dev python3-venv python3-dev iproute2 lsb-release
  # Hardware startup also uses MuJoCo for collision monitoring.
  sudo apt-get install -y libgl1 libegl1 libglfw3 libosmesa6
fi
/usr/bin/python3 -m venv "$ROOT/.venv"
"$ROOT/.venv/bin/python" -m pip install -r "$ROOT/requirements.txt"
"$ROOT/.venv/bin/python" -m pip install -r "$ROOT/requirements-simulation.txt"
"$ROOT/.venv/bin/python" -m pip install --no-build-isolation --no-deps "$ROOT/vendor/DynamixelSDK/python"
"$ROOT/.venv/bin/python" -m pip install --no-build-isolation --no-deps \
  -e "$ROOT/standalone/dual_franka_gello"
cmake -S "$ROOT/vendor/libfranka-0.9.1" -B "$ROOT/build/libfranka" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$ROOT/.local" \
  -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_DOCUMENTATION=OFF
cmake --build "$ROOT/build/libfranka" -j2
cmake --install "$ROOT/build/libfranka"
cmake -S "$ROOT/standalone/dual_franka_gello" -B "$ROOT/build/dual_franka_gello" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$ROOT/.local" \
  -DFranka_DIR="$ROOT/.local/lib/cmake/Franka" \
  -DCMAKE_BUILD_RPATH="$ROOT/.local/lib" -DCMAKE_INSTALL_RPATH="$ROOT/.local/lib"
cmake --build "$ROOT/build/dual_franka_gello" -j2
ctest --test-dir "$ROOT/build/dual_franka_gello" --output-on-failure
TEST_ARGS=("$ROOT/standalone/dual_franka_gello/tests")
if ! "$ROOT/.venv/bin/python" -c 'import mujoco, dm_control' >/dev/null 2>&1; then
  TEST_ARGS+=(--ignore="$ROOT/standalone/dual_franka_gello/tests/test_mujoco_sim.py")
  echo 'MuJoCo extras not installed; skipping only simulation tests.'
fi
"$ROOT/.venv/bin/python" -m pytest -q "${TEST_ARGS[@]}"
"$ROOT/start.sh" --dry-run
printf '\n安装及离线测试完成；尚未连接机械臂。接下来阅读 DEPLOY_ZH.md，配置权限和 CPU，并运行 ./check_host.py。\n'
