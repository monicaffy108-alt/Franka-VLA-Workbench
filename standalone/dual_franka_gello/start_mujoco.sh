#!/usr/bin/env bash
# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail

# Match RoboLab scripts/try_latency.sh for the teleop process tree.
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
PYTHON="$REPO_ROOT/.venv/bin/python"
if [[ ! -x "$PYTHON" ]]; then
  echo "Python environment not found: $PYTHON" >&2
  exit 1
fi

DRY_RUN=false
if [[ "${1:-}" == "--dry-run" ]]; then
  DRY_RUN=true
  shift
fi
COMMAND=(
  "$PYTHON" "$SCRIPT_DIR/python/run_dual_mujoco.py"
  --config "$SCRIPT_DIR/config/mujoco.calibrated.json"
  "$@"
)
if [[ "$DRY_RUN" == true ]]; then
  printf '%q ' "${COMMAND[@]}"
  printf '\n'
  exit 0
fi

printf '%s\n' \
  'MuJoCo 双臂遥操：使用已标定的 GELLO；间距 80 cm；启动保持初始位置。' \
  '本终端按键：e=回位后张开夹爪，Enter=对齐后跟踪，p=暂停，s=状态，q=回位张开后退出。'
exec "${COMMAND[@]}"
