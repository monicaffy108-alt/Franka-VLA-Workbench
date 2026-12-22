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
exec "$PYTHON" "$SCRIPT_DIR/python/start_dual_teleop.py" "$@"
