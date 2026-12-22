#!/usr/bin/env bash
# Run SmolVLA against an already running Franka Native Env.
# Usage: run_smolvla_real.sh [--dry-run] [runner arguments...]
# --dry-run must appear first; it only prints the command.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

dry_run=false
if [[ "${1:-}" == --dry-run ]]; then
  dry_run=true
  shift
fi

assets="$ROOT/logs/smolvla"
command=(
  "$ROOT/.venv/bin/python" -m robots.franka.run_smolvla
  --env-endpoint http://127.0.0.1:8770
  --model-python "$assets/venv/bin/python"
  --checkpoint "$assets/models/lerobot-smolvla-libero"
  --vlm-path "$assets/models/smolvlm2-processor"
  --task 'Pick up the pink cube.'
  --chunks 1 --steps-per-chunk 1
  --output-dir "$assets/franka-runs/$(date +%Y%m%d-%H%M%S)-$$"
  "$@"
)

if "$dry_run"; then
  printf '%q ' "${command[@]}"
  printf '\n'
  exit 0
fi
exec "${command[@]}"
