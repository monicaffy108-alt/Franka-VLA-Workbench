#!/usr/bin/env bash
# External Env must be started separately; no arm activation on Dashboard launch.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
PLANNER_CONFIG="${RPENT_PLANNER_CONFIG:-$ROOT/robots/franka/config/planner.local.yaml}"
if [[ $# -eq 0 ]]; then
  echo "Usage: $0 --robot-ip IPV4 [other RPent options]" >&2
  exit 2
fi
cd "$ROOT"
"$ROOT/robots/franka/start_vla_tunnel.sh" --start
exec "$ROOT/.venv/bin/python" -m robots.franka.planner_config \
  --config "$PLANNER_CONFIG" -- "$ROOT/.venv/bin/rpent" --robot franka --dashboard \
  --dashboard-host 127.0.0.1 --dashboard-port 8771 --dashboard-language zh-cn \
  --task-id 0 --robot-config "$ROOT/robots/franka/config/robot3.yaml" \
  --env-endpoint http://127.0.0.1:8770 \
  --vla-endpoint http://127.0.0.1:8220 "$@"
