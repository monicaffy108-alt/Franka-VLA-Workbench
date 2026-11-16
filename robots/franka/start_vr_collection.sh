#!/usr/bin/env bash
# Start Quest 3 teleoperation for robot 172.16.0.60; motion remains explicit.
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

exec "$ROOT/.venv/bin/python" -m robots.franka.vr_teleop \
  --robot-config "$ROOT/robots/franka/config/robot3.yaml" \
  --robot-ip 172.16.0.60 "$@"
