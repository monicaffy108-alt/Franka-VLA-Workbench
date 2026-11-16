#!/usr/bin/env bash
# Start RPent's existing native Env; runtime overrides never rewrite site YAML.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
exec "$ROOT/.venv/bin/python" -m robots.franka.native_server \
  --robot-config "$ROOT/robots/franka/config/robot3.yaml" "$@"
