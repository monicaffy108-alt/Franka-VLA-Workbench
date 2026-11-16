#!/usr/bin/env bash
# Reuse the existing 3090 DROID service, never start or stop its model process.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
RUNTIME="$ROOT/logs/franka_runtime"
mkdir -p "$RUNTIME"
CONTROL="$RUNTIME/3090-vla.ssh"
case "${1:---start}" in
  --stop)
    ssh -S "$CONTROL" -O exit 3090
    exit 0 ;;
  --status)
    ssh -S "$CONTROL" -O check 3090 ;;
  --start)
    if ! ssh -S "$CONTROL" -O check 3090 >/dev/null 2>&1; then
      ssh -M -S "$CONTROL" -fNT \
        -o BatchMode=yes -o ConnectTimeout=8 -o ExitOnForwardFailure=yes \
        -o ServerAliveInterval=15 -o ServerAliveCountMax=3 \
        -L 127.0.0.1:8220:127.0.0.1:8220 3090
    fi ;;
  *) echo "Usage: $0 [--start|--status|--stop]" >&2; exit 2 ;;
esac
cd "$ROOT"
exec "$ROOT/.venv/bin/python" - <<'PY'
from rpent.utils.rpc.http_rpc import HttpRpcClient
from rpent.robots.components.pi05_vla_client import Pi05VLAClient
rpc = HttpRpcClient("http://127.0.0.1:8220")
health = rpc.call("healthz", timeout_s=10)
status = Pi05VLAClient(rpc, embodiment="droid").status(timeout_s=10)
if health.get("status") != "ok" or status.get("action_chunk") != 15:
    raise RuntimeError(f"Unexpected DROID service contract: {health}, {status}")
print("3090 pi0.5-DROID connected: http://127.0.0.1:8220; action_chunk=15")
PY
