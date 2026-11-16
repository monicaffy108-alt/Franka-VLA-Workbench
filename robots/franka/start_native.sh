#!/usr/bin/env bash
# Start RPent's existing native Env; runtime overrides never rewrite site YAML.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
BRIDGE_SOCKET="/tmp/rpent-pi05-franka.sock"

# A normally stopped Native Env removes its owned socket. Recover only an
# orphaned filesystem entry; never unlink a socket held by another bridge.
if [[ -S "$BRIDGE_SOCKET" ]]; then
  if fuser "$BRIDGE_SOCKET" >/dev/null 2>&1; then
    echo "pi0.5 bridge socket is owned by a live process: $BRIDGE_SOCKET" >&2
    fuser -v "$BRIDGE_SOCKET" >&2 || true
    exit 1
  fi
  echo "Removing orphaned pi0.5 bridge socket: $BRIDGE_SOCKET" >&2
  rm -f -- "$BRIDGE_SOCKET"
fi

cd "$ROOT"
exec "$ROOT/.venv/bin/python" -m robots.franka.native_server \
  --robot-config "$ROOT/robots/franka/config/robot3.yaml" "$@"
