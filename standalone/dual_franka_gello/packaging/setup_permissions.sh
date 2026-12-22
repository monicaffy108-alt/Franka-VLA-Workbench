#!/usr/bin/env bash
# Copyright 2026 The RPent Authors. SPDX-License-Identifier: Apache-2.0
set -euo pipefail
if [[ "${1:-}" == --help ]]; then
  echo 'Usage: ./setup_permissions.sh'
  echo 'Adds the current user to dfg-realtime and dialout; grants rtprio 99 and unlimited memlock.'
  exit 0
fi
if [[ $# -ne 0 || $EUID -eq 0 ]]; then
  echo 'Run ./setup_permissions.sh as the operator account, not via sudo.' >&2; exit 2
fi
ACCOUNT="$(id -un)"
sudo groupadd -f dfg-realtime
sudo usermod -aG dfg-realtime,dialout "$ACCOUNT"
LIMITS="$(mktemp)"
trap 'rm -f "$LIMITS"' EXIT
cat > "$LIMITS" <<'LIMITS_EOF'
# dual-franka-gello operator realtime permissions
@dfg-realtime - rtprio 99
@dfg-realtime - memlock unlimited
LIMITS_EOF
sudo install -m 0644 "$LIMITS" /etc/security/limits.d/99-dual-franka-gello.conf
printf '已为 %s 配置权限。请完全退出桌面登录并重新登录，再运行 ./check_host.py。\n' "$ACCOUNT"
