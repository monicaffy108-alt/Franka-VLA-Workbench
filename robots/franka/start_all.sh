#!/usr/bin/env bash
# Idempotently start the local RPent Franka stack. Only recognized RPent
# processes on required ports may be replaced; unrelated listeners are refused.
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
RUNTIME="$ROOT/logs/franka_runtime/start_all"
PYTHON="$ROOT/.venv/bin/python"
ROBOT_IP="${RPENT_ROBOT_IP:-172.16.0.60}"
WRIST_SERIAL="${RPENT_WRIST_SERIAL:-262422273537}"
KINECT_SERIAL="${RPENT_KINECT_SERIAL:-277805633947}"
MODE="start"
ENABLE_MOTION=0

usage() {
  cat <<USAGE
Usage: $0 [--start|--stop|--status] [--robot-ip IPV4] [--enable-motion]

Starts or reuses, in order:
  1. D405 wrist camera       http://127.0.0.1:8765/raw/wrist
  2. Kinect V2 external     http://127.0.0.1:8766/raw/base
  3. 3090 pi0.5 VLA tunnel  http://127.0.0.1:8220
  4. Franka Native Env      http://127.0.0.1:8770
  5. RPent Dashboard         http://127.0.0.1:8771

Motion is disabled by default. Pass --enable-motion only when the workspace is clear.
With --enable-motion, missing FCI network priorities are prepared through sudo
before components start (password prompt if needed); the launcher stays unprivileged.
Repeated --start calls reuse healthy components. Incompatible old listeners are
stopped only when their command line is a recognized RPent component.
USAGE
}

while (($#)); do
  case "$1" in
    --start|--stop|--status) MODE="${1#--}"; shift ;;
    --robot-ip) [[ $# -ge 2 ]] || { usage >&2; exit 2; }; ROBOT_IP="$2"; shift 2 ;;
    --enable-motion) ENABLE_MOTION=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

mkdir -p "$RUNTIME"

log() { printf '[rpent-start] %s\n' "$*"; }
fail() { printf '[rpent-start] ERROR: %s\n' "$*" >&2; exit 1; }

pid_cmdline() {
  local pid="$1"
  [[ -r "/proc/$pid/cmdline" ]] || return 1
  tr '\0' ' ' < "/proc/$pid/cmdline"
}

pid_is_component() {
  local pid="$1" component="$2" cmd
  cmd="$(pid_cmdline "$pid")" || return 1
  case "$component" in
    wrist) [[ "$cmd" == *"calibration_tools/raw_camera_service.py"* && "$cmd" == *"--port 8765"* ]] ;;
    kinect) [[ "$cmd" == *"build/calibration_tools/kinect_camera_service"* && "$cmd" == *"--port 8766"* ]] ;;
    native) [[ "$cmd" == *"robots.franka.native_server"* && "$cmd" == *"--port 8770"* ]] ;;
    dashboard) [[ "$cmd" == *"rpent"* && "$cmd" == *"--robot franka"* && "$cmd" == *"--dashboard-port 8771"* ]] ;;
    tunnel) [[ "$cmd" == *"ssh"* && "$cmd" == *"127.0.0.1:8220:127.0.0.1:8220"* ]] ;;
    bridge) [[ "$cmd" == *"build/pi05_control/robolab_pi05_franka_bridge"* && "$cmd" == *"--socket /tmp/rpent-pi05-franka.sock"* ]] ;;
    *) return 1 ;;
  esac
}

tracked_pid() {
  local component="$1" file pid
  file="$RUNTIME/$component.pid"
  [[ -f "$file" ]] || return 1
  read -r pid < "$file" || true
  [[ "$pid" =~ ^[0-9]+$ ]] && kill -0 "$pid" 2>/dev/null && pid_is_component "$pid" "$component" || {
    rm -f -- "$file"
    return 1
  }
  printf '%s\n' "$pid"
}

stop_pid() {
  local pid="$1" component="$2" deadline
  pid_is_component "$pid" "$component" || fail "refusing to stop PID $pid: it is not recognized as $component"
  log "stopping old $component process PID $pid"
  kill -TERM "$pid" 2>/dev/null || true
  deadline=$((SECONDS + 8))
  while kill -0 "$pid" 2>/dev/null && ((SECONDS < deadline)); do sleep 0.1; done
  if kill -0 "$pid" 2>/dev/null; then
    log "$component PID $pid did not stop; sending KILL"
    kill -KILL "$pid" 2>/dev/null || true
    # SIGKILL delivery and descriptor teardown are asynchronous. In particular,
    # Kinect's flock can remain owned for a short interval after kill returns.
    deadline=$((SECONDS + 3))
    while kill -0 "$pid" 2>/dev/null && ((SECONDS < deadline)); do sleep 0.05; done
  fi
  rm -f -- "$RUNTIME/$component.pid"
}

port_pids() {
  local port="$1"
  fuser -n tcp "$port" 2>/dev/null | tr ' ' '\n' | grep -E '^[0-9]+$' || true
}

clear_recognized_listener() {
  local component="$1" port="$2" pids pid found=0
  pids="$(port_pids "$port")"
  [[ -n "$pids" ]] || return 0
  while read -r pid; do
    [[ -n "$pid" ]] || continue
    if pid_is_component "$pid" "$component"; then
      found=1
      stop_pid "$pid" "$component"
    else
      fail "port $port is owned by unrelated PID $pid: $(pid_cmdline "$pid" 2>/dev/null || echo unknown)"
    fi
  done <<< "$pids"
  ((found == 1)) || fail "port $port is occupied but no compatible $component owner was found"
}

probe_camera() {
  local url="$1" serial="$2"
  "$PYTHON" - "$url" "$serial" <<'PY' >/dev/null 2>&1
import json, math, sys, time, urllib.request
url, serial = sys.argv[1:]
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
with opener.open(url, timeout=1.5) as response:
    frame = json.load(response)
received = frame.get("host_received_s")
if frame.get("serial") != serial:
    raise SystemExit(1)
if not isinstance(received, (int, float)) or not math.isfinite(received):
    raise SystemExit(1)
if not 0 <= time.time() - received <= 1.0 or not frame.get("png_b64"):
    raise SystemExit(1)
PY
}

probe_env() {
  "$PYTHON" - "$ROBOT_IP" <<'PY' >/dev/null 2>&1
import sys
from rpent.utils.rpc.http_rpc import HttpRpcClient
from robots.franka.droid_actions import CONTRACT_ID
meta = HttpRpcClient("http://127.0.0.1:8770").call("env.get_env_meta", timeout_s=2)
contract = meta.get("droid_action_contract") or {}
if (
    meta.get("backend") != "pi05_droid"
    or meta.get("robot_ip") != sys.argv[1]
    or meta.get("configured_control_cpu") != 19
    or meta.get("configured_command_cpu") != 13
    or meta.get("gil_switch_interval_s") != 0.001
    or contract.get("contract_id") != CONTRACT_ID
    or meta.get("policy_session_version") != 1
    or contract.get("frequency_hz") != 15.0
    or contract.get("execution_horizon") != 8
    or meta.get("task_session_version") != 1
    or meta.get("session_loss_policy") != "stop"
    or contract.get("execution_owner") != "cpp_task_executor"
    or contract.get("bridge_command_hz") is not None
    or contract.get("status_poll_hz") != 10.0
    or contract.get("session_heartbeat_hz") != 5.0
):
    raise SystemExit(1)
PY
}

probe_dashboard() {
  "$PYTHON" - <<'PY' >/dev/null 2>&1
import json, urllib.request
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
with opener.open("http://127.0.0.1:8771/api/session/state", timeout=2) as response:
    body = json.load(response)
if not isinstance(body, dict) or "state" not in body:
    raise SystemExit(1)
PY
}

probe_vla() {
  "$PYTHON" - <<'PY' >/dev/null 2>&1
from rpent.robots.components.pi05_vla_client import Pi05VLAClient
from rpent.utils.rpc.http_rpc import HttpRpcClient
rpc = HttpRpcClient("http://127.0.0.1:8220")
health = rpc.call("healthz", timeout_s=3)
status = Pi05VLAClient(rpc, embodiment="droid").status(timeout_s=3)
if health.get("status") != "ok" or status.get("action_chunk") != 15:
    raise SystemExit(1)
PY
}

probe_wrist() { probe_camera "http://127.0.0.1:8765/raw/wrist" "$WRIST_SERIAL"; }
probe_kinect() { probe_camera "http://127.0.0.1:8766/raw/base" "$KINECT_SERIAL"; }

motion_is_enabled() {
  probe_env || return 1
  "$PYTHON" - <<'PYMOTION' >/dev/null 2>&1
from rpent.utils.rpc.http_rpc import HttpRpcClient
state = HttpRpcClient("http://127.0.0.1:8770").call("env.control_status", timeout_s=3)
if state.get("motion_enabled") is not True:
    raise SystemExit(1)
PYMOTION
}

check_network_priority() {
  (cd "$ROOT" && "$PYTHON" -m robots.franka.native_server \
    --robot-config "$ROOT/robots/franka/config/robot3.yaml" \
    --robot-ip "$ROBOT_IP" --check-network)
}

ensure_network_priority() {
  ((ENABLE_MOTION)) || return 0
  if motion_is_enabled; then
    log "native motion is already enabled; leaving network scheduling untouched"
    return 0
  fi
  if check_network_priority; then
    log "FCI network priorities are ready; no sudo needed"
    return 0
  fi
  log "FCI network preparation required; requesting sudo for the setup helper only"
  local sudo_args=()
  # Never wait for a password in a non-interactive launcher. Cached credentials
  # or an administrator's narrowly scoped sudo policy may still permit setup.
  if [[ ! -t 0 ]]; then sudo_args+=(-n); fi
  sudo "${sudo_args[@]}" /usr/bin/python3 \
    "$ROOT/robots/franka/fix_fci_network_priority.py" \
    --robot-ip "$ROBOT_IP" --bridge "$BRIDGE_EXECUTABLE" --apply || \
    fail "FCI network preparation failed or sudo was denied; rerun from an interactive terminal. No new components were started"
  check_network_priority || fail "FCI network verification failed after preparation; refusing startup"
  log "FCI network priorities prepared and verified"
}

check_realtime_limits() {
  local nice_level memlock_kb rtprio
  nice_level="$(ps -o ni= -p $$ | xargs)"
  [[ "$nice_level" == 0 ]] || fail     "current session nice=$nice_level; Franka control requires nice=0 (fix @realtime priority and log in again)"
  memlock_kb="$(ulimit -l)"
  if [[ "$memlock_kb" != unlimited ]]; then
    [[ "$memlock_kb" =~ ^[0-9]+$ ]] || fail "cannot read the current memlock limit: $memlock_kb"
    ((memlock_kb >= 262144)) || fail       "memlock=${memlock_kb}KB is too small; Franka control requires at least 262144KB (prefer unlimited)"
  fi
  rtprio="$(ulimit -r)"
  [[ "$rtprio" =~ ^[0-9]+$ ]] && ((rtprio >= 99)) || fail     "real-time priority limit $rtprio is too small; Franka control requires rtprio >= 99"
}

wait_kinect_device_lock() {
  local lock="/tmp/rpent-kinect-${KINECT_SERIAL}.lock" deadline holder
  deadline=$((SECONDS + 8))
  until flock -n "$lock" true >/dev/null 2>&1; do
    if ((SECONDS >= deadline)); then
      holder="$(fuser "$lock" 2>/dev/null | tr '\n' ' ' | xargs || true)"
      [[ -n "$holder" ]] || holder=unknown
      fail "Kinect device lock is still owned by PID(s) $holder: $lock"
    fi
    sleep 0.1
  done
}

clear_bridge_socket() {
  local socket=/tmp/rpent-pi05-franka.sock pids pid
  [[ -S "$socket" ]] || return 0
  pids="$(fuser "$socket" 2>/dev/null | tr ' ' '\n' | grep -E '^[0-9]+$' || true)"
  if [[ -z "$pids" ]]; then
    rm -f -- "$socket"
    log "removed orphaned Franka bridge socket"
    return 0
  fi
  while read -r pid; do
    [[ -n "$pid" ]] || continue
    if pid_is_component "$pid" bridge; then
      stop_pid "$pid" bridge
    else
      fail "bridge socket is owned by unrelated PID $pid: $(pid_cmdline "$pid" 2>/dev/null || echo unknown)"
    fi
  done <<< "$pids"
  [[ ! -e "$socket" ]] || rm -f -- "$socket"
}

wait_probe() {
  local name="$1" probe="$2" timeout="$3" deadline pid_file pid
  deadline=$((SECONDS + timeout))
  pid_file="$RUNTIME/$name.pid"
  until "$probe"; do
    if [[ -f "$pid_file" ]]; then
      read -r pid < "$pid_file" || true
      if [[ "$pid" =~ ^[0-9]+$ ]] && ! kill -0 "$pid" 2>/dev/null; then
        tail -n 40 "$RUNTIME/$name.log" >&2 2>/dev/null || true
        rm -f -- "$pid_file"
        fail "$name exited before becoming healthy"
      fi
    fi
    ((SECONDS < deadline)) || {
      tail -n 40 "$RUNTIME/$name.log" >&2 2>/dev/null || true
      fail "$name did not become healthy within ${timeout}s"
    }
    sleep 0.25
  done
}

spawn_component() {
  local component="$1"; shift
  local log_file pid
  log_file="$RUNTIME/$component.log"
  log "starting $component"
  nohup "$@" >>"$log_file" 2>&1 </dev/null &
  pid=$!
  printf '%s\n' "$pid" > "$RUNTIME/$component.pid"
}

ensure_component() {
  local component="$1" port="$2" probe="$3" timeout="$4"; shift 4
  local pid
  if "$probe"; then
    log "$component is already healthy; reusing it"
    return 0
  fi
  if pid="$(tracked_pid "$component")"; then
    stop_pid "$pid" "$component"
  fi
  clear_recognized_listener "$component" "$port"
  if [[ "$component" == kinect ]]; then
    wait_kinect_device_lock
  fi
  spawn_component "$component" "$@"
  wait_probe "$component" "$probe" "$timeout"
  log "$component is ready"
}

stop_owned() {
  local component="$1" pid
  if pid="$(tracked_pid "$component")"; then
    stop_pid "$pid" "$component"
  else
    log "$component was not started by this launcher"
  fi
}

status_line() {
  local name="$1" probe="$2"
  if "$probe"; then printf '%-12s %s\n' "$name" healthy; else printf '%-12s %s\n' "$name" stopped/unhealthy; fi
}

stop_stack() {
  stop_owned dashboard
  stop_owned native
  stop_owned kinect
  stop_owned wrist
  if [[ -f "$RUNTIME/tunnel.owned" ]]; then
    "$ROOT/robots/franka/start_vla_tunnel.sh" --stop >/dev/null 2>&1 || true
    rm -f -- "$RUNTIME/tunnel.owned"
    rm -f -- "$ROOT/logs/franka_runtime/3090-vla.ssh"
    log "stopped owned 3090 VLA tunnel"
  else
    log "3090 VLA tunnel was not started by this launcher"
  fi
  if [[ -S /tmp/rpent-pi05-franka.sock ]] && ! fuser /tmp/rpent-pi05-franka.sock >/dev/null 2>&1; then
    rm -f -- /tmp/rpent-pi05-franka.sock
    log "removed orphaned Franka bridge socket"
  fi
}

case "$MODE" in
  status)
    status_line D405 probe_wrist
    status_line Kinect probe_kinect
    status_line VLA probe_vla
    status_line Native-Env probe_env
    status_line Dashboard probe_dashboard
    exit 0 ;;
  stop)
    stop_stack
    exit 0 ;;
esac

((EUID != 0)) || fail "Run start_all.sh as the ordinary operator, not sudo; only network preparation uses sudo"
[[ -x "$PYTHON" ]] || fail "RPent virtual environment is missing: $PYTHON"
if ((ENABLE_MOTION)); then check_realtime_limits; fi
[[ -x "$ROOT/build/calibration_tools/kinect_camera_service" ]] || fail "Kinect service is not built"
# Check the exact configured binary before starting cameras, tunnels, or FCI.
# Call the Python entry directly: start_native.sh also manages orphan sockets.
BRIDGE_INFO="$(cd "$ROOT" && "$PYTHON" -m robots.franka.native_server \
  --robot-config "$ROOT/robots/franka/config/robot3.yaml" \
  --robot-ip "$ROBOT_IP" --check-bridge)" || fail "Franka bridge preflight failed"
printf '%s\n' "$BRIDGE_INFO"
BRIDGE_EXECUTABLE="$("$PYTHON" -c 'import json, sys; print(json.loads(sys.argv[1])["executable"])' "$BRIDGE_INFO")" || fail "Cannot resolve the configured Bridge executable"
[[ -f "$ROOT/robots/franka/config/planner.local.yaml" ]] || fail "planner.local.yaml is missing"
ensure_network_priority

ensure_component wrist 8765 probe_wrist 20 \
  "$PYTHON" "$ROOT/calibration_tools/raw_camera_service.py" \
  --wrist-serial "$WRIST_SERIAL" --port 8765 --width 640 --height 480 \
  --fps 15 --publish-fps 10

ensure_component kinect 8766 probe_kinect 25 \
  "$ROOT/build/calibration_tools/kinect_camera_service" \
  --serial "$KINECT_SERIAL" --port 8766 --width 640 --height 360 \
  --publish-fps 10 --rotate-deg 0

if probe_vla; then
  log "3090 VLA is already healthy; reusing it"
else
  # A stale control socket is not proof of a live master. Remove it only after
  # the SSH control check fails, then clear only the recognized 8220 forwarder.
  if ! "$ROOT/robots/franka/start_vla_tunnel.sh" --status >/dev/null 2>&1; then
    rm -f -- "$ROOT/logs/franka_runtime/3090-vla.ssh"
  fi
  clear_recognized_listener tunnel 8220
  "$ROOT/robots/franka/start_vla_tunnel.sh" --start
  touch "$RUNTIME/tunnel.owned"
  probe_vla || fail "3090 VLA tunnel started but its RPC contract is unhealthy"
  log "3090 VLA tunnel is ready"
fi

native_args=(
  "$ROOT/robots/franka/start_native.sh"
  --robot-ip "$ROBOT_IP"
  --port 8770
)
if ((ENABLE_MOTION)); then native_args+=(--enable-motion); fi
if probe_env; then
  log "native is already healthy; reusing it"
else
  if pid="$(tracked_pid native)"; then stop_pid "$pid" native; fi
  clear_recognized_listener native 8770
  clear_bridge_socket
  spawn_component native "${native_args[@]}"
  wait_probe native probe_env 15
  log "native is ready"
fi
if ((ENABLE_MOTION)); then
  "$PYTHON" - <<'PY'
from rpent.utils.rpc.http_rpc import HttpRpcClient
rpc = HttpRpcClient("http://127.0.0.1:8770")
state = rpc.call("env.control_status", timeout_s=3)
if not state.get("motion_enabled"):
    state = rpc.call("env.set_motion_enabled", kwargs={"enabled": True}, timeout_s=15)
if not state.get("motion_enabled"):
    raise RuntimeError("Native Env did not enable Franka motion")
print("[rpent-start] Franka motion is enabled")
PY
fi

ensure_component dashboard 8771 probe_dashboard 30 \
  "$ROOT/robots/franka/start_dashboard.sh" --robot-ip "$ROBOT_IP"

log "RPent is ready: http://127.0.0.1:8771/"
if ((ENABLE_MOTION)); then
  log "Franka motion was explicitly enabled"
else
  log "Franka motion remains disabled; enable it from the Dashboard when ready"
fi
log "Logs: $RUNTIME"
