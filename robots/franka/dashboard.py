# Copyright 2026 The RPent Authors. Apache-2.0.
"""Robot-owned live video and operator controls for the existing RPent Dashboard."""

import base64
import json
import subprocess
import threading
import time
import urllib.request
from pathlib import Path
from urllib.parse import urlsplit

from rpent.utils.rpc import make_rpc_client

NATIVE_ENV_UNIT = "rpent-native.service"


def _operator_request_allowed(request) -> bool:
    """Return whether a browser request is an explicit same-origin action."""
    origin = request.headers.get("origin")
    return request.headers.get("x-rpent-operator") == "1" and (
        not origin or origin == f"{request.url.scheme}://{request.headers.get('host')}"
    )


def _restart_native_env(rpc, *, timeout_s: float = 30.0) -> dict:
    """Restart the fixed Franka Env service and restore its motion state."""
    restore_motion = False
    try:
        previous_state = rpc.call("env.control_status", timeout_s=3)
        restore_motion = bool(previous_state.get("motion_enabled"))
    except Exception:
        # A dead Env has no trustworthy motion state to restore.
        pass
    try:
        rpc.call("env.stop", timeout_s=3)
    except Exception:
        # A broken FCI connection is the main reason this operation exists.
        pass
    completed = subprocess.run(
        ["systemctl", "--user", "restart", NATIVE_ENV_UNIT],
        check=False,
        capture_output=True,
        text=True,
        timeout=15,
    )
    if completed.returncode != 0:
        detail = (completed.stderr or completed.stdout).strip()
        raise RuntimeError(detail or f"failed to restart {NATIVE_ENV_UNIT}")

    deadline = time.monotonic() + timeout_s
    last_error: Exception | None = None
    while time.monotonic() < deadline:
        try:
            rpc.call("healthz", timeout_s=1)
            state = rpc.call("env.control_status", timeout_s=3)
            if restore_motion and not state.get("motion_enabled"):
                rpc.call(
                    "env.set_motion_enabled",
                    kwargs={"enabled": True},
                    timeout_s=10,
                )
                state = rpc.call("env.control_status", timeout_s=3)
                if not state.get("motion_enabled"):
                    raise RuntimeError("restarted Env did not restore motion")
            return {
                "ok": True,
                "unit": NATIVE_ENV_UNIT,
                "motion_enabled": bool(state.get("motion_enabled")),
                "motion_restored": restore_motion,
                "control_status": state,
            }
        except Exception as error:
            last_error = error
            time.sleep(0.5)
    raise TimeoutError(
        f"{NATIVE_ENV_UNIT} did not become ready within {timeout_s:.0f}s: {last_error}"
    )


def _home_robot(rpc, dashboard_state) -> dict:
    """Execute an operator-confirmed RoboLab home while no task owns motion."""
    session = dashboard_state.snapshot()
    if (
        session.get("state") in {"starting", "running"}
        or session.get("session_state")
        in {"task_starting", "switch_pending", "running"}
        or session.get("pending_task") is not None
    ):
        raise RuntimeError("Stop the active RPent task before homing Franka")
    control = rpc.call("env.control_status", timeout_s=3)
    if not control.get("motion_enabled"):
        raise RuntimeError("Enable Franka motion before homing")
    if control.get("busy"):
        raise RuntimeError("Another Franka control operation is already running")
    from robots.franka.env_client import FrankaEnvClient

    return FrankaEnvClient(rpc, reset_on_connect=False, disarm_on_close=False).home()


def configure_dashboard(server, args) -> None:
    """Attach local routes without camera ownership or background FCI polling."""
    import yaml
    from fastapi import APIRouter, Body, Request
    from fastapi.responses import FileResponse, JSONResponse, Response

    from robots.franka.site_config import get_robot_config_path

    if server.host not in ("127.0.0.1", "localhost"):
        raise ValueError("Franka operator Dashboard must bind to loopback")
    config = yaml.safe_load(
        Path(args.robot_config or get_robot_config_path()).read_text()
    )
    if config["robot"].get("backend") != "pi05_droid":
        raise ValueError("Franka Dashboard requires pi05_droid in the site config")
    rpc = make_rpc_client(args.env_endpoint)
    meta = rpc.call("env.get_env_meta", timeout_s=5)
    if (
        meta.get("backend") != "pi05_droid"
        or meta.get("reset_moves_robot") is not False
    ):
        raise ValueError(
            "Franka Dashboard requires a native external ENV with observation-only reset"
        )
    requested_ip = getattr(args, "robot_ip", None)
    if requested_ip is not None and meta.get("robot_ip") != requested_ip:
        raise ValueError(
            "Franka Dashboard target does not match --robot-ip; restart the Env"
        )
    settings = config.get("native_control", {})
    camera_urls = {
        str(role): str(url) for role, url in settings.get("camera_urls", {}).items()
    }
    if not camera_urls:
        camera_urls = {
            "wrist": str(settings.get("camera_url", "http://127.0.0.1:8765/raw/wrist"))
        }
    devices = {
        str(name): str(value["serial"])
        for name, value in config["cameras"]["devices"].items()
    }
    role_devices = {
        "wrist": next(
            (name for name in devices if "wrist" in name), next(iter(devices))
        ),
        "external": next(
            (
                name
                for name in devices
                if name != next(iter(devices))
                and any(token in name for token in ("external", "base", "third"))
            ),
            None,
        ),
    }
    for camera_url in camera_urls.values():
        camera_host = urlsplit(camera_url).hostname
        if camera_host not in ("127.0.0.1", "localhost"):
            raise ValueError("Live camera must use a loopback service")
    router = APIRouter()
    reconnect_lock = threading.Lock()
    home_lock = threading.Lock()

    @router.get("/api/franka/live.png")
    def live_frame(role: str = "wrist"):
        try:
            if role not in camera_urls:
                raise ValueError(f"Camera role {role!r} is not configured")
            device_name = role_devices.get(role)
            if device_name is None:
                raise ValueError(
                    "Fixed external camera is not configured; add its serial under cameras.devices"
                )
            with urllib.request.urlopen(camera_urls[role], timeout=3) as response:
                frame = json.load(response)
            if (
                frame["serial"] != devices[device_name]
                or not 0 <= time.time() - frame["host_received_s"] <= 0.5
            ):
                raise ValueError(f"Camera identity or freshness mismatch for {role}")
            return Response(
                base64.b64decode(frame["png_b64"], validate=True),
                media_type="image/png",
                headers={"Cache-Control": "no-store"},
            )
        except Exception as error:
            return JSONResponse({"error": str(error)}, status_code=503)

    @router.get("/api/franka/cameras")
    def cameras():
        return JSONResponse(
            {
                "roles": {
                    role: {
                        "configured": role in camera_urls
                        and role_devices.get(role) is not None,
                        "device": role_devices.get(role),
                    }
                    for role in ("external", "wrist")
                }
            }
        )

    @router.get("/api/franka/status")
    def status():
        try:
            return JSONResponse(rpc.call("env.control_status", timeout_s=3))
        except Exception as error:
            return JSONResponse({"error": str(error)}, status_code=503)

    @router.post("/api/franka/control")
    def control(request: Request, payload: dict = Body(default={})):
        # Browser actions are same-origin and use a non-simple request header.
        # This route is not a planner tool; motion remains under local operator control.
        if not _operator_request_allowed(request):
            return JSONResponse(
                {"error": "Operator request must be same-origin"}, status_code=403
            )
        enabled = payload.get("enabled")
        if type(enabled) is not bool:
            return JSONResponse({"error": "enabled must be a boolean"}, status_code=422)
        try:
            method = "env.set_motion_enabled" if enabled else "env.stop"
            return JSONResponse(
                rpc.call(
                    method, kwargs={"enabled": True} if enabled else {}, timeout_s=5
                )
            )
        except Exception as error:
            return JSONResponse({"error": str(error)}, status_code=409)

    @router.post("/api/franka/home")
    def home(request: Request, payload: dict = Body(default={})):
        """Move to the configured RoboLab home after explicit local confirmation."""
        if not _operator_request_allowed(request):
            return JSONResponse(
                {"error": "Operator request must be same-origin"}, status_code=403
            )
        if payload.get("confirmed") is not True:
            return JSONResponse(
                {"error": "RoboLab home motion requires explicit confirmation"},
                status_code=422,
            )
        if not home_lock.acquire(blocking=False):
            return JSONResponse(
                {"error": "Franka home is already running"}, status_code=409
            )
        try:
            return JSONResponse(_home_robot(rpc, server._state))
        except Exception as error:
            return JSONResponse({"error": str(error)}, status_code=409)
        finally:
            home_lock.release()

    @router.post("/api/franka/reconnect")
    def reconnect(request: Request):
        """Restart the supervised native Env and restore its motion state."""
        if not _operator_request_allowed(request):
            return JSONResponse(
                {"error": "Operator request must be same-origin"}, status_code=403
            )
        if not reconnect_lock.acquire(blocking=False):
            return JSONResponse(
                {"error": "Franka reconnect is already running"}, status_code=409
            )
        try:
            return JSONResponse(_restart_native_env(rpc))
        except Exception as error:
            return JSONResponse({"error": str(error)}, status_code=503)
        finally:
            reconnect_lock.release()

    @router.get("/franka/dashboard.js")
    def extension_script():
        return FileResponse(
            Path(__file__).with_name("dashboard.js"), media_type="text/javascript"
        )

    server.add_extension(router, script_url="/franka/dashboard.js")
