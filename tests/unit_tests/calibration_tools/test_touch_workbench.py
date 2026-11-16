# Copyright 2026 The RPent Authors.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Offline lifecycle, API boundary and synthetic end-to-end workbench checks."""

import copy
import importlib
import json
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import pytest


@pytest.fixture
def module(monkeypatch):
    cv2 = pytest.importorskip("cv2")
    if not hasattr(cv2, "aruco"):
        pytest.skip("OpenCV aruco required")
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[3] / "calibration_tools")
    )
    return importlib.import_module("touch_workbench")


@pytest.fixture
def app(module, tmp_path):
    config = module.CaptureConfig(
        "single",
        "demo-camera",
        "http://never-requested",
        ("no-reader", "192.0.2.1"),
        squares_x=8,
        squares_y=11,
        square_m=0.029,
        board_type="checkerboard",
    )
    app = module.Workbench(
        tmp_path / "sessions", config, module.DemoHardware(), demo=True, lease_s=100
    )
    yield app
    app.close()


def wait(predicate, timeout=8):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError("Timed out waiting for condition")


def run(app, lease, action, payload=None, ok=True):
    import uuid

    app.submit(action, payload or {}, lease, str(uuid.uuid4()))
    wait(lambda: app.busy is None)
    if ok:
        assert app.job["status"] == "completed", app.job
    else:
        assert app.job["status"] == "failed"


def initialize(app):
    lease = app.claim()
    run(app, lease, "init", {"spans_mm": [177, 265]})
    return lease


def begin(app, lease):
    run(app, lease, "start", {"clear_confirmed": True})
    wait(lambda: app.hold_phase == "holding")


def record(app, lease):
    run(
        app,
        lease,
        "capture",
        {
            "corner": app.queue[0]["corner"],
            "generation": app.data["generation"],
            "contact_confirmed": True,
        },
    )


def test_demo_complete_pipeline_and_atomic_repeat(app):
    lease = initialize(app)
    assert app.hold is None
    assert len(app.data["reference"]["points_px"]) == 70
    begin(app, lease)
    for _ in range(len(app.status()["plan"])):
        record(app, lease)
    wait(lambda: app.hold_phase == "stopped")
    run(app, lease, "check_solve")
    assert app.result["quality_passed"]
    assert app.result["simulation"]
    assert not app.status()["result_stale"]
    prior = copy.deepcopy(app.data["touches"][0])
    run(app, lease, "repeat", {"indices": [1]})
    assert app.data["touches"][0] == prior
    begin(app, lease)
    record(app, lease)
    wait(lambda: app.hold_phase == "stopped")
    assert app.data["touches"][0]["excluded"]
    assert app.data["touches"][-1]["replaces"] == 1
    assert app.data["touches"][-1]["repeat_delta_mm"] < 1e-8
    assert app.status()["result_stale"]
    assert app.data["board_check"] is None


def test_duplicate_request_and_failure_preserves_old_repeat(app, monkeypatch):
    lease = initialize(app)
    begin(app, lease)
    payload = {"corner": [0, 0], "generation": 0, "contact_confirmed": True}
    first = app.submit("capture", payload, lease, "same-request-id")
    wait(lambda: app.busy is None)
    assert app.submit("capture", payload, lease, "same-request-id") == first
    assert len(app.data["touches"]) == 1
    with pytest.raises(ValueError):
        app.submit("capture", {**payload, "corner": [6, 0]}, lease, "same-request-id")
    app.stop()
    wait(lambda: app.hold_phase == "stopped")
    run(app, lease, "repeat", {"indices": [1]})
    begin(app, lease)

    def fail(*args):
        raise ValueError("robot moving")

    monkeypatch.setattr(app.hardware, "touch", fail)
    run(
        app,
        lease,
        "capture",
        {"corner": [0, 0], "generation": 1, "contact_confirmed": True},
        ok=False,
    )
    assert len(app.data["touches"]) == 1 and not app.data["touches"][0]["excluded"]
    assert app.queue[0]["corner"] == [0, 0]


def test_stop_cancels_slow_capture_commit(app, monkeypatch):
    lease = initialize(app)
    begin(app, lease)
    entered, release = threading.Event(), threading.Event()
    original = app.hardware.touch

    def slow(*args):
        entered.set()
        release.wait(2)
        return original(*args)

    monkeypatch.setattr(app.hardware, "touch", slow)
    app.submit(
        "capture",
        {"corner": [0, 0], "generation": 0, "contact_confirmed": True},
        lease,
        "slow-capture-id",
    )
    assert entered.wait(2)
    app.stop()
    release.set()
    wait(lambda: app.busy is None and app.hold_phase == "stopped")
    assert not app.data["touches"]


def test_control_exclusion_and_lease_loss(app):
    lease = initialize(app)
    begin(app, lease)
    with pytest.raises(ValueError):
        app.claim()
    with pytest.raises(PermissionError):
        app.heartbeat("wrong-lease")
    app.watchdog.start()
    with app.mu:
        app.heartbeat_at = time.monotonic() - 101
    wait(lambda: app.owner is None and app.hold_phase == "stopped")
    assert not app.data["touches"]
    assert app.claim() != lease


def test_session_lock_blocks_cli_and_geometry_preserves_raw(app, module):
    lease = initialize(app)
    with pytest.raises(ValueError, match="Another command"):
        with module.locked_session(app.root):
            pass
    pixels = copy.deepcopy(app.data["reference"]["points_px"])
    run(app, lease, "geometry", {"spans_mm": [174, 261]})
    assert app.data["reference"]["points_px"] == pixels
    assert app.data["board"]["pitch_xy_m"] == pytest.approx([0.029, 0.029])
    assert list(app.root.glob("session_geometry_backup_*.json"))


def test_preflight_failure_never_closes_gripper(app, monkeypatch):
    lease = initialize(app)

    def fail(*args):
        raise ValueError("EE changed")

    def forbidden(*args):
        pytest.fail("Must not touch gripper after arm preflight failure")

    monkeypatch.setattr(app.hardware, "preflight", fail)
    monkeypatch.setattr(app.hardware, "hold", forbidden)
    run(app, lease, "start", {"clear_confirmed": True}, ok=False)
    assert app.hold is None


def test_failed_recheck_invalidates_old_result(app, monkeypatch):
    lease = initialize(app)
    begin(app, lease)
    for _ in range(len(app.status()["plan"])):
        record(app, lease)
    wait(lambda: app.hold_phase == "stopped")
    run(app, lease, "check_solve")
    assert app.data["board_check"]

    def fail(*args):
        raise ValueError("Need full grid")

    monkeypatch.setattr(app, "_snapshot", fail)
    run(app, lease, "check_solve", ok=False)
    assert app.data["board_check"] is None
    assert app.status()["result_stale"]


def test_http_auth_origin_host_and_read_only_routes(app, module):
    server = ThreadingHTTPServer(
        ("127.0.0.1", 0), module.make_handler(app, "secret-token")
    )
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    origin = f"http://127.0.0.1:{server.server_port}"

    def request(path, body=None, headers=None):
        req = urllib.request.Request(
            origin + path,
            data=None if body is None else json.dumps(body).encode(),
            headers=headers or {},
        )
        try:
            with urllib.request.urlopen(req, timeout=3) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            return e.code, e.read()

    try:
        assert request("/")[0] == 200
        assert request("/api/status")[0] == 403
        auth = {"X-Workbench-Token": "secret-token", "Origin": origin}
        assert request("/api/status", headers=auth)[0] == 200
        assert (
            request(
                "/api/claim",
                {},
                {"X-Workbench-Token": "secret-token", "Origin": "http://evil.test"},
            )[0]
            == 403
        )
        assert request("/api/status", headers={**auth, "Host": "evil.test"})[0] == 403
        code, body = request("/api/claim", {}, auth)
        assert code == 200
        lease = json.loads(body)["lease"]
        assert request("/api/claim", {}, auth)[0] == 409
        assert (
            request(
                "/api/action",
                {"action": "load", "payload": {"name": "../escape"}},
                {**auth, "X-Control-Lease": lease, "X-Request-ID": "request-path-test"},
            )[0]
            == 200
        )
        wait(lambda: app.busy is None)
        assert app.job["status"] == "failed"
        assert request("/api/stop", {}, auth)[0] == 200
        assert app.hold is None
        assert request("/api/../../etc/passwd", headers=auth)[0] == 404
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_live_frame_and_corner_metadata_are_same_detection(app, module):
    """The HTTP frame never uses saved reference positions or stale corners."""
    app.start_workers()
    wait(lambda: app.analysis["state"] == "complete")
    server = ThreadingHTTPServer(
        ("127.0.0.1", 0), module.make_handler(app, "frame-token")
    )
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    url = f"http://127.0.0.1:{server.server_port}/api/frame"

    def fetch_frame():
        request = urllib.request.Request(
            url, headers={"X-Workbench-Token": "frame-token"}
        )
        with urllib.request.urlopen(request, timeout=3) as response:
            return json.loads(response.headers["X-Detection"]), response.read()

    try:
        detection, jpeg = fetch_frame()
        assert detection["state"] == "complete"
        assert len(detection["points_px"]) == 70
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        assert image is not None
        live = module.Collector(app.config, app.sessions)
        _, corners, _, _, _ = live.detect_points(image)
        assert (
            np.max(
                np.linalg.norm(corners.reshape(-1, 2) - detection["points_px"], axis=1)
            )
            < 1
        )

        with app.mu:
            app.analysis = {"state": "incomplete", "message": "棋盘被遮挡"}
            app.detected_jpeg = None
            app.detected_at = 0
        detection, jpeg = fetch_frame()
        assert detection["state"] == "incomplete"
        assert detection["points_px"] == []
        assert cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR) is not None

        with app.mu:
            app.analysis = {
                "state": "complete",
                "points_px": [[0, 0]] * 70,
                "rms_px": 0.1,
            }
            app.detected_jpeg = b"old"
            app.detected_at = time.time() - 10
        detection, _ = fetch_frame()
        assert detection["state"] == "incomplete" and detection["points_px"] == []
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_failed_repeat_disk_write_keeps_original_active(app, module, monkeypatch):
    lease = initialize(app)
    begin(app, lease)
    record(app, lease)
    app.stop()
    wait(lambda: app.hold_phase == "stopped")
    run(app, lease, "repeat", {"indices": [1]})
    begin(app, lease)

    def fail(*args):
        raise OSError("disk full")

    monkeypatch.setattr(module, "atomic_json", fail)
    run(
        app,
        lease,
        "capture",
        {"corner": [0, 0], "generation": 1, "contact_confirmed": True},
        ok=False,
    )
    assert len(app.data["touches"]) == 1
    assert not app.data["touches"][0]["excluded"]
    assert app.queue[0]["corner"] == [0, 0]


def test_load_current_session_does_not_relock_or_move(app):
    lease = initialize(app)
    root = app.root
    run(app, lease, "load", {"name": root.name})
    assert app.root == root
    assert app.hold is None


def test_non_owner_cannot_start_or_save(app):
    initialize(app)
    with pytest.raises(PermissionError):
        app.submit("start", {"clear_confirmed": True}, "wrong", "unowned-request")
    assert app.hold is None


def version(app):
    return {"session": app.root.name, "generation": app.data["generation"]}


def test_reset_retains_history_and_reopens_all_targets(app):
    lease = initialize(app)
    begin(app, lease)
    record(app, lease)
    app.stop()
    wait(lambda: app.hold_phase == "stopped")
    original = copy.deepcopy(app.data["touches"][0])
    run(app, lease, "reset", version(app))
    assert not app._active()
    assert len(app._missing()) == len(app.status()["plan"]) == 18
    assert app.data["touches"][0]["before"] == original["before"]
    assert app.data["touches"][0]["excluded"]
    assert app.data["board_check"] is None
    assert list(app.root.glob("session_before_reset_*.json"))


def test_archive_restore_and_new_session_preserve_old_files(app):
    lease = initialize(app)
    root = app.root
    image = (root / "board.png").read_bytes()
    run(app, lease, "archive", version(app))
    assert app.root is None and app.data is None
    assert json.loads((root / "session.json").read_text())["archived_at_s"]
    assert (root / "board.png").read_bytes() == image
    run(app, lease, "init", {"spans_mm": [177, 265]})
    assert app.root != root and not app.data["touches"]
    run(app, lease, "load", {"name": root.name}, ok=False)
    run(app, lease, "restore", {"name": root.name})
    run(app, lease, "load", {"name": root.name})
    assert app.root == root
    assert not app.data.get("archived_at_s")
    assert app.hold is None


@pytest.mark.parametrize("action", ["reset", "archive", "exclude"])
def test_data_management_requires_current_version_and_stopped_gripper(app, action):
    lease = initialize(app)
    with pytest.raises(ValueError, match="版本"):
        app.submit(
            action, {"session": "wrong", "generation": 0}, lease, "stale-management"
        )
    begin(app, lease)
    with pytest.raises(ValueError, match="停止"):
        app.submit(action, version(app), lease, "moving-management")


def test_failed_new_board_detection_retains_loaded_session(app, monkeypatch):
    lease = initialize(app)
    root = app.root
    raw = (root / "session.json").read_bytes()

    def fail(*args):
        raise ValueError("Need full grid")

    monkeypatch.setattr(app, "_snapshot", fail)
    run(app, lease, "init", {"spans_mm": [177, 265]}, ok=False)
    assert app.root == root and (root / "session.json").read_bytes() == raw
    assert app.job["error"] == "Need full grid"


def test_latched_hardware_fault_allows_data_management_not_motion(app):
    lease = initialize(app)
    app.stop(release=True)
    app.stop_error = "STOP unconfirmed: operator inspection required"
    app.hold_phase = "stop_failed"
    lease = app.claim()
    run(app, lease, "reset", version(app))
    with pytest.raises(ValueError, match="故障"):
        app.submit("start", {"clear_confirmed": True}, lease, "faulted-start-id")
    assert app.hold is None


@pytest.mark.parametrize(
    "outcome,phase,message",
    [
        ("not_commanded", "fault", "未发送闭合命令"),
        ("confirmed", "fault", "STOP 已得到反馈确认"),
        ("unconfirmed", "stop_failed", "停止结果需检查"),
    ],
)
def test_fault_display_preserves_actual_stop_evidence(app, outcome, phase, message):
    class Guard:
        def __enter__(self):
            raise ValueError("not ready")

        def __exit__(self, *args):
            pass

        def stop_outcome(self):
            return outcome

    app._run_hold(Guard(), app.epoch)
    assert app.hold_phase == phase
    assert message in app.message
    assert app.stop_error == "not ready"
    assert app.hold is None


def test_duplicate_server_start_reports_lock_without_hardware(
    app, module, monkeypatch, capsys
):
    import sys

    initialize(app)

    def forbidden(*args, **kwargs):
        pytest.fail("Duplicate startup must not reach hardware activation")

    monkeypatch.setattr(module, "startup_check", forbidden)
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "touch_workbench",
            "--demo",
            "--sessions-dir",
            str(app.sessions),
            "--session",
            str(app.root),
        ],
    )
    with pytest.raises(SystemExit) as error:
        module.main()
    assert error.value.code == 2
    message = capsys.readouterr().err
    assert "不要删除 .lock" in message
    assert "Another command is using this session" in message
    assert "Traceback" not in message


def test_old_threshold_report_marked_stale_without_rewriting(app):
    lease = initialize(app)
    begin(app, lease)
    for _ in range(len(app.status()["plan"])):
        record(app, lease)
    wait(lambda: app.hold_phase == "stopped")
    run(app, lease, "check_solve")
    assert not app.status()["result_stale"]
    app.result["thresholds_mm"] = {"rms": 3, "max": 6}
    app.result.pop("threshold_comparison")
    previous = copy.deepcopy(app.result)
    assert app.status()["result_stale"]
    assert app.result == previous


def test_old_nine_point_report_is_stale(app):
    lease = initialize(app)
    begin(app, lease)
    for _ in range(len(app.status()["plan"])):
        record(app, lease)
    wait(lambda: app.hold_phase == "stopped")
    run(app, lease, "check_solve")
    assert not app.status()["result_stale"]
    app.result["counts"] = {"fit": 6, "validation": 3}
    assert app.status()["result_stale"]
