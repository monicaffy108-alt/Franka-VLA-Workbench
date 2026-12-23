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
"""Offline checks for calibration sample preview and exclusion."""

from __future__ import annotations

import base64
import copy
import importlib
import io
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


@pytest.fixture
def session(monkeypatch, tmp_path):
    cv2 = pytest.importorskip("cv2")
    if not hasattr(cv2, "aruco") or not hasattr(cv2.aruco, "CharucoDetector"):
        pytest.skip("Calibration requires OpenCV with the ChArUco detector")
    pytest.importorskip("scipy")
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[3] / "calibration_tools")
    )
    collector_module = importlib.import_module("base_handeye_collect")
    config = collector_module.CaptureConfig(
        arm="left",
        camera_serial="offline-camera",
        camera_url="http://offline.invalid/frame",
        reader_command=("offline-reader",),
    )
    collector = collector_module.Collector(config, tmp_path / "session")
    state = {
        "O_T_EE": collector_module.np.eye(4).flatten(order="F").tolist(),
        "dq": [0.0] * 7,
        "robot_mode": 1,
        "has_errors": False,
    }
    state["F_T_EE"] = state["O_T_EE"].copy()
    image = collector.board.generateImage((680, 880), marginSize=40)
    success, encoded = collector_module.cv2.imencode(".png", image)
    assert success
    camera = {
        "serial": config.camera_serial,
        "width": 680,
        "height": 880,
        "K": [[800.0, 0.0, 340.0], [0.0, 800.0, 440.0], [0.0, 0.0, 1.0]],
        "distortion": [0.0] * 5,
        "distortion_model": "distortion.brown_conrady",
        "png_b64": base64.b64encode(encoded.tobytes()).decode(),
    }

    def camera_response(*args, **kwargs):
        return io.BytesIO(
            json.dumps(
                {**camera, "host_received_s": collector_module.time.time()}
            ).encode()
        )

    monkeypatch.setattr(
        collector_module.Collector, "read_state", lambda self: copy.deepcopy(state)
    )
    clock = [1000.0]

    def advance_clock(seconds):
        clock[0] += seconds

    monkeypatch.setattr(
        collector_module,
        "time",
        SimpleNamespace(time=lambda: clock[0], sleep=advance_clock),
    )
    monkeypatch.setattr(collector_module.urllib.request, "urlopen", camera_response)
    return collector_module, collector, state


def snapshot(folder):
    return {
        str(path.relative_to(folder)): path.read_bytes()
        for path in folder.rglob("*")
        if path.is_file()
    }


def request_handler(module, collector, path, method="POST"):
    """Exercise actual HTTP routing without opening a listening socket."""
    handler = object.__new__(module.make_handler(collector))
    handler.path = path
    responses = []
    handler.reply = lambda code, body, kind="application/json": responses.append(
        (code, body, kind)
    )
    getattr(handler, f"do_{method}")()
    assert len(responses) == 1
    return responses[0]


def test_review_exclude_and_continue_capture(session):
    collector_module, collector, state = session
    code, page, kind = request_handler(collector_module, collector, "/", "GET")
    assert (code, kind) == (200, "text/html; charset=utf-8")
    assert b"Fix the checkerboard to the end effector" in page
    code, body, _ = request_handler(collector_module, collector, "/sample")
    assert code == 200 and json.loads(body)["accepted"]
    original = snapshot(collector.root / "sample_001")
    code, image, kind = request_handler(
        collector_module, collector, "/samples/1/annotated.png", "GET"
    )
    assert (code, image, kind) == (200, original["annotated.png"], "image/png")
    with collector.lock:
        for path in ("/sample", "/samples/1/delete"):
            assert request_handler(collector_module, collector, path)[0] == 409
    code, body, _ = request_handler(collector_module, collector, "/samples/1/delete")
    assert code == 200 and json.loads(body)["deleted"]
    archived = collector.root / "excluded" / "sample_001"
    assert snapshot(archived) == original

    assert collector.status()["count"] == 0
    state["O_T_EE"][12] = 0.1
    code, body, _ = request_handler(collector_module, collector, "/sample")
    result = json.loads(body)
    assert code == 200 and result["accepted"]
    assert Path(result["saved"]).name == "sample_002"
    assert [sample["index"] for sample in collector.status()["samples"]] == [2]
    assert snapshot(archived) == original
    for index in range(1, 10):
        state["O_T_EE"][12] = 0.1 + index * 0.02
        collector.sample()
    root = collector.root
    solver = importlib.import_module("solve_base_handeye")
    assert len(solver.load_samples(root, "left")[1]) == 10


def test_user_stopped_read_only_state_validation(session):
    """A stopped arm is readable, while errors and motion remain rejected."""
    module, _, state = session
    state["robot_mode"] = 5
    module.check_state(state)
    state["has_errors"] = True
    with pytest.raises(ValueError, match="free of errors"):
        module.check_state(state)
    state["has_errors"] = False
    state["dq"][0] = 0.02
    with pytest.raises(ValueError, match="still moving"):
        module.check_state(state)
    state["dq"][0] = 0.0
    for mode in (0, 2, 4, 6):
        state["robot_mode"] = mode
        with pytest.raises(ValueError, match="Robot must be"):
            module.check_state(state)


@pytest.mark.parametrize("inverse", [False, True])
def test_distorted_capture_preserves_raw_metadata(session, monkeypatch, inverse):
    """Recover a known board pose and retain raw corners, image, and intrinsics."""
    module, collector, _ = session
    np, cv2 = module.np, module.cv2
    original_response = module.urllib.request.urlopen
    with original_response() as response:
        camera = json.load(response)
    camera["distortion"] = [-0.052, 0.051, 0.000074, -0.00031, -0.01576]
    if inverse:
        camera["distortion_model"] = "distortion.inverse_brown_conrady"
        rs = pytest.importorskip("pyrealsense2")
        intrinsics = rs.intrinsics()
        intrinsics.width, intrinsics.height = camera["width"], camera["height"]
        intrinsics.fx = intrinsics.fy = 800
        intrinsics.ppx, intrinsics.ppy = 340, 440
        intrinsics.coeffs = camera["distortion"]
        intrinsics.model = rs.distortion.inverse_brown_conrady
    obj = np.zeros((70, 1, 3), dtype=float)
    obj[:, 0, :2] = np.mgrid[0:7, 0:10].T.reshape(-1, 2) * 0.029
    rv = np.array([0.2, -0.3, 0.1])
    tv = np.array([-0.04, -0.12, 0.65])
    if inverse:
        points = obj[:, 0] @ cv2.Rodrigues(rv)[0].T + tv
        img = np.array(
            [
                rs.rs2_project_point_to_pixel(intrinsics, point.tolist())
                for point in points
            ]
        ).reshape(-1, 1, 2)
    else:
        img = cv2.projectPoints(
            obj, rv, tv, np.array(camera["K"]), np.array(camera["distortion"])
        )[0]

    def response(*args, **kwargs):
        return io.BytesIO(
            json.dumps(
                {
                    **camera,
                    "host_received_s": module.time.time(),
                }
            ).encode()
        )

    monkeypatch.setattr(module.urllib.request, "urlopen", response)
    monkeypatch.setattr(
        collector,
        "detect_points",
        lambda *args: (
            obj,
            img,
            np.arange(70),
            img.reshape(-1, 2),
            0,
        ),
    )
    result = collector.sample()
    assert result["accepted"]
    folder = Path(result["saved"])
    record = json.loads((folder / "sample.json").read_text())
    pose = np.array(record["T_camera_board"])
    assert np.allclose(pose[:3, :3], cv2.Rodrigues(rv)[0], atol=1e-5)
    assert np.allclose(pose[:3, 3], tv, atol=1e-6)
    assert record["reprojection_rms_px"] < 0.001
    assert record["camera"]["distortion"] == camera["distortion"]
    assert record["camera"]["distortion_model"] == camera["distortion_model"]
    assert record["camera"]["K"] == camera["K"]
    assert np.array_equal(record["points_px"], img.reshape(-1, 2))
    assert (folder / "color.png").read_bytes() == base64.b64decode(camera["png_b64"])
    assert cv2.imread(str(folder / "annotated.png")) is not None


@pytest.mark.parametrize(
    "model", ["distortion.ftheta", "distortion.modified_brown_conrady"]
)
def test_unknown_nonzero_distortion_remains_rejected(session, model):
    """Do not bypass the model guard for other nonzero distortion models."""
    module, _, _ = session
    with module.urllib.request.urlopen() as response:
        camera = json.load(response)
    camera.update(distortion_model=model, distortion=[0.1, 0, 0, 0, 0])
    with pytest.raises(ValueError, match="Unsupported nonzero distortion"):
        module.CameraGeometry(camera)


def test_inverse_distortion_requires_sdk_only_when_used(session, monkeypatch):
    """Offline Brown-Conrady use works without the optional RealSense package."""
    import sys

    module, _, _ = session
    with module.urllib.request.urlopen() as response:
        camera = json.load(response)
    monkeypatch.setitem(sys.modules, "pyrealsense2", None)
    module.CameraGeometry(camera)
    camera.update(distortion_model="distortion.inverse_brown_conrady")
    module.CameraGeometry(camera)
    camera["distortion"][0] = -0.05
    with pytest.raises(ValueError, match="requires pyrealsense2"):
        module.CameraGeometry(camera)


@pytest.mark.parametrize("error_type", [BrokenPipeError, ConnectionResetError])
@pytest.mark.parametrize("failed_write", [1, 2])
def test_preview_disconnect_does_not_send_second_response(
    session, monkeypatch, error_type, failed_write
):
    """Disconnects during headers or JPEG writes must not trigger a second reply."""
    module, collector, _ = session
    handler = object.__new__(module.make_handler(collector))
    handler.path = "/frame.jpg?t=1"
    handler.request_version = "HTTP/1.1"
    handler.requestline = "GET /frame.jpg?t=1 HTTP/1.1"
    handler.close_connection = False
    writes = []

    def write(data):
        writes.append(data)
        if len(writes) == failed_write:
            raise error_type("browser disconnected")

    handler.wfile = SimpleNamespace(write=write)
    monkeypatch.setattr(collector, "preview", lambda: b"jpeg-data")
    handler.do_GET()
    assert len(writes) == failed_write
    assert b"200 OK" in writes[0]
    assert handler.close_connection


def test_preview_camera_failure_still_returns_503(session, monkeypatch):
    """Only transport disconnects are suppressed; camera failures remain visible."""
    module, collector, _ = session

    def unavailable():
        raise OSError("camera unavailable")

    monkeypatch.setattr(collector, "preview", unavailable)
    code, body, _ = request_handler(module, collector, "/frame.jpg", "GET")
    assert code == 503
    assert json.loads(body) == {"error": "camera unavailable"}


def test_preview_waits_for_load_or_error_before_refresh():
    """Slow frames stay in flight while status polling continues independently."""
    import shutil
    import subprocess

    node = shutil.which("node")
    if node is None:
        pytest.skip("Preview scheduling test requires Node.js")
    page = (
        Path(__file__).resolve().parents[3]
        / "calibration_tools/base_handeye_collect.html"
    )
    script = r"""
const assert = require('node:assert/strict');
const vm = require('node:vm');
const fs = require('node:fs');
const source = fs.readFileSync(process.argv[1], 'utf8').split('<script>')[1].split('</script>')[0];
const timers = [], frames = [];
const view = {set src(value) {frames.push(value);}};
const elements = {view, status:{}, 'sample-count':{}, samples:{replaceChildren(){}}};
let statusRequests = 0;
const context = {
 document:{getElementById:id=>elements[id]},
 fetch:async()=>{statusRequests++;return {json:async()=>({count:0,samples:[],last:{}})};},
 setTimeout:(fn,ms)=>{timers.push(fn);return timers.length;}, Date, JSON,
};
vm.runInNewContext(source, context);
(async()=>{
 const tick=()=>new Promise(resolve=>setImmediate(resolve));
 await tick();
 assert.equal(frames.length,1);
 assert.equal(timers.length,1);
 // Status ticks must not cancel the slow first image request.
 for(let i=0;i<3;i++){timers.shift()();await tick();}
 assert.equal(frames.length,1);
 assert.equal(statusRequests,4);
 for(const event of ['onload','onerror']){
   view[event]();
   const before=frames.length;
   const pending=timers.splice(0);
   for(const callback of pending)callback();
   await tick();
   assert.equal(frames.length,before+1);
   assert.equal(timers.length,1);
 }
})().catch(error=>{console.error(error);process.exitCode=1;});
"""
    subprocess.run(
        [node, "-e", script, str(page)],
        check=True,
        timeout=10,
        capture_output=True,
        text=True,
    )


def test_camera_geometry_maps_flipped_display_rows(session):
    module, _, _ = session
    with module.urllib.request.urlopen() as response:
        camera = json.load(response)
    camera["intrinsics_pixel_transform"] = "flip_y"
    geometry = module.CameraGeometry(camera)
    displayed = np.array([[[123.0, 200.0]]])
    intrinsic = geometry.pnp_points(displayed)
    assert np.allclose(intrinsic, [[[123.0, camera["height"] - 1 - 200.0]]])
    object_point = np.array([[[0.0, 0.0, 1.0]]], dtype=float)
    projected = geometry.project(object_point, np.zeros(3), np.zeros(3)).reshape(-1, 2)[
        0
    ]
    assert np.allclose(
        projected,
        [camera["K"][0][2], camera["height"] - 1 - camera["K"][1][2]],
    )
