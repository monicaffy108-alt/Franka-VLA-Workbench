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
"""Offline checks of startup ownership using an actual loopback child service."""

import base64
import copy
import errno
import importlib
import json
import socket
import sys
import time
import urllib.error
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


@pytest.fixture
def module(monkeypatch):
    pytest.importorskip("cv2")
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[3] / "calibration_tools")
    )
    return importlib.import_module("camera_service_startup")


@pytest.fixture
def camera(module):
    png = module.cv2.imencode(".png", np.zeros((24, 32, 3), np.uint8))[1]
    return {
        "serial": "test-d435i",
        "width": 32,
        "height": 24,
        "K": [[30.0, 0, 16.0], [0, 30.0, 12.0], [0, 0, 1]],
        "distortion": [0.0] * 5,
        "distortion_model": "distortion.brown_conrady",
        "host_received_s": time.time(),
        "png_b64": base64.b64encode(png).decode(),
    }


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def child_script(module, camera, tmp_path, monkeypatch):
    script = tmp_path / "fake_camera.py"
    script.write_text(
        """
import argparse,json,time
from http.server import BaseHTTPRequestHandler,HTTPServer
parser=argparse.ArgumentParser()
parser.add_argument('--base-serial');parser.add_argument('--port',type=int)
parser.add_argument('--width',type=int);parser.add_argument('--height',type=int)
parser.add_argument('--fps');parser.add_argument('--publish-fps');a=parser.parse_args()
camera=CAMERA
camera.update(serial=a.base_serial)
assert (a.width,a.height)==(camera['width'],camera['height'])
class Handler(BaseHTTPRequestHandler):
 def do_GET(self):
  camera['host_received_s']=time.time()
  data=json.dumps(camera).encode()
  self.send_response(200);self.send_header('Content-Length',str(len(data)))
  self.end_headers();self.wfile.write(data)
 def log_message(self,*args):pass
try:
 with HTTPServer(('127.0.0.1',a.port),Handler) as s:s.serve_forever()
except KeyboardInterrupt:pass
""".replace("CAMERA", repr(camera))
    )
    monkeypatch.setattr(module, "SERVICE", script)
    return script


def test_start_missing_service_and_cleanup_only_owned_child(
    module, camera, child_script
):
    manager = module.CameraServiceStartup(
        f"http://127.0.0.1:{free_port()}/raw/base",
        camera["serial"],
        camera,
        timeout_s=3,
    )
    try:
        result = manager.ensure()
        assert result["state"] == "started", result
        child = manager.process
        assert child.poll() is None
        assert manager.probe()["serial"] == camera["serial"]
        borrower = module.CameraServiceStartup(manager.url, camera["serial"], camera)
        assert borrower.ensure()["state"] == "reused"
        assert borrower.process is None
        borrower.close()
        assert child.poll() is None
    finally:
        manager.close()
    assert child.poll() is not None
    assert manager.process is None and manager.log is None


@pytest.mark.parametrize(
    "change", ["wrong_serial", "stale", "intrinsics", "image", "http_error"]
)
def test_unhealthy_existing_endpoint_never_spawns(module, camera, monkeypatch, change):
    manager = module.CameraServiceStartup(
        "http://127.0.0.1:8765/raw/base", camera["serial"], camera
    )
    modified = copy.deepcopy(camera)
    if change == "wrong_serial":
        modified["serial"] = "other-camera"
    elif change == "stale":
        modified["host_received_s"] -= 60
    elif change == "intrinsics":
        modified["K"][0][0] += 2
    elif change == "image":
        modified["png_b64"] = base64.b64encode(b"not png").decode()

    class Response:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def read(self):
            return json.dumps(modified).encode()

    def opened(*args, **kwargs):
        if change == "http_error":
            raise urllib.error.HTTPError(manager.url, 503, "stale", {}, None)
        return Response()

    monkeypatch.setattr(manager.opener, "open", opened)

    def spawn(*args, **kwargs):
        pytest.fail("Must not replace an existing listener")

    monkeypatch.setattr(module.subprocess, "Popen", spawn)
    assert manager.ensure()["state"] == "unavailable"
    assert manager.process is None


@pytest.mark.parametrize(
    "url,enabled",
    [
        ("http://192.0.2.1:8765/raw/base", True),
        ("http://127.0.0.1:8765/raw/wrist", True),
        ("http://127.0.0.1:8765/raw/base", False),
    ],
)
def test_remote_custom_or_disabled_never_autostarts(
    module, camera, monkeypatch, url, enabled
):
    manager = module.CameraServiceStartup(url, camera["serial"], auto_start=enabled)

    def refused(*args, **kwargs):
        raise urllib.error.URLError(
            ConnectionRefusedError(errno.ECONNREFUSED, "refused")
        )

    monkeypatch.setattr(manager, "probe", refused)
    monkeypatch.setattr(
        module.subprocess, "Popen", lambda *a, **k: pytest.fail("Unexpected spawn")
    )
    assert manager.ensure()["state"] == "unavailable"


def test_child_exit_retains_error_log_and_cleans_up(
    module, camera, tmp_path, monkeypatch
):
    script = tmp_path / "fails.py"
    script.write_text(
        "import sys\nprint('device already in use',flush=True)\nsys.exit(7)\n"
    )
    monkeypatch.setattr(module, "SERVICE", script)
    manager = module.CameraServiceStartup(
        f"http://127.0.0.1:{free_port()}/raw/base",
        camera["serial"],
        camera,
        timeout_s=2,
    )
    result = manager.ensure()
    assert result["state"] == "unavailable" and "code=7" in result["message"]
    assert "device already in use" in manager.log_path.read_text()
    assert manager.process is None and manager.log is None


def test_startup_timeout_terminates_owned_process(
    module, camera, tmp_path, monkeypatch
):
    script = tmp_path / "hang.py"
    script.write_text("import time\ntime.sleep(30)\n")
    monkeypatch.setattr(module, "SERVICE", script)
    popen = module.subprocess.Popen
    children = []

    def spawn(*args, **kwargs):
        p = popen(*args, **kwargs)
        children.append(p)
        return p

    monkeypatch.setattr(module.subprocess, "Popen", spawn)
    manager = module.CameraServiceStartup(
        f"http://127.0.0.1:{free_port()}/raw/base",
        camera["serial"],
        camera,
        timeout_s=0.3,
    )
    result = manager.ensure()
    assert result["state"] == "unavailable" and "超时" in result["message"]
    assert len(children) == 1 and children[0].poll() is not None


def test_raw_service_claims_port_before_opening_camera(module, monkeypatch):
    raw = importlib.import_module("raw_camera_service")
    with socket.socket() as owner:
        owner.bind(("127.0.0.1", 0))
        owner.listen()
        monkeypatch.setattr(
            sys,
            "argv",
            [
                "raw_camera_service",
                "--base-serial",
                "test",
                "--port",
                str(owner.getsockname()[1]),
            ],
        )
        monkeypatch.setattr(
            raw,
            "Stream",
            lambda *a, **k: pytest.fail("Opened device before claiming HTTP port"),
        )
        with pytest.raises(OSError):
            raw.main()


@pytest.mark.parametrize("demo", [False, True])
def test_workbench_startup_uses_loaded_session_and_closes_own_service(
    module, monkeypatch, tmp_path, demo
):
    web = importlib.import_module("touch_workbench")
    events = []
    saved_config = SimpleNamespace(
        camera_url="http://127.0.0.1:9999/raw/base", camera_serial="saved-camera"
    )
    ref = {"width": 1280, "height": 720}

    class App:
        def __init__(self, *a, **k):
            import threading

            self.config = saved_config
            self.data = {"reference": {"camera": ref}}
            self.mu = threading.RLock()

        def _event(self, message):
            events.append("message")

        def start_workers(self):
            events.append("workers")

        def close(self):
            events.append("app_close")

    class Manager:
        def __init__(self, url, serial, reference, **kwargs):
            assert (
                url == saved_config.camera_url
                and serial == "saved-camera"
                and reference == ref
            )
            events.append("manager")

        def ensure(self):
            events.append("ensure")
            return {"state": "started", "message": "ready"}

        def close(self):
            events.append("camera_close")

    class Server:
        def __init__(self, *a):
            pass

        def __enter__(self):
            events.append("bind")
            return self

        def __exit__(self, *a):
            events.append("server_close")

        def serve_forever(self):
            raise KeyboardInterrupt

    monkeypatch.setattr(web, "Workbench", App)
    monkeypatch.setattr(web, "CameraServiceStartup", Manager)
    monkeypatch.setattr(web, "ThreadingHTTPServer", Server)
    monkeypatch.setattr(web.signal, "signal", lambda *a: None)
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "touch_workbench",
            "--sessions-dir",
            str(tmp_path),
            *(["--demo"] if demo else []),
        ],
    )
    web.main()
    if demo:
        assert "manager" not in events and "camera_close" not in events
    else:
        assert (
            events.index("bind")
            < events.index("ensure")
            < events.index("workers")
            < events.index("app_close")
            < events.index("camera_close")
        )


def test_port_race_does_not_launch_second_owner(module, camera, monkeypatch):
    with socket.socket() as owner:
        owner.bind(("127.0.0.1", 0))
        owner.listen()
        manager = module.CameraServiceStartup(
            f"http://127.0.0.1:{owner.getsockname()[1]}/raw/base", camera["serial"]
        )

        def refused(*args, **kwargs):
            raise urllib.error.URLError(
                ConnectionRefusedError(errno.ECONNREFUSED, "previous probe")
            )

        monkeypatch.setattr(manager, "probe", refused)
        monkeypatch.setattr(
            module.subprocess, "Popen", lambda *a, **k: pytest.fail("Port is occupied")
        )
        assert manager.ensure()["state"] == "unavailable"
        assert manager.process is None


def test_connect_timeout_does_not_spawn(module, camera, monkeypatch):
    manager = module.CameraServiceStartup(
        "http://127.0.0.1:8765/raw/base", camera["serial"]
    )

    def timeout(*args, **kwargs):
        raise urllib.error.URLError(TimeoutError("slow existing server"))

    monkeypatch.setattr(manager, "probe", timeout)
    monkeypatch.setattr(
        module.subprocess,
        "Popen",
        lambda *a, **k: pytest.fail("Must not start on timeout"),
    )
    assert manager.ensure()["state"] == "unavailable"


def test_kinect_driver_command_and_recorded_rotation(module):
    manager = module.CameraServiceStartup(
        "http://127.0.0.1:8766/raw/base", "277805633947", backend="kinect2"
    )
    cmd = manager.command(8766, 640, 360)
    assert cmd[0] == str(module.KINECT_SERVICE)
    assert "--base-serial" not in cmd
    assert cmd[cmd.index("--serial") + 1] == "277805633947"
    assert cmd[cmd.index("--rotate-deg") + 1] == "0"
    manager.reference = {"rotate_deg": 270}
    assert manager.command(8766, 360, 640)[-1] == "270"


def test_kinect_rotation_change_rejected(module, camera):
    from common import check_camera

    reference = {**camera, "rotate_deg": 0, "optical_frame": "kinect_color_rotated_0"}
    with pytest.raises(ValueError, match="rotate_deg"):
        check_camera({**reference, "rotate_deg": 180}, reference)
