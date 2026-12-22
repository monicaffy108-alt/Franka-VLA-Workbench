# Copyright 2026 The RPent Authors. Apache-2.0.
"""Exercise Studio's HTTP boundary without a robot or dashboard process."""

from __future__ import annotations

import json
from contextlib import contextmanager
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Thread
from typing import TYPE_CHECKING

import pytest

from standalone.franka_studio.server import StudioServer

if TYPE_CHECKING:
    from collections.abc import Iterator


@contextmanager
def _serving(server: ThreadingHTTPServer) -> Iterator[None]:
    with server:
        worker = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01})
        worker.start()
        try:
            yield
        finally:
            server.shutdown()
            worker.join()


@pytest.fixture
def preview() -> Iterator[tuple[int, list[str]]]:
    observed = []

    class Dashboard(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            observed.append(self.path)
            responses = {
                "/api/franka/status": (
                    200,
                    "application/json",
                    b'{"motion_enabled": false, "busy": true, "robot_ip": "site-specific"}',
                ),
                "/api/franka/live.png?role=external": (200, "image/png", b"external"),
                "/api/franka/live.png?role=wrist": (503, "application/json", b"{}"),
            }
            status, mime, data = responses.get(self.path, (404, "text/plain", b""))
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.end_headers()
            self.wfile.write(data)

    fake = ThreadingHTTPServer(("127.0.0.1", 0), Dashboard)
    with _serving(fake):
        studio = StudioServer(0, dashboard_port=fake.server_port)
        with _serving(studio):
            yield studio.server_port, observed


def _request(
    port: int, path: str, *, method: str = "GET", host: str | None = None
) -> tuple[int, dict[str, str], bytes]:
    connection = HTTPConnection("127.0.0.1", port, timeout=2)
    try:
        connection.request(method, path, headers={"Host": host} if host else {})
        response = connection.getresponse()
        return response.status, dict(response.getheaders()), response.read()
    finally:
        connection.close()


def test_studio_serves_page_and_only_public_control_flags(preview):
    port, observed = preview
    status, _, html = _request(port, "/")
    assert status == 200 and b"Franka Studio" in html
    assert b"./media/task-studio.webp" in html
    status, headers, image = _request(port, "/media/task-studio.webp")
    assert status == 200 and headers["Content-Type"] == "image/webp"
    assert image[:4] == b"RIFF" and image[8:12] == b"WEBP"
    status, headers, body = _request(port, "/api/status")
    assert status == 200
    assert json.loads(body) == {"motion_enabled": False, "busy": True}
    assert headers["Cross-Origin-Resource-Policy"] == "same-origin"
    assert observed == ["/api/franka/status"]


def test_camera_paths_preserve_camera_roles_and_signal_unavailable_frames(preview):
    port, observed = preview
    status, headers, body = _request(port, "/api/camera/external?role=wrist")
    assert status == 200 and headers["Content-Type"] == "image/png"
    assert body == b"external" and headers["Cache-Control"] == "no-store"
    status, _, body = _request(port, "/api/camera/wrist")
    assert status == 503 and json.loads(body)["error"]
    assert observed == [
        "/api/franka/live.png?role=external",
        "/api/franka/live.png?role=wrist",
    ]


def test_studio_cannot_forward_robot_commands_or_serve_nonlocal_host(preview):
    port, observed = preview
    assert _request(port, "/api/franka/control", method="POST")[0] == 405
    assert _request(port, "/api/franka/home")[0] == 404
    assert _request(port, "/api/status", host="not-local.example")[0] == 403
    assert not observed
