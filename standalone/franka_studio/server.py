# Copyright 2026 The RPent Authors. Apache-2.0.
"""Serve Franka Studio and its allowlisted, loopback-only monitoring feed."""

from __future__ import annotations

import argparse
import json
import logging
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

_ROOT = Path(__file__).resolve().parent
_LOG = logging.getLogger(__name__)
_ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/studio.css": ("studio.css", "text/css; charset=utf-8"),
    "/studio.js": ("studio.js", "text/javascript; charset=utf-8"),
    "/icon.svg": ("icon.svg", "image/svg+xml"),
    "/media/hero-arm.webp": ("media/hero-arm.webp", "image/webp"),
    "/media/demo-bench.webp": ("media/demo-bench.webp", "image/webp"),
    "/media/demo-wrist.webp": ("media/demo-wrist.webp", "image/webp"),
    "/media/task-studio.webp": ("media/task-studio.webp", "image/webp"),
}
_CAMERAS = {
    "/api/camera/external": "/api/franka/live.png?role=external",
    "/api/camera/wrist": "/api/franka/live.png?role=wrist",
}


def _dashboard_get(port: int, path: str, media_type: str, max_size: int) -> bytes:
    # HTTPConnection neither follows redirects nor uses environment proxies.
    connection = HTTPConnection("127.0.0.1", port, timeout=4)
    try:
        connection.request("GET", path)
        response = connection.getresponse()
        content_type = response.getheader("Content-Type", "").split(";", 1)[0]
        if response.status != 200 or content_type != media_type:
            raise ValueError("Unexpected dashboard response")
        data = response.read(max_size + 1)
        if not data or len(data) > max_size:
            raise ValueError("Unexpected dashboard body size")
        return data
    finally:
        connection.close()


class StudioServer(ThreadingHTTPServer):
    """Serve a local preview without accepting an external bind or upstream host."""

    def __init__(self, port: int, *, dashboard_port: int = 8771) -> None:
        self.dashboard_port = dashboard_port
        super().__init__(("127.0.0.1", port), _StudioHandler)


class _StudioHandler(BaseHTTPRequestHandler):
    server: StudioServer

    def do_GET(self) -> None:
        host = self.headers.get("Host")
        port = self.server.server_port
        if host not in {f"127.0.0.1:{port}", f"localhost:{port}"}:
            self._json(403, {"error": "Studio is only available on localhost"})
            return

        path = self.path.partition("?")[0]
        if path in _ASSETS:
            filename, content_type = _ASSETS[path]
            self._respond(200, content_type, (_ROOT / filename).read_bytes())
            return
        if path not in _CAMERAS and path != "/api/status":
            self._json(404, {"error": "Not found"})
            return

        try:
            upstream = self.server.dashboard_port
            if path in _CAMERAS:
                frame = _dashboard_get(upstream, _CAMERAS[path], "image/png", 4 << 20)
            else:
                status = json.loads(
                    _dashboard_get(
                        upstream, "/api/franka/status", "application/json", 1 << 16
                    )
                )
                if not isinstance(status, dict) or any(
                    not isinstance(status.get(key), bool)
                    for key in ("motion_enabled", "busy")
                ):
                    raise ValueError("Invalid Franka status")
        except (HTTPException, OSError, ValueError):
            self._json(503, {"error": "Franka monitoring data is unavailable"})
            return

        if path in _CAMERAS:
            self._respond(200, "image/png", frame)
        else:
            self._json(200, {key: status[key] for key in ("motion_enabled", "busy")})

    def do_POST(self) -> None:
        self._json(405, {"error": "Franka Studio does not accept commands"})

    def log_request(self, code: int | str = "-", size: int | str = "-") -> None:
        # Repeated camera polling should not fill the development log.
        if not self.path.startswith("/api/"):
            super().log_request(code, size)

    def _json(self, status: int, payload: dict[str, str | bool]) -> None:
        self._respond(status, "application/json", json.dumps(payload).encode())

    def _respond(self, status: int, media_type: str, body: bytes) -> None:
        self.send_response(status)
        self.send_header("Content-Type", media_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; img-src 'self' blob:; object-src 'none'; "
            "base-uri 'none'; frame-ancestors 'none'; form-action 'none'",
        )
        try:
            self.end_headers()
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            # Tabs may close while a camera request is still in flight.
            pass


def main() -> None:
    """Launch the standalone website on the local control computer."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8772)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    with StudioServer(args.port) as server:
        _LOG.info("Franka Studio: http://127.0.0.1:%d/", server.server_port)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            return


if __name__ == "__main__":
    main()
