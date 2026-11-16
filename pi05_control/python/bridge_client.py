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

"""Synchronous client for the local pi0.5 Franka Unix-socket bridge."""

from __future__ import annotations

import json
import socket
import uuid
from pathlib import Path
from typing import Any


class BridgeError(RuntimeError):
    """Raised when the native bridge rejects or cannot service a request."""


class BridgeClient:
    """Own one bridge claim and preserve its ordered command sequence."""

    def __init__(self, socket_path: str | Path, *, timeout_s: float = 0.5) -> None:
        self.socket_path = Path(socket_path)
        self.timeout_s = float(timeout_s)
        self.controller_id = uuid.uuid4().hex
        self.session: str | None = None
        self.sequence = 0
        self._sequence_uncertain = False

    def request(self, payload: dict[str, Any]) -> dict[str, Any]:
        wire = (
            json.dumps(payload, separators=(",", ":"), allow_nan=False).encode() + b"\n"
        )
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
                client.settimeout(self.timeout_s)
                client.connect(str(self.socket_path))
                client.sendall(wire)
                response = bytearray()
                while b"\n" not in response:
                    chunk = client.recv(4096)
                    if not chunk:
                        raise BridgeError("bridge closed the connection")
                    response.extend(chunk)
                    if len(response) > 65536:
                        raise BridgeError("bridge response exceeded 64 KiB")
        except (OSError, TimeoutError) as exc:
            raise BridgeError(f"bridge request failed: {exc}") from exc
        try:
            result = json.loads(response.split(b"\n", 1)[0])
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise BridgeError("bridge returned malformed JSON") from exc
        if not result.get("ok", False):
            raise BridgeError(str(result.get("error") or "bridge rejected request"))
        return result

    def state(self) -> dict[str, Any]:
        """Read the latest state without requiring bridge ownership."""
        state = self.request({"op": "state", "protocol": 1})
        self.session = str(state["session"])
        return state

    def claim(self) -> dict[str, Any]:
        """Claim the current bridge session for this client."""
        state = self.state()
        self.request(
            {
                "op": "claim",
                "protocol": 1,
                "session": self.session,
                "controller_id": self.controller_id,
            }
        )
        self.sequence = int(state.get("last_sequence", 0))
        return state

    def _control(
        self, operation: str, state_sequence: int, **values: Any
    ) -> dict[str, Any]:
        """Match RoboLab's ordered command/hold acknowledgement contract."""
        if self.session is None:
            raise BridgeError("bridge must be claimed before sending control requests")
        if self._sequence_uncertain:
            raise BridgeError(
                "bridge command sequence is uncertain; stop and start a new session"
            )
        self.sequence += 1
        try:
            reply = self.request(
                {
                    "op": operation,
                    "protocol": 1,
                    "session": self.session,
                    "controller_id": self.controller_id,
                    "sequence": self.sequence,
                    "state_sequence": int(state_sequence),
                    **values,
                }
            )
        except Exception:
            self.sequence -= 1
            raise
        if type(reply.get("sequence")) is not int or reply["sequence"] != self.sequence:
            self._sequence_uncertain = True
            raise BridgeError("bridge command ACK sequence mismatch; stop the session")
        return reply

    def command(
        self,
        *,
        q_target: list[float],
        gripper_width: float,
        state_sequence: int,
    ) -> dict[str, Any]:
        """Submit an absolute joint target and physical width, as RoboLab does."""
        return self._control(
            "command",
            state_sequence,
            q_target=[float(value) for value in q_target],
            gripper_width=float(gripper_width),
        )

    def hold(self, *, state_sequence: int) -> dict[str, Any]:
        """Request a bridge-managed hold and preserve command ordering."""
        return self._control("hold", state_sequence)

    def stop(self) -> dict[str, Any]:
        """Permanently stop the current bridge session."""
        if self.session is None:
            return {"ok": True}
        return self.request(
            {
                "op": "stop",
                "protocol": 1,
                "session": self.session,
                "controller_id": self.controller_id,
            }
        )
