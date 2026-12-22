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


class BridgeTransportError(BridgeError):
    """The peer may have accepted a request whose acknowledgement was lost."""


class BridgeClient:
    """Own one bridge claim and preserve its ordered command sequence."""

    def __init__(self, socket_path: str | Path, *, timeout_s: float = 0.5) -> None:
        self.socket_path = Path(socket_path)
        self.timeout_s = float(timeout_s)
        self.controller_id = uuid.uuid4().hex
        self.session: str | None = None
        self.sequence = 0
        self._sequence_uncertain = False
        self._heartbeat_sequence = 0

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
                        raise BridgeTransportError("bridge closed the connection")
                    response.extend(chunk)
                    if len(response) > 65536:
                        raise BridgeTransportError("bridge response exceeded 64 KiB")
        except (OSError, TimeoutError) as exc:
            raise BridgeTransportError(f"bridge request failed: {exc}") from exc
        try:
            result = json.loads(response.split(b"\n", 1)[0])
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise BridgeTransportError("bridge returned malformed JSON") from exc
        if not result.get("ok", False):
            raise BridgeError(str(result.get("error") or "bridge rejected request"))
        return result

    def state(self) -> dict[str, Any]:
        """Read the latest state without requiring bridge ownership."""
        state = self.request({"op": "state", "protocol": 1})
        self.session = str(state["session"])
        return state

    def claim(self, *, execution_mode: str = "stream") -> dict[str, Any]:
        """Claim the current bridge session for this client."""
        state = self.state()
        self.request(
            {
                "op": "claim",
                "execution_mode": execution_mode,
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
        except BridgeTransportError:
            self._sequence_uncertain = True
            raise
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

    def home(
        self,
        *,
        q_target: list[float],
        gripper_width: float,
        state_sequence: int,
    ) -> dict[str, Any]:
        """Submit an absolute joint target with RoboLab's home profile."""
        return self._control(
            "command",
            state_sequence,
            q_target=[float(value) for value in q_target],
            gripper_width=float(gripper_width),
            motion_profile="home",
        )

    def hold(self, *, state_sequence: int) -> dict[str, Any]:
        """Request a bridge-managed hold and preserve command ordering."""
        return self._control("hold", state_sequence)

    def task(self, *, state_sequence: int, **payload: Any) -> dict[str, Any]:
        """Submit one bounded goal, home operation, or DROID action block."""
        return self._control("task", state_sequence, **payload)

    def cancel(self, *, state_sequence: int) -> dict[str, Any]:
        """Cancel execution and wait for held status before another task."""
        return self._control("cancel", state_sequence)

    def heartbeat(self) -> dict[str, Any]:
        """Renew owner liveness without resending targets or consuming task IDs."""
        self._heartbeat_sequence += 1
        return self.request(
            {
                "op": "heartbeat",
                "protocol": 1,
                "session": self.session,
                "controller_id": self.controller_id,
                "heartbeat_sequence": self._heartbeat_sequence,
            }
        )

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
