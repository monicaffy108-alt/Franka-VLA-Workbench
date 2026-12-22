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

"""Unix-socket client for one standalone Franka arm daemon."""

from __future__ import annotations

import json
import socket
import uuid
from pathlib import Path
from typing import Any


class ArmClientError(RuntimeError):
    """The daemon rejected a request or returned invalid data."""


class ArmTransportError(ArmClientError):
    """Transport failed after the daemon may have accepted the request."""


class ArmClient:
    """Own one daemon session and maintain its contiguous command sequence."""

    def __init__(
        self,
        socket_path: str | Path,
        *,
        controller_id: str | None = None,
        timeout_s: float = 0.2,
    ) -> None:
        self.socket_path = Path(socket_path)
        self.controller_id = controller_id or uuid.uuid4().hex
        self.timeout_s = float(timeout_s)
        self.session: str | None = None
        self.sequence = 0
        self.sequence_uncertain = False

    def request(self, payload: dict[str, Any]) -> dict[str, Any]:
        wire = (
            json.dumps(payload, separators=(",", ":"), allow_nan=False).encode() + b"\n"
        )
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
                connection.settimeout(self.timeout_s)
                connection.connect(str(self.socket_path))
                connection.sendall(wire)
                response = bytearray()
                while b"\n" not in response:
                    chunk = connection.recv(4096)
                    if not chunk:
                        raise ArmTransportError("daemon closed the socket")
                    response.extend(chunk)
                    if len(response) > 65536:
                        raise ArmTransportError("daemon response exceeded 64 KiB")
        except ArmTransportError:
            raise
        except (OSError, TimeoutError) as exc:
            raise ArmTransportError(f"daemon request failed: {exc}") from exc
        try:
            result = json.loads(response.split(b"\n", 1)[0])
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise ArmTransportError("daemon returned malformed JSON") from exc
        if not isinstance(result, dict) or not result.get("ok", False):
            error = result.get("error") if isinstance(result, dict) else None
            detail = str(error or "daemon rejected request")
            if isinstance(result, dict) and "diagnostics" in result:
                detail += "; diagnostics=" + json.dumps(result["diagnostics"])
            raise ArmClientError(f"{self.socket_path} op={payload.get('op')}: {detail}")
        return result

    def state(self) -> dict[str, Any]:
        result = self.request({"op": "state", "protocol": 1})
        self.session = str(result["session"])
        return result

    def claim(self) -> dict[str, Any]:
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
        self,
        operation: str,
        *,
        state_sequence: int,
        pair_sequence: int,
        **values: Any,
    ) -> dict[str, Any]:
        if self.session is None:
            raise ArmClientError("claim the daemon before sending control requests")
        if self.sequence_uncertain:
            raise ArmClientError(
                "command sequence is uncertain; stop this daemon session"
            )
        self.sequence += 1
        try:
            result = self.request(
                {
                    "op": operation,
                    "protocol": 1,
                    "session": self.session,
                    "controller_id": self.controller_id,
                    "sequence": self.sequence,
                    "pair_sequence": int(pair_sequence),
                    "state_sequence": int(state_sequence),
                    **values,
                }
            )
        except ArmTransportError:
            self.sequence_uncertain = True
            raise
        except Exception:
            self.sequence -= 1
            raise
        if result.get("sequence") != self.sequence:
            self.sequence_uncertain = True
            raise ArmClientError("daemon command acknowledgement sequence mismatch")
        return result

    def command(
        self,
        q_target: list[float],
        gripper_width: float,
        *,
        state_sequence: int,
        pair_sequence: int,
        motion_profile: str = "teleop",
    ) -> dict[str, Any]:
        return self._control(
            "command",
            state_sequence=state_sequence,
            pair_sequence=pair_sequence,
            motion_profile=motion_profile,
            q_target=[float(value) for value in q_target],
            gripper_width=float(gripper_width),
        )

    def hold(self, *, state_sequence: int, pair_sequence: int) -> dict[str, Any]:
        return self._control(
            "hold", state_sequence=state_sequence, pair_sequence=pair_sequence
        )

    def stop(self) -> None:
        if self.session is None:
            return
        try:
            self.request(
                {
                    "op": "stop",
                    "protocol": 1,
                    "session": self.session,
                    "controller_id": self.controller_id,
                }
            )
        except ArmClientError:
            pass
