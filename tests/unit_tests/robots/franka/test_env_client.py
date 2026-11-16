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

"""Offline tests for the Franka RPC client contract."""

from __future__ import annotations

import numpy as np

from robots.franka.env_client import FrankaEnvClient


class FakeRpcClient:
    """Record calls and return deterministic method-tagged payloads."""

    def __init__(self) -> None:
        self.calls: list[tuple[str, tuple, dict, float | None]] = []

    def call(
        self,
        method: str,
        args: tuple = (),
        kwargs: dict | None = None,
        *,
        timeout_s: float | None = None,
    ):
        payload = kwargs or {}
        self.calls.append((method, args, payload, timeout_s))
        return {"method": method, **payload}


def test_franka_client_uses_explicit_env_methods():
    rpc = FakeRpcClient()
    client = FrankaEnvClient(rpc)

    client.move_delta([0.01, 0.0, -0.02])
    client.rotate_delta([0.0, 0.0, 0.1])
    client.set_gripper(open=True)
    client.chunk_step(np.zeros((2, 7), dtype=np.float64))

    calls_by_method = {
        method: payload for method, _args, payload, _timeout in rpc.calls
    }
    assert set(calls_by_method) == {
        "env.get_env_meta",
        "env.reset",
        "env.move_delta",
        "env.rotate_delta",
        "env.set_gripper",
        "env.chunk_step",
    }
    np.testing.assert_allclose(
        calls_by_method["env.move_delta"]["delta_xyz"],
        np.array([0.01, 0.0, -0.02], dtype=np.float32),
    )
    assert calls_by_method["env.set_gripper"] == {"open": True}
    assert calls_by_method["env.chunk_step"]["actions"].dtype == np.float32


def test_native_close_stops_bridge_without_closing_env_server():
    class NativeRpc(FakeRpcClient):
        def call(self, method, args=(), kwargs=None, *, timeout_s=None):
            if method == "env.get_env_meta":
                self.calls.append((method, args, kwargs or {}, timeout_s))
                return {"backend": "pi05_droid"}
            return super().call(method, args, kwargs, timeout_s=timeout_s)

    rpc = NativeRpc()
    client = FrankaEnvClient(rpc, reset_on_connect=False)
    client.close()

    assert [call[0] for call in rpc.calls] == ["env.get_env_meta", "env.stop"]


def test_close_does_not_stop_non_native_env():
    rpc = FakeRpcClient()
    client = FrankaEnvClient(rpc, reset_on_connect=False)
    client.close()
    assert [call[0] for call in rpc.calls] == ["env.get_env_meta"]
