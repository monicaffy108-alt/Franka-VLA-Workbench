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


def test_native_motion_owns_lease_and_renews_during_blocked_call():
    import threading

    from robots.franka.env_client import FrankaEnvClient

    calls = []
    renewed = threading.Event()

    class Rpc:
        def call(self, method, **kwargs):
            calls.append((method, kwargs))
            if method == "env.get_env_meta":
                return {"backend": "pi05_droid", "task_session_version": 1}
            if method == "env.task_session.heartbeat":
                renewed.set()
            if method == "env.move_delta":
                assert renewed.wait(2)
            return {"ok": True}

    client = FrankaEnvClient(Rpc(), reset_on_connect=False)
    client.move_delta([0.01, 0, 0])
    methods = [method for method, _ in calls]
    assert methods.index("env.task_session.acquire") < methods.index("env.move_delta")
    assert methods[-1] == "env.task_session.release"
    owners = [
        kwargs["kwargs"]["owner"]
        for method, kwargs in calls
        if "task_session" in method
    ]
    assert len(set(owners)) == 1
    motion = next(kwargs for method, kwargs in calls if method == "env.move_delta")
    assert motion["kwargs"]["_task_owner"] == owners[0]


def test_native_motion_failure_stops_before_releasing_lease():
    import pytest

    from robots.franka.env_client import FrankaEnvClient

    calls = []

    class Rpc:
        def call(self, method, **kwargs):
            calls.append(method)
            if method == "env.get_env_meta":
                return {"backend": "pi05_droid", "task_session_version": 1}
            if method == "env.move_delta":
                raise TimeoutError("lost result")
            return {"ok": True}

    client = FrankaEnvClient(Rpc(), reset_on_connect=False)
    with pytest.raises(TimeoutError, match="lost result"):
        client.move_delta([0.01, 0, 0])
    assert calls[-2:] == ["env.stop", "env.task_session.release"]


def test_policy_lease_spans_chunks_and_finishes_before_release():
    calls = []

    class Rpc:
        def call(self, method, **kwargs):
            calls.append((method, kwargs))
            if method == "env.get_env_meta":
                return {"task_session_version": 1, "policy_session_version": 1}
            if method == "env.policy_finish":
                return {"ok": True, "status": "held"}
            return {"ok": True}

    client = FrankaEnvClient(Rpc(), reset_on_connect=False)
    with client.motion_session(policy=True):
        client.chunk_step(np.zeros((15, 8)))
        client.get_observation()
        client.chunk_step(np.zeros((15, 8)))
    methods = [method for method, _ in calls]
    assert methods.count("env.task_session.acquire") == 1
    assert methods[-2:] == ["env.policy_finish", "env.task_session.release"]
    acquire = next(kw["kwargs"] for method, kw in calls if method.endswith("acquire"))
    assert acquire["policy"] is True
    owners = [
        kw["kwargs"]["_task_owner"]
        for method, kw in calls
        if method in {"env.chunk_step", "env.policy_finish"}
    ]
    assert owners == [acquire["owner"]] * 3


def test_policy_late_prediction_failure_stops_without_finish():
    import pytest

    calls = []

    class Rpc:
        def call(self, method, **kwargs):
            calls.append(method)
            if method == "env.get_env_meta":
                return {"task_session_version": 1, "policy_session_version": 1}
            if method == "env.policy_finish":
                return {"ok": True, "status": "held"}
            return {"ok": True}

    client = FrankaEnvClient(Rpc(), reset_on_connect=False)
    with pytest.raises(TimeoutError, match="prediction"):
        with client.motion_session(policy=True):
            raise TimeoutError("prediction expired")
    assert calls[-2:] == ["env.stop", "env.task_session.release"]
    assert "env.policy_finish" not in calls


def test_policy_rejects_old_env_before_acquiring_motion():
    import pytest

    calls = []

    class Rpc:
        def call(self, method, **kwargs):
            calls.append(method)
            return {"task_session_version": 1}

    client = FrankaEnvClient(Rpc(), reset_on_connect=False)
    with pytest.raises(RuntimeError, match="restart"):
        with client.motion_session(policy=True):
            pytest.fail("old Env must not receive policy commands")
    assert calls == ["env.get_env_meta"]


def test_policy_release_failure_stops_and_preserves_original_error():
    import pytest

    calls = []

    class Rpc:
        def call(self, method, **kwargs):
            calls.append(method)
            if method == "env.get_env_meta":
                return {"task_session_version": 1, "policy_session_version": 1}
            if method == "env.policy_finish":
                return {"ok": True, "status": "held"}
            if method == "env.task_session.release":
                raise TimeoutError("release result lost")
            return {"ok": True}

    client = FrankaEnvClient(Rpc(), reset_on_connect=False)
    with pytest.raises(TimeoutError, match="release result lost"):
        with client.motion_session(policy=True):
            pass
    assert calls[-2:] == ["env.task_session.release", "env.stop"]
    with pytest.raises(ValueError, match="prediction failed"):
        with client.motion_session(policy=True):
            raise ValueError("prediction failed")
    assert calls[-3:] == ["env.stop", "env.task_session.release", "env.stop"]


def test_policy_requires_explicit_final_hold_acknowledgement():
    import pytest

    calls = []

    class Rpc:
        def call(self, method, **kwargs):
            calls.append(method)
            if method == "env.get_env_meta":
                return {"task_session_version": 1, "policy_session_version": 1}
            return {"ok": True}

    client = FrankaEnvClient(Rpc(), reset_on_connect=False)
    with pytest.raises(RuntimeError, match="confirmed hold"):
        with client.motion_session(policy=True):
            pass
    assert calls[-3:] == ["env.policy_finish", "env.stop", "env.task_session.release"]


def test_policy_rejects_env_without_task_leases():
    import pytest

    rpc = FakeRpcClient()
    client = FrankaEnvClient(rpc, reset_on_connect=False)
    with pytest.raises(RuntimeError, match="restart"):
        with client.motion_session(policy=True):
            pytest.fail("legacy Env must not receive policy commands")
    assert [call[0] for call in rpc.calls] == ["env.get_env_meta"]
