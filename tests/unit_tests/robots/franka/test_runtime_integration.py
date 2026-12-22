# Copyright 2026 The RPent Authors. Apache-2.0.
"""Regression coverage for additive RLinf and DROID runtime integration."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from robots.franka import env_server, robot_spec, runtime_config, site_config
from robots.franka.env_client import FrankaEnvClient
from robots.franka.native_server import NativeFacade
from robots.franka.tools import FrankaPrimitives
from rpent.dashboard.events import NullDashboardEventSink
from rpent.robots.components.pi05_vla_client import Pi05VLAClient


@pytest.fixture
def runtime_args(tmp_path: Path) -> argparse.Namespace:
    config = tmp_path / "robot.yaml"
    config.write_text(
        "robot: {backend: pi05_droid, ip: 192.0.2.40}\n"
        "vla: {model_path: /models/pi05-droid}\n"
    )
    return argparse.Namespace(
        robot_config=str(config),
        task_id=0,
        env_endpoint=None,
        vla_endpoint=None,
        vla_model_path=None,
        instruction=None,
        dashboard=False,
    )


@pytest.fixture
def daemons(monkeypatch):
    created = []

    class Daemon:
        def __init__(self, name, cmd, **kwargs):
            self.name, self.cmd, self.kwargs = name, cmd, kwargs
            self.started = False
            created.append(self)

        def start(self):
            self.started = True

    monkeypatch.setattr(robot_spec, "ProcessDaemon", Daemon)
    monkeypatch.setattr(robot_spec, "pick_free_port", lambda: 23456)
    return created


@pytest.mark.parametrize("backend", ["franky", "pi05_droid"])
def test_rpent_manages_either_backend_through_original_env_entry(
    backend,
    runtime_args,
    daemons,
    tmp_path,
):
    Path(runtime_args.robot_config).write_text(f"robot: {{backend: {backend}}}\n")
    daemon, _rpc = robot_spec._spawn_env_server(runtime_args, tmp_path)
    assert daemon is daemons[0]
    assert daemon.started
    assert daemon.cmd[:3] == [sys.executable, "-m", "robots.franka.env_server"]
    assert "--parent-watch" in daemon.cmd
    assert (
        daemon.cmd[daemon.cmd.index("--robot-config") + 1] == runtime_args.robot_config
    )


def test_external_env_remains_attach_only(runtime_args, daemons, tmp_path, monkeypatch):
    rpc = object()
    runtime_args.env_endpoint = "http://control:8770"
    monkeypatch.setattr(robot_spec, "make_rpc_client", lambda endpoint: rpc)
    daemon, result = robot_spec._spawn_env_server(runtime_args, tmp_path)
    assert daemon is None and result is rpc
    assert not daemons


@pytest.mark.parametrize(
    ("backend", "embodiment"), [("franky", "franka"), ("pi05_droid", "droid")]
)
def test_rpent_manages_matching_low_level_policy(
    backend,
    embodiment,
    runtime_args,
    daemons,
    tmp_path,
):
    Path(runtime_args.robot_config).write_text(
        f"robot: {{backend: {backend}}}\nvla: {{model_path: /models/policy}}\n"
    )
    daemon, _rpc = robot_spec._spawn_vla_server(runtime_args, tmp_path)
    assert daemon.started
    assert daemon.cmd[:3] == [
        sys.executable,
        "-m",
        "rpent.robots.components.pi05_vla_server",
    ]
    assert daemon.cmd[daemon.cmd.index("--embodiment") + 1] == embodiment
    assert daemon.cmd[daemon.cmd.index("--model-path") + 1] == "/models/policy"
    assert "--parent-watch" in daemon.cmd


def test_external_policy_is_optional_and_never_owned(
    runtime_args, daemons, tmp_path, monkeypatch
):
    rpc = object()
    runtime_args.vla_endpoint = "http://inference:8880"
    monkeypatch.setattr(robot_spec, "make_rpc_client", lambda endpoint: rpc)
    assert robot_spec._spawn_vla_server(runtime_args, tmp_path) == (None, rpc)
    assert not daemons


def test_init_runtime_keeps_env_and_droid_policy_inside_rpent(
    runtime_args, tmp_path, monkeypatch
):
    started, connected = [], []
    env, model = object(), object()
    monkeypatch.setattr(
        robot_spec, "_spawn_env_server", lambda *args: ("owned-env", "env-rpc")
    )
    monkeypatch.setattr(
        robot_spec, "_spawn_vla_server", lambda *args: ("owned-policy", "vla-rpc")
    )
    monkeypatch.setattr(robot_spec, "_connect_env", lambda *args: env)
    monkeypatch.setattr(
        "rpent.robots.components.pi05_vla_client.Pi05VLAClient",
        lambda rpc, *, embodiment: connected.append((rpc, embodiment)) or model,
    )
    monkeypatch.setattr(
        "robots.franka.flash.replay.authorize_runtime", lambda args: None
    )

    def spawn(owned, events, component, start):
        daemon, rpc = start()
        owned[component] = daemon
        started.append(component)
        return daemon, rpc

    monkeypatch.setattr(robot_spec, "try_spawn_server", spawn)
    monkeypatch.setattr(robot_spec, "try_wait_server", lambda *args, post_fn: post_fn())
    owned, kwargs = robot_spec._init_runtime(
        runtime_args,
        tmp_path,
        NullDashboardEventSink(),
        None,
    )
    assert started == ["env", "vla"]
    assert owned == ["owned-env", "owned-policy"]
    assert kwargs["env"] is env and kwargs["model"] is model
    assert connected == [("vla-rpc", "droid")]


@pytest.mark.parametrize(
    ("backend", "meta"),
    [
        ("franky", {"action_dim": 7}),
        (
            "pi05_droid",
            {"backend": "pi05_droid", "action_dim": 8, "reset_moves_robot": False},
        ),
    ],
)
def test_same_client_connects_both_env_contracts(backend, meta, runtime_args):
    Path(runtime_args.robot_config).write_text(f"robot: {{backend: {backend}}}\n")
    calls = []

    def call(method, **kwargs):
        calls.append(method)
        return meta if method == "env.get_env_meta" else {}

    client = robot_spec._connect_env(SimpleNamespace(call=call), runtime_args)
    assert isinstance(client, FrankaEnvClient)
    assert calls[-1] == "env.reset"


def test_dashboard_connection_does_not_disarm_native_env(runtime_args):
    Path(runtime_args.robot_config).write_text("robot: {backend: pi05_droid}\n")
    runtime_args.dashboard = True
    calls = []

    def call(method, **kwargs):
        calls.append(method)
        return {
            "backend": "pi05_droid",
            "action_dim": 8,
            "reset_moves_robot": False,
        }

    client = robot_spec._connect_env(SimpleNamespace(call=call), runtime_args)
    assert isinstance(client, FrankaEnvClient)
    client.close()
    next_client = robot_spec._connect_env(SimpleNamespace(call=call), runtime_args)
    next_client.close()
    assert calls == ["env.get_env_meta"] * 4


def test_policy_env_mismatch_is_rejected_before_reset(runtime_args):
    calls = []

    def call(method, **kwargs):
        calls.append(method)
        return {"action_dim": 7}

    with pytest.raises(ValueError, match="does not match"):
        robot_spec._connect_env(SimpleNamespace(call=call), runtime_args)
    assert calls == ["env.get_env_meta"]


def test_legacy_and_native_imports_share_config_owner(tmp_path):
    custom = tmp_path / "site.yaml"
    try:
        runtime_config.set_robot_config_path(custom)
        assert site_config.get_robot_config_path() == custom
        site_config.set_robot_config_path(None)
        assert runtime_config.get_robot_config_path() == runtime_config.DEFAULT_CONFIG
    finally:
        runtime_config.set_robot_config_path(None)


def test_droid_dispatch_does_not_import_or_launch_rlinf(runtime_args, monkeypatch):
    import robots.franka.native_backend as native

    calls = []
    backend = object()
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "env_server",
            "--robot-config",
            runtime_args.robot_config,
            "--task-description",
            "pick up",
            "--port",
            "8770",
            "--parent-watch",
        ],
    )
    monkeypatch.setattr(native, "NativeBackend", lambda config: backend)

    class Facade:
        def __init__(self, instance):
            assert instance is backend

        def serve(self, **kwargs):
            calls.append(kwargs)

        def close(self):
            calls.append("closed")

    monkeypatch.setattr("robots.franka.native_server.NativeFacade", Facade)

    def forbidden(*args, **kwargs):
        pytest.fail("DROID execution must not launch a second RLinf controller")

    assert (
        env_server.main(create_worker_class=forbidden, load_runtime_config=forbidden)
        == 0
    )
    assert calls == [
        {"transport": "http", "host": "127.0.0.1", "port": 8770, "parent_watch": True},
        "closed",
    ]


def test_original_rlinf_dispatch_still_launches_and_closes_worker(
    runtime_args, monkeypatch
):
    Path(runtime_args.robot_config).write_text("robot: {backend: franky}\n")
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "env_server",
            "--robot-config",
            runtime_args.robot_config,
            "--task-description",
            "pick up",
            "--parent-watch",
        ],
    )
    calls = []
    worker = SimpleNamespace(
        close_env=lambda: SimpleNamespace(wait=lambda: calls.append("closed"))
    )
    runtime = SimpleNamespace(rlinf="rlinf-config", controller={"timeout": 15})
    worker_factory = object()

    def launch(cfg, controller, *, create_worker_class):
        assert cfg == runtime.rlinf and controller == runtime.controller
        assert create_worker_class is worker_factory
        calls.append("launched")
        return worker

    class Facade:
        def __init__(self, backend):
            assert backend.worker is worker

        def serve(self, **kwargs):
            calls.append("served")

    monkeypatch.setattr(env_server, "_launch_worker", launch)
    assert (
        env_server.main(
            create_worker_class=worker_factory,
            load_runtime_config=lambda *args, **kwargs: runtime,
            facade_class=Facade,
        )
        == 0
    )
    assert calls == ["launched", "served", "closed"]


def test_rpent_vla_grasp_keeps_droid_observation_prediction_and_execution_together():
    observation = {
        "main_images": np.zeros((4, 5, 3), dtype=np.uint8),
        "wrist_images": np.ones((4, 5, 3), dtype=np.uint8),
        "states": np.array([0.0] * 7 + [0.5], dtype=np.float32),
    }
    action = np.zeros((15, 8), dtype=np.float32)
    requests, executed = [], []

    def predict(method, args=(), **kwargs):
        if method == "vla.status":
            return {"action_chunk": 15, "embodiment": "droid"}
        assert method == "vla.predict"
        requests.append(args[0])
        return action[None]

    class Env:
        def get_observation(self):
            return observation

        def chunk_step(self, actions):
            executed.append(actions)
            return {"observation": observation, "ok": True}

        def get_robot_state(self):
            return {"joints": observation["states"][:7]}

    primitives = FrankaPrimitives(
        env=Env(),
        model=Pi05VLAClient(SimpleNamespace(call=predict), embodiment="droid"),
        task_description="pick up",
        check_cancelled=lambda: None,
    )
    result = primitives.vla_grasp("pick up", max_chunks=1)
    assert result.data["chunks_executed"] == 1
    assert requests[0]["prompt"] == "pick up"
    assert requests[0]["observation/joint_position"].shape == (7,)
    np.testing.assert_array_equal(
        requests[0]["observation/wrist_image_left"], observation["wrist_images"]
    )
    np.testing.assert_array_equal(executed[0], action)


def test_native_facade_extends_original_franka_contract():
    assert issubclass(NativeFacade, env_server.FrankaEnvFacade)
    assert NativeFacade._METHODS == env_server.FrankaEnvFacade._METHODS


@pytest.mark.parametrize("backend", ["franky", "pi05_droid"])
def test_rlinf_keeps_operator_terminal_safety_guard(backend, runtime_args, monkeypatch):
    Path(runtime_args.robot_config).write_text(f"robot: {{backend: {backend}}}\n")
    monkeypatch.setattr(sys, "stdin", SimpleNamespace(isatty=lambda: False))
    if backend == "franky":
        with pytest.raises(ValueError, match="requires a TTY"):
            robot_spec._validate_args(runtime_args)
    else:
        robot_spec._validate_args(runtime_args)


def test_flash_accepts_rpent_managed_policy_and_retains_confirmation(
    runtime_args, monkeypatch
):
    import importlib

    replay = importlib.import_module("robots.franka.flash.replay")
    runtime_args.planner = "flash"
    runtime_args._flash_options = {
        "card": {"robot": "franka", "plan": [{"action": "vla_grasp"}]}
    }
    prompts = []
    monkeypatch.setattr(
        replay, "ask_human", lambda *args: prompts.append(args) or "ready"
    )
    replay.authorize_runtime(runtime_args)
    assert len(prompts) == 1
    monkeypatch.setattr(replay, "ask_human", lambda *args: "abort")
    with pytest.raises(RuntimeError, match="operator aborted"):
        replay.authorize_runtime(runtime_args)


def test_primitive_rpc_state_is_preserved_by_original_client_cache():
    states = np.arange(7, dtype=np.float32)

    def call(method, **kwargs):
        if method == "env.move_delta":
            return {"states": states}
        return {}

    client = FrankaEnvClient(SimpleNamespace(call=call), reset_on_connect=False)
    client.move_delta([0, 0, 0])
    np.testing.assert_array_equal(client.get_observation()["states"], states)
    np.testing.assert_array_equal(
        client.get_robot_state()["wrapped_state_vector"], states
    )


@pytest.mark.parametrize("address", ["192.0.2.40", "192.0.2.41"])
def test_launch_ip_override_is_process_local(runtime_args, address):
    path = Path(runtime_args.robot_config)
    before = path.read_bytes()
    config = runtime_config.load_robot_config(path, robot_ip=address)
    assert config["robot"]["ip"] == address
    assert path.read_bytes() == before
    assert runtime_config.load_robot_config(path)["robot"]["ip"] == "192.0.2.40"


@pytest.mark.parametrize("ip_field", ["", "ip: null,"])
def test_launch_requires_an_address_when_yaml_has_none(tmp_path, ip_field):
    path = tmp_path / "robot.yaml"
    path.write_text(f"robot: {{{ip_field} backend: pi05_droid}}\n")
    with pytest.raises(ValueError, match="pass --robot-ip"):
        runtime_config.load_robot_config(path)
    assert (
        runtime_config.load_robot_config(path, robot_ip="192.0.2.40")["robot"]["ip"]
        == "192.0.2.40"
    )


@pytest.mark.parametrize("address", ["", "not-an-ip", "192.0.2.999", "::1"])
def test_launch_rejects_invalid_ip_override(runtime_args, address):
    with pytest.raises(ValueError, match="valid IPv4"):
        runtime_config.load_robot_config(runtime_args.robot_config, robot_ip=address)


def test_runtime_forwards_robot_ip_to_owned_env(runtime_args, daemons, tmp_path):
    runtime_args.robot_ip = "192.0.2.41"
    daemon, _rpc = robot_spec._spawn_env_server(runtime_args, tmp_path)
    assert daemon.cmd[daemon.cmd.index("--robot-ip") + 1] == "192.0.2.41"


def test_external_env_rejects_wrong_robot_before_reset(runtime_args):
    runtime_args.robot_ip = "192.0.2.41"
    calls = []

    def call(method, **kwargs):
        calls.append(method)
        return {"backend": "pi05_droid", "action_dim": 8, "robot_ip": "192.0.2.40"}

    with pytest.raises(ValueError, match="robot IP does not match"):
        robot_spec._connect_env(SimpleNamespace(call=call), runtime_args)
    assert calls == ["env.get_env_meta"]


def test_dashboard_rejects_wrong_external_robot(runtime_args, monkeypatch):
    from robots.franka import dashboard

    runtime_args.robot_ip = "192.0.2.41"
    runtime_args.env_endpoint = "http://example.invalid:8770"
    rpc = SimpleNamespace(
        call=lambda *a, **k: {
            "backend": "pi05_droid",
            "reset_moves_robot": False,
            "robot_ip": "192.0.2.40",
        }
    )
    monkeypatch.setattr(dashboard, "make_rpc_client", lambda *a: rpc)
    with pytest.raises(ValueError, match="target does not match"):
        dashboard.configure_dashboard(SimpleNamespace(host="127.0.0.1"), runtime_args)


def test_native_print_config_resolves_ip_without_hardware(
    runtime_args, monkeypatch, capsys
):
    import yaml

    from robots.franka import native_server

    monkeypatch.setattr(
        sys,
        "argv",
        [
            "native_server",
            "--robot-config",
            runtime_args.robot_config,
            "--robot-ip",
            "192.0.2.41",
            "--print-config",
        ],
    )
    monkeypatch.setattr(
        native_server,
        "NativeBackend",
        lambda *a: pytest.fail("print-config must not open hardware"),
    )
    native_server.main()
    assert yaml.safe_load(capsys.readouterr().out)["robot"]["ip"] == "192.0.2.41"


@pytest.mark.parametrize("enable_motion", [False, True])
def test_native_launch_keeps_disarm_default_and_cleans_up(
    runtime_args, monkeypatch, enable_motion
):
    from robots.franka import native_server

    events = []

    class Backend:
        def __init__(self, config):
            assert config["robot"]["ip"] == "192.0.2.41"

        def set_motion_enabled(self, enabled):
            events.append(("enable", enabled))

    class Facade:
        def __init__(self, backend):
            pass

        def serve(self, **kwargs):
            events.append("serve")

        def close(self):
            events.append("closed")

    argv = [
        "native_server",
        "--robot-config",
        runtime_args.robot_config,
        "--robot-ip",
        "192.0.2.41",
    ]
    if enable_motion:
        argv.append("--enable-motion")
    monkeypatch.setattr(sys, "argv", argv)
    monkeypatch.setattr(native_server, "NativeBackend", Backend)
    monkeypatch.setattr(native_server, "NativeFacade", Facade)
    native_server.main()
    expected = [("enable", True)] if enable_motion else []
    assert events == [*expected, "serve", "closed"]


def test_failed_motion_enable_closes_native_backend(runtime_args, monkeypatch):
    from robots.franka import native_server

    events = []

    def enable(value):
        raise ValueError("bridge startup failed")

    monkeypatch.setattr(
        sys,
        "argv",
        [
            "native_server",
            "--robot-config",
            runtime_args.robot_config,
            "--enable-motion",
        ],
    )
    monkeypatch.setattr(
        native_server,
        "NativeBackend",
        lambda config: SimpleNamespace(set_motion_enabled=enable),
    )
    monkeypatch.setattr(
        native_server,
        "NativeFacade",
        lambda backend: SimpleNamespace(
            serve=lambda **k: pytest.fail("must not serve"),
            close=lambda: events.append("closed"),
        ),
    )
    with pytest.raises(ValueError, match="bridge startup failed"):
        native_server.main()
    assert events == ["closed"]
