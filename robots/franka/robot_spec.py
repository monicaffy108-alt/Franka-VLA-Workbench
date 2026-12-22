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

"""Single-Franka robot extension — RobotSpec factory, toolkit factory, and runtime hooks."""

from __future__ import annotations

import argparse
import sys
from datetime import datetime
from functools import partial
from pathlib import Path
from typing import TYPE_CHECKING, Any

from robots.franka.prompt_bundle import system_prompt, user_prompt
from robots.franka.runtime_config import (
    get_control_backend,
    get_policy_model_path,
    get_robot_config_path,
    set_robot_config_path,
    validate_calibration_sources,
)
from robots.franka.tasks import FRANKA_TASKS, get_franka_task
from rpent.dashboard.events import DashboardEventSink, RuntimeStatusEvent
from rpent.dashboard.spec import DashboardSpec
from rpent.memory import MemoryManager
from rpent.robots.prompt_bundle import PromptBundle
from rpent.robots.robot_spec import RobotSpec, RunConfig
from rpent.robots.runtime import try_spawn_server, try_wait_server
from rpent.utils.config import get_memory_dir, get_repo_root
from rpent.utils.daemon import ProcessDaemon, pick_free_port
from rpent.utils.rpc import make_rpc_client
from rpent.utils.rpc.http_rpc import HttpRpcClient

if TYPE_CHECKING:
    from rpent.utils.rpc import RpcClient


FRANKA_DASHBOARD_SPEC: DashboardSpec = {
    "external_env": True,
    "task": {
        "command": "/rpent-task",
        "usage": "/rpent-task <task_id> [instruction]",
        "fields": (
            {
                "name": "task_id",
                "kind": "integer",
                "minimum": 0,
                "suggestions": (0, 1),
            },
            {"name": "instruction", "kind": "text", "optional": True},
        ),
        "display": "Franka task {task_id}",
        "output_slug": "franka_t{task_id}",
    },
    "runtime_components": (
        {"name": "env", "label": "FRANKA", "scope": "unique"},
        {"name": "vla", "label": "VLA", "scope": "shared"},
    ),
    "primitives": (
        "move_delta",
        "rotate_delta",
        "open_gripper",
        "close_gripper",
        "vla_grasp",
    ),
}


def get_robot_spec() -> RobotSpec:
    """Return the Franka identity, prompts, runtime hooks, and dashboard spec."""
    from robots.franka.dashboard import configure_dashboard

    return RobotSpec(
        name="franka",
        run_flash=_run_flash,
        prompts=PromptBundle(system=system_prompt, user=user_prompt),
        add_cli_args=_add_cli_args,
        parse_config=_parse_config,
        init_runtime=_init_runtime,
        dashboard=FRANKA_DASHBOARD_SPEC,
        configure_dashboard=configure_dashboard,
        validate_args=_validate_args,
        is_real_robot=True,
        supports_exploration=False,
    )


def _run_flash(toolkit, cell_tag, note):
    """Replay a reviewed single-Franka card through RPent tools."""
    from robots.franka.flash.replay import replay_card

    return replay_card(toolkit, cell_tag, note)


def get_toolkit(
    *,
    runtime_kwargs: dict[str, Any],
    dashboard_events: DashboardEventSink,
    config: RunConfig,
):
    """Return the Franka toolkit."""
    from robots.franka.toolkit import FrankaToolkit

    memory = MemoryManager(
        root=config.prompt_vars.get("memory_dir") or get_memory_dir("franka"),
    )
    return FrankaToolkit(
        runtime_kwargs=runtime_kwargs,
        dashboard_events=dashboard_events,
        memory=memory,
    )


def _add_cli_args(parser: argparse.ArgumentParser, use_dashboard: bool) -> None:
    from robots.franka.flash.replay import add_cli_args

    add_cli_args(parser)
    parser.add_argument(
        "--task-id",
        type=int,
        default=None if use_dashboard else 0,
        choices=sorted(FRANKA_TASKS),
    )
    parser.add_argument("--env-endpoint", default=None)
    parser.add_argument("--vla-endpoint", default=None)
    parser.add_argument(
        "--vla-model-path",
        default=None,
        help="Checkpoint for the RPent-managed low-level policy; overrides vla.model_path",
    )
    parser.add_argument("--robot-config", default=None)
    parser.add_argument(
        "--robot-ip", help="Override and verify the target robot IPv4 address"
    )
    parser.add_argument(
        "--instruction", default=None, help="Override the task instruction"
    )


def _validate_args(args: argparse.Namespace) -> None:
    """Preserve RLinf operator-terminal requirements with native Dashboard support."""
    if get_control_backend(args.robot_config) == "pi05_droid":
        return
    if getattr(args, "dashboard", False) or getattr(args, "interactive", False):
        raise ValueError("RLinf Franka control requires a plain operator terminal")
    if sys.stdin is None or not sys.stdin.isatty():
        raise ValueError("This robot requires a TTY for operator confirmation.")


def _parse_config(args: argparse.Namespace) -> RunConfig:
    set_robot_config_path(args.robot_config)
    if get_control_backend() != "pi05_droid":
        validate_calibration_sources()
    if args.task_id is None:
        raise ValueError("--task-id is required")
    from robots.franka.flash.replay import prepare

    args._flash_options = prepare(args, "franka")
    task = get_franka_task(args.task_id)
    timestamp = datetime.now().strftime("%Y%m%d-%H:%M:%S")
    output_dir = Path(
        args.output_dir
        or get_repo_root() / "logs" / f"{timestamp}_franka_t{args.task_id}"
    )
    constraints = "\n".join(
        f"{index}. {constraint}" for index, constraint in enumerate(task.constraints, 1)
    )
    return RunConfig(
        recipe_tag=f"franka_t{args.task_id}",
        output_dir=output_dir,
        prompt_vars={
            "task_name": task.name,
            "instruction": getattr(args, "instruction", None)
            or (
                "Observe the current wrist camera and robot state, describe what you see, "
                "and wait for the operator's next instruction. Do not move the robot."
                if getattr(args, "dashboard", False)
                else task.instruction
            ),
            "success_criteria": task.success_criteria,
            "constraints": constraints,
        },
        task_desc={"task_id": args.task_id, "task_name": task.name},
    )


def _env_server_command(
    args: argparse.Namespace,
    *,
    host: str,
    port: int,
) -> list[str]:
    task = get_franka_task(args.task_id)
    command = [
        sys.executable,
        "-m",
        "robots.franka.env_server",
        "--transport",
        "http",
        "--host",
        host,
        "--port",
        str(port),
        "--task-description",
        task.instruction,
        "--parent-watch",
    ]
    command.extend(
        ["--robot-config", str(args.robot_config or get_robot_config_path())]
    )
    if getattr(args, "robot_ip", None) is not None:
        command.extend(["--robot-ip", args.robot_ip])
    return command


def _spawn_env_server(
    args: argparse.Namespace,
    output_dir: Path,
) -> tuple[ProcessDaemon | None, RpcClient]:
    """Spawn the configured RPent Franka environment, or attach to one.

    Returns ``(daemon, rpc)`` — the daemon is ``None`` when an external
    endpoint was attached (the caller must not own it).
    """
    if args.env_endpoint is not None:
        return None, make_rpc_client(args.env_endpoint)
    host, port = "127.0.0.1", pick_free_port()
    daemon = ProcessDaemon(
        name="franka_env_server",
        cmd=_env_server_command(args, host=host, port=port),
        log_path=str(output_dir / "franka_env_server.log"),
    )
    daemon.start()
    return daemon, HttpRpcClient(f"http://{host}:{port}")


def _policy_model_path(args: argparse.Namespace) -> str | None:
    """Resolve the configured checkpoint for RPent's low-level policy."""
    return get_policy_model_path(
        args.robot_config,
        model_path=getattr(args, "vla_model_path", None),
    )


def _policy_embodiment(args: argparse.Namespace) -> str:
    """Keep the policy's observation/action contract matched to its Env."""
    return (
        "droid" if get_control_backend(args.robot_config) == "pi05_droid" else "franka"
    )


def _spawn_vla_server(
    args: argparse.Namespace,
    output_dir: Path,
) -> tuple[ProcessDaemon | None, RpcClient]:
    """Manage the configured RPent policy, or reuse an explicit endpoint."""
    if args.vla_endpoint is not None:
        return None, make_rpc_client(args.vla_endpoint)
    model_path = _policy_model_path(args)
    if not model_path:
        raise ValueError(
            "Configure vla.model_path, --vla-model-path, or --vla-endpoint"
        )
    host, port = "127.0.0.1", pick_free_port()
    daemon = ProcessDaemon(
        name="franka_vla_server",
        cmd=[
            sys.executable,
            "-m",
            "rpent.robots.components.pi05_vla_server",
            "--embodiment",
            _policy_embodiment(args),
            "--model-path",
            model_path,
            "--transport",
            "http",
            "--host",
            host,
            "--port",
            str(port),
            "--parent-watch",
        ],
        log_path=str(output_dir / "franka_vla_server.log"),
    )
    daemon.start()
    return daemon, HttpRpcClient(f"http://{host}:{port}")


def _init_runtime(
    args: argparse.Namespace,
    output_dir: Path,
    dashboard_events: DashboardEventSink,
    components: set[str] | None,
) -> tuple[list[ProcessDaemon], dict[str, Any]]:
    """Initialize every Franka component, or only ``components`` when given.

    RPent owns its configured Env and low-level policy processes. Explicit
    endpoints reuse existing services without taking ownership of them.
    """
    from rpent.robots.components.pi05_vla_client import Pi05VLAClient

    available = {"env", "vla"}
    selected = available if components is None else components
    unknown = selected.difference(available)
    if unknown:
        raise ValueError(f"unknown Franka runtime components: {sorted(unknown)}")

    needs_vla = args.vla_endpoint is not None or _policy_model_path(args) is not None
    if options := getattr(args, "_flash_options", None):
        from robots.franka.flash.common import VLA_ACTIONS

        if not needs_vla and any(
            entry["action"] in VLA_ACTIONS for entry in options["card"]["plan"]
        ):
            raise ValueError("Flash VLA actions require a configured low-level policy")

    from robots.franka.flash.replay import authorize_runtime

    if "env" in selected:
        authorize_runtime(args)
    starters = {
        "env": lambda: _spawn_env_server(args, output_dir),
        "vla": lambda: _spawn_vla_server(args, output_dir),
    }
    connectors = {
        "env": lambda rpc: {
            "env": _connect_env(rpc, args),
            "task_description": getattr(args, "instruction", None)
            or get_franka_task(args.task_id).instruction,
        },
        "vla": lambda rpc: {
            "model": Pi05VLAClient(rpc, embodiment=_policy_embodiment(args))
        },
    }

    owned_daemons: dict[str, ProcessDaemon] = {}
    pending: dict[str, tuple[ProcessDaemon | None, RpcClient]] = {}
    for component, starter in starters.items():
        if component not in selected:
            continue
        if component == "vla" and not needs_vla:
            continue
        pending[component] = try_spawn_server(
            owned_daemons, dashboard_events, component, starter
        )

    runtime_kwargs: dict[str, Any] = {}
    for component, (daemon, rpc) in pending.items():
        component_kwargs = try_wait_server(
            owned_daemons,
            dashboard_events,
            component,
            rpc,
            daemon,
            300.0,
            post_fn=partial(connectors[component], rpc),
        )
        runtime_kwargs.update(component_kwargs)

    if "vla" in selected and not needs_vla:
        dashboard_events.emit(RuntimeStatusEvent("vla", "ready"))
        runtime_kwargs["model"] = None

    if getattr(args, "_flash_options", None) is not None:
        runtime_kwargs["flash_options"] = args._flash_options
    return list(owned_daemons.values()), runtime_kwargs


def _connect_env(rpc, args):
    """Connect either Env; browser motion still requires observation-only reset."""
    from robots.franka.env_client import FrankaEnvClient

    meta = rpc.call("env.get_env_meta", timeout_s=10)
    expects_droid = _policy_embodiment(args) == "droid"
    requested_ip = getattr(args, "robot_ip", None)
    if (
        expects_droid
        and requested_ip is not None
        and meta.get("robot_ip") != requested_ip
    ):
        raise ValueError(
            "Franka Env robot IP does not match --robot-ip; restart the Env for that target"
        )
    if expects_droid != (meta.get("backend") == "pi05_droid"):
        raise ValueError(
            "Franka Env backend does not match the configured low-level policy"
        )
    if expects_droid and meta.get("action_dim") != 8:
        raise ValueError("pi0.5-DROID requires an 8-dimensional Env action contract")
    if getattr(args, "dashboard", False):
        if (
            meta.get("backend") != "pi05_droid"
            or meta.get("reset_moves_robot") is not False
        ):
            raise ValueError(
                "Franka requires the native pi0.5-DROID external ENV with observation-only reset"
            )
    # A Dashboard TaskRun reconnect is not a physical reset. Native reset
    # deliberately disarms the bridge, so preserve an operator's explicit
    # motion opt-in across the per-task client connection.
    dashboard = getattr(args, "dashboard", False)
    return FrankaEnvClient(
        rpc, reset_on_connect=not dashboard, disarm_on_close=not dashboard
    )
