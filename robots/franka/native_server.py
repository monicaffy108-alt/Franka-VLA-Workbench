# Copyright 2026 The RPent Authors. Apache-2.0.
"""Compatibility server for RPent's native execution backend, disarmed by default."""

from __future__ import annotations

import argparse
import json
import signal
from pathlib import Path

from robots.franka.env_server import FrankaEnvFacade
from robots.franka.native_backend import NativeBackend, TaskCancelled
from robots.franka.runtime_config import load_robot_config


class NativeFacade(FrankaEnvFacade):
    """Adapt native execution to the complete RPent Franka RPC surface."""

    def _register_rpc(self) -> None:
        super()._register_rpc()
        self._rpc["env.control_status"] = self._backend.control_status
        self._rpc["env.set_motion_enabled"] = self._backend.set_motion_enabled
        self._rpc["env.home"] = self._backend.home
        self._rpc["env.get_wrist_observation"] = self._backend.get_wrist_observation
        # Validate ownership inside RpcFacade's execution lock, not before a
        # queued request waits for an earlier task to finish.
        for name in (
            "move_delta",
            "rotate_delta",
            "move_pose_delta",
            "set_gripper",
            "chunk_step",
            "smolvla_chunk_step",
            "home",
            "policy_finish",
        ):
            handler = getattr(self._backend, name)

            def owned(*args, _task_owner=None, _handler=handler, **kwargs):
                self._backend.validate_task_session(_task_owner)
                try:
                    return _handler(*args, **kwargs)
                except TaskCancelled as exc:
                    return {"ok": False, "status": "cancelled", "error": str(exc)}

            self._rpc[f"env.{name}"] = owned
        self._readonly_methods.update(
            {
                "env.get_env_meta",
                "env.get_robot_state",
                "env.get_observation",
                "env.get_wrist_observation",
                "env.get_camera_meta",
                "env.control_status",
            }
        )

    def _dispatch(self, method, args, kwargs, *, session_id=None):
        # No state read, new FCI session, or wait on the running motion here.
        if method == "env.stop":
            return self._backend.stop()
        if method == "env.task_session.acquire":
            return self._backend.acquire_task_session(**kwargs)
        if method == "env.task_session.heartbeat":
            return self._backend.task_session_heartbeat(**kwargs)
        if method == "env.task_session.release":
            return self._backend.release_task_session(**kwargs)
        if method == "env.cancel":
            self._backend.validate_task_session(kwargs.get("owner"))
            return self._backend.cancel_task()
        if method == "env.control_status":
            return self._backend.control_status()
        return super()._dispatch(method, args, kwargs, session_id=session_id)

    def close(self) -> None:
        close = getattr(self._backend, "close", None)
        if close is not None:
            close()
        else:
            self._backend.stop()


def main() -> None:
    """Expose local Env RPC, entering hardware hold only with explicit opt-in."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-config", type=Path, required=True)
    parser.add_argument("--robot-ip", help="Override the robot IP for this process")
    parser.add_argument("--port", type=int, default=8770)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--print-config",
        action="store_true",
        help="Resolve configuration without contacting hardware",
    )
    mode.add_argument(
        "--check-bridge",
        action="store_true",
        help="Check configured bridge capabilities without contacting hardware",
    )
    mode.add_argument(
        "--check-network",
        action="store_true",
        help="Verify administrator-prepared network priority without contacting hardware",
    )
    mode.add_argument(
        "--enable-motion",
        action="store_true",
        help="Start the reviewed hardware bridge in hold",
    )
    args = parser.parse_args()
    config = load_robot_config(args.robot_config, robot_ip=args.robot_ip)
    if args.print_config:
        import yaml

        print(yaml.safe_dump(config))
        return
    backend = NativeBackend(config)
    if args.check_network:
        print(json.dumps(backend.check_network_priority()))
        return
    if args.check_bridge:
        print(json.dumps(backend.check_bridge_capabilities()))
        return
    facade = NativeFacade(backend)

    def terminate(_signum, _frame):
        raise KeyboardInterrupt

    previous_term = signal.signal(signal.SIGTERM, terminate)
    previous_hup = signal.signal(signal.SIGHUP, terminate)
    try:
        if args.enable_motion:
            backend.set_motion_enabled(True)
        facade.serve(transport="http", host="127.0.0.1", port=args.port)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            facade.close()
        finally:
            signal.signal(signal.SIGTERM, previous_term)
            signal.signal(signal.SIGHUP, previous_hup)


if __name__ == "__main__":
    main()
