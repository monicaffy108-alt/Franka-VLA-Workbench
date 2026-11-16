# Copyright 2026 The RPent Authors. Apache-2.0.
"""Compatibility server for RPent's native execution backend, disarmed by default."""

from __future__ import annotations

import argparse
import signal
from pathlib import Path

from robots.franka.env_server import FrankaEnvFacade
from robots.franka.native_backend import NativeBackend
from robots.franka.runtime_config import load_robot_config


class NativeFacade(FrankaEnvFacade):
    """Adapt native execution to the complete RPent Franka RPC surface."""

    def _register_rpc(self) -> None:
        super()._register_rpc()
        self._rpc["env.control_status"] = self._backend.control_status
        self._rpc["env.set_motion_enabled"] = self._backend.set_motion_enabled
        self._readonly_methods.update(
            {
                "env.get_env_meta",
                "env.get_robot_state",
                "env.get_observation",
                "env.get_camera_meta",
                "env.control_status",
            }
        )

    def _dispatch(self, method, args, kwargs, *, session_id=None):
        # No state read, new FCI session, or wait on the running motion here.
        if method == "env.stop":
            return self._backend.stop()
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
