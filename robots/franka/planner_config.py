# Copyright 2026 The RPent Authors. Apache-2.0.
"""Load a private relay configuration and exec the Franka Dashboard."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
from urllib.parse import urlsplit

import yaml

_PROVIDER = "openai"
_ENV_KEY = "OPENAI_API_KEY"
_API_FORMAT = "responses"
_REASONING_EFFORTS = {"none", "low", "medium", "high", "xhigh"}


def load_planner_config(path: str | Path) -> dict[str, str]:
    """Load and validate a private API planner configuration."""
    config_path = Path(path).expanduser()
    if not config_path.is_file():
        raise ValueError(f"planner config does not exist: {config_path}")
    data = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    if not isinstance(data, dict):
        raise ValueError("planner config must be a YAML mapping")
    provider = str(data.get("provider", "")).strip()
    model = str(data.get("model", "")).strip()
    base_url = str(data.get("base_url", "")).strip().rstrip("/")
    api_key = str(data.get("api_key", "")).strip()
    api_format = str(data.get("api_format", "")).strip()
    reasoning_effort = str(data.get("reasoning_effort", "")).strip()
    if provider != _PROVIDER:
        raise ValueError("provider must be openai for the Responses API relay")
    if api_format != _API_FORMAT:
        raise ValueError("api_format must be responses")
    if reasoning_effort not in _REASONING_EFFORTS:
        allowed = ", ".join(sorted(_REASONING_EFFORTS))
        raise ValueError(f"reasoning_effort must be one of: {allowed}")
    if not model:
        raise ValueError("model must not be empty")
    parsed = urlsplit(base_url)
    if parsed.scheme not in {"http", "https"} or not parsed.netloc:
        raise ValueError("base_url must be an absolute http(s) URL")
    if not api_key:
        raise ValueError("api_key must not be empty")
    return {
        "provider": provider,
        "model": model,
        "base_url": base_url,
        "api_key": api_key,
        "env_key": _ENV_KEY,
        "api_format": api_format,
        "reasoning_effort": reasoning_effort,
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if not args.command:
        parser.error("a command is required after --")
    command = args.command[1:] if args.command[0] == "--" else args.command
    config = load_planner_config(args.config)
    env = os.environ.copy()
    env[config["env_key"]] = config["api_key"]
    argv = [
        *command,
        "--planner",
        "api",
        "--model",
        f"{config['provider']}:{config['model']}",
        "--base-url",
        config["base_url"],
        "--reasoning-effort",
        config["reasoning_effort"],
    ]
    os.execvpe(argv[0], argv, env)


if __name__ == "__main__":
    main()
