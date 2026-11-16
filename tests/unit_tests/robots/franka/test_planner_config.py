# Copyright 2026 The RPent Authors. Apache-2.0.
"""Tests for the private Franka relay configuration loader."""

from __future__ import annotations

from pathlib import Path

import pytest

from robots.franka.planner_config import load_planner_config


def _write(path: Path, text: str) -> Path:
    path.write_text(text, encoding="utf-8")
    return path


def test_load_planner_config_maps_openai_responses_relay(tmp_path: Path):
    config = load_planner_config(
        _write(
            tmp_path / "planner.yaml",
            "provider: openai\n"
            "api_format: responses\n"
            "reasoning_effort: xhigh\n"
            "model: relay-model\n"
            "base_url: https://relay.example/v1/\n"
            "api_key: secret-value\n",
        )
    )
    assert config == {
        "provider": "openai",
        "model": "relay-model",
        "base_url": "https://relay.example/v1",
        "api_key": "secret-value",
        "env_key": "OPENAI_API_KEY",
        "api_format": "responses",
        "reasoning_effort": "xhigh",
    }


@pytest.mark.parametrize(
    ("body", "message"),
    [
        (
            "provider: openai-chat\napi_format: responses\nreasoning_effort: xhigh\nmodel: x\nbase_url: https://relay.example\napi_key: s\n",
            "Responses API",
        ),
        (
            "provider: openai\napi_format: chat\nreasoning_effort: xhigh\nmodel: x\nbase_url: https://relay.example\napi_key: s\n",
            "api_format",
        ),
        (
            "provider: openai\napi_format: responses\nreasoning_effort: ultra\nmodel: x\nbase_url: https://relay.example\napi_key: s\n",
            "reasoning_effort",
        ),
        (
            "provider: openai\napi_format: responses\nreasoning_effort: xhigh\nmodel: ''\nbase_url: https://relay.example\napi_key: s\n",
            "model",
        ),
        (
            "provider: openai\napi_format: responses\nreasoning_effort: xhigh\nmodel: x\nbase_url: relay.example\napi_key: s\n",
            "base_url",
        ),
        (
            "provider: openai\napi_format: responses\nreasoning_effort: xhigh\nmodel: x\nbase_url: https://relay.example\napi_key: ''\n",
            "api_key",
        ),
    ],
)
def test_load_planner_config_rejects_invalid_values_without_echoing_key(
    tmp_path: Path, body: str, message: str
):
    path = _write(tmp_path / "planner.yaml", body)
    with pytest.raises(ValueError, match=message) as error:
        load_planner_config(path)
    assert "secret-value" not in str(error.value)


def test_load_planner_config_requires_existing_file(tmp_path: Path):
    with pytest.raises(ValueError, match="does not exist"):
        load_planner_config(tmp_path / "missing.yaml")
