# Copyright 2026 The RPent Authors. Apache-2.0.
"""Shadow replay produces a mapping report without opening a control connection."""

import json
import sys

import numpy as np
import pytest

from robots.franka import droid_shadow


@pytest.mark.parametrize("invalid", [False, True])
def test_saved_observation_shadow_never_connects_to_robot_or_policy(
    tmp_path, monkeypatch, invalid
):
    bridge = tmp_path / "bridge.json"
    bridge.write_text(
        json.dumps(
            {
                "max_velocity": [0.3] * 4 + [0.4] * 3,
                "joint_lower": [-1] * 7,
                "joint_upper": [1] * 7,
                "gripper_max_width": 0.085,
                "max_tracking_error": [0.05] * 7,
            }
        )
    )
    cfg = tmp_path / "robot.yaml"
    cfg.write_text(
        f"robot: {{backend: pi05_droid, ip: null}}\nnative_control:\n  pi05_bridge:\n    config: {bridge}\n    control_hz: 100\n"
    )
    observation = tmp_path / "observation.npz"
    np.savez(
        observation,
        main_images=np.zeros((4, 4, 3), np.uint8),
        wrist_images=np.ones((4, 4, 3), np.uint8),
        states=np.zeros(8),
    )
    actions = tmp_path / "actions.npy"
    a = np.zeros((15, 8), np.float32)
    a[:, :7] = 0.1
    if invalid:
        a[0, 0] = np.nan
    np.save(actions, a)
    output = tmp_path / "shadow.json"
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "droid_shadow",
            "--robot-config",
            str(cfg),
            "--robot-ip",
            "192.0.2.60",
            "--observation",
            str(observation),
            "--actions",
            str(actions),
            "--prompt",
            "pick",
            "--output",
            str(output),
        ],
    )
    monkeypatch.setattr(
        droid_shadow,
        "HttpRpcClient",
        lambda *_: pytest.fail("saved-action replay must not open RPC"),
    )
    if invalid:
        with pytest.raises(ValueError, match="finite numeric"):
            droid_shadow.main()
        assert not output.exists()
        return
    droid_shadow.main()
    report = json.loads(output.read_text())
    assert report["steps_selected"] == 8
    assert report["steps_discarded"] == 7
    assert report["actual_model_inference_requested"] is False
    assert report["robot_motion_sent"] is False
    assert report["feedback_mode"] == "fixed_captured_joints_not_physical_tracking"
    for row in report["hypothetical_targets_from_single_observation"]:
        np.testing.assert_allclose(row["q_target"], np.full(7, 0.02))
