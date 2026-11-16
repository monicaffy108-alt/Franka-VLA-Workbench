# Copyright 2026 The RPent Authors. Apache-2.0.
"""VR collection state-machine tests without hardware or HDF5."""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np
import pytest

from robots.franka.vr_protocol import QuestSnapshot
from robots.franka.vr_recording import (
    make_episode_writer,
    source_provenance,
    validate_vr_episode,
)
from robots.franka.vr_teleop import VRCollectionSession, probe_quest_stream


class _Quest:
    def __init__(self):
        self.value = QuestSnapshot(
            1, "absolute", np.zeros((24, 3)), "High", "High", time.monotonic()
        )

    def snapshot(self):
        return self.value


class _Clock:
    def __init__(self):
        self.value = 0.0

    def monotonic(self):
        return self.value

    def sleep(self, duration):
        self.value += duration


class _ProbeQuest:
    def __init__(self, clock, *, live):
        self.clock = clock
        self.live = live

    def snapshot(self):
        if self.clock.value < 0.1:
            return QuestSnapshot(0, None, None, "High", "Low", 0.0)
        sequence = 1 + int((self.clock.value - 0.1) / 0.02) if self.live else 1
        updated = self.clock.value if self.live else 0.1
        return QuestSnapshot(
            sequence,
            "absolute",
            np.zeros((24, 3)),
            "High",
            "High",
            updated,
        )


class _Backend:
    ip = "172.16.0.60"

    def __init__(self):
        self.holds = 0
        self.targets = 0

    def begin_stream_control(self, owner):
        self.owner = owner

    def hold_stream_control(self, owner, **kwargs):
        self.holds += 1
        return {"state": {"O_T_EE": np.eye(4).ravel(order="F"), "gripper_width": 0.085}}

    def stream_pose_target(self, owner, target, width, **kwargs):
        self.targets += 1
        sample_time = time.monotonic()
        return {
            "bridge_ack": {
                "measured_q": [0.0] * 7,
                "q_target": [0.001] * 7,
                "measured_gripper_width": 0.085,
                "gripper_width_target": width,
                "state_sequence": 10,
                "state_age_s": 0.001,
                "gripper_age_s": 0.002,
                "state_client_receive_s": sample_time,
                "bridge_reply": {"ok": True, "sequence": 4},
            }
        }

    def matrix(self, state):
        return np.asarray(state["O_T_EE"]).reshape(4, 4, order="F")

    def end_stream_control(self, owner):
        self.ended = owner


class _Mapper:
    calibrated = True

    def target(self, keypoints, resolution):
        return np.eye(4), 0.04, {"pinch_distance_m": 0.03}

    def invalidate(self):
        self.calibrated = False

    def reset(self, robot_pose, keypoints, current_gripper_width):
        self.calibrated = True


class _Cameras:
    def recording_payload(self, *, reference_monotonic_s=None):
        stamp = reference_monotonic_s or time.monotonic()
        receive = stamp - 0.01
        ready = stamp - 0.005
        image = np.zeros((224, 224, 3), dtype=np.uint8)
        metadata = {
            key: {
                "receive_monotonic_s": receive,
                "ready_monotonic_s": ready,
                "source_time_s": None,
                "source_clock": "test",
                "frame_id": 1,
            }
            for key in ("main", "wrist")
        }
        return {
            "frames": {key: (image.copy(), receive) for key in ("main", "wrist")},
            "depths": {
                key: np.zeros((2, 2), dtype=np.float32) for key in ("main", "wrist")
            },
            "camera_metadata": metadata,
            "camera_contracts": {"main": {}, "wrist": {}},
        }


class _Writer:
    def __init__(self):
        self.values = []

    def check(self):
        pass

    def append(self, **values):
        self.values.append(values)

    def finish(self, outcome, reason):
        return None

    def close_incomplete(self):
        pass


class _AsyncWriter(_Writer):
    def __init__(self, path):
        super().__init__()
        self.path = path
        self.count = 1
        self.finished = False
        self.outcome = None

    def begin_finish(self, outcome, reason):
        self.outcome = outcome

    def poll_finished(self):
        return self.path if self.finished else None


def test_quest_smoke_probe_requires_a_sustained_fresh_stream():
    clock = _Clock()
    report = probe_quest_stream(
        _ProbeQuest(clock, live=True),
        first_frame_timeout_s=0.5,
        observation_s=0.1,
        stale_after_s=0.03,
        minimum_new_frames=2,
        monotonic=clock.monotonic,
        sleep=clock.sleep,
    )

    assert report["new_frames"] >= 2
    assert report["keypoint_count"] == 24
    assert report["last_frame_age_s"] <= 0.03


def test_quest_smoke_probe_rejects_an_apk_that_stops_after_one_frame():
    clock = _Clock()
    with pytest.raises(RuntimeError, match="did not remain live"):
        probe_quest_stream(
            _ProbeQuest(clock, live=False),
            first_frame_timeout_s=0.5,
            observation_s=0.1,
            stale_after_s=0.03,
            minimum_new_frames=2,
            monotonic=clock.monotonic,
            sleep=clock.sleep,
        )


def test_recording_only_appends_acknowledged_active_quest_commands(tmp_path):
    writer = _Writer()
    backend = _Backend()
    quest = _Quest()
    session = VRCollectionSession(
        backend,
        _Cameras(),
        quest,
        _Mapper(),
        task="insert",
        session="test",
        collector="operator",
        task_id="vr",
        output=tmp_path,
        provenance={},
        control={},
        writer_factory=lambda *args, **kwargs: writer,
    )
    session.start()
    assert session.handle_keys(["r"])
    result = session.tick()

    assert result["motion"] == "commanded"
    assert backend.targets == 1
    assert len(writer.values) == 1
    assert writer.values[0]["ack"] is True
    assert writer.values[0]["quest"]["sequence"] == 1


def test_review_phase_holds_and_stops_recording(tmp_path):
    writer = _Writer()
    backend = _Backend()
    session = VRCollectionSession(
        backend,
        _Cameras(),
        _Quest(),
        _Mapper(),
        task="insert",
        session="test",
        collector="operator",
        task_id="vr",
        output=tmp_path,
        provenance={},
        control={},
        writer_factory=lambda *args, **kwargs: writer,
    )
    session.start()
    session.handle_keys(["r", "e"])
    result = session.tick()
    assert result["motion"] == "held_for_review"
    assert backend.holds >= 1
    assert writer.values == []


def test_async_save_keeps_hold_until_storage_finishes(tmp_path, monkeypatch):
    path = tmp_path / "episode.h5"
    path.touch()
    writer = _AsyncWriter(path)
    backend = _Backend()
    session = VRCollectionSession(
        backend,
        _Cameras(),
        _Quest(),
        _Mapper(),
        task="insert",
        session="test",
        collector="operator",
        task_id="vr",
        output=tmp_path,
        provenance={},
        control={},
        writer_factory=lambda *args, **kwargs: writer,
    )
    monkeypatch.setattr(
        "robots.franka.vr_teleop.validate_vr_episode",
        lambda saved, provenance: {"frames": 1},
    )
    session.start()
    session.writer = writer
    session.phase = "review"
    session._holding = True

    session.handle_keys(["s"])
    assert session.phase == "saving"
    assert session.tick()["motion"] == "held_while_saving"
    writer.finished = True
    assert session.tick()["motion"] == "saved"
    assert session.phase == "standby"
    assert writer.outcome == "success"


def test_real_robolab_writer_round_trips_vr_rgbd_episode(tmp_path):
    h5py = pytest.importorskip("h5py")
    try:
        provenance = source_provenance()
    except ValueError as exc:
        pytest.skip(str(exc))
    writer = make_episode_writer(
        tmp_path,
        task="insert",
        session="test",
        collector="operator",
        task_id="vr",
        robot_ip="172.16.0.60",
        provenance=provenance,
        camera_contracts={"main": {"serial": "kinect"}, "wrist": {"serial": "d405"}},
        mock=True,
    )
    sample_time = time.monotonic()
    receive_time = sample_time - 0.01
    ready_time = sample_time - 0.005
    image = np.zeros((224, 224, 3), dtype=np.uint8)
    q = np.array([0.0, -0.5, 0.0, -1.5, 0.0, 1.0, 0.0])
    writer.append(
        q=q,
        target=q + 0.001,
        width=0.085,
        command_width=0.04,
        frames={
            "main": (image.copy(), receive_time),
            "wrist": (image.copy(), receive_time + 0.001),
        },
        timestamp=sample_time,
        state_sequence=10,
        command_sequence=11,
        ack=True,
        state_age=0.001,
        gripper_age=0.002,
        camera_metadata={
            "main": {
                "receive_monotonic_s": receive_time,
                "ready_monotonic_s": ready_time,
                "source_time_s": 1.0,
                "source_clock": "kinect_v2",
                "frame_id": 1,
            },
            "wrist": {
                "receive_monotonic_s": receive_time + 0.001,
                "ready_monotonic_s": ready_time + 0.001,
                "source_time_s": 2.0,
                "source_clock": "hardware_clock",
                "frame_id": 2,
            },
        },
        depths={
            "main": np.full((2, 3), 0.5, dtype=np.float32),
            "wrist": np.full((2, 3), 0.75, dtype=np.float32),
        },
        quest={
            "keypoints": np.zeros((24, 3), dtype=np.float32),
            "sequence": 7,
            "receive_monotonic_s": sample_time - 0.02,
            "resolution": "High",
            "pinch_distance_m": 0.03,
        },
    )
    path = writer.finish("success", "test")
    assert path is not None
    report = validate_vr_episode(Path(path), provenance, allow_mock=True)

    assert report["frames"] == 1
    with h5py.File(path, "r") as episode:
        np.testing.assert_array_equal(episode["depth/main"][0], 500)
        np.testing.assert_array_equal(episode["depth/wrist"][0], 750)
        assert episode["quest/source_sequence"][0] == 7
        assert episode["images/main"].shape == (1, 224, 224, 3)
