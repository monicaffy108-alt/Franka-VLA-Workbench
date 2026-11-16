# Copyright 2026 The RPent Authors. Apache-2.0.
"""Runtime adapter for RoboLab HDF5 episodes with RPent RGB-D/Quest metadata."""

from __future__ import annotations

import hashlib
import importlib
import json
import subprocess
import sys
from pathlib import Path
from types import ModuleType
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
ROBOLAB_COMMIT = "ff8d0c428b436413d22a69a3bd073dcff1c08ecd"
OPEN_TEACH_COMMIT = "32a7d44b33953066ff27312a7b2b4c294f4f52c5"
OPEN_TEACH_APK_SHA256 = (
    "5a4547e24d4bd20b9b54ee19fdba6c858ab945bbb4730427d56a1c650ee93b98"
)


def _checkout_commit(path: Path, expected: str, name: str) -> None:
    if not (path / ".git").is_dir():
        raise ValueError(
            f"{name} checkout is missing at {path}; run scripts/fetch_vr_collection_sources.sh"
        )
    completed = subprocess.run(
        ["git", "-C", str(path), "rev-parse", "HEAD"],
        text=True,
        capture_output=True,
        check=False,
    )
    if completed.returncode or completed.stdout.strip() != expected:
        actual = completed.stdout.strip() or completed.stderr.strip() or "unknown"
        raise ValueError(
            f"{name} checkout revision mismatch: expected {expected}, got {actual}"
        )
    status = subprocess.run(
        ["git", "-C", str(path), "diff-index", "--quiet", "HEAD", "--"],
        check=False,
    )
    if status.returncode:
        raise ValueError(
            f"{name} checkout has local changes; restore the pinned source"
        )


def source_provenance(
    robolab_path: Path | None = None, open_teach_path: Path | None = None
) -> dict[str, str]:
    """Validate both pinned checkouts and the exact Quest APK artifact."""
    robolab = Path(
        robolab_path or ROOT / "third_party/robolab-collecting-pipeline"
    ).resolve()
    open_teach = Path(open_teach_path or ROOT / "third_party/Open-Teach").resolve()
    _checkout_commit(robolab, ROBOLAB_COMMIT, "RoboLab collection")
    _checkout_commit(open_teach, OPEN_TEACH_COMMIT, "Open-Teach")
    apk = open_teach / "VR/APK/SingleArmBot.apk"
    if not apk.is_file():
        raise ValueError(f"Open-Teach Quest APK is missing: {apk}")
    digest = hashlib.sha256(apk.read_bytes()).hexdigest()
    if digest != OPEN_TEACH_APK_SHA256:
        raise ValueError(
            "Open-Teach Quest APK hash mismatch; fetch the pinned source artifact"
        )
    return {
        "robolab_checkout": str(robolab),
        "robolab_commit": ROBOLAB_COMMIT,
        "open_teach_checkout": str(open_teach),
        "open_teach_commit": OPEN_TEACH_COMMIT,
        "quest_apk": str(apk),
        "quest_apk_sha256": digest,
    }


def _load_robolab_modules(checkout: Path) -> tuple[ModuleType, ModuleType]:
    checkout_text = str(checkout)
    if checkout_text not in sys.path:
        sys.path.insert(0, checkout_text)
    try:
        episode = importlib.import_module("pi05_demo.episode")
        asynchronous = importlib.import_module("pi05_demo.async_episode")
    except ModuleNotFoundError as exc:
        if exc.name == "h5py":
            raise RuntimeError(
                "VR episode recording requires h5py; install the Franka extra"
            ) from exc
        raise
    return episode, asynchronous


def make_episode_writer(
    output: Path,
    *,
    task: str,
    session: str,
    collector: str,
    task_id: str,
    robot_ip: str,
    provenance: dict[str, str],
    camera_contracts: dict[str, dict[str, Any]],
    mock: bool = False,
):
    """Create RoboLab's bounded async writer with RPent depth/Quest extensions."""
    checkout = Path(provenance["robolab_checkout"])
    episode_module, asynchronous_module = _load_robolab_modules(checkout)
    base_writer = episode_module.EpisodeWriter

    class VRRGBDEpisodeWriter(base_writer):
        """Extend the upstream append-only episode with aligned RGB-D and VR input."""

        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.f.attrs.update(
                control_source="open_teach_meta_quest_3",
                robot_ip=robot_ip,
                depth_unit="uint16_millimeters",
                robolab_source_commit=provenance["robolab_commit"],
                open_teach_source_commit=provenance["open_teach_commit"],
                open_teach_quest_apk_sha256=provenance["quest_apk_sha256"],
                camera_contracts_json=json.dumps(camera_contracts, sort_keys=True),
            )
            self.f.flush()

        def _append_extra(self, name: str, value: Any, index: int) -> None:
            array = np.asarray(value)
            if name not in self._datasets:
                compression = {"compression": "lzf"} if array.ndim else {}
                self._datasets[name] = self.f.create_dataset(
                    name,
                    shape=(0, *array.shape),
                    maxshape=(None, *array.shape),
                    chunks=(1, *array.shape),
                    dtype=array.dtype,
                    **compression,
                )
            dataset = self._datasets[name]
            if dataset.shape[1:] != array.shape or dataset.dtype != array.dtype:
                raise ValueError(f"VR episode field changed shape or dtype: {name}")
            dataset.resize(index + 1, axis=0)
            dataset[index] = array

        def append(
            self,
            *,
            depths: dict[str, np.ndarray],
            quest: dict[str, Any],
            **values: Any,
        ) -> None:
            index = self.count
            super().append(**values)
            if set(depths) != {"main", "wrist"}:
                raise ValueError("VR episodes require main and wrist depth")
            for name, depth_m in depths.items():
                depth = np.asarray(depth_m, dtype=np.float32)
                if depth.ndim != 2 or not np.isfinite(depth).all() or np.any(depth < 0):
                    raise ValueError(f"{name} depth must be finite non-negative meters")
                depth_mm = np.rint(np.clip(depth * 1000.0, 0, 65535)).astype(np.uint16)
                self._append_extra(f"depth/{name}", depth_mm, index)
            keypoints = np.asarray(quest["keypoints"], dtype=np.float32)
            if keypoints.shape != (24, 3) or not np.isfinite(keypoints).all():
                raise ValueError("recorded Quest keypoints must be finite [24,3]")
            self._append_extra("quest/keypoints", keypoints, index)
            self._append_extra(
                "quest/source_sequence", np.int64(quest["sequence"]), index
            )
            self._append_extra(
                "quest/receive_monotonic_s",
                np.float64(quest["receive_monotonic_s"]),
                index,
            )
            self._append_extra(
                "quest/resolution_high",
                np.bool_(quest["resolution"] == "High"),
                index,
            )
            self._append_extra(
                "quest/pinch_distance_m",
                np.float32(quest["pinch_distance_m"]),
                index,
            )
            self.f.flush()

    config = {
        "task": task,
        "control_hz": 15,
        "control_source": "open_teach_meta_quest_3",
        "cameras": {"views": ["main", "wrist"]},
        "robot_ip": robot_ip,
        "source_revisions": {
            "robolab": provenance["robolab_commit"],
            "open_teach": provenance["open_teach_commit"],
        },
    }
    collector_config = {
        "name": collector,
        "task_id": task_id,
        "counter_root": str(Path(output).resolve()),
    }
    return asynchronous_module.AsyncEpisodeWriter(
        output,
        mock=mock,
        task=task,
        session=session,
        config=config,
        collector=collector_config,
        save_success_only=True,
        writer_factory=VRRGBDEpisodeWriter,
    )


def validate_vr_episode(
    path: Path, provenance: dict[str, str], *, allow_mock: bool = False
) -> dict[str, Any]:
    """Run upstream inspection plus the RPent RGB-D/Quest extension checks."""
    checkout = Path(provenance["robolab_checkout"])
    episode_module, _ = _load_robolab_modules(checkout)
    result = episode_module.inspect_episode(path, allow_mock=allow_mock)
    import h5py

    with h5py.File(path, "r") as episode:
        frames = int(episode.attrs["frames"])
        for name in (
            "depth/main",
            "depth/wrist",
            "quest/keypoints",
            "quest/source_sequence",
            "quest/receive_monotonic_s",
            "quest/resolution_high",
            "quest/pinch_distance_m",
        ):
            if name not in episode or len(episode[name]) != frames:
                raise ValueError(f"VR episode is missing {name}")
        if episode["quest/keypoints"].shape[1:] != (24, 3):
            raise ValueError("VR episode Quest keypoint shape is invalid")
        if episode["depth/main"].dtype != np.uint16:
            raise ValueError("VR episode main depth is not uint16 millimeters")
        if episode["depth/wrist"].dtype != np.uint16:
            raise ValueError("VR episode wrist depth is not uint16 millimeters")
        if episode.attrs.get("control_source") != "open_teach_meta_quest_3":
            raise ValueError("VR episode control source is invalid")
        if episode.attrs.get("robolab_source_commit") != ROBOLAB_COMMIT:
            raise ValueError("VR episode RoboLab provenance is invalid")
        if episode.attrs.get("open_teach_source_commit") != OPEN_TEACH_COMMIT:
            raise ValueError("VR episode Open-Teach provenance is invalid")
    return result
