# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Measured-pose MuJoCo distance checking, independent of simulated dynamics."""

from __future__ import annotations

import time

import numpy as np

from .collision import CollisionConfig
from .mujoco_sim import DualPandaMujoco


class CollisionGeometry:
    """Check cross-arm/environment pairs; never check within one robot arm."""

    def __init__(self, config: CollisionConfig) -> None:
        import mujoco

        self.config = config
        self.mujoco = mujoco
        self.scene = DualPandaMujoco(
            initial_q=np.array(
                [0, -np.pi / 5, 0, -4 * np.pi / 5, 0, 3 * np.pi / 5, np.pi / 4]
            ),
            base_separation_m=config.base_separation_m,
        )
        self.model, self.data = self.scene.model, self.scene.data
        model = self.model
        self.qpos = np.array(
            [
                [
                    model.jnt_qposadr[model.joint(f"{side}/joint{i}").id]
                    for i in range(1, 8)
                ]
                for side in ("left", "right")
            ]
        )
        self.fingers = np.array(
            [
                [
                    model.jnt_qposadr[model.joint(f"{side}/finger_joint{i}").id]
                    for i in (1, 2)
                ]
                for side in ("left", "right")
            ]
        )
        excluded = set()
        for a, b in config.excluded_body_pairs:
            excluded.add(frozenset((model.body(a).id, model.body(b).id)))
        # MuJoCo's model-level exclusions are body pairs encoded as b1<<16 | b2.
        for signature in model.exclude_signature:
            excluded.add(frozenset((int(signature) >> 16, int(signature) & 65535)))
        physical = np.flatnonzero(model.geom_contype | model.geom_conaffinity)
        pairs = []
        for k, first in enumerate(physical):
            for second in physical[k + 1 :]:
                a, b = int(model.geom_bodyid[first]), int(model.geom_bodyid[second])
                wa, wb = int(model.body_weldid[a]), int(model.body_weldid[b])
                if wa == wb or frozenset((a, b)) in excluded:
                    continue
                an, bn = model.body(a).name, model.body(b).name
                same_arm = (
                    an.split("/")[0] == bn.split("/")[0] and "/" in an and "/" in bn
                )
                if same_arm:
                    continue
                pairs.append((first, second))
        self.pairs = np.asarray(pairs, dtype=int)
        self.radii = model.geom_rbound[self.pairs].sum(axis=1)
        self.is_plane = np.any(
            model.geom_type[self.pairs] == mujoco.mjtGeom.mjGEOM_PLANE, axis=1
        )
        self.segment = np.zeros(6)

    def apply(self, sample: dict) -> None:
        q = np.asarray(sample["q"], dtype=float)
        width = np.asarray(sample["width"], dtype=float)
        if q.shape != (2, 7) or not np.isfinite(q).all():
            raise ValueError("collision q must be finite 2x7 measured joints")
        if (
            width.shape != (2,)
            or not np.isfinite(width).all()
            or np.any((width < 0) | (width > 0.081))
        ):
            raise ValueError(
                "collision width must be two measured Hand widths in [0, 0.081]"
            )
        self.data.qpos[self.qpos] = q
        self.data.qpos[self.fingers] = width[:, None] / 2
        # No mj_step: the displayed/checked pose always comes from the robot.
        self.mujoco.mj_kinematics(self.model, self.data)
        self.mujoco.mj_comPos(self.model, self.data)

    def check(self, sample: dict) -> dict:
        began = time.monotonic()
        self.apply(sample)
        margin = self.config.security_margin_m
        # Conservative bounding-sphere rejection reduces mesh-distance calls.
        centers = self.data.geom_xpos[self.pairs]
        lower = np.linalg.norm(centers[:, 0] - centers[:, 1], axis=1) - self.radii
        candidates = np.flatnonzero((lower <= margin) | self.is_plane)
        collisions = []
        minimum = None
        for index in candidates:
            first, second = map(int, self.pairs[index])
            distance = self.mujoco.mj_geomDistance(
                self.model, self.data, first, second, margin + 1e-6, self.segment
            )
            if distance <= margin:
                minimum = distance if minimum is None else min(minimum, distance)
                collisions.append(
                    {
                        "bodies": [
                            self.model.body(int(self.model.geom_bodyid[i])).name
                            for i in (first, second)
                        ],
                        "geoms": [
                            self.model.geom(i).name or f"geom#{i}"
                            for i in (first, second)
                        ],
                        "distance_m": float(distance),
                        "margin_m": float(margin),
                    }
                )
        return {
            "op": "result",
            "sequence": sample["sequence"],
            "sample_mono_s": sample["sample_mono_s"],
            "collision": bool(collisions),
            "pairs": collisions[:32],
            "violating_pair_count": len(collisions),
            "minimum_violating_distance_m": minimum,
            "check_started_mono_s": began,
            "check_finished_mono_s": time.monotonic(),
            "security_margin_m": margin,
        }
