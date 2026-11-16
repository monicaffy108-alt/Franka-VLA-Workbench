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
"""Register the specified static Desk assembly to the closed Robotiq URDF."""

from __future__ import annotations

import argparse
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from common import rigid_transform
from robotiq_closed_tip import NS, compute, mesh_vertices
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def assembly_parts(path: Path) -> list[tuple[str, np.ndarray, str]]:
    """Read native assembly coordinates, including all nested node transforms."""
    root = ET.parse(path).getroot()
    unit = float(root.find("c:asset/c:unit", NS).get("meter"))
    if unit != 1:
        raise ValueError("This reference reader requires meter units")
    geometries = {}
    for geometry in root.findall(".//c:geometry", NS):
        mesh = geometry.find("c:mesh", NS)
        source_id = mesh.find("c:vertices/c:input[@semantic='POSITION']", NS).get(
            "source"
        )[1:]
        source = next(
            s for s in mesh.findall("c:source", NS) if s.get("id") == source_id
        )
        geometries[geometry.get("id")] = np.fromstring(
            source.find("c:float_array", NS).text, sep=" "
        ).reshape(-1, 3)
    parts = []

    def visit(node, parent):
        matrix = node.find("c:matrix", NS)
        transform = (
            parent
            if matrix is None
            else parent @ np.fromstring(matrix.text, sep=" ").reshape(4, 4)
        )
        if any(
            node.find(f"c:{tag}", NS) is not None
            for tag in ("translate", "rotate", "scale")
        ):
            raise ValueError("Reference reader expects matrix-only scene transforms")
        for instance in node.findall("c:instance_geometry", NS):
            points = geometries[instance.get("url")[1:]]
            material = instance.find(".//c:instance_material", NS)
            parts.append(
                (
                    node.get("name"),
                    points @ transform[:3, :3].T + transform[:3, 3],
                    "" if material is None else material.get("target"),
                )
            )
        for child in node.findall("c:node", NS):
            visit(child, transform)

    for node in root.findall(".//c:visual_scene/c:node", NS):
        visit(node, np.eye(4))
    return parts


def register_base(
    source: np.ndarray, target: np.ndarray, initial_yaw: float
) -> tuple[np.ndarray, dict]:
    """Fit rigid base geometry using gated point-to-point ICP; never fit scale."""
    target = np.unique(target, axis=0)
    tree = cKDTree(target)
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_euler("z", initial_yaw).as_matrix()
    transform[2, 3] = np.median(target[:, 2]) - np.median(source[:, 2])
    # Bounds give a more repeatable axial initialization across tessellations.
    transform[2, 3] = target[:, 2].max() - source[:, 2].max()
    for _ in range(100):
        moved = source @ transform[:3, :3].T + transform[:3, 3]
        distance, index = tree.query(moved)
        keep = distance < 0.001
        if keep.sum() < 100:
            break
        a, b = moved[keep], target[index[keep]]
        ac, bc = a.mean(0), b.mean(0)
        u, _, vt = np.linalg.svd((a - ac).T @ (b - bc))
        rotation = vt.T @ u.T
        if np.linalg.det(rotation) < 0:
            vt[-1] *= -1
            rotation = vt.T @ u.T
        delta = np.eye(4)
        delta[:3, :3] = rotation
        delta[:3, 3] = bc - rotation @ ac
        transform = delta @ transform
        if np.linalg.norm(delta - np.eye(4)) < 1e-11:
            break
    distance, _ = tree.query(source @ transform[:3, :3].T + transform[:3, 3])
    return transform, {
        "initial_yaw_rad": initial_yaw,
        "vertex_distance_median_mm": float(np.median(distance) * 1000),
        "vertex_distance_p95_mm": float(np.percentile(distance, 95) * 1000),
        "fraction_within_0_1mm": float(np.mean(distance < 0.0001)),
    }


def solve(
    description: Path, mesh: Path, reference_urdf: Path, state_path: Path
) -> dict:
    """Compute an offline nominal contact offset for user-selected installation 1."""
    source_path = description / "meshes/visual/2f_85/robotiq_base.dae"
    source = mesh_vertices(source_path)
    parts = assembly_parts(mesh)
    target = np.concatenate(
        [v for name, v, _ in parts if name.endswith("PAD OPEN_base.step")]
    )
    trials = [
        register_base(source, target, yaw) for yaw in (0, np.pi / 2, np.pi, -np.pi / 2)
    ]
    assembly_base, stats = min(
        trials, key=lambda trial: trial[1]["vertex_distance_median_mm"]
    )
    if (
        stats["vertex_distance_median_mm"] > 0.05
        or stats["fraction_within_0_1mm"] < 0.7
    ):
        raise ValueError("Base registration does not sufficiently match this reference")
    # This distinctive blue part at the lower front is interpreted as the LED.
    blue = np.concatenate(
        [v for _, v, material in parts if "0.011765_0.380392_0.972549" in material]
    )
    led_assembly = blue.mean(0)
    led_base = (np.linalg.inv(assembly_base) @ np.r_[led_assembly, 1])[:3]
    if led_base[1] < 0.03 or abs(led_base[0]) > 0.005:
        raise ValueError("Reference LED-side interpretation changed")
    # Looking from +Y with +Z up, observer-left is -X; front is +Y.
    origin = ET.parse(reference_urdf).find(".//visual/origin")
    flange_assembly = np.eye(4)
    flange_assembly[:3, :3] = Rotation.from_euler(
        "xyz", np.fromstring(origin.get("rpy"), sep=" ")
    ).as_matrix()
    flange_assembly[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
    flange_base = flange_assembly @ assembly_base
    state = json.loads(state_path.read_text())
    flange_ee = rigid_transform(
        np.array(state["F_T_EE"]).reshape(4, 4, order="F"), "saved F_T_EE"
    )
    nominal = compute(
        description,
        {
            "T_flange_gripper_base": flange_base.tolist(),
            "T_flange_ee": flange_ee.tolist(),
        },
    )
    candidate = next(c for c in nominal["candidates"] if c["id"] == "right_v1148")
    point = np.r_[candidate["p_gripper_base_m"], 1]
    assert np.allclose(
        flange_ee @ np.r_[candidate["p_ee_m"], 1], flange_base @ point, atol=1e-10
    )
    files = [source_path, mesh, reference_urdf, state_path]
    return {
        "status": "nominal_model_estimate_requires_physical_validation",
        "contact": "A: fully closed; tips up; observer-left outer front corner viewed from LED face",
        "reference_mount": "nickswalker/franka-robotiq-end-effectors/robotiq-2f-85",
        "reference_revision": "e053dff4df3ebc2bed9b62ac255d30aaac18a29e",
        "coordinate_interpretation": "Native assembly node coordinates composed with supplied URDF visual origin; no extra asset-up-axis rotation. Physical long axis matches reference TCP +Z.",
        "led_identification": "Inferred from blue circular component geometry/material at lower front; not a semantic LED label",
        "led_centroid_assembly_m": led_assembly.tolist(),
        "led_centroid_official_base_m": led_base.tolist(),
        "registration_trials": [s for _, s in trials],
        "selected_registration": stats,
        "T_assembly_official_gripper_base": assembly_base.tolist(),
        "T_flange_gripper_base": flange_base.tolist(),
        "T_flange_ee_saved": flange_ee.tolist(),
        "candidate": candidate,
        "p_flange_tip_m": (flange_base @ point)[:3].tolist(),
        "p_ee_tip_m": candidate["p_ee_m"],
        "closed_driver_angle_rad": nominal["closed_driver_angle_rad"],
        "source_sha256": {
            **nominal["source_sha256"],
            **{
                str(p.resolve()): hashlib.sha256(p.read_bytes()).hexdigest()
                for p in files
            },
        },
        "limitations": [
            "URDF/mesh estimate, not an empirical contact calibration.",
            "Uses saved 174 mm EE state; reject use if actual F_T_EE differs.",
            "Requires actual installation to match user-selected first reference package.",
            "Mesh registration residuals measure model agreement, not physical TCP accuracy.",
            "Physical full closure has not been measured in this calculation.",
        ],
        "controller_tcp_changed": False,
        "motion_sent": False,
        "physical_validation_passed": False,
    }


def main() -> None:
    """Calculate a new report from local model assets without hardware access."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--description", type=Path, required=True)
    parser.add_argument("--mesh", type=Path, required=True)
    parser.add_argument("--reference-urdf", type=Path, required=True)
    parser.add_argument("--state-json", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = solve(args.description, args.mesh, args.reference_urdf, args.state_json)
    with args.output.open("x", encoding="utf-8") as handle:
        json.dump(report, handle, indent=2, allow_nan=False)
        handle.write("\n")
    print(
        json.dumps(
            {
                "p_ee_tip_mm": (np.array(report["p_ee_tip_m"]) * 1000).tolist(),
                "candidate": report["candidate"]["id"],
                "registration": report["selected_registration"],
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
