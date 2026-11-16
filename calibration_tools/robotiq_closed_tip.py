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
"""Compute nominal closed 2F-85 mesh tips; never command or configure hardware."""

from __future__ import annotations

import argparse
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from common import rigid_transform
from scipy.spatial.transform import Rotation

NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
XACRO = "{http://wiki.ros.org/xacro}"


def model_chain(macro_path: Path) -> tuple[dict[str, np.ndarray], float]:
    """Read the literal kinematic subtree of the official 2F-85 macro."""
    macro = ET.parse(macro_path).getroot().find(f"{XACRO}macro")
    params = macro.attrib["params"].split()
    closed = float(
        next(
            p.split(":=", 1)[1]
            for p in params
            if p.startswith("gripper_closed_position:=")
        )
    )
    joints = {
        j.attrib["name"].replace("${prefix}", ""): j for j in macro.findall("joint")
    }
    driver = "robotiq_85_left_knuckle_joint"
    lower, upper = (
        float(joints[driver].find("limit").attrib[k]) for k in ("lower", "upper")
    )
    if not lower <= closed <= upper:
        raise ValueError("Closed position is outside the URDF joint limits")

    def angle(name: str, active: frozenset[str] = frozenset()) -> float:
        if name in active:
            raise ValueError("Cyclic mimic joints")
        joint = joints[name]
        if joint.attrib["type"] == "fixed":
            return 0.0
        if name == driver:
            return closed
        mimic = joint.find("mimic")
        if mimic is None:
            raise ValueError(f"Unconfigured actuated joint: {name}")
        return float(mimic.get("multiplier", "1")) * angle(
            mimic.attrib["joint"].replace("${prefix}", ""), active | {name}
        ) + float(mimic.get("offset", "0"))

    transforms = {"robotiq_85_base_link": np.eye(4)}
    pending = {name: j for name, j in joints.items() if name != "robotiq_85_base_joint"}
    while pending:
        progressed = False
        for name, joint in list(pending.items()):
            parent = joint.find("parent").attrib["link"].replace("${prefix}", "")
            child = joint.find("child").attrib["link"].replace("${prefix}", "")
            if parent not in transforms:
                continue
            origin = joint.find("origin")
            local = np.eye(4)
            local[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
            local[:3, :3] = Rotation.from_euler(
                "xyz", np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
            ).as_matrix()
            motion = np.eye(4)
            if joint.attrib["type"] != "fixed":
                if joint.attrib["type"] != "revolute":
                    raise ValueError("Only fixed/revolute 2F-85 joints are supported")
                axis = np.fromstring(joint.find("axis").attrib["xyz"], sep=" ")
                motion[:3, :3] = Rotation.from_rotvec(
                    axis / np.linalg.norm(axis) * angle(name)
                ).as_matrix()
            transforms[child] = transforms[parent] @ local @ motion
            del pending[name]
            progressed = True
        if not progressed:
            raise ValueError("Disconnected or cyclic URDF chain")
    return transforms, closed


def mesh_vertices(path: Path) -> np.ndarray:
    """Read this asset's visual mesh, rejecting unhandled scene transformations."""
    root = ET.parse(path).getroot()
    if root.find("c:asset/c:up_axis", NS).text != "Z_UP":
        raise ValueError("Expected Z_UP mesh")
    unit = float(root.find("c:asset/c:unit", NS).attrib["meter"])
    nodes = root.findall(".//c:visual_scene/c:node", NS)
    if len(nodes) != 1:
        raise ValueError("Expected a single mesh scene node")
    for node in nodes:
        matrix = node.find("c:matrix", NS)
        if matrix is None or not np.allclose(
            np.fromstring(matrix.text, sep=" ").reshape(4, 4), np.eye(4)
        ):
            raise ValueError(
                "Non-identity mesh scene transform requires explicit handling"
            )
        if any(
            node.find(f"c:{tag}", NS) is not None
            for tag in ("translate", "rotate", "scale", "node")
        ):
            raise ValueError("Additional mesh scene transforms are unsupported")
    geometries = root.findall(".//c:geometry", NS)
    if len(geometries) != 1:
        raise ValueError("Expected one geometry in finger-tip asset")
    mesh = geometries[0].find("c:mesh", NS)
    source_id = mesh.find("c:vertices/c:input[@semantic='POSITION']", NS).attrib[
        "source"
    ][1:]
    source = next(
        s for s in mesh.findall("c:source", NS) if s.attrib["id"] == source_id
    )
    vertices = (
        np.fromstring(source.find("c:float_array", NS).text, sep=" ").reshape(-1, 3)
        * unit
    )
    if not np.isfinite(vertices).all():
        raise ValueError("Non-finite mesh vertices")
    return vertices


def compute(description: Path, mount: dict | None = None) -> dict:
    """Report distal mesh-vertex candidates without claiming physical calibration."""
    macro = description / "urdf/robotiq_2f_85_macro.urdf.xacro"
    transforms, closed = model_chain(macro)
    paths = [macro]
    ee_base = None
    if mount is not None:
        flange_base = rigid_transform(mount["T_flange_gripper_base"], "mount")
        flange_ee = rigid_transform(mount["T_flange_ee"], "EE")
        ee_base = np.linalg.inv(flange_ee) @ flange_base
    candidates = []
    for side in ("left", "right"):
        path = description / f"meshes/visual/2f_85/{side}_finger_tip.dae"
        paths.append(path)
        vertices = mesh_vertices(path)
        ids = np.flatnonzero(
            np.isclose(vertices[:, 2], vertices[:, 2].max(), atol=1e-7, rtol=0)
        )
        link = f"robotiq_85_{side}_finger_tip_link"
        for index in ids:
            point = transforms[link] @ np.append(vertices[index], 1.0)
            item = {
                "id": f"{side}_v{index}",
                "link": link,
                "vertex_index": int(index),
                "p_link_m": vertices[index].tolist(),
                "p_gripper_base_m": point[:3].tolist(),
            }
            if ee_base is not None:
                item["p_ee_m"] = (ee_base @ point)[:3].tolist()
            candidates.append(item)
    return {
        "schema": "rpent.robotiq_closed_tip_candidates.v1",
        "status": "nominal_urdf_candidates_not_physical_calibration",
        "hardware_motion_sent": False,
        "closed_driver_joint": "robotiq_85_left_knuckle_joint",
        "closed_driver_angle_rad": closed,
        "physical_closure_verified": False,
        "selected_candidate": None,
        "ee_conversion_available": ee_base is not None,
        "mount_inputs": mount,
        "source_sha256": {
            str(p.resolve()): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths
        },
        "candidates": candidates,
        "constraints": [
            "Photo-to-model corner identity must be confirmed.",
            "Model closed angle is not a measured hardware joint angle.",
            "EE conversion needs the actual flange-to-gripper mounting transform.",
            "Do not install any candidate as a controller TCP without validation.",
        ],
    }


def main() -> None:
    """Write a new offline candidate report; never overwrite an existing report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--description", type=Path, required=True)
    parser.add_argument(
        "--mount-json",
        type=Path,
        help="JSON with explicit row-major 4x4 T_flange_gripper_base and T_flange_ee",
    )
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    mount = json.loads(args.mount_json.read_text()) if args.mount_json else None
    report = compute(args.description, mount)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as handle:
        json.dump(report, handle, indent=2, allow_nan=False)
        handle.write("\n")
    print(args.output)


if __name__ == "__main__":
    main()
