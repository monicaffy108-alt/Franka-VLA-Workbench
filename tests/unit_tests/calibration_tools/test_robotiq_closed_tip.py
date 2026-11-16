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
"""Offline tests for closed-link FK and explicit EE conversion."""

import importlib
from pathlib import Path

import numpy as np
import pytest


@pytest.fixture
def module(monkeypatch):
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[3] / "calibration_tools")
    )
    return importlib.import_module("robotiq_closed_tip")


def test_closed_mimic_chain(module, tmp_path):
    macro = tmp_path / "model.xacro"
    macro.write_text("""<robot xmlns:xacro="http://wiki.ros.org/xacro">
    <xacro:macro name="robotiq_gripper" params="gripper_closed_position:=0.7929">
    <joint name="robotiq_85_left_knuckle_joint" type="revolute">
      <parent link="robotiq_85_base_link"/><child link="knuckle"/>
      <origin xyz="0 0 1"/><axis xyz="0 -1 0"/><limit lower="0" upper="0.8"/>
    </joint>
    <joint name="tip" type="revolute">
      <parent link="knuckle"/><child link="tip"/>
      <origin xyz="0 0 1"/><axis xyz="0 -1 0"/>
      <mimic joint="robotiq_85_left_knuckle_joint" multiplier="-1"/>
    </joint></xacro:macro></robot>""")
    transforms, closed = module.model_chain(macro)
    assert closed == 0.7929
    assert np.allclose(transforms["tip"][:3, :3], np.eye(3))
    assert np.allclose(
        transforms["tip"][:3, 3], [-np.sin(closed), 0, 1 + np.cos(closed)]
    )


def test_tip_coordinates_require_mount(module, tmp_path, monkeypatch):
    macro = tmp_path / "urdf/robotiq_2f_85_macro.urdf.xacro"
    macro.parent.mkdir()
    macro.write_text("fixture")
    transforms = {}
    for side in ("left", "right"):
        mesh = tmp_path / f"meshes/visual/2f_85/{side}_finger_tip.dae"
        mesh.parent.mkdir(parents=True, exist_ok=True)
        mesh.write_text("fixture")
        transforms[f"robotiq_85_{side}_finger_tip_link"] = np.eye(4)
    monkeypatch.setattr(module, "model_chain", lambda path: (transforms, 0.7929))
    monkeypatch.setattr(
        module, "mesh_vertices", lambda path: np.array([[0.01, 0.02, 0.03], [0, 0, 0]])
    )
    nominal = module.compute(tmp_path)
    assert nominal["selected_candidate"] is None
    assert not nominal["ee_conversion_available"]
    assert "p_ee_m" not in nominal["candidates"][0]
    flange_base = np.eye(4)
    flange_base[:3, 3] = [0.1, 0, 0.04]
    flange_ee = np.eye(4)
    flange_ee[:3, 3] = [0, 0, 0.174]
    report = module.compute(
        tmp_path,
        {
            "T_flange_gripper_base": flange_base.tolist(),
            "T_flange_ee": flange_ee.tolist(),
        },
    )
    assert np.allclose(report["candidates"][0]["p_ee_m"], [0.11, 0.02, -0.104])
    assert not report["physical_closure_verified"]


def test_mesh_scene_rotation_is_not_silently_ignored(module, tmp_path):
    path = tmp_path / "mesh.dae"
    path.write_text("""<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema">
    <asset><unit meter="1"/><up_axis>Z_UP</up_axis></asset>
    <library_visual_scenes><visual_scene><node><matrix>0 -1 0 0 1 0 0 0 0 0 1 0 0 0 0 1</matrix></node></visual_scene></library_visual_scenes>
    </COLLADA>""")
    with pytest.raises(ValueError, match="Non-identity"):
        module.mesh_vertices(path)


def test_reference_registration_recovers_rigid_transform(module):
    """Recover known installation yaw/translation from an asymmetric base cloud."""
    solver = importlib.import_module("solve_robotiq_reference_tip")
    rng = np.random.default_rng(12)
    source = rng.uniform([-0.04, -0.025, 0], [0.025, 0.035, 0.09], (1000, 3))
    rotation = np.diag([-1.0, -1.0, 1.0])
    shift = np.array([0.0001, -0.0002, 0.008])
    target = source @ rotation.T + shift
    transform, stats = solver.register_base(source, target, np.pi)
    assert np.allclose(transform[:3, :3], rotation, atol=1e-8)
    assert np.allclose(transform[:3, 3], shift, atol=1e-8)
    assert stats["vertex_distance_p95_mm"] < 1e-6


def test_reference_reader_composes_nested_transforms(module, tmp_path):
    """Preserve nested CAD placements instead of using only the URDF visual yaw."""
    solver = importlib.import_module("solve_robotiq_reference_tip")
    mesh = tmp_path / "nested.dae"
    mesh.write_text("""<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema">
    <asset><unit meter="1"/><up_axis>Y_UP</up_axis></asset>
    <library_geometries><geometry id="g"><mesh>
      <source id="pos"><float_array>0 0 0 1 0 0 0 1 0</float_array></source>
      <vertices><input semantic="POSITION" source="#pos"/></vertices>
    </mesh></geometry></library_geometries>
    <library_visual_scenes><visual_scene><node name="parent">
      <matrix>1 0 0 0 0 1 0 0 0 0 1 0.008 0 0 0 1</matrix>
      <node name="child"><matrix>0 -1 0 0 1 0 0 0 0 0 1 0 0 0 0 1</matrix>
        <instance_geometry url="#g"/>
      </node>
    </node></visual_scene></library_visual_scenes></COLLADA>""")
    parts = solver.assembly_parts(mesh)
    assert len(parts) == 1
    assert parts[0][0] == "child"
    assert np.allclose(parts[0][1], [[0, 0, 0.008], [0, 1, 0.008], [-1, 0, 0.008]])
