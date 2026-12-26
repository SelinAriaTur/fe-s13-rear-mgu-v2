"""Checks that the CAD render scripts colour the Halbach magnets as the FEA magnetises them."""

from __future__ import annotations

import ast
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

pytest.importorskip("gmsh")
pytest.importorskip("ezdxf")

import render_cad_2d  # noqa: E402
import render_cad_tessellate as tess  # noqa: E402

FEA_METADATA = ROOT / "docs" / "stage_outputs" / "6.2_mesh_metadata.json"


def _wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _fea_categories() -> dict[float, str]:
    """Block centre angle -> direction, from the FEA global magnetisation angle."""
    segs = json.loads(FEA_METADATA.read_text(encoding="utf-8"))["full_360"]["magnet_segments"]
    out = {}
    for s in segs:
        c = float(s["theta_center_deg"]) % 360.0
        radial = math.cos(math.radians(float(s["m_global_angle_deg"]) - c))
        out[c] = "outward" if radial > 0.7 else "inward" if radial < -0.7 else "tangential"
    return out


def _fea_category_at(deg: float) -> str:
    fea = _fea_categories()
    c = min(fea, key=lambda k: abs(_wrap(k - deg)))
    assert abs(_wrap(c - deg)) < 1.0
    return fea[c]


def test_render_block_categories_match_fea(tmp_path: Path) -> None:
    out = tmp_path / "magnet_angles.json"
    tess.export_magnet_angles_json(out)
    blocks_3d = json.loads(out.read_text(encoding="utf-8"))["blocks"]
    blocks_2d = render_cad_2d._load_cad_magnet_blocks()
    assert len(blocks_3d) == len(blocks_2d) == len(_fea_categories()) == 16
    for b in [*blocks_3d, *blocks_2d]:
        assert str(b["category"]).lower() == _fea_category_at(float(b["theta_center_deg"]))

    order = [str(b["category"]) for b in sorted(blocks_3d, key=lambda b: float(b["theta_center_deg"]) % 360.0)]
    assert order == ["outward", "tangential", "inward", "tangential"] * 4


def test_quarter_cut_magnets_keep_axial_joint_lines(tmp_path: Path) -> None:
    """Joints between axial magnet segments must be drawn on both cut faces (theta = 0 and 90 deg)."""
    job = next(j for j in tess.DEFAULT_JOBS if j[1] == "mag_q")
    tess.tessellate_part(job[0], job[1], tmp_path, cut=job[2])
    d = np.load(tmp_path / "mag_q.npz")
    z_vertices = np.unique(np.round(d["V"][:, 2], 3))
    z_joints = [z for z in z_vertices[1:-1] if np.isclose(d["E"][:, 2], z, atol=1e-3).any()]
    assert z_joints, "magnets are expected to be axially segmented"
    curves = np.split(d["E"], np.cumsum(d["EL"])[:-1])
    for axis in (1, 0):  # y = 0 face, then x = 0 face
        for z in z_joints:
            assert any(
                np.allclose(c[:, axis], 0.0, atol=0.02)  # blocks sit half a 0.01 mm joint off the plane
                and np.allclose(c[:, 2], z, atol=1e-3)
                and np.linalg.norm(c[-1] - c[0]) > 5.0
                for c in curves
            ), f"no joint line at z={z} mm on the {'y' if axis else 'x'}=0 cut face"


def test_every_blender_scene_mesh_is_tessellated() -> None:
    """bpy is not installed in the project venv, so read SCENES from the source."""
    tree = ast.parse((ROOT / "scripts" / "render_cad_blender.py").read_text(encoding="utf-8"))
    scenes = next(
        ast.literal_eval(n.value)
        for n in tree.body
        if isinstance(n, ast.AnnAssign) and getattr(n.target, "id", "") == "SCENES"
    )
    available = {j[1] for j in tess.DEFAULT_JOBS}
    needed = {item[0] for scene in scenes.values() for item in scene}
    assert needed <= available, f"missing meshes: {needed - available}"
