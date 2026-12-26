"""Tessellate Stage 7 STEP files and export CAD magnetisation metadata for Blender rendering.

Adapted from the original scratchpad tessellation script with temporary paths removed.

Usage::

    .venv/bin/python scripts/render_cad_tessellate.py --all --mesh-dir /tmp/fe_s13_cad_mesh
    .venv/bin/python scripts/render_cad_tessellate.py --mesh-dir /tmp/fe_s13_cad_mesh rotor_magnets mag
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import gmsh
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

STEP_DIR = PROJECT_ROOT / "docs" / "deliverables" / "cad" / "step"
DEFAULT_MESH_DIR = Path("/tmp/fe_s13_cad_mesh")

# Exact part/cut definitions matching the published isometric renders in docs/deliverables/cad/render/.
A_CUT = -3.75
B_CUT = 93.75
DEFAULT_JOBS: list[tuple[str, str, tuple[float, float, float, float] | None]] = [
    ("housing_envelope", "housing", None),
    ("housing_envelope", "housing_cut", (A_CUT, B_CUT, -200.0, 200.0)),
    ("stator_core", "stator", None),
    ("stator_core", "stator_cut", (A_CUT, B_CUT, -100.0, 100.0)),
    ("winding_envelope", "wind", None),
    ("winding_envelope", "wind_cut", (A_CUT, B_CUT, -200.0, 200.0)),
    ("winding_envelope", "wind_front", (A_CUT, B_CUT, 75.0, 200.0)),
    ("rotor_core", "core", None),
    ("rotor_core", "core_q", (0.0, 90.0, -200.0, 200.0)),
    ("rotor_shaft", "shaft", None),
    ("rotor_magnets", "mag", None),
    ("rotor_magnets", "mag_q", (0.0, 90.0, -200.0, 200.0)),
    ("rotor_sleeve", "sleeve", None),
    ("rotor_sleeve", "sleeve_cut", (-22.5, 112.5, -20.0, 100.0)),
    ("rotor_sleeve", "sleeve_q", (0.0, 90.0, -200.0, 200.0)),
]


def _classify_magnet_direction(m_rel_deg: float) -> str:
    """Classify relative magnetisation angle into outward, inward, or tangential."""
    mag_rel = abs(m_rel_deg)
    if mag_rel < 45.0:
        return "outward"
    if abs(mag_rel - 180.0) < 45.0:
        return "inward"
    return "tangential"


def export_magnet_angles_json(out_path: Path) -> None:
    """Write per-block magnetisation angles directly from the frozen CAD model."""
    from src.cad.geometry_model import (
        _angle_diff_mod360_deg,
        _magnet_loop_center_angle_deg,
        build_motor_2d_profiles,
    )
    from src.config_loader import load_design_requirements
    from src.fea.mesh_generator import DEFAULT_CANDIDATE_PATH, DEFAULT_CONFIG_PATH
    from src.postproc.build_stage7_deliverables import build_frozen_cad_geometry

    cfg = load_design_requirements(PROJECT_ROOT / DEFAULT_CONFIG_PATH)
    cand = json.loads((PROJECT_ROOT / DEFAULT_CANDIDATE_PATH).read_text(encoding="utf-8"))
    geom = build_frozen_cad_geometry(cfg, cand)
    profiles = build_motor_2d_profiles(geom)

    blocks: list[dict[str, float | str]] = []
    for lp in profiles.magnet_loops:
        if lp.magnetization_angle_rad is None:
            raise ValueError(f"CAD magnet loop {lp.label} is missing magnetization_angle_rad.")
        c_deg = _magnet_loop_center_angle_deg(lp)
        m_glob_deg = math.degrees(lp.magnetization_angle_rad)
        m_rel_deg = _angle_diff_mod360_deg(m_glob_deg, c_deg)
        blocks.append(
            {
                "label": lp.label,
                "theta_center_deg": c_deg,
                "m_angle_from_radial_deg": m_rel_deg,
                "m_global_angle_deg": m_glob_deg,
                "category": _classify_magnet_direction(m_rel_deg),
            }
        )
    out_path.write_text(json.dumps({"blocks": blocks}, indent=2) + "\n", encoding="utf-8")
    print(f"magnet_angles.json blocks={len(blocks)}", flush=True)


def tessellate_part(
    part: str,
    outname: str,
    mesh_dir: Path,
    cut: tuple[float, float, float, float] | None = None,
) -> None:
    """Tessellate one STEP part, optionally removing an angular wedge."""
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.option.setNumber("General.NumThreads", 1)
        occ = gmsh.model.occ
        v = occ.importShapes(str(STEP_DIR / f"{part}.step"))
        v = [t for t in v if t[0] == 3]
        if cut is not None:
            a0, a1, z0, z1 = cut
            w = occ.addCylinder(0.0, 0.0, z0, 0.0, 0.0, z1 - z0, 300.0, angle=math.radians(a1 - a0))
            occ.rotate([(3, w)], 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, math.radians(a0))
            v, _ = occ.cut(v, [(3, w)])
        occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 120)
        gmsh.option.setNumber("Mesh.MeshSizeMax", 40)
        gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0)
        gmsh.model.mesh.generate(2)

        verts: list[np.ndarray] = []
        faces: list[np.ndarray] = []
        solids: list[np.ndarray] = []
        edges: list[np.ndarray] = []
        n = 0
        for _, sol in gmsh.model.getEntities(3):
            for _, s in gmsh.model.getBoundary([(3, sol)], oriented=False):
                tags, xyz, _ = gmsh.model.mesh.getNodes(2, s, includeBoundary=True)
                tags, ix = np.unique(tags, return_index=True)
                xyz = xyz.reshape(-1, 3)[ix]
                et, _, en = gmsh.model.mesh.getElements(2, s)
                tri = np.concatenate([e for t, e in zip(et, en) if t == 2]).reshape(-1, 3)
                f = np.searchsorted(tags, tri)
                verts.append(xyz)
                faces.append(f + n)
                solids.append(np.full(len(f), sol))
                n += len(xyz)
        for _, c in gmsh.model.getEntities(1):
            up, _ = gmsh.model.getAdjacencies(1, c)
            if len(up) < 2:
                continue  # cylinder seam (one face), not a real edge; joints between touching solids have 3+
            b = gmsh.model.getParametrizationBounds(1, c)
            k = 2 if gmsh.model.getType(1, c) == "Line" else 97
            edges.append(gmsh.model.getValue(1, c, np.linspace(b[0][0], b[1][0], k)).reshape(-1, 3))

        np.savez(
            mesh_dir / f"{outname}.npz",
            V=np.concatenate(verts),
            F=np.concatenate(faces),
            S=np.concatenate(solids),
            E=np.concatenate(edges),
            EL=np.array([len(e) for e in edges]),
        )
        print(
            outname,
            "tris",
            sum(map(len, faces)),
            "edges",
            len(edges),
            "solids",
            len(gmsh.model.getEntities(3)),
            flush=True,
        )
    finally:
        gmsh.finalize()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mesh-dir", type=Path, default=DEFAULT_MESH_DIR)
    parser.add_argument("--all", action="store_true", help="Tessellate all standard scenes and export magnet angles.")
    parser.add_argument("part", nargs="?", help="STEP part basename without .step")
    parser.add_argument("outname", nargs="?", help="Output .npz basename")
    parser.add_argument("cut", nargs="*", type=float, help="Optional angular cut: a0 a1 zmin zmax")
    args = parser.parse_args()

    args.mesh_dir.mkdir(parents=True, exist_ok=True)
    if args.all:
        for part, outname, cut in DEFAULT_JOBS:
            tessellate_part(part, outname, args.mesh_dir, cut=cut)
        export_magnet_angles_json(args.mesh_dir / "magnet_angles.json")
        return 0

    if not args.part or not args.outname:
        parser.error("Provide --all or <part> <outname> [a0 a1 zmin zmax].")
    if args.cut and len(args.cut) != 4:
        parser.error("cut requires exactly 4 numbers: a0 a1 zmin zmax.")
    cut_tuple = tuple(args.cut) if args.cut else None
    tessellate_part(args.part, args.outname, args.mesh_dir, cut=cut_tuple)  # type: ignore[arg-type]
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
