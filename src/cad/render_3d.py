"""Geometry-derived 3D scene planning, Gmsh/OCC STEP tessellation, and Blender Cycles launcher."""

from __future__ import annotations

import json
import math
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

import numpy as np

from src.cad.geometry_model import RadialMotorCadGeometry
from src.cad.render_common import PART_COLORS
from src.cad.step_exporter import _gmsh_session, _require_gmsh

BLENDER_SETUP_INSTRUCTIONS = (
    "Blender Cycles (bpy) is required for 3D CAD rendering (no fallback renderer is used).\n"
    "Set up a dedicated Python 3.11 environment in .venv-render/ (gitignored):\n"
    "  /opt/homebrew/bin/python3.11 -m venv .venv-render\n"
    "  .venv-render/bin/pip install bpy==4.5.18 numpy==1.26.4 Pillow\n"
    "Then re-run scripts/render_cad.py."
)

# Canonical 3D scene names produced by the reusable CAD image pipeline.
SCENE_NAMES_3D: tuple[str, ...] = (
    "motor_cutaway_isometric",
    "motor_exploded_isometric",
    "rotor_isometric",
    "rotor_section_isometric",
    "stator_isometric",
    "stator_core_isometric",
)

RENDER_PRESETS_3D: dict[str, dict[str, int]] = {
    "draft": {"width": 1200, "dpi": 150, "samples": 24, "shadow_samples": 12},
    "final": {"width": 3600, "dpi": 300, "samples": 160, "shadow_samples": 48},
}


@dataclass(frozen=True)
class TessellationJob:
    """One STEP part tessellation job (optionally with an OCC wedge cut)."""

    step_part: str
    mesh_name: str
    cut: tuple[float, float, float, float] | None
    cut_radius_mm: float


@dataclass(frozen=True)
class Scene3DSpec:
    """One 3D isometric scene definition referencing tessellated mesh names."""

    name: str
    parts: tuple[tuple[str, str, float], ...]  # (mesh_name, material_key, axial_offset_dz_mm)


@dataclass(frozen=True)
class Render3DPlan:
    """Single source of truth pairing every 3D scene with the exact tessellation jobs it needs."""

    jobs: tuple[TessellationJob, ...]
    scenes: tuple[Scene3DSpec, ...]


def build_3d_scene_plan(
    geom: RadialMotorCadGeometry,
    available_step_parts: set[str] | None = None,
) -> Render3DPlan:
    """Derive 3D cut planes, exploded spacing, and tessellation jobs directly from ``geom``."""
    l_stk_mm = geom.active_stack_length_m * 1000.0
    l_env_mm = geom.total_axial_envelope_m * 1000.0
    l_shaft_mm = geom.resolved_total_shaft_length_m * 1000.0
    l_ew_max_mm = max(geom.end_winding_overhang_de_m, geom.end_winding_overhang_nde_m) * 1000.0
    r_hs_mm = 0.5 * geom.housing_outer_diameter_m * 1000.0
    cut_radius_mm = max(1.5 * r_hs_mm + 20.0, 50.0)

    slot_pitch_deg = 360.0 / geom.num_slots
    # Cut cleanly through ~1/4 sector aligned midway between slot centers so teeth remain clean.
    half_slot = 0.5 * slot_pitch_deg
    a_cut = -half_slot
    b_cut = 90.0 + half_slot

    z_env_lim = max(0.5 * l_env_mm + 25.0, 0.5 * l_shaft_mm + 25.0)
    z_stk_lim = 0.5 * l_stk_mm + 25.0
    z_ew_front_cut = 0.5 * l_stk_mm

    def _has_part(part: str) -> bool:
        if available_step_parts is not None and part not in available_step_parts:
            return False
        if part == "rotor_sleeve":
            return geom.sleeve_thickness_m > 0.0
        return True

    has_housing = _has_part("housing_envelope")
    has_winding = _has_part("winding_envelope")
    has_sleeve = _has_part("rotor_sleeve")
    is_inner = geom.flux_direction == "radial_inner_rotor"

    # Sequential non-overlapping axial exploded offsets derived purely from part lengths.
    gap_mm = max(0.35 * l_stk_mm, 35.0)
    z_housing = -(0.5 * l_env_mm + 0.5 * l_stk_mm + gap_mm)
    z_stator = 0.0
    z_wind = 0.0
    cursor = 0.5 * l_stk_mm + l_ew_max_mm + gap_mm
    z_sleeve = 0.0
    if has_sleeve:
        z_sleeve = cursor + 0.5 * l_stk_mm
        cursor = z_sleeve + 0.5 * l_stk_mm + gap_mm
    z_mag = cursor + 0.5 * l_stk_mm
    cursor = z_mag + 0.5 * l_stk_mm + gap_mm
    z_core_shaft = cursor + 0.5 * max(l_stk_mm, l_shaft_mm)

    # Sleeve cutaway angle slightly wider than quarter so magnets peek cleanly underneath.
    pole_half_deg = 90.0 / max(geom.pole_pairs, 1)
    slv_a0 = -min(pole_half_deg, 25.0)
    slv_a1 = 90.0 + min(pole_half_deg, 25.0)

    # Build scenes first, then register the exact set of tessellation jobs they reference.
    cutaway_parts: list[tuple[str, str, float]] = []
    if has_housing:
        cutaway_parts.append(("housing_cut", "housing", 0.0))
    if is_inner:
        cutaway_parts.append(("stator_cut", "stator", 0.0))
        if has_winding:
            cutaway_parts.append(("wind_cut", "copper", 0.0))
        if has_sleeve:
            cutaway_parts.append(("sleeve_cut", "sleeve", 0.0))
        cutaway_parts.extend([
            ("mag", "mag", 0.0),
            ("core", "core", 0.0),
            ("shaft", "shaft", 0.0),
        ])
    else:
        cutaway_parts.extend([
            ("core_q", "core", 0.0),
            ("mag", "mag", 0.0),
            ("stator", "stator", 0.0),
        ])
        if has_winding:
            cutaway_parts.append(("wind_front", "copper", 0.0))
        cutaway_parts.append(("shaft", "shaft", 0.0))

    exploded_parts: list[tuple[str, str, float]] = []
    if has_housing:
        exploded_parts.append(("housing", "housing", z_housing))
    exploded_parts.append(("stator", "stator", z_stator))
    if has_winding:
        exploded_parts.append(("wind", "copper", z_wind))
    if has_sleeve:
        exploded_parts.append(("sleeve", "sleeve", z_sleeve))
    exploded_parts.extend([
        ("mag", "mag", z_mag),
        ("core_q", "core", z_core_shaft),
        ("shaft", "shaft", z_core_shaft),
    ])

    rotor_parts: list[tuple[str, str, float]] = []
    if has_sleeve:
        rotor_parts.append(("sleeve_cut", "sleeve", 0.0))
    if is_inner:
        rotor_parts.extend([
            ("mag", "mag", 0.0),
            ("core", "core", 0.0),
            ("shaft", "shaft", 0.0),
        ])
    else:
        rotor_parts.extend([
            ("core_q", "core", 0.0),
            ("mag_q", "mag", 0.0),
            ("shaft", "shaft", 0.0),
        ])

    rotor_section_parts: list[tuple[str, str, float]] = []
    if has_sleeve:
        rotor_section_parts.append(("sleeve_q", "sleeve", 0.0))
    # Always keep shaft uncut and quarter-cut rotor core + magnets so the rotor-to-shaft joint is visible.
    rotor_section_parts.extend([
        ("mag_q", "mag", 0.0),
        ("core_q", "core", 0.0),
        ("shaft", "shaft", 0.0),
    ])

    stator_parts: list[tuple[str, str, float]] = [("stator", "stator", 0.0)]
    if has_winding:
        stator_parts.append(("wind_front", "copper", 0.0))

    scenes: tuple[Scene3DSpec, ...] = (
        Scene3DSpec("motor_cutaway_isometric", tuple(cutaway_parts)),
        Scene3DSpec("motor_exploded_isometric", tuple(exploded_parts)),
        Scene3DSpec("rotor_isometric", tuple(rotor_parts)),
        Scene3DSpec("rotor_section_isometric", tuple(rotor_section_parts)),
        Scene3DSpec("stator_isometric", tuple(stator_parts)),
        Scene3DSpec("stator_core_isometric", (("stator", "stator", 0.0),)),
    )

    job_registry: dict[str, TessellationJob] = {
        "housing": TessellationJob("housing_envelope", "housing", None, cut_radius_mm),
        "housing_cut": TessellationJob(
            "housing_envelope", "housing_cut", (a_cut, b_cut, -z_env_lim, z_env_lim), cut_radius_mm
        ),
        "stator": TessellationJob("stator_core", "stator", None, cut_radius_mm),
        "stator_cut": TessellationJob(
            "stator_core", "stator_cut", (a_cut, b_cut, -z_stk_lim, z_stk_lim), cut_radius_mm
        ),
        "wind": TessellationJob("winding_envelope", "wind", None, cut_radius_mm),
        "wind_cut": TessellationJob(
            "winding_envelope", "wind_cut", (a_cut, b_cut, -z_env_lim, z_env_lim), cut_radius_mm
        ),
        "wind_front": TessellationJob(
            "winding_envelope", "wind_front", (a_cut, b_cut, z_ew_front_cut, z_env_lim), cut_radius_mm
        ),
        "core": TessellationJob("rotor_core", "core", None, cut_radius_mm),
        "core_q": TessellationJob(
            "rotor_core", "core_q", (0.0, 90.0, -z_env_lim, z_env_lim), cut_radius_mm
        ),
        "shaft": TessellationJob("rotor_shaft", "shaft", None, cut_radius_mm),
        "mag": TessellationJob("rotor_magnets", "mag", None, cut_radius_mm),
        "mag_q": TessellationJob(
            "rotor_magnets", "mag_q", (0.0, 90.0, -z_env_lim, z_env_lim), cut_radius_mm
        ),
        "sleeve": TessellationJob("rotor_sleeve", "sleeve", None, cut_radius_mm),
        "sleeve_cut": TessellationJob(
            "rotor_sleeve",
            "sleeve_cut",
            (slv_a0, slv_a1, -0.25 * l_stk_mm, z_stk_lim),
            cut_radius_mm,
        ),
        "sleeve_q": TessellationJob(
            "rotor_sleeve", "sleeve_q", (0.0, 90.0, -z_env_lim, z_env_lim), cut_radius_mm
        ),
    }

    needed_names: list[str] = []
    seen: set[str] = set()
    for sc in scenes:
        for mesh_name, _, _ in sc.parts:
            if mesh_name not in seen:
                seen.add(mesh_name)
                needed_names.append(mesh_name)
    jobs = tuple(job_registry[name] for name in needed_names)
    return Render3DPlan(jobs=jobs, scenes=scenes)


def extract_tessellation_arrays(
    step_path: Path,
    *,
    cut: tuple[float, float, float, float] | None = None,
    cut_radius_mm: float = 300.0,
    curvature_points: int = 120,
    edge_min_adjacent_faces: int = 2,
) -> dict[str, np.ndarray]:
    """Tessellate one STEP file via Gmsh OCC and return ``V, F, S, E, EL`` arrays.

    By default ``edge_min_adjacent_faces=2`` keeps EVERY curve bordering two or more faces
    (including 3- and 4-face joints between axially segmented magnets on quarter-cut planes),
    skipping only cylinder seams (which border a single face).
    """
    if not step_path.is_file():
        raise FileNotFoundError(f"STEP file not found: {step_path}")
    gmsh = _require_gmsh()
    with _gmsh_session("render_tess"):
        occ = gmsh.model.occ
        imported = occ.importShapes(str(step_path))
        vols = [t for t in imported if t[0] == 3]
        if not vols:
            raise ValueError(f"No 3D solids found in STEP file: {step_path}")
        if cut is not None:
            a0, a1, z0, z1 = cut
            wedge = occ.addCylinder(
                0.0, 0.0, z0, 0.0, 0.0, z1 - z0, cut_radius_mm, angle=math.radians(a1 - a0)
            )
            occ.rotate([(3, wedge)], 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, math.radians(a0))
            vols, _ = occ.cut(vols, [(3, wedge)])
        occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", curvature_points)
        gmsh.option.setNumber("Mesh.MeshSizeMax", max(cut_radius_mm / 7.5, 10.0))
        gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0)
        gmsh.model.mesh.generate(2)

        verts: list[np.ndarray] = []
        faces: list[np.ndarray] = []
        solids: list[np.ndarray] = []
        edges: list[np.ndarray] = []
        offset = 0
        for _, sol in gmsh.model.getEntities(3):
            for _, surf in gmsh.model.getBoundary([(3, sol)], oriented=False):
                tags, xyz, _ = gmsh.model.mesh.getNodes(2, surf, includeBoundary=True)
                if len(tags) == 0:
                    continue
                tags, ix = np.unique(tags, return_index=True)
                xyz = xyz.reshape(-1, 3)[ix]
                etypes, _, enodes = gmsh.model.mesh.getElements(2, surf)
                tri_chunks = [e for t, e in zip(etypes, enodes) if t == 2]
                if not tri_chunks:
                    continue
                tri = np.concatenate(tri_chunks).reshape(-1, 3)
                f = np.searchsorted(tags, tri)
                verts.append(xyz)
                faces.append(f + offset)
                solids.append(np.full(len(f), sol, dtype=np.int32))
                offset += len(xyz)

        for _, curve in gmsh.model.getEntities(1):
            up, _ = gmsh.model.getAdjacencies(1, curve)
            if len(up) < edge_min_adjacent_faces:
                continue
            b = gmsh.model.getParametrizationBounds(1, curve)
            k = 2 if gmsh.model.getType(1, curve) == "Line" else 97
            pts = gmsh.model.getValue(1, curve, np.linspace(b[0][0], b[1][0], k)).reshape(-1, 3)
            edges.append(pts)

        if not verts or not faces:
            raise ValueError(f"Tessellation produced zero triangles for {step_path}")
        edge_pts = np.concatenate(edges) if edges else np.empty((0, 3), dtype=float)
        edge_lens = np.array([len(e) for e in edges], dtype=np.int32)
        return {
            "V": np.concatenate(verts),
            "F": np.concatenate(faces).astype(np.int32),
            "S": np.concatenate(solids).astype(np.int32),
            "E": edge_pts,
            "EL": edge_lens,
        }


def tessellate_step_to_npz(
    step_path: Path,
    out_npz: Path,
    *,
    cut: tuple[float, float, float, float] | None = None,
    cut_radius_mm: float = 300.0,
    curvature_points: int = 120,
) -> dict[str, int]:
    """Tessellate one STEP part and write a compressed-free ``.npz`` mesh archive."""
    arrays = extract_tessellation_arrays(
        step_path,
        cut=cut,
        cut_radius_mm=cut_radius_mm,
        curvature_points=curvature_points,
        edge_min_adjacent_faces=2,
    )
    out_npz.parent.mkdir(parents=True, exist_ok=True)
    np.savez(out_npz, **arrays)
    return {
        "vertices": int(len(arrays["V"])),
        "triangles": int(len(arrays["F"])),
        "edges": int(len(arrays["EL"])),
        "solids": int(len(np.unique(arrays["S"]))),
    }


def tessellate_plan(plan: Render3DPlan, step_dir: Path, mesh_dir: Path) -> list[Path]:
    """Execute every tessellation job in ``plan`` into ``mesh_dir``."""
    mesh_dir.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    for job in plan.jobs:
        step_path = step_dir / f"{job.step_part}.step"
        out_npz = mesh_dir / f"{job.mesh_name}.npz"
        tessellate_step_to_npz(
            step_path,
            out_npz,
            cut=job.cut,
            cut_radius_mm=job.cut_radius_mm,
        )
        written.append(out_npz)
    return written


def _python_has_bpy(py_exe: Path) -> bool:
    if not py_exe.is_file():
        return False
    try:
        proc = subprocess.run(
            [str(py_exe), "-c", "import bpy, numpy, PIL"],
            capture_output=True,
            text=True,
            timeout=20,
        )
        return proc.returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def find_blender_python(
    explicit: Path | None = None,
    project_root: Path | None = None,
) -> Path | None:
    """Locate a Python interpreter capable of importing ``bpy``, ``numpy``, and ``PIL``."""
    candidates: list[Path] = []
    if explicit is not None:
        candidates.append(explicit)
    root = Path(__file__).resolve().parents[2] if project_root is None else project_root
    candidates.extend([
        root / ".venv-render" / "bin" / "python",
        Path(sys.executable),
    ])
    py311 = shutil.which("python3.11")
    if py311:
        candidates.append(Path(py311))
    seen: set[str] = set()
    for cand in candidates:
        key = str(cand)
        if key in seen:
            continue
        seen.add(key)
        if _python_has_bpy(cand):
            return cand
    return None


def run_blender_render(
    plan: Render3DPlan,
    mesh_dir: Path,
    out_dir: Path,
    magnet_angles_path: Path,
    *,
    mode: Literal["draft", "final"] = "final",
    blender_python: Path | None = None,
    project_root: Path | None = None,
    scene_filter: list[str] | None = None,
) -> list[Path]:
    """Run Blender Cycles headless worker to render 3D isometric scenes into ``out_dir``.

    Raises ``RuntimeError`` with setup instructions if ``bpy`` is unavailable (no fallback renderer).
    """
    py_exe = find_blender_python(explicit=blender_python, project_root=project_root)
    if py_exe is None:
        raise RuntimeError(BLENDER_SETUP_INSTRUCTIONS)

    preset = RENDER_PRESETS_3D[mode]
    scenes_to_run = [
        sc for sc in plan.scenes if (scene_filter is None or sc.name in scene_filter)
    ]
    if not scenes_to_run:
        raise ValueError(f"No 3D scenes matched filter={scene_filter!r}.")

    out_dir.mkdir(parents=True, exist_ok=True)
    spec_path = mesh_dir / "render_3d_job.json"
    spec_payload: dict[str, Any] = {
        "mesh_dir": str(mesh_dir.resolve()),
        "out_dir": str(out_dir.resolve()),
        "magnet_angles_path": str(magnet_angles_path.resolve()),
        "width": preset["width"],
        "dpi": preset["dpi"],
        "samples": preset["samples"],
        "shadow_samples": preset["shadow_samples"],
        "part_colors": PART_COLORS,
        "scenes": [
            {
                "name": sc.name,
                "parts": [
                    {"mesh": m, "material": mat, "dz_mm": dz} for m, mat, dz in sc.parts
                ],
            }
            for sc in scenes_to_run
        ],
    }
    spec_path.write_text(json.dumps(spec_payload, indent=2) + "\n", encoding="utf-8")

    worker_script = Path(__file__).resolve().with_name("blender_worker.py")
    proc = subprocess.run(
        [str(py_exe), str(worker_script), str(spec_path)],
        capture_output=True,
        text=True,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"Blender Cycles render failed (exit {proc.returncode}):\n"
            f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        )
    return [out_dir / f"{sc.name}.png" for sc in scenes_to_run]
