"""Gmsh OpenCASCADE 3D STEP AP214 (mm) exporter and round-trip CAD verifier."""

from __future__ import annotations

import hashlib
import json
import math
import uuid
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterator

gmsh: Any = None


def _require_gmsh() -> Any:
    """Lazily import gmsh on demand; raise a clear ImportError naming the optional extra."""
    global gmsh
    if gmsh is not None:
        return gmsh
    try:
        import gmsh as _gmsh  # type: ignore[import-untyped]
    except ImportError as exc:
        raise ImportError(
            "gmsh is required for 3D STEP CAD export and verification. "
            "Install optional extra: pip install -e '.[cad]' (or '.[all]')."
        ) from exc
    gmsh = _gmsh
    return gmsh

from src.cad.dxf_exporter import export_dxf_package
from src.cad.geometry_model import (
    ArcSegment2D,
    CadFileRecord,
    ClosedLoop2D,
    LineSegment2D,
    Point2D,
    RadialMotorCadGeometry,
    _build_single_slot_points,
    build_motor_2d_profiles,
    compute_geometry_volumes_m3,
    resolve_hub_web_lighten_geometry,
)


@dataclass(frozen=True)
class StepVerificationResult:
    """Round-trip OpenCASCADE STEP AP214 verification result."""

    path: str
    passed: bool
    has_iso_header: bool
    has_mm_units: bool
    solid_count: int
    total_volume_m3: float
    bbox_min_mm: tuple[float, float, float]
    bbox_max_mm: tuple[float, float, float]
    errors: tuple[str, ...]


@dataclass(frozen=True)
class AssemblyInterferencePair:
    """Single overlapping pair of named 3D CAD solids."""

    part_a: str
    part_b: str
    overlap_volume_m3: float

    @property
    def overlap_volume_cm3(self) -> float:
        return self.overlap_volume_m3 * 1e6

    def to_dict(self) -> dict[str, Any]:
        return {
            "part_a": self.part_a,
            "part_b": self.part_b,
            "overlap_volume_m3": self.overlap_volume_m3,
            "overlap_volume_cm3": round(self.overlap_volume_cm3, 6),
        }


@dataclass(frozen=True)
class AssemblyInterferenceResult:
    """Result of pairwise OpenCASCADE 3D interference/clash checking."""

    passed: bool
    pairs_checked: int
    tolerance_m3: float
    interferences: tuple[AssemblyInterferencePair, ...]
    total_overlap_m3: float


@dataclass(frozen=True)
class CadExportManifest:
    """Complete manifest of exported 2D DXF and 3D STEP CAD files and volume checks."""

    project_name: str
    topology: str
    units: str
    dxf_files: tuple[CadFileRecord, ...]
    step_files: tuple[CadFileRecord, ...]
    analytical_volumes_m3: dict[str, float]
    cad_volumes_m3: dict[str, float]
    true_magnet_axial_segments: int
    exported_magnet_axial_segments: int
    manifest_path: str
    assembly_interference_passed: bool = True
    interference_pairs: tuple[dict[str, Any], ...] = ()


@contextmanager
def _gmsh_session(model_name_prefix: str = "em_cad") -> Iterator[None]:
    """Safely manage Gmsh lifecycle in mm OCC units without breaking caller state."""
    _gmsh = _require_gmsh()
    already_initialized = bool(_gmsh.isInitialized())
    if not already_initialized:
        _gmsh.initialize()
    _gmsh.option.setNumber("General.Terminal", 0)
    _gmsh.option.setString("Geometry.OCCTargetUnit", "MM")
    model_name = f"{model_name_prefix}_{uuid.uuid4().hex[:8]}"
    _gmsh.model.add(model_name)
    try:
        yield
    finally:
        try:
            _gmsh.model.setCurrent(model_name)
            _gmsh.model.remove()
        except Exception:
            pass
        if not already_initialized:
            _gmsh.finalize()


def _occ_annulus_face(r_in_mm: float, r_out_mm: float) -> list[tuple[int, int]]:
    d_out = gmsh.model.occ.addDisk(0.0, 0.0, 0.0, r_out_mm, r_out_mm)
    if r_in_mm <= 1e-6:
        return [(2, d_out)]
    d_in = gmsh.model.occ.addDisk(0.0, 0.0, 0.0, r_in_mm, r_in_mm)
    res, _ = gmsh.model.occ.cut([(2, d_out)], [(2, d_in)])
    return [dt for dt in res if dt[0] == 2]


def _occ_extrude_faces_z(
    faces: list[tuple[int, int]],
    z_start_mm: float,
    dz_mm: float,
) -> list[tuple[int, int]]:
    if abs(z_start_mm) > 1e-12:
        gmsh.model.occ.translate(faces, 0.0, 0.0, z_start_mm)
    out = gmsh.model.occ.extrude(faces, 0.0, 0.0, dz_mm)
    return [dt for dt in out if dt[0] == 3]


def _occ_face_from_loop(loop: ClosedLoop2D) -> int:
    """Create a 2D OCC PlaneSurface from a ClosedLoop2D (converting m -> mm)."""
    # Expand arcs > 2.4 rad into two sub-arcs so OCC addCircleArc stays strictly < 180 deg
    expanded_segs: list[LineSegment2D | ArcSegment2D] = []
    for seg in loop.segments:
        if isinstance(seg, ArcSegment2D):
            dtheta = seg.end_angle_rad - seg.start_angle_rad
            if abs(dtheta) > 2.4:
                a_mid = 0.5 * (seg.start_angle_rad + seg.end_angle_rad)
                expanded_segs.append(
                    ArcSegment2D(seg.center, seg.radius_m, seg.start_angle_rad, a_mid, ccw=seg.ccw)
                )
                expanded_segs.append(
                    ArcSegment2D(seg.center, seg.radius_m, a_mid, seg.end_angle_rad, ccw=seg.ccw)
                )
                continue
        expanded_segs.append(seg)

    vertex_tags: list[int] = []
    for seg in expanded_segs:
        pt = seg.start
        vertex_tags.append(gmsh.model.occ.addPoint(pt.x_m * 1000.0, pt.y_m * 1000.0, 0.0))

    curve_tags: list[int] = []
    n = len(expanded_segs)
    for idx, seg in enumerate(expanded_segs):
        v0 = vertex_tags[idx]
        v1 = vertex_tags[(idx + 1) % n]
        if isinstance(seg, LineSegment2D):
            curve_tags.append(gmsh.model.occ.addLine(v0, v1))
        else:
            c_tag = gmsh.model.occ.addPoint(seg.center.x_m * 1000.0, seg.center.y_m * 1000.0, 0.0)
            curve_tags.append(gmsh.model.occ.addCircleArc(v0, c_tag, v1))

    cl = gmsh.model.occ.addCurveLoop(curve_tags)
    return gmsh.model.occ.addPlaneSurface([cl])


def _build_stator_core_solids(geom: RadialMotorCadGeometry) -> list[tuple[int, int]]:
    r_si_mm = 0.5 * geom.stator_inner_diameter_m * 1000.0
    r_so_mm = 0.5 * geom.stator_outer_diameter_m * 1000.0
    l_stk_mm = geom.active_stack_length_m * 1000.0

    annulus = _occ_annulus_face(r_si_mm, r_so_mm)
    slot_pts = _build_single_slot_points(geom)
    # Overhang bore points by 0.5 mm to guarantee clean non-tangent OCC boolean cut
    slot_mm: list[tuple[float, float]] = [(p.x_m * 1000.0, p.y_m * 1000.0) for p in slot_pts]
    if geom.flux_direction == "radial_inner_rotor":
        slot_mm[0] = (r_si_mm - 0.5, slot_mm[0][1])
        slot_mm[-1] = (r_si_mm - 0.5, slot_mm[-1][1])
    else:
        slot_mm[0] = (r_so_mm + 0.5, slot_mm[0][1])
        slot_mm[-1] = (r_so_mm + 0.5, slot_mm[-1][1])

    p_tags = [gmsh.model.occ.addPoint(x, y, 0.0) for x, y in slot_mm]
    l_tags = [gmsh.model.occ.addLine(p_tags[i], p_tags[(i + 1) % len(p_tags)]) for i in range(len(p_tags))]
    cl = gmsh.model.occ.addCurveLoop(l_tags)
    slot0 = gmsh.model.occ.addPlaneSurface([cl])

    slot_faces: list[tuple[int, int]] = [(2, slot0)]
    for k in range(1, geom.num_slots):
        copied = gmsh.model.occ.copy([(2, slot0)])
        gmsh.model.occ.rotate(copied, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, k * 2.0 * math.pi / geom.num_slots)
        slot_faces.extend(copied)

    slotted_faces, _ = gmsh.model.occ.cut(annulus, slot_faces)
    slotted_2d = [dt for dt in slotted_faces if dt[0] == 2]
    return _occ_extrude_faces_z(slotted_2d, -0.5 * l_stk_mm, l_stk_mm)


def _build_hub_web_solids(geom: RadialMotorCadGeometry) -> list[tuple[int, int]]:
    """Build annular bridging web(s) (with optional lightening holes) connecting shaft OD to hub ID."""
    if not geom.has_hub_web or geom.hub_web_axial_thickness_m is None:
        return []
    r_in_mm = 0.5 * geom.shaft_outer_diameter_m * 1000.0
    r_out_mm = 0.5 * geom.rotor_inner_diameter_m * 1000.0
    t_mm = geom.hub_web_axial_thickness_m * 1000.0
    achieved_frac = 0.0
    r_hole_mm = 0.0
    n_holes = 0
    if geom.hub_web_lighten_fraction > 0.0:
        achieved_frac, r_hole_m, n_holes = resolve_hub_web_lighten_geometry(
            geom.shaft_outer_diameter_m,
            geom.rotor_inner_diameter_m,
            geom.hub_web_lighten_fraction,
        )
        r_hole_mm = r_hole_m * 1000.0
    r_mid = 0.5 * (r_in_mm + r_out_mm)
    all_webs: list[tuple[int, int]] = []
    for z_c_m in geom.hub_web_z_centers_m:
        z_c_mm = z_c_m * 1000.0
        web_faces = _occ_annulus_face(r_in_mm, r_out_mm)
        web_solids = _occ_extrude_faces_z(web_faces, z_c_mm - 0.5 * t_mm, t_mm)
        if achieved_frac > 0.0:
            hole_tools: list[tuple[int, int]] = []
            for k in range(n_holes):
                ang = k * (2.0 * math.pi / n_holes)
                cx = r_mid * math.cos(ang)
                cy = r_mid * math.sin(ang)
                cyl = gmsh.model.occ.addCylinder(
                    cx, cy, z_c_mm - 0.5 * t_mm - 1.0, 0.0, 0.0, t_mm + 2.0, r_hole_mm
                )
                hole_tools.append((3, cyl))
            cut_web, _ = gmsh.model.occ.cut(web_solids, hole_tools)
            web_solids = [dt for dt in cut_web if dt[0] == 3]
        all_webs.extend(web_solids)
    return all_webs


def _build_rotor_core_solids(geom: RadialMotorCadGeometry) -> list[tuple[int, int]]:
    profiles = build_motor_2d_profiles(geom)
    l_stk_mm = geom.active_stack_length_m * 1000.0
    assert profiles.rotor_core_inner_circle is not None and profiles.rotor_core_outer_circle is not None
    r_in_mm = profiles.rotor_core_inner_circle.radius_m * 1000.0
    r_out_mm = profiles.rotor_core_outer_circle.radius_m * 1000.0
    if geom.axial_skew_steps > 1 and geom.total_skew_angle_mech_deg > 0.0 and profiles.ipm_pocket_loops:
        n_slices = geom.axial_skew_steps
        dz_mm = l_stk_mm / n_slices
        all_solids: list[tuple[int, int]] = []
        for s_idx in range(n_slices):
            z0 = -0.5 * l_stk_mm + s_idx * dz_mm
            core_faces = _occ_annulus_face(r_in_mm, r_out_mm)
            pocket_faces = [(2, _occ_face_from_loop(loop)) for loop in profiles.ipm_pocket_loops]
            skew_rad = math.radians(
                geom.total_skew_angle_mech_deg * ((s_idx + 0.5) / n_slices - 0.5)
            )
            gmsh.model.occ.rotate(pocket_faces, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, skew_rad)
            cut_faces, _ = gmsh.model.occ.cut(core_faces, pocket_faces)
            core_2d = [dt for dt in cut_faces if dt[0] == 2]
            all_solids.extend(_occ_extrude_faces_z(core_2d, z0, dz_mm))
        if geom.has_hub_web:
            web_solids = _build_hub_web_solids(geom)
            if web_solids:
                fused, _ = gmsh.model.occ.fuse(all_solids, web_solids)
                all_solids = [dt for dt in fused if dt[0] == 3]
        return all_solids
    core_faces = _occ_annulus_face(r_in_mm, r_out_mm)
    if profiles.ipm_pocket_loops:
        pocket_faces = [(2, _occ_face_from_loop(loop)) for loop in profiles.ipm_pocket_loops]
        cut_faces, _ = gmsh.model.occ.cut(core_faces, pocket_faces)
        core_faces = [dt for dt in cut_faces if dt[0] == 2]
    core_solids = _occ_extrude_faces_z(core_faces, -0.5 * l_stk_mm, l_stk_mm)
    if geom.has_hub_web:
        web_solids = _build_hub_web_solids(geom)
        if web_solids:
            fused, _ = gmsh.model.occ.fuse(core_solids, web_solids)
            core_solids = [dt for dt in fused if dt[0] == 3]
    return core_solids


def _build_magnet_solids(
    geom: RadialMotorCadGeometry,
    max_axial_segments_in_step: int = 8,
) -> tuple[list[tuple[int, int]], int, int]:
    profiles = build_motor_2d_profiles(geom)
    l_stk_mm = geom.active_stack_length_m * 1000.0

    if geom.magnet_axial_segment_length_m is not None and geom.magnet_axial_segment_length_m < geom.active_stack_length_m:
        true_seg_count = max(1, round(geom.active_stack_length_m / geom.magnet_axial_segment_length_m))
    else:
        true_seg_count = 1

    if geom.axial_skew_steps > 1:
        n_slices = geom.axial_skew_steps
    else:
        n_slices = min(true_seg_count, max(1, max_axial_segments_in_step))

    dz_mm = l_stk_mm / n_slices
    all_solids: list[tuple[int, int]] = []
    for s_idx in range(n_slices):
        z0 = -0.5 * l_stk_mm + s_idx * dz_mm
        faces = [(2, _occ_face_from_loop(mloop)) for mloop in profiles.magnet_loops]
        if geom.axial_skew_steps > 1 and geom.total_skew_angle_mech_deg > 0.0:
            skew_rad = math.radians(
                geom.total_skew_angle_mech_deg * ((s_idx + 0.5) / n_slices - 0.5)
            )
            gmsh.model.occ.rotate(faces, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, skew_rad)
        all_solids.extend(_occ_extrude_faces_z(faces, z0, dz_mm))

    return all_solids, true_seg_count, n_slices


def _build_sleeve_solids(geom: RadialMotorCadGeometry) -> list[tuple[int, int]]:
    if geom.sleeve_thickness_m <= 0.0:
        return []
    profiles = build_motor_2d_profiles(geom)
    if profiles.sleeve_inner_circle is None or profiles.sleeve_outer_circle is None:
        return []
    l_stk_mm = geom.active_stack_length_m * 1000.0
    faces = _occ_annulus_face(
        profiles.sleeve_inner_circle.radius_m * 1000.0,
        profiles.sleeve_outer_circle.radius_m * 1000.0,
    )
    return _occ_extrude_faces_z(faces, -0.5 * l_stk_mm, l_stk_mm)


def _build_shaft_solids(geom: RadialMotorCadGeometry) -> list[tuple[int, int]]:
    l_shaft_mm = geom.resolved_total_shaft_length_m * 1000.0
    r_in_mm = 0.5 * geom.shaft_inner_diameter_m * 1000.0
    r_out_mm = 0.5 * geom.shaft_outer_diameter_m * 1000.0
    if geom.bearing_journal_diameter_m is not None and geom.bearing_journal_diameter_m < geom.shaft_outer_diameter_m:
        r_j_mm = 0.5 * geom.bearing_journal_diameter_m * 1000.0
        l_center_m = (
            geom.bearing_span_m
            if geom.bearing_span_m is not None
            else min(geom.resolved_total_shaft_length_m, geom.active_stack_length_m + 0.02)
        )
        l_center_mm = l_center_m * 1000.0
        f_full = _occ_annulus_face(0.0, r_j_mm)
        s_full = _occ_extrude_faces_z(f_full, -0.5 * l_shaft_mm, l_shaft_mm)
        f_mid = _occ_annulus_face(0.0, r_out_mm)
        s_mid = _occ_extrude_faces_z(f_mid, -0.5 * l_center_mm, l_center_mm)
        fused, _ = gmsh.model.occ.fuse(s_full, s_mid)
        shaft_solids = [dt for dt in fused if dt[0] == 3]
        if r_in_mm > 1e-6:
            f_bore = _occ_annulus_face(0.0, r_in_mm)
            s_bore = _occ_extrude_faces_z(f_bore, -0.5 * l_shaft_mm - 1.0, l_shaft_mm + 2.0)
            cut_res, _ = gmsh.model.occ.cut(shaft_solids, s_bore)
            shaft_solids = [dt for dt in cut_res if dt[0] == 3]
        return shaft_solids
    faces = _occ_annulus_face(r_in_mm, r_out_mm)
    return _occ_extrude_faces_z(faces, -0.5 * l_shaft_mm, l_shaft_mm)


def _build_winding_envelope_solids(geom: RadialMotorCadGeometry) -> list[tuple[int, int]]:
    l_stk_mm = geom.active_stack_length_m * 1000.0
    l_de_mm = geom.end_winding_overhang_de_m * 1000.0
    l_nde_mm = geom.end_winding_overhang_nde_m * 1000.0
    if geom.flux_direction == "radial_inner_rotor":
        r_in_mm = (0.5 * geom.stator_inner_diameter_m + geom.tooth_tip_height_m + geom.slot_wedge_height_m) * 1000.0
        r_out_mm = (0.5 * geom.stator_inner_diameter_m + geom.slot_depth_m) * 1000.0
    else:
        r_out_mm = (0.5 * geom.stator_outer_diameter_m - geom.tooth_tip_height_m - geom.slot_wedge_height_m) * 1000.0
        r_in_mm = (0.5 * geom.stator_outer_diameter_m - geom.slot_depth_m) * 1000.0

    solids: list[tuple[int, int]] = []
    if l_de_mm > 0.1:
        f_de = _occ_annulus_face(r_in_mm, r_out_mm)
        solids.extend(_occ_extrude_faces_z(f_de, 0.5 * l_stk_mm, l_de_mm))
    if l_nde_mm > 0.1:
        f_nde = _occ_annulus_face(r_in_mm, r_out_mm)
        solids.extend(_occ_extrude_faces_z(f_nde, -0.5 * l_stk_mm - l_nde_mm, l_nde_mm))
    return solids


def _build_housing_envelope_solids(geom: RadialMotorCadGeometry) -> list[tuple[int, int]]:
    r_inner = (
        0.5 * geom.stator_outer_diameter_m * 1000.0
        if geom.flux_direction == "radial_inner_rotor"
        else 0.5 * geom.rotor_outer_diameter_m * 1000.0
    )
    r_outer = 0.5 * geom.housing_outer_diameter_m * 1000.0
    if r_outer <= r_inner + 0.05:
        return []
    l_env_mm = geom.total_axial_envelope_m * 1000.0
    faces = _occ_annulus_face(r_inner, r_outer)
    return _occ_extrude_faces_z(faces, -0.5 * l_env_mm, l_env_mm)


def _bboxes_overlap(
    bb_a: tuple[float, float, float, float, float, float],
    bb_b: tuple[float, float, float, float, float, float],
    shrink_mm: float = 1e-4,
) -> bool:
    return (
        bb_a[3] - shrink_mm > bb_b[0]
        and bb_b[3] - shrink_mm > bb_a[0]
        and bb_a[4] - shrink_mm > bb_b[1]
        and bb_b[4] - shrink_mm > bb_a[1]
        and bb_a[5] - shrink_mm > bb_b[2]
        and bb_b[5] - shrink_mm > bb_a[2]
    )


def check_assembly_interferences(
    solids_by_part: dict[str, list[tuple[int, int]]],
    *,
    tol_m3: float = 1e-9,
    allowed_pairs: set[frozenset[str]] | None = None,
) -> AssemblyInterferenceResult:
    """Check pairwise 3D boolean overlap volume among named solids in the active Gmsh OCC session."""
    _gmsh = _require_gmsh()
    _gmsh.model.occ.synchronize()
    names = [name for name, sols in solids_by_part.items() if sols]
    bboxes: dict[str, tuple[float, float, float, float, float, float]] = {}
    for name in names:
        xs_min: list[float] = []
        ys_min: list[float] = []
        zs_min: list[float] = []
        xs_max: list[float] = []
        ys_max: list[float] = []
        zs_max: list[float] = []
        for _, tag in solids_by_part[name]:
            bb = _gmsh.model.getBoundingBox(3, tag)
            xs_min.append(bb[0])
            ys_min.append(bb[1])
            zs_min.append(bb[2])
            xs_max.append(bb[3])
            ys_max.append(bb[4])
            zs_max.append(bb[5])
        bboxes[name] = (min(xs_min), min(ys_min), min(zs_min), max(xs_max), max(ys_max), max(zs_max))

    allowed = allowed_pairs or set()
    interferences: list[AssemblyInterferencePair] = []
    pairs_checked = 0
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            na, nb = names[i], names[j]
            if frozenset((na, nb)) in allowed:
                continue
            pairs_checked += 1
            if not _bboxes_overlap(bboxes[na], bboxes[nb]):
                continue
            res, _ = _gmsh.model.occ.intersect(
                solids_by_part[na],
                solids_by_part[nb],
                removeObject=False,
                removeTool=False,
            )
            _gmsh.model.occ.synchronize()
            hit_3d = [dt for dt in res if dt[0] == 3]
            overlap_mm3 = sum(float(_gmsh.model.occ.getMass(3, tag)) for _, tag in hit_3d)
            if res:
                _gmsh.model.occ.remove(res, recursive=True)
                _gmsh.model.occ.synchronize()
            overlap_m3 = overlap_mm3 * 1e-9
            if overlap_m3 > tol_m3:
                interferences.append(
                    AssemblyInterferencePair(part_a=na, part_b=nb, overlap_volume_m3=overlap_m3)
                )

    total_overlap = sum(p.overlap_volume_m3 for p in interferences)
    return AssemblyInterferenceResult(
        passed=len(interferences) == 0,
        pairs_checked=pairs_checked,
        tolerance_m3=tol_m3,
        interferences=tuple(interferences),
        total_overlap_m3=total_overlap,
    )


def check_step_files_interferences(
    part_step_paths: dict[str, Path],
    *,
    tol_m3: float = 1e-9,
    allowed_pairs: set[frozenset[str]] | None = None,
) -> AssemblyInterferenceResult:
    """Import individual STEP AP214 part files into a fresh OCC session and check pairwise clashes."""
    _gmsh = _require_gmsh()
    with _gmsh_session("check_interferences"):
        solids_by_part: dict[str, list[tuple[int, int]]] = {}
        for name, path in part_step_paths.items():
            if not path.is_file():
                raise FileNotFoundError(f"STEP file not found for interference check: {path}")
            imported = _gmsh.model.occ.importShapes(str(path))
            sols = [dt for dt in imported if dt[0] == 3]
            if sols:
                solids_by_part[name] = sols
        return check_assembly_interferences(
            solids_by_part, tol_m3=tol_m3, allowed_pairs=allowed_pairs
        )


def _measure_and_write_step(
    solids: list[tuple[int, int]],
    step_path: Path,
    base_dir: Path,
    subsystem: str,
) -> CadFileRecord:
    gmsh.model.occ.synchronize()
    total_vol_mm3 = sum(gmsh.model.occ.getMass(3, tag) for _, tag in solids)
    bb = gmsh.model.getBoundingBox(-1, -1)
    step_path.parent.mkdir(parents=True, exist_ok=True)
    gmsh.write(str(step_path))
    data = step_path.read_bytes()
    rel = str(step_path.relative_to(base_dir)) if step_path.is_relative_to(base_dir) else step_path.name
    return CadFileRecord(
        filename=step_path.name,
        relative_path=rel,
        format="STEP_AP214",
        units="mm",
        subsystem=subsystem,
        entity_count=len(solids),
        solid_count=len(solids),
        volume_m3=total_vol_mm3 * 1e-9,
        bbox_min_mm=(round(bb[0], 4), round(bb[1], 4), round(bb[2], 4)),
        bbox_max_mm=(round(bb[3], 4), round(bb[4], 4), round(bb[5], 4)),
        layers=(subsystem,),
        bytes=len(data),
        sha256=hashlib.sha256(data).hexdigest(),
    )


def export_step_package(
    geom: RadialMotorCadGeometry,
    output_dir: Path,
    project_name: str = "",
    include_envelopes: bool = True,
    max_axial_segments_in_step: int = 8,
    k_cu_net: float = 0.55,
    also_export_dxf: bool = True,
) -> CadExportManifest:
    """Export individual STEP AP214 solids, consolidated assembly STEP, DXFs, and cad_manifest.json."""
    output_dir.mkdir(parents=True, exist_ok=True)
    step_dir = output_dir / "step"
    dxf_dir = output_dir / "dxf"
    step_dir.mkdir(parents=True, exist_ok=True)

    dxf_records: list[CadFileRecord] = []
    if also_export_dxf:
        dxf_records = export_dxf_package(geom, dxf_dir, project_name=project_name)
        # Re-normalize relative_path to output_dir
        dxf_records = [
            CadFileRecord(
                filename=r.filename,
                relative_path=f"dxf/{r.filename}",
                format=r.format,
                units=r.units,
                subsystem=r.subsystem,
                entity_count=r.entity_count,
                solid_count=r.solid_count,
                volume_m3=r.volume_m3,
                bbox_min_mm=r.bbox_min_mm,
                bbox_max_mm=r.bbox_max_mm,
                layers=r.layers,
                bytes=r.bytes,
                sha256=r.sha256,
            )
            for r in dxf_records
        ]

    step_records: list[CadFileRecord] = []
    cad_volumes: dict[str, float] = {}
    true_mag_segs = 1
    exported_mag_segs = 1

    # Individual STEP parts
    part_builders = [
        ("stator_core.step", "stator_core", _build_stator_core_solids),
        ("rotor_core.step", "rotor_core", _build_rotor_core_solids),
        ("rotor_shaft.step", "rotor_shaft", _build_shaft_solids),
    ]
    for fname, subsys, builder in part_builders:
        with _gmsh_session(subsys):
            solids = builder(geom)
            rec = _measure_and_write_step(solids, step_dir / fname, output_dir, subsys)
            step_records.append(rec)
            if rec.volume_m3 is not None:
                cad_volumes[subsys] = rec.volume_m3

    with _gmsh_session("rotor_magnets"):
        mag_solids, true_mag_segs, exported_mag_segs = _build_magnet_solids(
            geom, max_axial_segments_in_step=max_axial_segments_in_step
        )
        rec = _measure_and_write_step(mag_solids, step_dir / "rotor_magnets.step", output_dir, "rotor_magnets")
        step_records.append(rec)
        if rec.volume_m3 is not None:
            cad_volumes["magnets"] = rec.volume_m3

    if geom.sleeve_thickness_m > 0.0:
        with _gmsh_session("rotor_sleeve"):
            slv_solids = _build_sleeve_solids(geom)
            if slv_solids:
                rec = _measure_and_write_step(
                    slv_solids, step_dir / "rotor_sleeve.step", output_dir, "rotor_sleeve"
                )
                step_records.append(rec)
                if rec.volume_m3 is not None:
                    cad_volumes["rotor_sleeve"] = rec.volume_m3

    if include_envelopes:
        with _gmsh_session("winding_envelope"):
            ew_solids = _build_winding_envelope_solids(geom)
            if ew_solids:
                rec = _measure_and_write_step(
                    ew_solids, step_dir / "winding_envelope.step", output_dir, "winding_envelope"
                )
                step_records.append(rec)
                if rec.volume_m3 is not None:
                    cad_volumes["winding_envelope"] = rec.volume_m3

        with _gmsh_session("housing_envelope"):
            hs_solids = _build_housing_envelope_solids(geom)
            if hs_solids:
                rec = _measure_and_write_step(
                    hs_solids, step_dir / "housing_envelope.step", output_dir, "housing_envelope"
                )
                step_records.append(rec)
                if rec.volume_m3 is not None:
                    cad_volumes["housing_envelope"] = rec.volume_m3

    # Consolidated multi-body STEP assembly + pairwise OCC interference check
    with _gmsh_session("motor_assembly"):
        solids_by_part: dict[str, list[tuple[int, int]]] = {
            "stator_core": _build_stator_core_solids(geom),
            "rotor_core": _build_rotor_core_solids(geom),
        }
        m_sols, _, _ = _build_magnet_solids(geom, max_axial_segments_in_step=max_axial_segments_in_step)
        solids_by_part["rotor_magnets"] = m_sols
        slv_sols = _build_sleeve_solids(geom)
        if slv_sols:
            solids_by_part["rotor_sleeve"] = slv_sols
        solids_by_part["rotor_shaft"] = _build_shaft_solids(geom)
        if include_envelopes:
            ew_sols = _build_winding_envelope_solids(geom)
            if ew_sols:
                solids_by_part["winding_envelope"] = ew_sols
            hs_sols = _build_housing_envelope_solids(geom)
            if hs_sols:
                solids_by_part["housing_envelope"] = hs_sols
        interference_res = check_assembly_interferences(solids_by_part)
        asm_solids: list[tuple[int, int]] = [
            dt for part_list in solids_by_part.values() for dt in part_list
        ]
        asm_rec = _measure_and_write_step(
            asm_solids, step_dir / "motor_assembly.step", output_dir, "motor_assembly"
        )
        step_records.append(asm_rec)

    analytical_vols = compute_geometry_volumes_m3(geom, k_cu_net=k_cu_net)
    interference_dicts = tuple(p.to_dict() for p in interference_res.interferences)
    manifest_path = output_dir / "cad_manifest.json"
    manifest = CadExportManifest(
        project_name=project_name,
        topology=f"{geom.flux_direction}/{geom.rotor_type}",
        units="mm",
        dxf_files=tuple(dxf_records),
        step_files=tuple(step_records),
        analytical_volumes_m3={k: round(v, 9) for k, v in analytical_vols.items()},
        cad_volumes_m3={k: round(v, 9) for k, v in cad_volumes.items()},
        true_magnet_axial_segments=true_mag_segs,
        exported_magnet_axial_segments=exported_mag_segs,
        manifest_path=str(manifest_path),
        assembly_interference_passed=interference_res.passed,
        interference_pairs=interference_dicts,
    )
    manifest_payload = {
        "project_name": manifest.project_name,
        "topology": manifest.topology,
        "units": manifest.units,
        "true_magnet_axial_segments": manifest.true_magnet_axial_segments,
        "exported_magnet_axial_segments": manifest.exported_magnet_axial_segments,
        "assembly_interference_passed": manifest.assembly_interference_passed,
        "interference_pairs": list(manifest.interference_pairs),
        "analytical_volumes_m3": manifest.analytical_volumes_m3,
        "cad_volumes_m3": manifest.cad_volumes_m3,
        "dxf_files": [r.__dict__ for r in manifest.dxf_files],
        "step_files": [r.__dict__ for r in manifest.step_files],
    }
    manifest_path.write_text(json.dumps(manifest_payload, indent=2) + "\n", encoding="utf-8")
    return manifest


def verify_step_file(
    path: Path,
    expected_max_radius_mm: float | None = None,
    expected_z_span_mm: float | None = None,
    tol_mm: float = 0.25,
) -> StepVerificationResult:
    """Re-import a STEP AP214 file via Gmsh OCC and verify units, solids, volume, and bbox."""
    errors: list[str] = []
    if not path.is_file():
        return StepVerificationResult(
            path=str(path),
            passed=False,
            has_iso_header=False,
            has_mm_units=False,
            solid_count=0,
            total_volume_m3=0.0,
            bbox_min_mm=(0.0, 0.0, 0.0),
            bbox_max_mm=(0.0, 0.0, 0.0),
            errors=(f"STEP file not found: {path}",),
        )

    txt = path.read_text(encoding="utf-8", errors="ignore")
    has_iso = "ISO-10303-21" in txt and "MANIFOLD_SOLID_BREP" in txt
    has_mm = "SI_UNIT(.MILLI.,.METRE.)" in txt
    if not has_iso:
        errors.append("Missing ISO-10303-21 or MANIFOLD_SOLID_BREP markers.")
    if not has_mm:
        errors.append("Missing SI_UNIT(.MILLI.,.METRE.) mm unit declaration.")

    solids_count = 0
    total_vol_m3 = 0.0
    bmin = (0.0, 0.0, 0.0)
    bmax = (0.0, 0.0, 0.0)

    with _gmsh_session("verify_step"):
        imported = gmsh.model.occ.importShapes(str(path))
        gmsh.model.occ.synchronize()
        vols = gmsh.model.getEntities(3)
        solids_count = len(vols)
        if solids_count == 0:
            errors.append(f"No 3D solids found on STEP re-import (imported={len(imported)}).")
        else:
            total_vol_mm3 = sum(gmsh.model.occ.getMass(3, tag) for _, tag in vols)
            total_vol_m3 = total_vol_mm3 * 1e-9
            if total_vol_m3 <= 0.0:
                errors.append(f"Non-positive total STEP solid volume: {total_vol_m3}")
            bb = gmsh.model.getBoundingBox(-1, -1)
            bmin = (round(bb[0], 4), round(bb[1], 4), round(bb[2], 4))
            bmax = (round(bb[3], 4), round(bb[4], 4), round(bb[5], 4))
            if expected_max_radius_mm is not None:
                r_max = max(abs(bb[0]), abs(bb[1]), abs(bb[3]), abs(bb[4]))
                if abs(r_max - expected_max_radius_mm) > tol_mm:
                    errors.append(
                        f"Max XY radius {r_max:.3f} mm differs from expected {expected_max_radius_mm:.3f} mm."
                    )
            if expected_z_span_mm is not None:
                z_span = bb[5] - bb[2]
                if abs(z_span - expected_z_span_mm) > tol_mm:
                    errors.append(
                        f"Z-span {z_span:.3f} mm differs from expected {expected_z_span_mm:.3f} mm."
                    )

    return StepVerificationResult(
        path=str(path),
        passed=len(errors) == 0,
        has_iso_header=has_iso,
        has_mm_units=has_mm,
        solid_count=solids_count,
        total_volume_m3=total_vol_m3,
        bbox_min_mm=bmin,
        bbox_max_mm=bmax,
        errors=tuple(errors),
    )
