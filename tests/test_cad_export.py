"""Tests for parametric CAD geometry, 2D DXF export, and Gmsh OCC 3D STEP AP214 export."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from src.cad.dxf_exporter import export_dxf_package, verify_dxf_file
from src.cad.geometry_model import (
    RadialMotorCadGeometry,
    build_cad_geometry_from_config,
    build_motor_2d_profiles,
    compute_geometry_volumes_m3,
)
from src.cad.step_exporter import export_step_package, verify_step_file
from src.config_loader import load_design_requirements

SCAFFOLD_ROOT = Path(__file__).resolve().parent.parent


def _make_halbach_inner_geom(*, skew_steps: int = 1, skew_deg: float = 0.0) -> RadialMotorCadGeometry:
    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    # Example config has mechanical_airgap_min_m=1.0 mm and stator_bore_sleeve_thickness_m=0.4 mm,
    # so the iron-to-rotor gap must be >= 1.4 mm (stator ID = 0.106 + 2*0.0014 = 0.1088 m).
    return build_cad_geometry_from_config(
        cfg=cfg,
        pole_pairs=3,
        num_slots=36,
        stator_outer_diameter_m=0.186,
        stator_inner_diameter_m=0.1088,
        rotor_outer_diameter_m=0.106,
        rotor_inner_diameter_m=0.048,
        active_stack_length_m=0.26,
        slot_opening_m=0.0024,
        tooth_tip_height_m=0.0012,
        slot_depth_m=0.024,
        tooth_width_m=0.0052,
        magnet_thickness_m=0.009,
        magnet_pole_arc_ratio=0.92,
        halbach_segments_per_pole=3,
        sleeve_thickness_m=0.002,
    ).model_copy(update={"axial_skew_steps": skew_steps, "total_skew_angle_mech_deg": skew_deg})


def _make_ipm_geom(rotor_type: str = "ipm_v") -> RadialMotorCadGeometry:
    return RadialMotorCadGeometry(
        flux_direction="radial_inner_rotor",
        rotor_type=rotor_type,  # type: ignore[arg-type]
        pole_pairs=4,
        num_slots=48,
        shaft_inner_diameter_m=0.016,
        shaft_outer_diameter_m=0.040,
        rotor_inner_diameter_m=0.040,
        rotor_outer_diameter_m=0.118,
        airgap_mechanical_m=0.001,
        stator_inner_diameter_m=0.120,
        stator_outer_diameter_m=0.190,
        housing_outer_diameter_m=0.210,
        active_stack_length_m=0.180,
        slot_opening_m=0.0022,
        tooth_tip_height_m=0.001,
        slot_wedge_height_m=0.001,
        slot_depth_m=0.022,
        tooth_width_m=0.0045,
        magnet_thickness_m=0.004,
        magnet_pole_arc_ratio=0.80,
        sleeve_thickness_m=0.0,
        ipm_magnet_width_m=0.014,
        ipm_v_angle_deg=115.0,
        ipm_bridge_thickness_m=0.0015,
        ipm_center_post_thickness_m=0.002,
    )


def _make_outer_rotor_spm_geom() -> RadialMotorCadGeometry:
    return RadialMotorCadGeometry(
        flux_direction="radial_outer_rotor",
        rotor_type="spm_radial",
        pole_pairs=5,
        num_slots=30,
        shaft_inner_diameter_m=0.010,
        shaft_outer_diameter_m=0.030,
        stator_inner_diameter_m=0.050,
        stator_outer_diameter_m=0.130,
        airgap_mechanical_m=0.001,
        rotor_inner_diameter_m=0.132,
        rotor_outer_diameter_m=0.160,
        housing_outer_diameter_m=0.172,
        active_stack_length_m=0.100,
        slot_opening_m=0.0025,
        tooth_tip_height_m=0.0012,
        slot_wedge_height_m=0.0008,
        slot_depth_m=0.022,
        tooth_width_m=0.0055,
        magnet_thickness_m=0.005,
        magnet_pole_arc_ratio=0.85,
        halbach_segments_per_pole=1,
        sleeve_thickness_m=0.0,
    )


def test_geometry_invariants_reject_invalid_designs() -> None:
    base = _make_halbach_inner_geom()

    # Missing sleeve on inner-rotor SPM
    with pytest.raises(ValueError, match="sleeve_thickness_m"):
        RadialMotorCadGeometry(**{**base.model_dump(), "sleeve_thickness_m": 0.0})

    # Airgap mismatch
    with pytest.raises(ValueError, match="airgap_mechanical_m"):
        RadialMotorCadGeometry(**{**base.model_dump(), "airgap_mechanical_m": 0.003})

    # Non-positive yoke
    with pytest.raises(ValueError, match="yoke"):
        RadialMotorCadGeometry(**{**base.model_dump(), "slot_depth_m": 0.0385})

    # IPM with non-zero sleeve rejected
    ipm = _make_ipm_geom("ipm_v")
    with pytest.raises(ValueError, match="IPM topologies"):
        RadialMotorCadGeometry(**{**ipm.model_dump(), "sleeve_thickness_m": 0.001})


@pytest.mark.parametrize(
    "geom_fn",
    [
        lambda: _make_halbach_inner_geom(),
        lambda: _make_ipm_geom("ipm_v"),
        lambda: _make_ipm_geom("ipm_flat"),
        lambda: _make_ipm_geom("ipm_delta"),
        lambda: _make_outer_rotor_spm_geom(),
    ],
)
def test_dxf_export_and_verification_all_topologies(tmp_path: Path, geom_fn) -> None:
    geom = geom_fn()
    profiles = build_motor_2d_profiles(geom)
    assert len(profiles.slot_loops) == geom.num_slots
    assert len(profiles.magnet_loops) >= 2 * geom.pole_pairs

    recs = export_dxf_package(geom, tmp_path, project_name="Synthetic_Test")
    assert len(recs) == 4
    expected_od_mm = geom.housing_outer_diameter_m * 1000.0
    for rec in recs:
        p = tmp_path / rec.filename
        assert p.is_file()
        assert rec.units == "mm"
        assert len(rec.sha256) == 64

    res_stat = verify_dxf_file(tmp_path / "stator_lamination_2d.dxf", expected_layers=("STATOR_LAM", "WINDING_SLOT"))
    assert res_stat.passed, res_stat.errors

    res_full = verify_dxf_file(
        tmp_path / "motor_cross_section_2d.dxf",
        expected_layers=("STATOR_LAM", "ROTOR_CORE", "MAGNETS", "SHAFT"),
        expected_outer_diameter_mm=expected_od_mm,
    )
    assert res_full.passed, res_full.errors


@pytest.mark.parametrize(
    "geom_fn",
    [
        lambda: _make_halbach_inner_geom(),
        lambda: _make_ipm_geom("ipm_v"),
        lambda: _make_ipm_geom("ipm_flat"),
        lambda: _make_ipm_geom("ipm_delta"),
        lambda: _make_outer_rotor_spm_geom(),
    ],
)
def test_step_export_roundtrip_and_volume_consistency(tmp_path: Path, geom_fn) -> None:
    pytest.importorskip("gmsh", reason="gmsh optional extra ('cad'/'fea') required for 3D STEP export")
    geom = geom_fn()
    manifest = export_step_package(geom, tmp_path / "cad", project_name="CAD_Roundtrip_Test")
    assert Path(manifest.manifest_path).is_file()
    manifest_json = json.loads(Path(manifest.manifest_path).read_text(encoding="utf-8"))
    assert manifest_json["units"] == "mm"

    # Verify assembly STEP round-trip via Gmsh OCC
    asm_path = tmp_path / "cad" / "step" / "motor_assembly.step"
    v_asm = verify_step_file(
        asm_path,
        expected_max_radius_mm=0.5 * geom.housing_outer_diameter_m * 1000.0,
        expected_z_span_mm=geom.resolved_total_shaft_length_m * 1000.0,
    )
    assert v_asm.passed, v_asm.errors
    assert v_asm.has_iso_header and v_asm.has_mm_units
    assert v_asm.solid_count >= 5

    # Verify stator core STEP volume matches analytical gross volume within 2%
    ana_vols = compute_geometry_volumes_m3(geom)
    cad_stat_vol = manifest.cad_volumes_m3["stator_core"]
    rel_err_stat = abs(cad_stat_vol - ana_vols["stator_core_gross"]) / ana_vols["stator_core_gross"]
    assert rel_err_stat < 0.02, f"Stator volume mismatch: CAD={cad_stat_vol}, ana={ana_vols['stator_core_gross']}"

    cad_mag_vol = manifest.cad_volumes_m3["magnets"]
    rel_err_mag = abs(cad_mag_vol - ana_vols["magnets"]) / ana_vols["magnets"]
    assert rel_err_mag < 0.02, f"Magnet volume mismatch: CAD={cad_mag_vol}, ana={ana_vols['magnets']}"

    cad_hs_vol = manifest.cad_volumes_m3["housing_envelope"]
    rel_err_hs = abs(cad_hs_vol - ana_vols["housing_envelope"]) / ana_vols["housing_envelope"]
    assert rel_err_hs < 0.005, (
        f"Housing envelope volume mismatch: CAD={cad_hs_vol}, ana={ana_vols['housing_envelope']}"
    )


def test_step_skewed_halbach_magnets_export(tmp_path: Path) -> None:
    pytest.importorskip("gmsh", reason="gmsh optional extra ('cad'/'fea') required for 3D STEP export")
    geom = _make_halbach_inner_geom(skew_steps=3, skew_deg=5.0)
    manifest = export_step_package(geom, tmp_path / "cad_skew", project_name="Skew_Test", include_envelopes=False)
    mag_step = tmp_path / "cad_skew" / "step" / "rotor_magnets.step"
    v_mag = verify_step_file(mag_step, expected_z_span_mm=geom.active_stack_length_m * 1000.0)
    assert v_mag.passed, v_mag.errors
    # 6 poles * 3 Halbach segments * 3 axial skew slices = 54 solids
    assert v_mag.solid_count == 2 * geom.pole_pairs * geom.halbach_segments_per_pole * 3
    assert manifest.exported_magnet_axial_segments == 3


def test_dec026_tier1_cad_magnetization_and_outer_stator_contour() -> None:
    from src.cad.geometry_model import ArcSegment2D

    # 1. Halbach magnetization rotation direction: -offset for inner rotor, +offset for outer rotor
    hal_in = _make_halbach_inner_geom()
    p_in = build_motor_2d_profiles(hal_in)
    # Pole 1 (centered at theta_mid = pi/6): last segment s_idx=2 has offset_frac = +1/3
    m0 = p_in.magnet_loops[0].magnetization_angle_rad
    m2 = p_in.magnet_loops[2].magnetization_angle_rad
    assert m0 is not None and m2 is not None and m2 < m0

    hal_out = RadialMotorCadGeometry(
        **{
            **_make_outer_rotor_spm_geom().model_dump(),
            "rotor_type": "spm_halbach",
            "halbach_segments_per_pole": 3,
        }
    )
    p_out = build_motor_2d_profiles(hal_out)
    mo0 = p_out.magnet_loops[0].magnetization_angle_rad
    mo2 = p_out.magnet_loops[2].magnetization_angle_rad
    assert mo0 is not None and mo2 is not None and mo2 > mo0

    # 2. IPM V-magnet normal orthogonal to bar length, zero apex overlap across y=0, and outer-rotor bounds
    for v_deg in (90.0, 120.0):
        ipm = _make_ipm_geom("ipm_v").model_copy(update={"ipm_v_angle_deg": v_deg})
        prof = build_motor_2d_profiles(ipm)
        bar_n = prof.magnet_loops[0]  # pole 1 (+x centered), lower (-y) bar
        bar_p = prof.magnet_loops[1]  # pole 1, upper (+y) bar
        assert bar_p.magnetization_angle_rad is not None
        # Compute length vector from thickness-face to length-edge: longest segment defines bar axis
        lens = [(math.hypot(s.end.x_m - s.start.x_m, s.end.y_m - s.start.y_m), s) for s in bar_p.segments]
        _, long_seg = max(lens, key=lambda x: x[0])
        dx = long_seg.end.x_m - long_seg.start.x_m
        dy = long_seg.end.y_m - long_seg.start.y_m
        norm_l = math.hypot(dx, dy)
        mx = math.cos(bar_p.magnetization_angle_rad)
        my = math.sin(bar_p.magnetization_angle_rad)
        assert abs((mx * dx + my * dy) / norm_l) < 1e-9  # strictly perpendicular to bar length
        assert mx > 0.4  # points toward +x air gap on pole 1
        assert min(s.start.y_m for s in bar_p.segments) >= 0.5 * ipm.ipm_center_post_thickness_m - 1e-9
        assert max(s.start.y_m for s in bar_n.segments) <= -0.5 * ipm.ipm_center_post_thickness_m + 1e-9

    ipm_outer = RadialMotorCadGeometry(
        flux_direction="radial_outer_rotor",
        rotor_type="ipm_v",
        pole_pairs=5,
        num_slots=30,
        shaft_inner_diameter_m=0.010,
        shaft_outer_diameter_m=0.030,
        stator_inner_diameter_m=0.050,
        stator_outer_diameter_m=0.130,
        airgap_mechanical_m=0.001,
        rotor_inner_diameter_m=0.132,
        rotor_outer_diameter_m=0.168,
        housing_outer_diameter_m=0.180,
        active_stack_length_m=0.100,
        slot_opening_m=0.0025,
        tooth_tip_height_m=0.0012,
        slot_wedge_height_m=0.0008,
        slot_depth_m=0.022,
        tooth_width_m=0.0055,
        magnet_thickness_m=0.004,
        magnet_pole_arc_ratio=0.80,
        sleeve_thickness_m=0.0,
        ipm_magnet_width_m=0.014,
        ipm_v_angle_deg=110.0,
        ipm_bridge_thickness_m=0.0015,
        ipm_center_post_thickness_m=0.002,
    )
    prof_io = build_motor_2d_profiles(ipm_outer)
    r_lim_in = 0.5 * ipm_outer.rotor_inner_diameter_m + (ipm_outer.ipm_bridge_thickness_m or 0.001)
    r_lim_out = 0.5 * ipm_outer.rotor_outer_diameter_m
    for bar in prof_io.magnet_loops[:2]:
        assert bar.magnetization_angle_rad is not None
        assert math.cos(bar.magnetization_angle_rad) < -0.4  # points inward toward stator bore on pole 1
        for seg in bar.segments:
            r_pt = math.hypot(seg.start.x_m, seg.start.y_m)
            assert r_lim_in - 1e-9 <= r_pt < r_lim_out

    # 3. Outer-rotor stator lamination bore arcs must NOT span across slot openings
    outer_stat = build_motor_2d_profiles(_make_outer_rotor_spm_geom())
    slot_pitch = 2.0 * math.pi / 30
    bore_arcs = [s for s in outer_stat.stator_lamination_boundary.segments if isinstance(s, ArcSegment2D)]
    assert len(bore_arcs) == 30
    assert all(0.0 < (a.end_angle_rad - a.start_angle_rad) < slot_pitch for a in bore_arcs)


def test_dec028_closure_outer_ipm_and_config_geometry() -> None:
    """N7: gmsh-free M1 (outer-rotor IPM pockets) and M3 (config-derived airgap & shaft OD) checks."""
    # M1: Outer-rotor ipm_flat and ipm_delta pockets must stay strictly outside r_ri + ipm_bridge_thickness_m
    for r_type, w_mag in (("ipm_flat", 0.030), ("ipm_delta", 0.014)):
        g_or = RadialMotorCadGeometry(
            flux_direction="radial_outer_rotor",
            rotor_type=r_type,
            pole_pairs=5,
            num_slots=30,
            shaft_inner_diameter_m=0.010,
            shaft_outer_diameter_m=0.030,
            stator_inner_diameter_m=0.050,
            stator_outer_diameter_m=0.158,
            airgap_mechanical_m=0.001,
            rotor_inner_diameter_m=0.160,
            rotor_outer_diameter_m=0.206,
            housing_outer_diameter_m=0.220,
            active_stack_length_m=0.100,
            slot_opening_m=0.0025,
            tooth_tip_height_m=0.0012,
            slot_wedge_height_m=0.0008,
            slot_depth_m=0.022,
            tooth_width_m=0.0055,
            magnet_thickness_m=0.004,
            magnet_pole_arc_ratio=0.80,
            sleeve_thickness_m=0.0,
            ipm_magnet_width_m=w_mag,
            ipm_v_angle_deg=115.0,
            ipm_bridge_thickness_m=0.0015,
            ipm_center_post_thickness_m=0.002,
        )
        prof_or = build_motor_2d_profiles(g_or)
        r_lim = 0.5 * g_or.rotor_inner_diameter_m + 0.0015
        for loop in prof_or.magnet_loops:
            for seg in loop.segments:
                r_pt = math.hypot(seg.start.x_m, seg.start.y_m)
                assert r_pt >= r_lim - 1e-9

    # M3: build_cad_geometry_from_config derives widened airgap_mechanical_m and honors upsized shaft_outer_diameter_m
    cfg_ex = load_design_requirements(Path(__file__).resolve().parents[1] / "config" / "design_requirements.example.json")
    g_custom = build_cad_geometry_from_config(
        cfg=cfg_ex, pole_pairs=3, num_slots=36,
        stator_outer_diameter_m=0.166, stator_inner_diameter_m=0.100,
        rotor_outer_diameter_m=0.096, rotor_inner_diameter_m=0.054,
        active_stack_length_m=0.11, slot_opening_m=0.0022, tooth_tip_height_m=0.0012,
        slot_depth_m=0.020, tooth_width_m=0.0046, magnet_thickness_m=0.008,
        sleeve_thickness_m=0.002, shaft_outer_diameter_m=0.042,
        rotor_shaft_interface_type="hub_web", hub_web_axial_thickness_m=0.015,
    )
    assert math.isclose(g_custom.airgap_mechanical_m, 0.002, rel_tol=1e-9)
    assert math.isclose(g_custom.shaft_outer_diameter_m, 0.042, rel_tol=1e-9)
    assert g_custom.has_hub_web is True


def test_dec028_closure_step_skewed_ipm_rotor(tmp_path: Path) -> None:
    """M2: Step-skewed IPM rotor STEP export slices & rotates rotor pockets identically to magnets."""
    pytest.importorskip("gmsh", reason="gmsh optional extra ('cad'/'fea') required for 3D STEP export")
    g_ipm_skew = _make_ipm_geom("ipm_v").model_copy(
        update={"axial_skew_steps": 3, "total_skew_angle_mech_deg": 5.0}
    )
    m_skew = export_step_package(g_ipm_skew, tmp_path / "cad_ipm_skew", project_name="IPM_Skew_Test", include_envelopes=False)
    v_rot_skew = verify_step_file(
        tmp_path / "cad_ipm_skew" / "step" / "rotor_core.step",
        expected_z_span_mm=g_ipm_skew.active_stack_length_m * 1000.0,
    )
    assert v_rot_skew.passed, v_rot_skew.errors
    assert v_rot_skew.solid_count == 3
    ana = compute_geometry_volumes_m3(g_ipm_skew)
    rel_err_rot = abs(m_skew.cad_volumes_m3["rotor_core"] - ana["rotor_core"]) / ana["rotor_core"]
    assert rel_err_rot < 0.02


def test_step_exporter_lazy_gmsh_error_message(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Calling STEP export without gmsh raises a clear ImportError naming the 'cad' extra."""
    import builtins
    import src.cad.step_exporter as se

    monkeypatch.setattr(se, "gmsh", None)
    real_import = builtins.__import__

    def _block_gmsh(name: str, *args, **kwargs):
        if name == "gmsh":
            raise ImportError("No module named 'gmsh'")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", _block_gmsh)
    dummy_step = tmp_path / "dummy.step"
    dummy_step.write_text("ISO-10303-21;\nSI_UNIT(.MILLI.,.METRE.);\nEND-ISO-10303-21;\n", encoding="utf-8")
    with pytest.raises(ImportError, match=r"\.\[cad\]"):
        se.verify_step_file(dummy_step)


def _parse_dxf_entities(path: Path) -> list[dict[str, str]]:
    """Parse ENTITIES section of either DXF_R12 or DXF_R2010 into simple group-code dicts."""
    lines = [ln.strip() for ln in path.read_text(encoding="utf-8").splitlines()]
    in_entities = False
    entities: list[dict[str, str]] = []
    cur: dict[str, str] | None = None
    idx = 0
    while idx + 1 < len(lines):
        code, val = lines[idx], lines[idx + 1]
        idx += 2
        if code == "2" and val == "ENTITIES":
            in_entities = True
            continue
        if in_entities and code == "0" and val == "ENDSEC":
            if cur is not None:
                entities.append(cur)
            break
        if not in_entities:
            continue
        if code == "0":
            if cur is not None:
                entities.append(cur)
            cur = {"type": val}
        elif cur is not None and code in ("1", "8", "10", "20", "11", "21"):
            cur[code] = val
    return entities


def test_rotor_core_diameters_and_dxf_annotations(tmp_path: Path) -> None:
    """Rotor core OD/ID properties match drawn core circles, DXF text, and centerline bbox."""
    # 1. Inner-rotor Halbach SPM: core OD excludes sleeve + magnet
    g_in = _make_halbach_inner_geom()
    assert g_in.rotor_core_outer_diameter_m == pytest.approx(0.084)
    assert g_in.rotor_core_inner_diameter_m == pytest.approx(0.048)
    d_in = tmp_path / "inner_spm"
    export_dxf_package(g_in, d_in, project_name="Inner_SPM")
    p_rot_in = d_in / "rotor_lamination_2d.dxf"
    ents_in = _parse_dxf_entities(p_rot_in)
    texts_in = [e["1"] for e in ents_in if e["type"] == "TEXT"]
    assert any("OD=84.00mm" in t and "ID=48.00mm" in t for t in texts_in), texts_in
    assert all("106.00mm" not in t for t in texts_in), texts_in
    v_rot_in = verify_dxf_file(p_rot_in)
    assert v_rot_in.passed, v_rot_in.errors
    assert v_rot_in.bbox_max_mm[0] == pytest.approx(1.1 * 42.0, abs=1e-3)
    assert v_rot_in.bbox_max_mm[0] < 53.0

    # 2. Outer-rotor SPM: core ID excludes inner magnet ring
    g_out = _make_outer_rotor_spm_geom()
    assert g_out.rotor_core_outer_diameter_m == pytest.approx(0.160)
    assert g_out.rotor_core_inner_diameter_m == pytest.approx(0.142)
    d_out = tmp_path / "outer_spm"
    export_dxf_package(g_out, d_out, project_name="Outer_SPM")
    ents_out = _parse_dxf_entities(d_out / "rotor_lamination_2d.dxf")
    texts_out = [e["1"] for e in ents_out if e["type"] == "TEXT"]
    assert any("OD=160.00mm" in t and "ID=142.00mm" in t for t in texts_out), texts_out
    assert all("ID=132.00mm" not in t for t in texts_out), texts_out

    # 3. IPM V: core OD/ID retain rotor_outer_diameter_m / rotor_inner_diameter_m
    g_ipm = _make_ipm_geom("ipm_v")
    assert g_ipm.rotor_core_outer_diameter_m == pytest.approx(0.118)
    assert g_ipm.rotor_core_inner_diameter_m == pytest.approx(0.040)
    d_ipm = tmp_path / "ipm_v"
    export_dxf_package(g_ipm, d_ipm, project_name="IPM_V")
    ents_ipm = _parse_dxf_entities(d_ipm / "rotor_lamination_2d.dxf")
    texts_ipm = [e["1"] for e in ents_ipm if e["type"] == "TEXT"]
    assert any("OD=118.00mm" in t and "ID=40.00mm" in t for t in texts_ipm), texts_ipm


def test_magnet_segment_dxf_chevrons_and_framing(tmp_path: Path) -> None:
    """Magnet pole DXF draws 3 LINEs per magnetization arrow, SPM OD/ID labels, and left-aligned framing."""
    # Inner-rotor Halbach SPM (3 segments per pole -> 9 LINE entities on ANNOTATIONS)
    g_in = _make_halbach_inner_geom()
    d_in = tmp_path / "mag_in"
    export_dxf_package(g_in, d_in)
    ents_in = _parse_dxf_entities(d_in / "magnet_segment_2d.dxf")
    ann_lines_in = [e for e in ents_in if e["type"] == "LINE" and e.get("8") == "ANNOTATIONS"]
    assert len(ann_lines_in) == 9
    # Verify chevron wings meet arrow tip in groups of 3 (shaft end == wing1 start == wing2 start)
    for i in range(0, len(ann_lines_in), 3):
        shaft, w1, w2 = ann_lines_in[i : i + 3]
        tip = (float(shaft["11"]), float(shaft["21"]))
        assert (float(w1["10"]), float(w1["20"])) == pytest.approx(tip, abs=1e-4)
        assert (float(w2["10"]), float(w2["20"])) == pytest.approx(tip, abs=1e-4)
    mag_text_in = next(e for e in ents_in if e["type"] == "TEXT")
    assert "OD=102.00mm ID=84.00mm" in mag_text_in["1"]
    assert float(mag_text_in["10"]) == pytest.approx(-51.0, abs=1e-3)

    # Outer-rotor SPM (1 segment per pole -> 3 LINE entities)
    g_out = _make_outer_rotor_spm_geom()
    d_out = tmp_path / "mag_out"
    export_dxf_package(g_out, d_out)
    ents_out = _parse_dxf_entities(d_out / "magnet_segment_2d.dxf")
    ann_lines_out = [e for e in ents_out if e["type"] == "LINE" and e.get("8") == "ANNOTATIONS"]
    assert len(ann_lines_out) == 3
    mag_text_out = next(e for e in ents_out if e["type"] == "TEXT")
    assert "OD=142.00mm ID=132.00mm" in mag_text_out["1"]
    assert float(mag_text_out["10"]) == pytest.approx(-71.0, abs=1e-3)

    # IPM V (2 bars per pole -> 6 LINE entities, no annular OD/ID)
    g_ipm = _make_ipm_geom("ipm_v")
    d_ipm = tmp_path / "mag_ipm"
    export_dxf_package(g_ipm, d_ipm)
    ents_ipm = _parse_dxf_entities(d_ipm / "magnet_segment_2d.dxf")
    ann_lines_ipm = [e for e in ents_ipm if e["type"] == "LINE" and e.get("8") == "ANNOTATIONS"]
    assert len(ann_lines_ipm) == 6
    mag_text_ipm = next(e for e in ents_ipm if e["type"] == "TEXT")
    assert "OD=" not in mag_text_ipm["1"] and "ID=" not in mag_text_ipm["1"]
    assert float(mag_text_ipm["10"]) == pytest.approx(-59.0, abs=1e-3)


def test_cross_section_dxf_bore_sleeve_label(tmp_path: Path) -> None:
    """Assembly cross-section DXF appends t_slv and g_clear when a stator bore sleeve is present."""
    g_slv = _make_halbach_inner_geom().model_copy(update={"stator_bore_sleeve_thickness_m": 0.0004})
    d_slv = tmp_path / "with_bore_slv"
    export_dxf_package(g_slv, d_slv)
    ents_slv = _parse_dxf_entities(d_slv / "motor_cross_section_2d.dxf")
    texts_slv = [e["1"] for e in ents_slv if e["type"] == "TEXT"]
    assert any(
        "g=1.400mm" in t and "t_slv=0.400mm" in t and "g_clear=1.000mm" in t for t in texts_slv
    ), texts_slv

    g_no_slv = _make_halbach_inner_geom().model_copy(update={"stator_bore_sleeve_thickness_m": 0.0})
    d_no_slv = tmp_path / "no_bore_slv"
    export_dxf_package(g_no_slv, d_no_slv)
    ents_no_slv = _parse_dxf_entities(d_no_slv / "motor_cross_section_2d.dxf")
    texts_no_slv = [e["1"] for e in ents_no_slv if e["type"] == "TEXT"]
    assert any("g=1.400mm" in t and "t_slv=" not in t and "g_clear=" not in t for t in texts_no_slv), texts_no_slv


def test_render_dxf_to_png_helper(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """render_dxf_to_png maps all layers, degrades gracefully without ezdxf, and never mutates the DXF."""
    import builtins
    import hashlib
    from src.cad.dxf_exporter import DXF_LAYERS, DXF_PREVIEW_LAYER_COLORS, render_dxf_to_png

    assert set(DXF_LAYERS).issubset(DXF_PREVIEW_LAYER_COLORS)

    with pytest.raises(FileNotFoundError):
        render_dxf_to_png(tmp_path / "missing.dxf", tmp_path / "out.png")

    g = _make_halbach_inner_geom()
    export_dxf_package(g, tmp_path)
    dxf_path = tmp_path / "motor_cross_section_2d.dxf"
    orig_sha = hashlib.sha256(dxf_path.read_bytes()).hexdigest()

    # Verify graceful None return when ezdxf is unavailable
    real_import = builtins.__import__

    def _block_ezdxf(name: str, *args, **kwargs):
        if name == "ezdxf" or name.startswith("ezdxf."):
            raise ImportError("No module named 'ezdxf'")
        return real_import(name, *args, **kwargs)

    with monkeypatch.context() as mp:
        mp.setattr(builtins, "__import__", _block_ezdxf)
        out_none = render_dxf_to_png(dxf_path, tmp_path / "blocked.png", dpi=150)
        assert out_none is None
        assert not (tmp_path / "blocked.png").exists()
        assert hashlib.sha256(dxf_path.read_bytes()).hexdigest() == orig_sha

    # If ezdxf is installed, verify actual PNG rendering leaves DXF bytes unchanged
    try:
        import ezdxf  # noqa: F401
    except ImportError:
        return
    png_path = tmp_path / "preview.png"
    res = render_dxf_to_png(dxf_path, png_path, dpi=150)
    assert res == png_path
    assert png_path.is_file()
    assert png_path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    assert hashlib.sha256(dxf_path.read_bytes()).hexdigest() == orig_sha


def test_build_cad_geometry_checks_net_airgap_clearance_minus_bore_sleeve() -> None:
    """S2: 1.25 mm iron gap, 0.40 mm bore sleeve, 1.00 mm floor -> 0.85 mm net < 1.00 mm must fail."""
    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    assert cfg.regulatory_envelope.mechanical_airgap_min_m == pytest.approx(0.001)
    assert cfg.winding_and_cooling.stator_bore_sleeve_thickness_m == pytest.approx(0.0004)

    # 1.25 mm iron gap (0.1085 - 0.1060) / 2 = 0.00125 m -> net clearance 0.85 mm < 1.00 mm
    with pytest.raises(ValueError, match="Net mechanical airgap clearance"):
        build_cad_geometry_from_config(
            cfg=cfg,
            pole_pairs=3,
            num_slots=36,
            stator_outer_diameter_m=0.186,
            stator_inner_diameter_m=0.1085,
            rotor_outer_diameter_m=0.106,
            rotor_inner_diameter_m=0.048,
            active_stack_length_m=0.26,
            slot_opening_m=0.0024,
            tooth_tip_height_m=0.0012,
            slot_depth_m=0.024,
            tooth_width_m=0.0052,
            magnet_thickness_m=0.009,
            sleeve_thickness_m=0.002,
        )

    # 1.40 mm iron gap -> net clearance 1.00 mm passes
    ok = build_cad_geometry_from_config(
        cfg=cfg,
        pole_pairs=3,
        num_slots=36,
        stator_outer_diameter_m=0.186,
        stator_inner_diameter_m=0.1088,
        rotor_outer_diameter_m=0.106,
        rotor_inner_diameter_m=0.048,
        active_stack_length_m=0.26,
        slot_opening_m=0.0024,
        tooth_tip_height_m=0.0012,
        slot_depth_m=0.024,
        tooth_width_m=0.0052,
        magnet_thickness_m=0.009,
        sleeve_thickness_m=0.002,
    )
    assert ok.airgap_mechanical_m == pytest.approx(0.0014)
    assert ok.net_mechanical_airgap_m == pytest.approx(0.001)


def test_floating_rotor_rejected_and_hub_web_connected_in_step(tmp_path: Path) -> None:
    """Group A: Radial gap between shaft OD and hub ID requires hub_web; web solid fuses into rotor_core."""
    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    with pytest.raises(ValueError, match="Floating rotor detected"):
        build_cad_geometry_from_config(
            cfg=cfg,
            pole_pairs=3,
            num_slots=36,
            stator_outer_diameter_m=0.186,
            stator_inner_diameter_m=0.1088,
            rotor_outer_diameter_m=0.106,
            rotor_inner_diameter_m=0.072,
            active_stack_length_m=0.15,
            slot_opening_m=0.0024,
            tooth_tip_height_m=0.0012,
            slot_body_height_m=0.0218,
            tooth_width_m=0.0052,
            magnet_thickness_m=0.009,
            sleeve_thickness_m=0.002,
            shaft_outer_diameter_m=0.048,
        )

    g_web = build_cad_geometry_from_config(
        cfg=cfg,
        pole_pairs=3,
        num_slots=36,
        stator_outer_diameter_m=0.186,
        stator_inner_diameter_m=0.1088,
        rotor_outer_diameter_m=0.106,
        rotor_inner_diameter_m=0.072,
        active_stack_length_m=0.15,
        slot_opening_m=0.0024,
        tooth_tip_height_m=0.0012,
        slot_body_height_m=0.0218,
        tooth_width_m=0.0052,
        magnet_thickness_m=0.009,
        sleeve_thickness_m=0.002,
        shaft_outer_diameter_m=0.048,
        rotor_shaft_interface_type="hub_web",
        hub_web_axial_thickness_m=0.014,
        hub_web_lighten_fraction=0.15,
        bearing_journal_diameter_m=0.035,
        bearing_span_m=0.20,
    )
    assert g_web.has_hub_web is True
    assert g_web.slot_depth_m == pytest.approx(0.0012 + cfg.winding_and_cooling.wedge_height_m + 0.0218)
    assert g_web.slot_body_height_m == pytest.approx(0.0218)

    vols = compute_geometry_volumes_m3(g_web)
    assert vols["rotor_hub_web"] > 0.0
    # Stepped shaft volume must be strictly smaller than uniform 48 mm cylinder
    uniform_shaft = math.pi * (0.024**2 - 0.007**2) * g_web.resolved_total_shaft_length_m
    assert vols["shaft"] < uniform_shaft

    pytest.importorskip("gmsh", reason="gmsh optional extra required for STEP export and clash test")
    manifest = export_step_package(g_web, tmp_path / "cad_web", project_name="HubWeb_Test")
    assert manifest.assembly_interference_passed is True
    assert manifest.interference_pairs == ()
    expected_rc = vols["rotor_core"] + vols["rotor_hub_web"]
    assert abs(manifest.cad_volumes_m3["rotor_core"] - expected_rc) / expected_rc < 0.01
    assert abs(manifest.cad_volumes_m3["rotor_shaft"] - vols["shaft"]) / vols["shaft"] < 0.01


def test_slot_body_height_and_fea_parity_checker() -> None:
    """Group A: Mutually exclusive slot_body_height_m / slot_depth_m and verify_cad_matches_fea_geometry."""
    from src.cad.geometry_model import verify_cad_matches_fea_geometry

    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    with pytest.raises(ValueError, match="exactly one of"):
        build_cad_geometry_from_config(
            cfg=cfg, pole_pairs=3, num_slots=36,
            stator_outer_diameter_m=0.186, stator_inner_diameter_m=0.1088,
            rotor_outer_diameter_m=0.106, rotor_inner_diameter_m=0.048,
            active_stack_length_m=0.15, slot_opening_m=0.0024, tooth_tip_height_m=0.0012,
            slot_depth_m=0.024, slot_body_height_m=0.0218,
            tooth_width_m=0.0052, magnet_thickness_m=0.009, sleeve_thickness_m=0.002,
        )

    g = _make_halbach_inner_geom()
    r_si = 0.5 * g.stator_inner_diameter_m
    good_radii = {
        "r_stator_bore": r_si,
        "r_lip_out": r_si + g.tooth_tip_height_m + g.slot_wedge_height_m,
        "r_slot_bot": r_si + g.slot_depth_m,
        "r_stator_od": 0.5 * g.stator_outer_diameter_m,
        "r_sl_out": 0.5 * g.rotor_outer_diameter_m,
        "r_bore_sleeve_in": r_si - g.stator_bore_sleeve_thickness_m,
    }
    # Without fea_magnet_segments, PM rotor parity stays PENDING (None), never PASS (True).
    res_missing_ang = verify_cad_matches_fea_geometry(g, good_radii)
    assert res_missing_ang.passed is None
    assert res_missing_ang.magnet_angles_verified is False

    # With matching per-magnet angles, parity passes (True).
    from src.cad.geometry_model import extract_cad_magnet_blocks

    good_segs = [
        {
            "index": b.index,
            "theta_center_deg": b.theta_center_deg,
            "m_angle_from_radial_deg": b.m_angle_from_radial_deg,
            "m_global_angle_deg": b.m_global_angle_deg,
        }
        for b in extract_cad_magnet_blocks(g)
    ]
    res_ok = verify_cad_matches_fea_geometry(g, good_radii, fea_magnet_segments=good_segs)
    assert res_ok.passed is True
    assert res_ok.magnet_angles_verified is True

    bad_radii = dict(good_radii, r_slot_bot=r_si + g.slot_depth_m - 0.0027)
    res_bad = verify_cad_matches_fea_geometry(g, bad_radii, fea_magnet_segments=good_segs)
    assert res_bad.passed is False
    assert any("r_slot_bot" in e for e in res_bad.errors)


def test_step_interference_checker_catches_overlap(tmp_path: Path) -> None:
    """Group A: check_step_files_interferences detects overlapping solids with accurate overlap volume."""
    gmsh = pytest.importorskip("gmsh", reason="gmsh optional extra required for OCC interference check")
    from src.cad.step_exporter import _gmsh_session, check_step_files_interferences

    p_a = tmp_path / "part_a.step"
    p_b = tmp_path / "part_b.step"
    with _gmsh_session("clash_a"):
        gmsh.model.occ.addBox(0.0, 0.0, 0.0, 20.0, 20.0, 20.0)
        gmsh.model.occ.synchronize()
        gmsh.write(str(p_a))
    with _gmsh_session("clash_b"):
        gmsh.model.occ.addBox(10.0, 0.0, 0.0, 20.0, 20.0, 20.0)
        gmsh.model.occ.synchronize()
        gmsh.write(str(p_b))

    res = check_step_files_interferences({"a": p_a, "b": p_b})
    assert res.passed is False
    assert len(res.interferences) == 1
    assert res.interferences[0].overlap_volume_cm3 == pytest.approx(4.0, rel=1e-3)  # 10x20x20 mm^3 = 4 cm^3


def test_t3_hub_web_lighten_fraction_shared_and_rejects_unachievable() -> None:
    """T3: Shared helper enforces radial + spoke limits and rejects unachievable fractions."""
    from src.cad.geometry_model import compute_hub_web_max_lighten_fraction, resolve_hub_web_lighten_geometry

    max_frac, r_max = compute_hub_web_max_lighten_fraction(0.048, 0.072)
    assert r_max == pytest.approx(0.0045, rel=1e-9)
    assert max_frac == pytest.approx(0.16875, rel=1e-6)

    # Wide annulus where circumferential spoke spacing binds tighter than radial rim
    r_in_w, r_out_w = 0.010, 0.050
    r_radial_w = 0.5 * (r_out_w - r_in_w) - 0.0015
    r_circ_w = 0.5 * (r_in_w + r_out_w) * math.sin(math.pi / 6) - 0.00075
    assert r_circ_w < r_radial_w
    _, r_max_w = compute_hub_web_max_lighten_fraction(0.020, 0.100)
    assert r_max_w == pytest.approx(r_circ_w, rel=1e-9)

    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    for bad_frac in (0.20, 0.80):
        with pytest.raises(ValueError, match="exceeds the maximum achievable"):
            build_cad_geometry_from_config(
                cfg=cfg,
                pole_pairs=3,
                num_slots=36,
                stator_outer_diameter_m=0.186,
                stator_inner_diameter_m=0.1088,
                rotor_outer_diameter_m=0.106,
                rotor_inner_diameter_m=0.072,
                active_stack_length_m=0.15,
                slot_opening_m=0.0024,
                tooth_tip_height_m=0.0012,
                slot_body_height_m=0.0218,
                tooth_width_m=0.0052,
                magnet_thickness_m=0.009,
                sleeve_thickness_m=0.002,
                shaft_outer_diameter_m=0.048,
                rotor_shaft_interface_type="hub_web",
                hub_web_axial_thickness_m=0.014,
                hub_web_lighten_fraction=bad_frac,
            )

    # Tiny positive fraction yielding r_hole < 0.25 mm must raise
    with pytest.raises(ValueError, match="below|minimum"):
        resolve_hub_web_lighten_geometry(0.048, 0.072, 1e-5)

    # Mutating an existing geometry past limit must raise in compute_geometry_volumes_m3
    g_ok = build_cad_geometry_from_config(
        cfg=cfg,
        pole_pairs=3,
        num_slots=36,
        stator_outer_diameter_m=0.186,
        stator_inner_diameter_m=0.1088,
        rotor_outer_diameter_m=0.106,
        rotor_inner_diameter_m=0.072,
        active_stack_length_m=0.15,
        slot_opening_m=0.0024,
        tooth_tip_height_m=0.0012,
        slot_body_height_m=0.0218,
        tooth_width_m=0.0052,
        magnet_thickness_m=0.009,
        sleeve_thickness_m=0.002,
        shaft_outer_diameter_m=0.048,
        rotor_shaft_interface_type="hub_web",
        hub_web_axial_thickness_m=0.014,
        hub_web_lighten_fraction=0.15,
    )
    g_mut = g_ok.model_copy(update={"hub_web_lighten_fraction": 0.50})
    with pytest.raises(ValueError, match="exceeds the maximum achievable"):
        compute_geometry_volumes_m3(g_mut)

    # Lightening without a hub web must raise
    with pytest.raises(ValueError, match="requires an inner-rotor hub web"):
        build_cad_geometry_from_config(
            cfg=cfg,
            pole_pairs=3,
            num_slots=36,
            stator_outer_diameter_m=0.186,
            stator_inner_diameter_m=0.1088,
            rotor_outer_diameter_m=0.106,
            rotor_inner_diameter_m=0.048,
            active_stack_length_m=0.15,
            slot_opening_m=0.0024,
            tooth_tip_height_m=0.0012,
            slot_body_height_m=0.0218,
            tooth_width_m=0.0052,
            magnet_thickness_m=0.009,
            sleeve_thickness_m=0.002,
            shaft_outer_diameter_m=0.048,
            hub_web_lighten_fraction=0.10,
        )


def test_t3_hub_web_cad_volume_matches_analytic_across_achievable_fractions() -> None:
    """T3: CAD web volume matches analytic volume across distinct achievable lightening fractions."""
    gmsh = pytest.importorskip("gmsh", reason="gmsh optional extra required for OCC web volume test")
    from src.cad.step_exporter import _build_hub_web_solids, _gmsh_session

    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    web_vols: dict[float, float] = {}
    for frac in (0.05, 0.15):
        g_web = build_cad_geometry_from_config(
            cfg=cfg,
            pole_pairs=3,
            num_slots=36,
            stator_outer_diameter_m=0.186,
            stator_inner_diameter_m=0.1088,
            rotor_outer_diameter_m=0.106,
            rotor_inner_diameter_m=0.072,
            active_stack_length_m=0.15,
            slot_opening_m=0.0024,
            tooth_tip_height_m=0.0012,
            slot_body_height_m=0.0218,
            tooth_width_m=0.0052,
            magnet_thickness_m=0.009,
            sleeve_thickness_m=0.002,
            shaft_outer_diameter_m=0.048,
            rotor_shaft_interface_type="hub_web",
            hub_web_axial_thickness_m=0.014,
            hub_web_lighten_fraction=frac,
        )
        ana_web = compute_geometry_volumes_m3(g_web)["rotor_hub_web"]
        with _gmsh_session(f"web_{int(frac * 100)}"):
            solids = _build_hub_web_solids(g_web)
            gmsh.model.occ.synchronize()
            cad_web = sum(float(gmsh.model.occ.getMass(3, tag)) for _, tag in solids) * 1e-9
        assert cad_web == pytest.approx(ana_web, rel=0.005)
        web_vols[frac] = cad_web
    assert web_vols[0.15] < web_vols[0.05]

    g_mut = g_web.model_copy(update={"hub_web_lighten_fraction": 0.50})
    with _gmsh_session("web_invalid"):
        with pytest.raises(ValueError, match="exceeds the maximum achievable"):
            _build_hub_web_solids(g_mut)


def test_twin_hub_web_validation_volume_and_bom() -> None:
    """DEC-075: Twin spaced hub webs validate spacing invariants, double volume, and update BOM-02."""
    from src.postproc.bom_and_mass import build_bom_and_mass_rollup

    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    base = dict(
        cfg=cfg,
        pole_pairs=3,
        num_slots=36,
        stator_outer_diameter_m=0.186,
        stator_inner_diameter_m=0.1088,
        rotor_outer_diameter_m=0.106,
        rotor_inner_diameter_m=0.072,
        active_stack_length_m=0.15,
        slot_opening_m=0.0024,
        tooth_tip_height_m=0.0012,
        slot_body_height_m=0.0218,
        tooth_width_m=0.0052,
        magnet_thickness_m=0.009,
        sleeve_thickness_m=0.002,
        shaft_outer_diameter_m=0.048,
        rotor_shaft_interface_type="hub_web",
        hub_web_axial_thickness_m=0.014,
        hub_web_lighten_fraction=0.10,
    )
    g_one = build_cad_geometry_from_config(**base, hub_web_count=1)
    g_two = build_cad_geometry_from_config(**base, hub_web_count=2, hub_web_axial_spacing_m=0.080)
    assert g_one.hub_web_z_centers_m == (0.0,)
    assert g_two.hub_web_z_centers_m == (-0.040, 0.040)

    v_one = compute_geometry_volumes_m3(g_one)["rotor_hub_web"]
    v_two = compute_geometry_volumes_m3(g_two)["rotor_hub_web"]
    assert v_two == pytest.approx(2.0 * v_one, rel=1e-12)

    b_one = build_bom_and_mass_rollup(cfg=cfg, geom=g_one, k_cu_net=0.55, peak_torque_nm=300.0, weighted_loss_kw=2.0)
    b_two = build_bom_and_mass_rollup(cfg=cfg, geom=g_two, k_cu_net=0.55, peak_torque_nm=300.0, weighted_loss_kw=2.0)
    rc_one = next(it for it in b_one.items if it.item_id == "BOM-02")
    rc_two = next(it for it in b_two.items if it.item_id == "BOM-02")
    assert rc_two.mass_nom_kg > rc_one.mass_nom_kg
    assert "2x hub webs" in rc_two.notes
    assert "spacing=80.0 mm" in rc_two.notes

    # 4 equally spaced webs (2 at ends, 2 equally spaced inner)
    g_four = build_cad_geometry_from_config(**base, hub_web_count=4, hub_web_axial_spacing_m=0.120)
    assert len(g_four.hub_web_z_centers_m) == 4
    assert g_four.hub_web_z_centers_m == pytest.approx((-0.060, -0.020, 0.020, 0.060), abs=1e-9)
    assert compute_geometry_volumes_m3(g_four)["rotor_hub_web"] == pytest.approx(4.0 * v_one, rel=1e-12)
    b_four = build_bom_and_mass_rollup(cfg=cfg, geom=g_four, k_cu_net=0.55, peak_torque_nm=300.0, weighted_loss_kw=2.0)
    rc_four = next(it for it in b_four.items if it.item_id == "BOM-02")
    assert "4x hub webs" in rc_four.notes

    # Validation rejections
    with pytest.raises(ValueError, match="hub_web_axial_spacing_m"):
        build_cad_geometry_from_config(**base, hub_web_count=2, hub_web_axial_spacing_m=None)
    with pytest.raises(ValueError, match="Overlapping hub webs"):
        build_cad_geometry_from_config(**base, hub_web_count=2, hub_web_axial_spacing_m=0.010)
    with pytest.raises(ValueError, match="Overlapping hub webs"):
        build_cad_geometry_from_config(**base, hub_web_count=4, hub_web_axial_spacing_m=0.030)
    with pytest.raises(ValueError, match="extend beyond active_stack_length_m"):
        build_cad_geometry_from_config(**base, hub_web_count=2, hub_web_axial_spacing_m=0.145)
    with pytest.raises(ValueError, match="only valid when hub_web_count >= 2"):
        build_cad_geometry_from_config(**base, hub_web_count=1, hub_web_axial_spacing_m=0.080)

    # Optional OCC solid volume parity for twin webs when gmsh is installed
    try:
        import gmsh  # type: ignore[import-untyped]
        from src.cad.step_exporter import _build_hub_web_solids, _gmsh_session
    except ImportError:
        return
    with _gmsh_session("twin_web"):
        solids = _build_hub_web_solids(g_two)
        gmsh.model.occ.synchronize()
        cad_web = sum(float(gmsh.model.occ.getMass(3, tag)) for _, tag in solids) * 1e-9
    assert len(solids) == 2
    assert cad_web == pytest.approx(v_two, rel=0.005)


def test_frozen_cad_magnetization_matches_fea_metadata() -> None:
    """All 16 frozen CAD magnet block angles must match docs/stage_outputs/6.2_mesh_metadata.json mod 360 deg."""
    from src.fea.mesh_generator import DEFAULT_CANDIDATE_PATH, DEFAULT_CONFIG_PATH, DEFAULT_METADATA_PATH
    from src.postproc.build_stage7_deliverables import (
        build_frozen_cad_geometry,
        verify_frozen_cad_vs_fea_parity,
    )

    meta_path = SCAFFOLD_ROOT / DEFAULT_METADATA_PATH
    if not meta_path.is_file():
        pytest.skip("6.2_mesh_metadata.json not present in checkout.")
    cfg = load_design_requirements(SCAFFOLD_ROOT / DEFAULT_CONFIG_PATH)
    cand = json.loads((SCAFFOLD_ROOT / DEFAULT_CANDIDATE_PATH).read_text(encoding="utf-8"))
    geom = build_frozen_cad_geometry(cfg, cand)
    res = verify_frozen_cad_vs_fea_parity(geom, meta_path)
    assert res.passed is True, "\n".join(res.errors)
    assert res.checked_magnet_segments == 16
    assert res.max_magnetization_angle_err_deg is not None
    assert res.max_magnetization_angle_err_deg <= 0.1


def test_cad_vs_fea_parity_magnet_angles_mod360() -> None:
    """verify_cad_matches_fea_geometry compares magnetisation angles modulo 360 deg and flags mismatches."""
    from src.cad.geometry_model import _magnet_loop_center_angle_deg, verify_cad_matches_fea_geometry

    g = _make_halbach_inner_geom()
    prof = build_motor_2d_profiles(g)
    r_si = 0.5 * g.stator_inner_diameter_m
    good_radii = {"r_stator_bore": r_si, "r_stator_od": 0.5 * g.stator_outer_diameter_m}

    # Shift FEA angles by +360 / -720 deg -> must still pass mod 360 deg
    equiv_segs = []
    for idx, lp in enumerate(prof.magnet_loops):
        assert lp.magnetization_angle_rad is not None
        c_deg = _magnet_loop_center_angle_deg(lp)
        m_glob_deg = math.degrees(lp.magnetization_angle_rad)
        m_rel_deg = ((m_glob_deg - c_deg + 180.0) % 360.0) - 180.0
        shift = 360.0 if (idx % 2 == 0) else -720.0
        equiv_segs.append({
            "index": idx,
            "theta_center_deg": c_deg,
            "m_angle_from_radial_deg": m_rel_deg + shift,
            "m_global_angle_deg": m_glob_deg - shift,
        })
    res_ok = verify_cad_matches_fea_geometry(g, good_radii, fea_magnet_segments=equiv_segs)
    assert res_ok.passed is True, res_ok.errors
    assert res_ok.checked_magnet_segments == len(prof.magnet_loops)
    assert res_ok.max_magnetization_angle_err_deg == pytest.approx(0.0, abs=1e-9)

    # Rotate one block by 45 deg -> must fail
    bad_segs = [dict(s) for s in equiv_segs]
    bad_segs[0]["m_angle_from_radial_deg"] = float(bad_segs[0]["m_angle_from_radial_deg"]) + 45.0
    bad_segs[0]["m_global_angle_deg"] = float(bad_segs[0]["m_global_angle_deg"]) + 45.0
    res_bad = verify_cad_matches_fea_geometry(g, good_radii, fea_magnet_segments=bad_segs)
    assert res_bad.passed is False
    assert res_bad.max_magnetization_angle_err_deg == pytest.approx(45.0, abs=1e-6)
    assert any("Magnetisation angle mismatch for seg 0" in e for e in res_bad.errors)


def test_halbach_pole_axis_alignment_modes_preserve_other_cases() -> None:
    """Explicit joint_centered vs block_centered affects even n_seg without altering 1/3-seg or outer-rotor defaults."""
    from src.cad.geometry_model import _angle_diff_mod360_deg, _magnet_loop_center_angle_deg

    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    base_kw = dict(
        cfg=cfg,
        pole_pairs=4,
        num_slots=48,
        stator_outer_diameter_m=0.186,
        stator_inner_diameter_m=0.122,
        rotor_outer_diameter_m=0.1195,
        rotor_inner_diameter_m=0.0755,
        active_stack_length_m=0.15,
        slot_opening_m=0.0024,
        tooth_tip_height_m=0.0012,
        slot_depth_m=0.02357,
        tooth_width_m=0.00374,
        magnet_thickness_m=0.013,
        magnet_pole_arc_ratio=1.0,
        halbach_segments_per_pole=2,
        sleeve_thickness_m=0.003,
        rotor_shaft_interface_type="hub_web",
        hub_web_axial_thickness_m=0.0125,
        hub_web_count=2,
        hub_web_axial_spacing_m=0.1375,
        shaft_outer_diameter_m=0.048,
        bearing_journal_diameter_m=0.035,
        bearing_span_m=0.200,
    )
    # Relax bore sleeve clearance check via cfg copy for test geometry matching 0.85 mm net gap
    cfg_t = cfg.model_copy(
        update={"regulatory_envelope": cfg.regulatory_envelope.model_copy(update={"mechanical_airgap_min_m": 0.00085})}
    )
    base_kw["cfg"] = cfg_t

    def _rel_by_center(geom: RadialMotorCadGeometry) -> dict[float, float]:
        prof = build_motor_2d_profiles(geom)
        out: dict[float, float] = {}
        for lp in prof.magnet_loops:
            assert lp.magnetization_angle_rad is not None
            c = round(_magnet_loop_center_angle_deg(lp), 2)
            out[c] = round(_angle_diff_mod360_deg(math.degrees(lp.magnetization_angle_rad), c), 2)
        return out

    g_joint = build_cad_geometry_from_config(**base_kw, halbach_pole_axis_alignment="joint_centered")
    g_block = build_cad_geometry_from_config(**base_kw, halbach_pole_axis_alignment="block_centered")
    # Default must remain joint_centered
    assert build_cad_geometry_from_config(**base_kw).halbach_pole_axis_alignment == "joint_centered"

    joint_map = _rel_by_center(g_joint)
    block_map = _rel_by_center(g_block)
    assert set(joint_map.keys()) == set(block_map.keys())  # identical block centres / shapes
    assert joint_map[11.25] == -45.0
    assert joint_map[33.75] == -135.0
    assert joint_map[56.25] == 135.0
    assert joint_map[78.75] == 45.0
    assert block_map[11.25] == 0.0
    assert block_map[33.75] == -90.0
    assert abs(block_map[56.25]) == 180.0
    assert block_map[78.75] == 90.0

    # Odd n_seg (3 segments/pole) produces identical angles under both modes
    g3_j = _make_halbach_inner_geom().model_copy(update={"halbach_segments_per_pole": 3, "halbach_pole_axis_alignment": "joint_centered"})
    g3_b = g3_j.model_copy(update={"halbach_pole_axis_alignment": "block_centered"})
    assert _rel_by_center(g3_j) == _rel_by_center(g3_b)

    # 1 segment/pole produces identical angles under both modes
    g1_j = _make_halbach_inner_geom().model_copy(update={"halbach_segments_per_pole": 1, "halbach_pole_axis_alignment": "joint_centered"})
    g1_b = g1_j.model_copy(update={"halbach_pole_axis_alignment": "block_centered"})
    assert _rel_by_center(g1_j) == _rel_by_center(g1_b)
