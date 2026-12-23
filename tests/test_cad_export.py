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
    return build_cad_geometry_from_config(
        cfg=cfg,
        pole_pairs=3,
        num_slots=36,
        stator_outer_diameter_m=0.186,
        stator_inner_diameter_m=0.108,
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
    )
    assert math.isclose(g_custom.airgap_mechanical_m, 0.002, rel_tol=1e-9)
    assert math.isclose(g_custom.shaft_outer_diameter_m, 0.042, rel_tol=1e-9)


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
