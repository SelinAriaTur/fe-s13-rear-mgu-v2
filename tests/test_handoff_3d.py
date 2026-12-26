"""Physical invariant tests for Item 2A (MCU handoff), 2B (Detailed 3D CAD/BOM) & 2C (3D Multiphysics)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from src.cad.step_exporter import verify_step_file

PROJECT_ROOT = Path(__file__).resolve().parents[1]
HANDOFF_DIR = PROJECT_ROOT / "docs" / "handoff"


def test_mcu_controls_handoff_invariants() -> None:
    p = HANDOFF_DIR / "mcu_controls_handoff.json"
    assert p.is_file()
    data = json.loads(p.read_text(encoding="utf-8"))
    assert data["calibration_row_count"] > 100
    assert (HANDOFF_DIR / "mcu_mtpa_mtpv_tables.csv").is_file()
    assert (HANDOFF_DIR / "mcu_controls_spec.md").is_file()

    # REG-34 DC-power limiter strictly enforces |P_dc| <= 350,000 W
    for op in data["mission_op_limiter_audit"]:
        assert op["passes_reg34_350kw_dc"] is True
        assert abs(op["p_dc_clamped_w"]) <= 350_001.0
    for key, pts in data["dc_limiter_curves"].items():
        assert len(pts) > 5, key
        for pt in pts:
            assert abs(pt["p_dc_limited_w"]) <= 350_001.0, (key, pt)

    # REC-04 <10 us ASC latch budget keeps bus under 1,000 V from 820 V nom
    asc = data["asc_latch_budget"]
    assert asc["passes_10us_under_1000v_from_nom"] is True
    assert asc["v_dc_after_10us_from_nom_pk_v"] < asc["v_dc_max_v"]
    assert asc["t_latch_max_from_nom_peak_us"] > 10.0


def test_detailed_3d_cad_and_bom_invariants() -> None:
    p = HANDOFF_DIR / "cad_bom_closure.json"
    assert p.is_file()
    data = json.loads(p.read_text(encoding="utf-8"))
    assert data["all_steps_verified"] is True
    assert data["assembly_interference_passed"] is True
    assert data["interference_pairs"] == []
    assert data["rec08_closed"] is True
    assert data["reg21_non_ti_m6_bolts_verified"] is True
    assert data["reg24_sensor_count"] <= 2

    bs = data["bom_summary"]
    assert bs["overhead_estimate_fraction_of_dry"] == 0.0
    assert bs["dry_assembly_rss_kg"]["nom_kg"] > 20.0
    assert bs["mass_declaration_band_pct"] <= 3.0

    # Re-verify every detailed STEP file on disk
    for rec in data["step_files"]:
        step_p = PROJECT_ROOT / rec["relative_path"]
        assert step_p.is_file()
        ver = verify_step_file(step_p)
        assert ver.passed is True, (rec["filename"], ver.errors)
        assert ver.total_volume_m3 > 0.0

    # REG-33 clear-gap trade accurately flags 0.85 mm < 1.00 mm
    reg33 = data["reg33_bore_sleeve_trade"]
    assert reg33["current_net_clear_fluid_gap_mm"] == pytest.approx(0.85, abs=0.01)
    assert reg33["passes_1mm_on_net_clear_gap"] is False


def test_cad_bom_closure_matches_design_package_summary() -> None:
    closure = json.loads((HANDOFF_DIR / "cad_bom_closure.json").read_text(encoding="utf-8"))
    summary_path = PROJECT_ROOT / "docs" / "deliverables" / "design_package_summary.json"
    summary = json.loads(summary_path.read_text(encoding="utf-8"))

    reg33 = closure["reg33_bore_sleeve_trade"]
    pkg_closure_pct = float(summary["mechanical_summary"]["dynamic_airgap_closure_pct"])
    assert reg33["dynamic_closure_pct_of_0p85mm"] == pytest.approx(pkg_closure_pct, abs=0.02)
    assert reg33["estimated_dynamic_radial_closure_mm"] == pytest.approx(
        pkg_closure_pct / 100.0 * reg33["current_net_clear_fluid_gap_mm"], abs=0.002
    )


def test_multiphysics_3d_fea_invariants() -> None:
    p = HANDOFF_DIR / "multiphysics_3d_results.json"
    assert p.is_file()
    assert (HANDOFF_DIR / "multiphysics_3d_report.md").is_file()
    assert (HANDOFF_DIR / "handoff_3d_summary.png").is_file()
    data = json.loads(p.read_text(encoding="utf-8"))

    # 3D eddy reaction-shielding: GetDP matches exact Helmholtz Fourier series (<2% err)
    eddy = data["eddy_3d_reaction_shielding"]
    assert eddy["helmholtz_vs_getdp_total_err_pct"] < 2.0
    for row in eddy["by_frequency"]:
        assert 0.0 < row["k_3d_getdp_fea"] < 1.0
        assert row["fea_vs_analytical_err_pct"] < 2.0
        assert row["helmholtz_vs_getdp_err_pct"] < 2.0

    # 3D Neumann end-winding L_ew and R_ew positive & physically plausible
    ew = data["end_winding_3d_neumann"]
    assert 1.0 < ew["l_ew_3d_neumann_uh"] < 20.0
    assert 1.0 < ew["r_ew_3d_20c_mohm"] < 20.0

    # 3D thermal FEA reconciles with LPTN and ONB/CHF passes; cold Delta P > hot Delta P
    th = data["thermal_3d_and_hydraulics"]
    assert 60.0 < th["t_winding_max_c"] < 180.0
    assert abs(th["winding_3d_minus_lptn_max_k"]) < 15.0
    assert th["onb_chf_stage6_fea"]["passed"] is True
    dp_0 = next(r["dp_total_pa"] for r in th["hydraulic_manifold_sweep"] if r["flow_fraction"] == 1.0 and r["temp_c"] == 0.0)
    dp_60 = next(r["dp_total_pa"] for r in th["hydraulic_manifold_sweep"] if r["flow_fraction"] == 1.0 and r["temp_c"] == 60.0)
    assert dp_0 > dp_60 > 0.0

    # 3D modal modes positive, ordered, and 2-level TET10 mesh converged <= 5%
    modal = data["stator_housing_3d_modal"]
    modes = modal["lowest_3d_elastic_modes_hz"]
    assert len(modes) >= 6
    assert all(m > 200.0 for m in modes)
    assert modes == sorted(modes)
    assert modal["mesh_convergence"]["converged_5pct"] is True
    assert modal["mesh_convergence"]["max_rel_shift_pct"] <= 5.0

    # 3D gyroscopic whirl split FW > BW >= 1.30x overspeed & bearing fit pass
    rd = data["rotordynamics_3d_gyroscopic"]
    assert rd["n_cr1_fw_rpm"] > rd["n_cr1_bw_rpm"]
    assert rd["passes_1p3x_overspeed"] is True
    assert rd["bearing_axial_thermal_fit"]["passed"] is True
