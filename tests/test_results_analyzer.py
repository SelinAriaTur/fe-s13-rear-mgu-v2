"""Verification tests for Stage 6.3b post-processor, SC ODEs, FEA losses, NVH, LPTN & demag."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from src.postproc.results_analyzer import (
    DEFAULT_DEMAG_PNG_PATH,
    DEFAULT_FIELD_PNG_PATH,
    DEFAULT_REPORT_PATH,
    DEFAULT_RESULTS_JSON_PATH,
    evaluate_patch_demag_stats,
    run_transient_torsional_check,
)

PROJECT_ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def audit_results() -> dict:
    path = PROJECT_ROOT / DEFAULT_RESULTS_JSON_PATH
    assert path.is_file(), f"Missing Stage 6.3b JSON output: {path}"
    return json.loads(path.read_text(encoding="utf-8"))


def test_stage_6_3b_artifacts_exist() -> None:
    for rel in (
        DEFAULT_RESULTS_JSON_PATH,
        DEFAULT_REPORT_PATH,
        DEFAULT_FIELD_PNG_PATH,
        DEFAULT_DEMAG_PNG_PATH,
    ):
        p = PROJECT_ROOT / rel
        assert p.is_file() and p.stat().st_size > 1000, f"Artifact missing or empty: {p}"


def test_material_law_audit_recorded_and_passed(audit_results: dict) -> None:
    ml = audit_results["material_law_audit"]
    assert ml["passed"] is True
    assert ml["stage_6_3a_audit"]["passed"] is True
    assert ml["all_full_360_fault_bh_passed"] is True
    assert len(ml["full_360_fault_solves"]) >= 1
    for lbl, aud in ml["full_360_fault_solves"].items():
        assert aud["passed"] is True, f"Full-360 fault '{lbl}' failed B-H material-law check: {aud}"
        assert aud["max_rel_err_pct"] < 1.0


def test_six_phase_channel_inductances_consistent(audit_results: dict) -> None:
    ind_h = audit_results["six_phase_inductances"]["hot_200c"]
    ind_c = audit_results["six_phase_inductances"]["cold_0c"]
    assert ind_h["l_d1_h"] > 0.0 and ind_h["m_d12_h"] > 0.0
    assert ind_c["l_d1_h"] > 0.0 and ind_c["m_d12_h"] > 0.0
    ckpt = json.loads((PROJECT_ROOT / "docs/stage_outputs/6.3a_checkpoint_summary.json").read_text(encoding="utf-8"))
    l_d_fea = ckpt["flux_map"]["l_d_fea_200c_h"]
    rel_err = abs(ind_h["l_d_eff_balanced_h"] - l_d_fea) / l_d_fea
    assert rel_err < 0.03, f"L_d1+M_d12 mismatch vs 6.3a L_d: {rel_err*100:.2f}%"


def test_sc_odes_physical_invariants(audit_results: dict) -> None:
    sc = audit_results["sc_odes"]
    assert sc["case04_hot_governing"]["i_phase_pk_a"] > 0.0
    assert sc["case04_cold_governing"]["i_phase_pk_a"] >= sc["case04_hot_governing"]["i_phase_pk_a"]
    assert sc["case05_cold"]["i_sc_pk_a"] >= sc["case05_hot"]["i_sc_pk_a"]
    assert sc["case07_cold_open"]["i_phase_pk_a"] >= sc["case07_hot_open"]["i_phase_pk_a"]
    assert sc["worst_t_sc_pk_nm"] > 0.0
    assert sc["worst_i2t_a2s"] > 0.0
    assert abs(sc["asc_braking_hot"]["t_brake_peak_nm"]) > 0.0


def test_transient_torsional_check_and_helper(audit_results: dict) -> None:
    tor = audit_results["torsional_transient"]
    assert len(tor["torsional_crossings_rpm"]) >= 4
    assert tor["transient_torsional_peak_shear_pa"] > 0.0
    assert tor["transient_torsional_sf"] >= 1.25
    assert tor["transient_torsional_verified"] is True

    # Unit invariant check on synthetic step
    t = np.linspace(0.0, 0.02, 200)
    t_step = np.full_like(t, 100.0)
    res = run_transient_torsional_check(
        f_torsional_hz=500.0,
        torsional_crossings_rpm={1: 7500.0},
        n_overspeed_rpm=20000.0,
        j_eff_kg_m2=0.01,
        k_tor_nm_rad=0.01 * (2.0 * math.pi * 500.0) ** 2,
        r_shaft_out_m=0.024,
        r_shaft_in_m=0.011,
        torsion_kt=1.6,
        shaft_yield_pa=1070.0e6,
        torque_harmonics_nm={1: 5.0},
        sc_torque_time_s=t,
        sc_torque_nm=t_step,
        zeta=0.02,
    )
    # Undamped/lightly damped step DAF lies near 2*(1 - exp(-pi*zeta)) ~ 1.94
    assert 1.7 <= res["sc_dynamic_amplification_factor"] <= 2.1


def test_rated_sweep_bertotti_and_av_eddy(audit_results: dict) -> None:
    rt = audit_results["rated_full360"]
    assert rt["steps"] == 240
    assert rt["delta_theta_elec_deg"] <= 2.0
    assert rt["steps_per_slot_pitch"] >= 12.0
    assert 0.0 < rt["efficiency_rated"] < 1.0
    assert rt["max_arkkio_vs_park_err_pct"] < 1.0

    lb = audit_results["losses_and_bertotti"]
    assert lb["bertotti_fit"]["k_h"] > 0.0
    assert lb["bertotti_fit"]["k_c"] > 0.0
    assert lb["bertotti_fit"]["k_e"] > 0.0
    assert lb["bertotti_quality_check"]["status"] == "PASS"
    assert lb["bertotti_quality_check"]["residual_dof"] >= 2
    assert lb["core_loss_fit_max_rel_err_pct"] <= 15.0
    assert lb["core_loss_fit_status"] == "PASS"
    assert lb["p_fe_rated_w"] > 0.0

    av = audit_results["pwm_av_eddy"]
    assert av["max_abs_net_current_a"] < 1e-10
    assert av["p_mag_eddy_2d_w"] > 0.0
    assert av["p_sleeve_eddy_2d_w"] >= 0.0
    assert av["axial_3d_audit_fsw"]["is_reaction_limited"] is True


def test_lptn_fea_closure(audit_results: dict) -> None:
    th = audit_results["lptn_fea_closure"]
    assert th["fea_to_lptn_closed"] is True
    assert th["ss_180kw_3d_eddy"]["t_winding_hotspot_c"] <= 180.0
    assert th["ss_180kw_3d_eddy"]["t_magnet_c"] <= 200.0
    assert th["ss_180kw_3d_eddy"]["t_coolant_out_c"] <= 120.0
    assert th["onb_chf_ss"]["passed"] is True
    assert th["onb_chf_pk"]["passed"] is True


def test_demag_audit_all_10_cases_and_patch_helper(audit_results: dict) -> None:
    cases = audit_results["demag_fault_cases"]
    assert len(cases) == 10
    for c in cases:
        assert c["patch_actual_area_mm2"] >= 0.24
        assert math.isfinite(c["hk_margin_pct"]) and math.isfinite(c["hd5_margin_pct"])
        if c["recoil_check_triggered"]:
            assert c["irreversible_flux_drop_pct"] is not None
            assert c["irreversible_flux_drop_pct"] < 1.0, f"{c['case_id']} flux drop >= 1%!"
        assert c["passed"] is True

    # Synthetic uniform opposing field check on evaluate_patch_demag_stats
    n = 10
    xc = np.linspace(0.05, 0.051, n)
    yc = np.zeros(n)
    areas = np.full(n, 0.05e-6)
    bx = np.full(n, 0.5)
    by = np.zeros(n)
    stats = evaluate_patch_demag_stats({100: (xc, yc, areas, bx, by, 0.0)}, br_t=1.115, recoil_mu_r=1.05)
    assert stats["patch_actual_area_m2"] >= 0.25e-6
    assert stats["h_opp_patch_a_m"] > 0.0
    assert math.isclose(stats["h_opp_patch_a_m"], stats["h_opp_elem_max_a_m"], rel_tol=1e-6)
