"""Automated pytest verification for Stage A 4-web rotor-to-shaft hub fix study."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from src.handoff.rotor_4web_fix_study import (
    OUT_JSON_PATH,
    OUT_MD_PATH,
    PLOT_AXIAL_PATH,
    PLOT_CAMPBELL_PATH,
    PLOT_SUMMARY_PATH,
    PLOT_UNBALANCE_PATH,
    PROJECT_ROOT,
)

RESULTS_PATH = PROJECT_ROOT / OUT_JSON_PATH


@pytest.fixture(scope="module")
def study_results() -> dict:
    assert RESULTS_PATH.is_file(), f"Missing study JSON: {RESULTS_PATH}. Run src.handoff.rotor_4web_fix_study first."
    return json.loads(RESULTS_PATH.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def by_id(study_results: dict) -> dict[str, dict]:
    return {c["id"]: c for c in study_results["candidates"]}


def test_stage_a_artifacts_exist_and_non_empty() -> None:
    for rel in (
        OUT_MD_PATH,
        OUT_JSON_PATH,
        PLOT_CAMPBELL_PATH,
        PLOT_UNBALANCE_PATH,
        PLOT_AXIAL_PATH,
        PLOT_SUMMARY_PATH,
    ):
        p = PROJECT_ROOT / rel
        assert p.is_file(), f"Missing Stage A artifact: {p}"
        assert p.stat().st_size > 1024, f"Artifact unexpectedly small: {p}"


def test_baseline_parity_with_frozen_deliverables_and_stage63b(study_results: dict, by_id: dict) -> None:
    bpar = study_results["baseline_parity"]
    c0 = by_id["1web_25p0mm"]

    # Active + insulation nominal mass matches frozen design_package_summary.json within 2 g
    assert abs(bpar["mass_diff_kg"]) < 0.002
    assert c0["mass_and_inertia"]["active_plus_insul_rss_nom_kg"] == pytest.approx(23.9361, abs=0.002)

    # Exact Stage 6.3b shrink-fit parity (incl. 20 C shaft-to-hub gradient)
    assert bpar["sf_63b_p_cold_mpa"] == pytest.approx(47.9945, abs=0.1)
    assert bpar["sf_63b_p_hot_mpa"] == pytest.approx(60.2059, abs=0.1)
    assert bpar["sf_63b_slip_torque_nm"] == pytest.approx(651.37, abs=1.0)

    # CFRP sleeve 4-corner parity
    assert bpar["sleeve_hoop_sf"] == pytest.approx(1.615, abs=0.005)
    assert bpar["sleeve_p_contact_min_mpa"] > 28.0
    assert bpar["sleeve_p_hub_mag_min_mpa"] > 5.0
    assert bpar["sleeve_radial_compressive"] is True


def test_mass_rollup_invariants_and_web_thickness_scaling(by_id: dict) -> None:
    base = by_id["1web_25p0mm"]["mass_and_inertia"]
    for cid in ("4web_6p25mm", "2web_12p5mm", "3web_8p33mm"):
        dm = by_id[cid]["mass_and_inertia"]["delta_active_mass_vs_baseline_kg"]
        assert abs(dm) < 0.001, f"{cid} should be mass-neutral vs 1x25 mm baseline, got {dm}"

    # Linear t_web scaling: 4 * (6.50 - 6.00) = +2.0 mm total -> ~ +0.02363 kg
    m_lo = by_id["4web_6p00mm"]["mass_and_inertia"]["m_webs_kg"]
    m_mid = by_id["4web_6p25mm"]["mass_and_inertia"]["m_webs_kg"]
    m_hi = by_id["4web_6p50mm"]["mass_and_inertia"]["m_webs_kg"]
    assert m_hi > m_mid > m_lo
    assert (m_hi - m_lo) == pytest.approx(2.0 * (m_hi - m_mid), rel=1e-6)
    assert (m_hi - m_lo) / 2.0 == pytest.approx(0.011815, abs=1e-4)

    # Lightening holes save ~0.060 kg
    dm_lt = by_id["4web_6p25mm_lightened"]["mass_and_inertia"]["delta_active_mass_vs_baseline_kg"]
    assert dm_lt == pytest.approx(-0.0603, abs=0.005)
    assert base["active_plus_insul_rss_nom_kg"] <= 24.0


def test_stiffness_and_rotordynamics_trends(study_results: dict, by_id: dict) -> None:
    k1 = by_id["1web_25p0mm"]["hub_web_stiffness"]
    k2 = by_id["2web_12p5mm"]["hub_web_stiffness"]
    k3 = by_id["3web_8p33mm"]["hub_web_stiffness"]
    k4 = by_id["4web_6p25mm"]["hub_web_stiffness"]

    # Fundamental physical invariants
    for k in (k1, k2, k3, k4):
        assert k["k_radial_n_m"] > 0.0
        assert k["k_tilting_nm_rad"] > 0.0
        assert k["k_axial_n_m"] > 0.0
        assert k["k_torsional_nm_rad"] > 0.0

    # Parallel-axis tilting stiffness ranking
    assert k2["k_tilting_nm_rad"] > k3["k_tilting_nm_rad"] > k4["k_tilting_nm_rad"] > 15.0 * k1["k_tilting_nm_rad"]

    # Critical speeds jump substantially over 1-web; at 265 mm config span, 1-web fails while 2/3/4-web pass >= 1.7x
    assert by_id["1web_25p0mm"]["rotordynamics_265mm"]["n_cr_min_margin_ratio"] < 1.30
    assert by_id["1web_25p0mm"]["rotordynamics_265mm"]["passed"] is False
    for cid in ("4web_6p25mm", "2web_12p5mm", "3web_8p33mm"):
        rd215 = by_id[cid]["rotordynamics_215mm"]
        rd265 = by_id[cid]["rotordynamics_265mm"]
        assert rd215["n_cr_min_margin_ratio"] > 2.0
        assert rd215["passed"] is True
        assert rd265["n_cr_min_margin_ratio"] >= 1.70
        assert rd265["passed"] is True

    # 3D multiphysics_3d_fea.py cross-check agrees within 10% (Euler-Bernoulli stiffer than Timoshenko)
    for row in study_results["crosscheck_3d"]["rows"]:
        assert 0.0 < row["diff_pct"] < 10.0


def test_axial_growth_contact_and_honest_gap_limit(by_id: dict) -> None:
    ax1 = by_id["1web_25p0mm"]["axial_growth"]
    ax2 = by_id["2web_12p5mm"]["axial_growth"]
    ax4 = by_id["4web_6p25mm"]["axial_growth"]

    # Narrow interior 4-web produces higher axial hub bending stress than 2 end webs
    assert ax4["max_hub_axial_bend_stress_pa"] > 2.0 * ax2["max_hub_axial_bend_stress_pa"]

    # Positive contact pressure holds everywhere (webs, inner bays, ends)
    for ax in (ax1, ax2, ax4):
        assert ax["full_z"]["all_positive_contact"] is True
        assert ax["full_z"]["global_min_p_hub_magnet_pa"] > 0.0
        assert ax["full_z"]["global_min_p_sleeve_pa"] > 0.0
        # Honest limit enforcement: frozen 0.85 mm net gap fails 35% closure
        assert ax["max_dynamic_closure_pct"] > 35.0
        assert ax["passed"] is False


def test_shrink_fit_combined_load_and_55um_tweak(by_id: dict) -> None:
    sf4_45 = by_id["4web_6p25mm"]["shrink_fit"]
    sf4_55 = by_id["4web_6p25mm_55um"]["shrink_fit"]
    sf2_55 = by_id["2web_12p5mm_55um"]["shrink_fit"]

    # Zero edge gapping at nominal unbalance moment, fretting flagged for dissimilar Ti/steel
    assert sf4_45["total_seat"]["edge_gapping"] is False
    assert sf4_45["total_seat"]["fretting_risk_flagged"] is True
    assert sf4_45["total_seat"]["slip_sf_combined"] >= 1.25
    assert sf4_45["single_end_web_uneven_1p25x"]["slip_sf_combined"] < 1.25

    # Increasing radial interference to 55 um lifts even conservative 1.25x uneven single-web SF above 1.25
    assert sf4_55["single_end_web_uneven_1p25x"]["slip_sf_combined"] >= 1.25
    assert sf2_55["single_end_web_uneven_1p25x"]["slip_sf_combined"] >= 1.25
    assert sf2_55["total_seat"]["inner_yield_sf"] > 3.0
    assert sf2_55["total_seat"]["outer_yield_sf"] > 2.5
