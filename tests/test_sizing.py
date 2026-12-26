"""Unit tests for Stage 5.2 analytical multi-physics sizing and screening."""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path

import pytest

from src.config_loader import DesignRequirements, load_design_requirements
from src.sizing.analytical_baseline import (
    DEFAULT_CONFIG_PATH,
    _build_stator_geometry,
    compute_packaging_bounds,
    evaluate_candidate,
    fit_core_loss_model,
    run_analytical_sweep,
)
from src.sizing.electrical_analysis import evaluate_winding_layout

PROJECT_ROOT = Path(__file__).resolve().parent.parent


@pytest.fixture(scope="module")
def frozen_cfg() -> DesignRequirements:
    return load_design_requirements(DEFAULT_CONFIG_PATH)


def _eval_cfg_0p85(cfg: DesignRequirements) -> DesignRequirements:
    """Allow frozen Stage 6 0.85 mm net clearance ONLY for geometry evaluation."""
    return cfg.model_copy(
        update={
            "regulatory_envelope": cfg.regulatory_envelope.model_copy(
                update={"mechanical_airgap_min_m": 0.00085}
            )
        }
    )


@pytest.fixture(scope="module")
def sweep_summary(frozen_cfg: DesignRequirements):
    return run_analytical_sweep(_eval_cfg_0p85(frozen_cfg), project_root=PROJECT_ROOT)


def test_sweep_produces_at_least_10_ranked_candidates(sweep_summary) -> None:
    assert sweep_summary.total_passed >= 10
    m_effs = [c.m_eff_kg for c in sweep_summary.ranked_candidates]
    assert m_effs == sorted(m_effs)
    # Confirm deliberately invalid pairs were filtered out
    assert sweep_summary.rejection_counts.get("winding_symmetry_or_harmonics", 0) >= 1
    assert sweep_summary.rejection_counts.get("pwm_to_fund_ratio", 0) >= 1


def test_rank1_physical_invariants(frozen_cfg: DesignRequirements, sweep_summary) -> None:
    best = sweep_summary.ranked_candidates[0]
    assert best.passed
    assert best.hard_violations == []
    assert 0.0 < best.efficiency_weighted < 1.0
    assert best.m_active_kg <= frozen_cfg.regulatory_envelope.max_active_mass_kg
    assert best.b_tooth_steel_t <= 1.05 * frozen_cfg.stator_steel.b_saturation_knee_t
    assert best.b_yoke_steel_t <= 0.95 * frozen_cfg.stator_steel.b_saturation_knee_t
    assert best.winding_loading.k_cu_net <= frozen_cfg.winding_and_cooling.packing_efficiency_max
    assert best.winding_loading.j_cu_cont_a_m2 <= frozen_cfg.winding_and_cooling.max_current_density_a_m2
    assert best.winding_loading.j_cu_peak_a_m2 <= frozen_cfg.winding_and_cooling.max_peak_current_density_a_m2
    assert best.ac_copper.k_ac_total_fund >= 1.0
    assert best.pdiv.passed
    assert best.dq_audit.passed
    assert best.dq_regen_750v_audit.passed
    assert best.dq_regen_820v_audit.passed
    assert best.dq_regen_750v_audit.base_speed_v_margin_pct > 18.0
    assert best.dq_regen_820v_audit.base_speed_v_margin_pct > 25.0
    l_mean_turn_3d = 2.0 * best.geom.stack_length_m + best.end_winding_rl.l_ew_per_turn_m
    expected_m_copper = (
        frozen_cfg.electrical_operating_limits.num_phases
        * best.n_series_turns_per_phase
        * best.geom.parallel_paths
        * best.winding_loading.a_cu_turn_m2
        * l_mean_turn_3d
        * 8960.0
    )
    assert best.m_copper_kg == pytest.approx(expected_m_copper, rel=1e-6)
    assert best.cas380_tj_peak_c <= 175.0
    assert best.cas380_tj_asc_c <= 175.0

    # 4-corner CFRP sleeve containment & Ti-6Al-4V hub checks
    assert best.sleeve_audit is not None and best.sleeve_audit.passed
    assert best.sleeve_audit.p_contact_min_pa > 0.0
    assert best.sleeve_audit.p_hub_magnet_min_pa > 0.0
    assert best.sleeve_audit.hoop_safety_factor_achieved >= frozen_cfg.rotor_sleeve.safety_factor_min
    assert best.hub_hot_yield_sf >= 1.25
    assert best.hub_conductivity_w_mk == pytest.approx(7.0)
    assert best.shaft_hub_shrink_fit_audit.passed
    assert best.shaft_hub_shrink_fit_audit.p_contact_cold_pa > 0.0
    assert best.airgap_audit.passed
    assert best.airgap_audit.g_running_min_m >= 0.00025
    assert best.rotordynamics_audit.passed
    assert (
        best.rotordynamics_audit.n_cr1_rpm
        >= 1.3 * frozen_cfg.regulatory_envelope.max_operating_speed_rpm * frozen_cfg.regulatory_envelope.overspeed_factor
    )
    # Effective mass formula invariant
    expected_m_eff = (
        best.m_active_kg * (1.0 + frozen_cfg.duty_cycle_and_objectives.housing_mass_overhead_ratio)
        + (best.p_loss_motor_weighted_w / 1000.0)
        * frozen_cfg.duty_cycle_and_objectives.mass_equivalence_kg_per_kw_loss
    )
    assert best.m_eff_kg == pytest.approx(expected_m_eff, rel=1e-9)


def test_six_phase_symmetry_and_pwm_ratio_filtering(frozen_cfg: DesignRequirements, sweep_summary) -> None:
    wl_3_48 = evaluate_winding_layout(48, 3, 6, 7, 2, "star_isolated", 2, True)
    wl_4_36 = evaluate_winding_layout(36, 4, 6, 4, 2, "star_isolated", 2, True)
    wl_4_48 = evaluate_winding_layout(48, 4, 6, 6, 2, "star_isolated", 2, True)
    assert not wl_3_48.passed
    assert not wl_4_36.passed
    assert wl_4_48.passed

    best = sweep_summary.ranked_candidates[0]
    assert best.winding_harmonics.k_w_by_order.get(5, 0.0) == pytest.approx(0.0, abs=1e-9)
    assert best.winding_harmonics.k_w_by_order.get(7, 0.0) == pytest.approx(0.0, abs=1e-9)

    f_e_p5 = 5 * frozen_cfg.regulatory_envelope.max_operating_speed_rpm / 60.0
    assert frozen_cfg.electrical_operating_limits.f_switching_pwm_hz / f_e_p5 < frozen_cfg.electrical_operating_limits.min_pwm_to_fund_ratio


def test_svpwm_voltage_headroom_rejection(frozen_cfg: DesignRequirements, sweep_summary) -> None:
    bounds = compute_packaging_bounds(frozen_cfg)
    fit = fit_core_loss_model(frozen_cfg, project_root=PROJECT_ROOT)
    built = _build_stator_geometry(
        frozen_cfg, 4, 48, 6, 10, 2, 0.122, 0.150, 0.180, 0.013, 0.003, 0.00125, 0.006, 0.048, 0.0024
    )
    assert built is not None
    cfg_eval = _eval_cfg_0p85(frozen_cfg)
    ev = evaluate_candidate(cfg_eval, built[0], fit)
    assert not ev.dq_audit.passed
    assert not ev.passed


def test_jcu_and_pdiv_rejection(frozen_cfg: DesignRequirements, sweep_summary) -> None:
    best_geom = sweep_summary.ranked_candidates[0].geom
    fit = fit_core_loss_model(frozen_cfg, project_root=PROJECT_ROOT)
    cfg_eval = _eval_cfg_0p85(frozen_cfg)
    # Reduced slot area (positive net area) forces J_cu violation
    ev_jcu = evaluate_candidate(cfg_eval, best_geom, fit, slot_area_override_m2=6.0e-5)
    assert not ev_jcu.winding_loading.passed
    assert not ev_jcu.passed

    # Insufficient PDIV floor fails pdiv check
    raw = json.loads(DEFAULT_CONFIG_PATH.read_text(encoding="utf-8"))
    raw["electrical_operating_limits"]["pdiv_min_v_pk"] = 1200.0
    cfg_bad_pdiv = _eval_cfg_0p85(DesignRequirements.model_validate(raw))
    ev_pdiv = evaluate_candidate(cfg_bad_pdiv, best_geom, fit)
    assert not ev_pdiv.pdiv.passed
    assert not ev_pdiv.passed


def test_cold_liftoff_and_hot_hoop_stress_rejection(frozen_cfg: DesignRequirements, sweep_summary) -> None:
    best_geom = sweep_summary.ranked_candidates[0].geom
    fit = fit_core_loss_model(frozen_cfg, project_root=PROJECT_ROOT)

    cfg_eval = _eval_cfg_0p85(frozen_cfg)
    # Too-small interference -> cold overspeed hub-magnet inner lift-off
    ev_cold = evaluate_candidate(cfg_eval, best_geom, fit, sleeve_interference_override_m=4.0e-5)
    assert ev_cold.sleeve_audit is not None
    assert not ev_cold.sleeve_audit.passed
    assert ev_cold.sleeve_audit.p_hub_magnet_min_pa <= 0.0

    # Too-large interference -> hot overspeed hoop safety factor < 1.50
    ev_hot = evaluate_candidate(cfg_eval, best_geom, fit, sleeve_interference_override_m=6.0e-4)
    assert ev_hot.sleeve_audit is not None
    assert not ev_hot.sleeve_audit.passed
    assert ev_hot.sleeve_audit.hoop_safety_factor_achieved < frozen_cfg.rotor_sleeve.safety_factor_min
