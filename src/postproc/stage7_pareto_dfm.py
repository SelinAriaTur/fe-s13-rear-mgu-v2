"""Prompt 7.1 — Pareto Sensitivity, Flux-Map Efficiency & DFM Tolerance Audit.

Executes all three Stage 7.1 workstreams using strictly local project files:
1. Stage-6-calibrated pymoo NSGA-II Pareto sweep (pole arc ratio, slot opening,
   split ratio, conductor strand diameter) + direct 2D nonlinear GetDP FEA & LPTN
   confirmation on the selected Pareto knee point.
2. Full-envelope motor & system (motor + SiC inverter) efficiency map from
   ``docs/flux_map_lut.csv`` via ``solve_lut_mtpa_fw_trajectory()`` across
   ``0..max_operating_speed_rpm`` (drive & regen) + mission OP scoring.
3. DFM tolerance stack-up & eccentricity sensitivity: live GetDP FEA for
   ``Br_min (-3%)``, magnet orientation ``±2°``, full-360° ``+10% g_mech``
   eccentricity UMP (vs. analytical), parallel-path unbalance (``a = 2``), and
   upper-bound ``core_loss_build_factor = 1.50``.

Run directly from repository root::

    MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python -u -m src.postproc.stage7_pareto_dfm
"""

from __future__ import annotations

import os

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import csv
import json
import math
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pymoo.algorithms.moo.nsga2 import NSGA2
from pymoo.core.problem import ElementwiseProblem
from pymoo.optimize import minimize

from src.config_adapters import build_cfrp_sleeve_kwargs, build_lptn_parameters
from src.config_loader import DesignRequirements, load_design_requirements
from src.fea.em_analysis import (
    MU_0,
    analytical_eccentricity_ump_n,
    arkkio_torque_nm,
    check_bh_material_law,
    eggshell_nodal_weights_from_radius,
    maxwell_stress_eggshell_force_n,
    solve_lut_mtpa_fw_trajectory,
)
from src.fea.mesh_generator import (
    DEFAULT_CANDIDATE_PATH,
    DEFAULT_CONFIG_PATH,
    DEFAULT_FULL_MSH_PATH,
    DEFAULT_METADATA_PATH,
    DEFAULT_SECTOR_MSH_PATH,
    TAG_MAGNET_ADHESIVE,
    TAG_MAGNET_BASE,
    TAG_ROTOR_AIRGAP,
    TAG_ROTOR_HUB,
    TAG_ROTOR_SLEEVE,
    TAG_SLOT_LAYER_IN_BASE,
    TAG_SLOT_LAYER_OUT_BASE,
    TAG_SLOT_LINER,
    TAG_SLOT_OPENING,
    TAG_SLOT_WEDGE,
    TAG_STATOR_AIRGAP,
    TAG_STATOR_BORE_SLEEVE,
    TAG_STATOR_IRON,
    CandidateMeshGeometry,
    generate_motor_mesh,
    load_candidate_geometry,
)
from src.fea.solver_runner import (
    DEFAULT_CHECKPOINT_JSON_PATH,
    DEFAULT_FLUX_MAP_CSV_PATH,
    TAG_BND_INNER,
    TAG_BND_OUTER,
    TAG_BND_ROTOR_MB,
    TAG_BND_STATOR_MB,
    TAG_MOVING_BAND,
    _build_bh_nu_table,
    _build_full360_pro_text,
    _compute_l_ew_h,
    _compute_layer_areas_from_msh,
    _make_base_task,
    _parse_getdp_elements_b,
    _read_msh_v22,
    _solve_worker,
    _write_msh_v22,
    build_full360_connected_mesh,
    build_winding_phase_map,
    compute_stage5_analytical_envelope_curves,
)
from src.materials.curve_validator import resolve_catalog_csvs
from src.materials.helpers import park_rms_to_peak, svpwm_voltage_limits
from src.mechanics.rotor_mechanics import (
    evaluate_cfrp_sleeve_4corner,
    evaluate_shrink_fits,
)
from src.postproc.design_report import DfmToleranceSummary
from src.postproc.envelope_plots import (
    compute_analytical_torque_power_envelope,
    compute_lut_torque_power_envelope,
    dc_bus_voltage_sweep_from_config,
)
from src.postproc.results_analyzer import (
    DEFAULT_RESULTS_JSON_PATH as DEFAULT_63B_JSON_PATH,
    evaluate_patch_demag_stats,
    load_flux_map_lut,
)
from src.sizing.analytical_baseline import (
    CAS380_ALPHA_RDS_PER_K,
    CAS380_RDS_25C_OHM,
    CAS380_TJ_MAX_C,
    HOUSING_DENSITY_DEFAULT_KG_M3,
    HOUSING_E_DEFAULT_PA,
    HOUSING_POISSON_DEFAULT,
    STEEL_CTE_DEFAULT_PER_K,
    STEEL_E_DEFAULT_PA,
    STEEL_POISSON_DEFAULT,
    STEEL_YIELD_DEFAULT_PA,
    compute_packaging_bounds,
)
from src.sizing.electrical_analysis import (
    copper_resistivity_ohm_m,
    estimate_end_winding_rl,
    evaluate_ac_copper_loss,
    evaluate_dq_voltage_speed_reachability,
    evaluate_inverter_loss_and_soa,
    evaluate_parallel_path_eccentricity_unbalance,
)
from src.thermal.lptn_model import (
    LptnLossInputs,
    contact_htc_from_pressure_w_m2k,
    convective_htc_channel_w_m2k,
    solve_lptn_steady_state,
)
from src.thermal.lptn_prescreening import (
    CASTROL_DC15_K_W_MK,
    CASTROL_DC15_NU_60C_M2_S,
)

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_EFF_MAP_CSV_PATH = Path("docs/efficiency_map_data.csv")
DEFAULT_EFF_MAP_PNG_PATH = Path("docs/efficiency_map.png")
DEFAULT_PARETO_PNG_PATH = Path("docs/pareto_front.png")
DEFAULT_TOLERANCE_MD_PATH = Path("docs/tolerance_sensitivity.md")
DEFAULT_STAGE71_JSON_PATH = Path("docs/stage_outputs/7.1_pareto_efficiency_dfm.json")
DEFAULT_3D_MULTIPHYSICS_JSON_PATH = Path("docs/handoff/multiphysics_3d_results.json")


# =============================================================================
# Shared Loss & LPTN Helpers Calibrated to Stage 6.3b
# =============================================================================


def _palmgren_bearing_drag_w(speed_rpm: float, ref_w_at_7500: float = 145.0, ref_w_at_15000: float = 365.0) -> float:
    """Smooth bearing drag power scaling fitted to Stage 6.3b (7.5 krpm / 15 krpm)."""
    if speed_rpm <= 0.0:
        return 0.0
    exp_b = math.log(ref_w_at_15000 / ref_w_at_7500) / math.log(2.0)
    return ref_w_at_7500 * ((speed_rpm / 7500.0) ** exp_b)


def _windage_loss_w(speed_rpm: float, ref_w_at_7500: float = 14.0, ref_w_at_22000: float = 207.8) -> float:
    """Smooth Taylor-Couette windage drag scaling calibrated to Stage 5/6."""
    if speed_rpm <= 0.0:
        return 0.0
    exp_w = math.log(ref_w_at_22000 / ref_w_at_7500) / math.log(22000.0 / 7500.0)
    return ref_w_at_7500 * ((speed_rpm / 7500.0) ** exp_w)


def _build_stage6_lptn_params(
    cfg: DesignRequirements,
    cand_json: dict[str, Any],
    *,
    p_contact_hot_pa: float,
    d_g_m: float | None = None,
    w_slot_body_m: float | None = None,
    h_slot_m: float | None = None,
    w_tooth_m: float | None = None,
    h_yoke_m: float | None = None,
    k_cu_net: float | None = None,
    masses_override: dict[str, float] | None = None,
):
    g = cand_json["geom"]
    wc = cfg.winding_and_cooling
    reg = cfg.regulatory_envelope
    l_stk = float(g["stack_length_m"])
    dg = float(d_g_m if d_g_m is not None else g["airgap_diameter_m"])
    wsb = float(w_slot_body_m if w_slot_body_m is not None else g["slot_body_width_m"])
    hs = float(h_slot_m if h_slot_m is not None else g["slot_height_m"])
    wt = float(w_tooth_m if w_tooth_m is not None else g["tooth_width_m"])
    hy = float(h_yoke_m if h_yoke_m is not None else g["stator_yoke_thickness_m"])
    kcu = float(k_cu_net if k_cu_net is not None else cand_json["k_cu_net"])
    r_stator_od = 0.5 * float(g["stator_outer_diameter_m"])
    masses = masses_override if masses_override is not None else cand_json["masses_kg"]

    masses_lptn = {
        "housing": masses["active_total"] * 0.30,
        "stator_yoke": masses["stator_iron"] * 0.45,
        "stator_teeth": masses["stator_iron"] * 0.55,
        "slot_cu_bottom": masses["copper"] * 0.30,
        "slot_cu_top": masses["copper"] * 0.30,
        "end_winding_de": masses["copper"] * 0.20,
        "end_winding_nde": masses["copper"] * 0.20,
        "rotor_sleeve": masses["sleeve"],
        "rotor_magnet": masses["magnet"],
        "rotor_hub_shaft": masses["hub"]
        + max(0.0, masses["rotor_total"] - masses["hub"] - masses["magnet"] - masses["sleeve"]),
        "bearings": 0.55,
    }
    frac_cool = wc.in_slot_cooling_area_fraction or 0.08
    a_ch = max(frac_cool * wsb * hs, 1e-7)
    dh_slot = 2.0 * math.sqrt(a_ch / math.pi)
    q_flow = wc.coolant_flow_rate_m3_s or 3.33e-4
    rho_oil = wc.coolant_density_kg_m3 or 835.0
    cp_oil = wc.coolant_specific_heat_j_kgk or 2240.0
    v_ch = q_flow / (int(g["num_slots"]) * a_ch)
    re_60 = v_ch * dh_slot / CASTROL_DC15_NU_60C_M2_S
    pr_60 = cp_oil * (rho_oil * CASTROL_DC15_NU_60C_M2_S) / CASTROL_DC15_K_W_MK
    h_slot = convective_htc_channel_w_m2k(re_60, pr_60, CASTROL_DC15_K_W_MK, dh_slot, l_stk)

    cfg_lptn_eval = cfg.model_copy(
        update={
            "regulatory_envelope": cfg.regulatory_envelope.model_copy(
                update={"mechanical_airgap_min_m": 0.00085}
            )
        }
    )
    return build_lptn_parameters(
        cfg_lptn_eval,
        airgap_diameter_m=dg,
        stack_length_m=l_stk,
        stator_outer_radius_m=r_stator_od,
        yoke_thickness_m=hy,
        tooth_height_m=hs,
        tooth_width_m=wt,
        slot_width_m=wsb,
        slot_height_m=hs,
        num_slots=int(g["num_slots"]),
        magnet_thickness_m=float(g["magnet_thickness_m"]),
        k_cu_net=kcu,
        masses_kg=masses_lptn,
        h_contact_stator_housing_w_m2k=contact_htc_from_pressure_w_m2k(float(p_contact_hot_pa)),
        h_coolant_housing_w_m2k=800.0,
        h_coolant_ew_de_w_m2k=950.0,
        h_coolant_ew_nde_w_m2k=950.0,
        h_coolant_in_slot_w_m2k=h_slot,
        h_coolant_shaft_bore_w_m2k=500.0,
        end_winding_cooling_topology="parallel_inlet",
        coolant_max_bulk_temp_c=wc.coolant_max_bulk_temp_c,
        coolant_max_wall_film_temp_c=wc.coolant_max_wall_film_temp_c,
        in_slot_channel_dh_m=dh_slot,
        coolant_channel_dh_m=dh_slot,
        coolant_channel_length_m=l_stk,
        coolant_parallel_channels=int(g["num_slots"]),
        coolant_channel_cross_section_area_m2=a_ch,
        rotor_hub_thickness_m=float(g["rotor_hub_thickness_m"]),
        rotor_sleeve_thickness_m=float(g["rotor_sleeve_thickness_m"]),
        shaft_outer_diameter_m=float(g["shaft_outer_diameter_m"]),
        candidate_mechanical_airgap_m=float(g["mechanical_airgap_m"]),
        t_ambient_c=reg.t_ambient_max_c,
    )


def _eval_point_losses(
    *,
    cfg: DesignRequirements,
    i_rms_a: float,
    speed_rpm: float,
    v_dc_v: float,
    mode: str,
    r_ph_hot: float,
    slot_width_m: float,
    strand_diam_m: float,
    n_layers: int,
    ew_ratio: float,
    p_fe_ref_rated_w: float,
    p_fe_pwm_w: float,
    p_mag_eddy_3d_w: float,
    p_slv_eddy_2d_w: float,
    build_factor_ratio: float = 1.0,
    build_factor_base: float = 1.2,
    p_fe_scale: float = 1.0,
    psi_mag_wb: float | None = None,
    psi_ref_wb: float | None = None,
) -> dict[str, float]:
    """Compute full SI loss breakdown at one (speed, torque, V_dc) operating point."""
    el = cfg.electrical_operating_limits
    wc = cfg.winding_and_cooling
    m_ph = int(el.num_phases)
    p = 4
    f_e = p * speed_rpm / 60.0
    t_cu = float(wc.max_winding_hotspot_c)

    p_cu_dc = m_ph * (i_rms_a**2) * r_ph_hot
    ac_res = evaluate_ac_copper_loss(
        conductor_type=wc.conductor_type,
        strand_or_bar_height_m=strand_diam_m,
        slot_width_m=slot_width_m,
        frequency_hz=max(f_e, 1.0),
        temp_c=t_cu,
        n_layers_radial=n_layers,
        n_strands_total_in_slot=max(1, int(round(1.6e-4 / (0.25 * math.pi * strand_diam_m**2)))),
        end_winding_to_slot_length_ratio=ew_ratio,
        f_sw_hz=float(el.f_switching_pwm_hz),
        i_ripple_to_fund_ratio=0.04 if i_rms_a > 5.0 else 0.0,
    )
    p_cu_ac = p_cu_dc * max(0.0, ac_res.k_ac_total_fund - 1.0)
    # Bertotti iron loss scaled by speed^1.45 (fitted to Stage 6.3b 7.5/14/22 krpm)
    # and flux-linkage ratio squared (clamped) when operating in field weakening.
    flux_scale = 1.0
    if psi_mag_wb is not None and psi_ref_wb is not None and psi_ref_wb > 0.0:
        flux_ratio = min(1.35, max(0.35, psi_mag_wb / psi_ref_wb))
        flux_scale = flux_ratio**2
    p_fe_fund = (
        p_fe_ref_rated_w
        * ((speed_rpm / 7500.0) ** 1.45)
        * flux_scale
        * build_factor_ratio
        * p_fe_scale
    )
    p_fe_pwm = p_fe_pwm_w * build_factor_ratio * (0.65 + 0.35 * min(speed_rpm / 7500.0, 1.5))
    p_mag = p_mag_eddy_3d_w * (0.5 + 0.5 * (speed_rpm / 7500.0))
    p_slv = p_slv_eddy_2d_w * (0.5 + 0.5 * (speed_rpm / 7500.0))
    p_wind = _windage_loss_w(speed_rpm)
    p_brg = _palmgren_bearing_drag_w(speed_rpm)

    p_motor_loss = p_cu_dc + p_cu_ac + p_fe_fund + p_fe_pwm + p_mag + p_slv + p_wind + p_brg

    p_inv_loss = 0.0
    if el.inverter_loss_model is not None and i_rms_a > 0.0:
        ilm = el.inverter_loss_model
        inv_res = evaluate_inverter_loss_and_soa(
            i_phase_rms_a=i_rms_a,
            v_dc_v=v_dc_v,
            f_switching_pwm_hz=float(el.f_switching_pwm_hz),
            num_phases=el.num_phases,
            r_ds_on_ref_ohm=float(ilm.r_ds_on_ohm),
            e_sw_total_j_at_ref=float(ilm.e_sw_total_j_at_ref),
            v_ref_v=float(ilm.v_ref_v),
            i_ref_a=float(ilm.i_ref_a),
            t_junction_c=115.0,
            alpha_rds_per_k=CAS380_ALPHA_RDS_PER_K,
            mode="drive" if mode == "drive" else "regen",
        )
        p_inv_loss = float(inv_res.p_inverter_total_w)

    return {
        "p_cu_dc_w": float(p_cu_dc),
        "p_cu_ac_w": float(p_cu_ac),
        "p_fe_fund_w": float(p_fe_fund),
        "p_fe_pwm_w": float(p_fe_pwm),
        "p_mag_eddy_w": float(p_mag),
        "p_slv_eddy_w": float(p_slv),
        "p_windage_w": float(p_wind),
        "p_bearing_w": float(p_brg),
        "p_motor_loss_w": float(p_motor_loss),
        "p_inv_loss_w": float(p_inv_loss),
        "k_ac": float(ac_res.k_ac_total_fund),
    }


def _efficiency_from_losses(p_mech_w: float, p_motor_loss_w: float, p_inv_loss_w: float, mode: str) -> tuple[float, float]:
    p_abs = abs(p_mech_w)
    if p_abs <= 1e-6:
        return 0.0, 0.0
    if mode == "drive":
        eta_m = p_abs / (p_abs + p_motor_loss_w)
        eta_s = p_abs / (p_abs + p_motor_loss_w + p_inv_loss_w)
    else:
        eta_m = max(0.0, p_abs - p_motor_loss_w) / p_abs
        eta_s = max(0.0, p_abs - p_motor_loss_w - p_inv_loss_w) / p_abs
    return float(eta_m), float(eta_s)


# =============================================================================
# Workstream 1: Stage-6-Calibrated pymoo NSGA-II Pareto Sweep + FEA Confirm
# =============================================================================


def run_workstream_1_pareto(
    root: Path,
    cfg: DesignRequirements,
    cand_json: dict[str, Any],
    ckpt_63a: dict[str, Any],
    audit_63b: dict[str, Any],
) -> dict[str, Any]:
    """Run Stage-6-calibrated NSGA-II Pareto sweep and direct 2D FEA+LPTN knee confirmation."""
    print("[7.1-W1] Running Stage-6-calibrated pymoo NSGA-II Pareto sweep (pop=40, gen=35)...")
    t0 = time.perf_counter()
    g = cand_json["geom"]
    wc = cfg.winding_and_cooling
    el = cfg.electrical_operating_limits
    reg = cfg.regulatory_envelope
    pm = cfg.permanent_magnet
    duty = cfg.duty_cycle_and_objectives

    od_core = float(g["stator_outer_diameter_m"])
    l_stk = float(g["stack_length_m"])
    d_g0 = float(g["airgap_diameter_m"])
    w_so0 = float(g["slot_opening_m"])
    h_slot0 = float(g["slot_height_m"])
    w_t0 = float(g["tooth_width_m"])
    w_sb0 = float(g["slot_body_width_m"])
    h_y0 = float(g["stator_yoke_thickness_m"])
    h_m0 = float(g["magnet_thickness_m"])
    t_sl0 = float(g["rotor_sleeve_thickness_m"])
    g_mech0 = float(g["mechanical_airgap_m"])
    h_hub0 = float(g["rotor_hub_thickness_m"])
    t_bs = float(wc.stator_bore_sleeve_thickness_m or 0.0)
    qs = int(g["num_slots"])
    p = int(g["pole_pairs"])
    m_ph = int(el.num_phases)
    layers = int(wc.coils_per_slot_layers or 2)
    n_c = int(g["turns_per_coil"])
    a_p = int(g["parallel_paths"])

    # Stage 6.3a/6.3b baseline calibration anchors
    psi_f0 = float(ckpt_63a["flux_map"]["psi_f_fea_200c_wb"])
    l_d0 = float(ckpt_63a["flux_map"]["l_d_fea_200c_h"])
    l_q0 = float(ckpt_63a["flux_map"]["l_q_fea_200c_h"])
    r_ph0 = float(cand_json["r_phase_hot_ohm"])
    p_fe0 = float(audit_63b["losses_and_bertotti"]["p_fe_rated_w"])
    p_fe_pwm0 = float(audit_63b["losses_and_bertotti"]["p_fe_pwm_w"])
    p_mag0 = float(audit_63b["pwm_av_eddy"]["p_mag_eddy_3d_factored_w"])
    p_slv0 = float(audit_63b["pwm_av_eddy"]["p_sleeve_eddy_2d_w"])
    h_opp0 = float(next(r for r in audit_63b["demag_fault_cases"] if r["case_id"] == "CASE-04")["h_opp_patch_a_m"])
    tw0 = float(audit_63b["lptn_fea_closure"]["ss_180kw_3d_eddy"]["t_winding_hotspot_c"])
    tm0 = float(audit_63b["lptn_fea_closure"]["ss_180kw_3d_eddy"]["t_magnet_c"])
    h_k_hot = float(pm.knee_field_hk_tmax_a_m)
    masses0 = cand_json["masses_kg"]
    k_cu0 = float(cand_json["k_cu_net"])
    r_ds_hot = (float(el.inverter_loss_model.r_ds_on_ohm) * 1.45) if el.inverter_loss_model else 0.0
    targets = compute_packaging_bounds(cfg)
    l_ew0 = float(ckpt_63a["l_ew_phase_h"])
    ew_ratio0 = float(cfg.rotor_core_and_shaft.overhang_length_m) / max(l_stk, 1e-6)
    p_contact_hot_sh = float(cand_json["p_contact_stator_housing_hot_pa"])

    # Baseline LPTN parameters for rapid delta calibration inside NSGA-II
    lptn_base = _build_stage6_lptn_params(cfg, cand_json, p_contact_hot_pa=p_contact_hot_sh)

    rho_fe = float(cfg.stator_steel.mass_density_kg_m3) * float(cfg.stator_steel.stacking_factor_kst)
    rho_cu = 8960.0
    rho_pm = float(pm.mass_density_kg_m3)
    rho_hub = float(cfg.rotor_core_and_shaft.mass_density_kg_m3)
    rho_slv = float(cfg.rotor_sleeve.mass_density_kg_m3)

    # Active copper area at baseline for scaling R_ph and k_cu
    slot_area0 = w_sb0 * h_slot0
    a_cu_slot0 = k_cu0 * slot_area0
    d_str0 = float(wc.strand_or_bar_height_m or 0.0001)
    split0 = d_g0 / od_core

    def _eval_surrogate(alpha_p: float, w_so: float, split: float, d_str: float) -> dict[str, Any]:
        d_g = split * od_core
        r_s = 0.5 * d_g
        r_od = 0.5 * od_core
        # Tooth width scales proportionally to D_g to hold tooth flux density near target
        tau_s = math.pi * d_g / qs
        w_t = w_t0 * (d_g / d_g0) * math.sqrt(max(alpha_p, 0.7))
        # Yoke thickness scales proportionally to flux per pole
        h_y = h_y0 * (d_g / d_g0) * (0.4 + 0.6 * alpha_p)
        h_slot = (r_od - h_y) - (r_s + 0.0027)
        if h_slot <= 0.008 or w_t <= 0.0022:
            return {"feasible": False, "g": [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]}

        r_mid = r_s + 0.0027 + 0.5 * h_slot
        w_sb = (2.0 * math.pi * r_mid / qs) - w_t
        if w_sb <= 0.0025:
            return {"feasible": False, "g": [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]}

        # Slot-opening Carter factor perturbation
        k_c0 = 1.0 + (w_so0**2) / (5.0 * (g_mech0 + h_m0 / 1.05) * (math.pi * d_g0 / qs))
        k_c = 1.0 + (w_so**2) / (5.0 * (g_mech0 + h_m0 / 1.05) * tau_s)
        # Pole-arc fundamental factor (sin(alpha_p * pi/2) for rectangular / Halbach blended)
        k_arc = (1.0 - 0.14 * (1.0 - alpha_p)) / 1.0
        psi_f = psi_f0 * (d_g / d_g0) * k_arc * (k_c0 / k_c)
        # Inductance scales with slot permeance (h_slot/w_sb) + gap permeance (D_g) + L_ew
        l_gap_scale = (d_g / d_g0) * (k_c0 / k_c)
        l_slot_scale = (h_slot / max(w_sb, 1e-4)) / (h_slot0 / w_sb0)
        l_d = l_ew0 + (l_d0 - l_ew0) * (0.45 * l_gap_scale + 0.55 * l_slot_scale)
        l_q = l_ew0 + (l_q0 - l_ew0) * (0.45 * l_gap_scale + 0.55 * l_slot_scale)

        # Bare copper area kept >= 88% of baseline by packing fill within k_cu <= 0.54
        slot_area = w_sb * h_slot
        k_cu = min(0.54, max(0.32, k_cu0 * (slot_area0 / slot_area) * (0.98 + 0.02 * (d_str / d_str0))))
        a_cu_slot = k_cu * slot_area
        a_cu_turn = a_cu_slot / (layers * n_c)
        j_cu_cont = (float(el.i_phase_cont_arms) / a_p) / a_cu_turn
        r_ph = r_ph0 * (a_cu_slot0 / a_cu_slot) * (0.65 + 0.35 * (d_g / d_g0))

        # Active mass rollup
        vol_teeth = qs * w_t * h_slot * l_stk
        vol_yoke = math.pi * (r_od**2 - (r_od - h_y) ** 2) * l_stk
        m_fe = (vol_teeth + vol_yoke) * rho_fe
        m_cu = masses0["copper"] * (a_cu_slot / a_cu_slot0) * (0.65 + 0.35 * (d_g / d_g0))
        r_mag_out = r_s - g_mech0 - t_sl0
        r_mag_in = r_mag_out - h_m0
        m_pm = math.pi * (r_mag_out**2 - r_mag_in**2) * l_stk * rho_pm * (0.3 + 0.7 * alpha_p)
        m_slv = math.pi * ((r_mag_out + t_sl0) ** 2 - r_mag_out**2) * l_stk * rho_slv
        r_hub_in = r_mag_in - h_hub0
        m_hub = math.pi * max(r_mag_in**2 - r_hub_in**2, 1e-6) * l_stk * rho_hub
        m_active = m_fe + m_cu + m_pm + m_slv + m_hub

        # CFRP sleeve 4-corner mechanics check at candidate rotor radius
        slv_kw = build_cfrp_sleeve_kwargs(
            cfg,
            r_hub_in_m=r_hub_in,
            r_hub_out_m=r_mag_in,
            r_mag_out_m=r_mag_out,
            stack_length_m=l_stk,
            radial_interference_m=float(g["sleeve_radial_interference_m"]),
            t_sc_pk_nm=float(audit_63b["sc_odes"]["worst_t_sc_pk_nm"]),
            radial_thickness_m=t_sl0,
        )
        slv_aud = evaluate_cfrp_sleeve_4corner(**slv_kw)

        # Exact d-q SVPWM voltage+current reachability at V_dc_min = 620 V (allowing mild FW i_d < 0,
        # matching Stage 6.3a LUT mtpa_base_620v_check & full-envelope plots)
        env_620 = compute_analytical_torque_power_envelope(
            psi_f_wb=psi_f,
            l_d_total_h=l_d,
            l_q_total_h=l_q,
            r_phase_ohm=r_ph,
            pole_pairs=p,
            num_phases=el.num_phases,
            v_dc_voltages_v=[("V_dc_min", float(el.v_dc_bus_min_v))],
            inverter_modulation_index_max=float(el.inverter_modulation_index_max),
            i_phase_max_arms=float(el.i_phase_max_arms),
            max_operating_speed_rpm=float(reg.max_operating_speed_rpm),
            winding_connection=wc.winding_connection,
            r_ds_on_ohm=r_ds_hot,
            min_speed_rpm=float(reg.base_speed_rpm),
            n_speeds=10,
            n_id_scan=40,
        )
        t_base_620 = float(env_620[0].torques_nm[0])
        p_nmax_620 = float(env_620[0].powers_w[-1])
        dq_ok = (t_base_620 >= float(targets.target_peak_drive_torque_nm)) and (p_nmax_620 >= float(duty.continuous_active_power_w))

        # Mission-weighted cycle efficiency & M_eff
        p_fe_scale = (m_fe / masses0["stator_iron"]) * (1.0 + 0.04 * (w_so / w_so0 - 1.0))
        p_mag_scale = (1.0 + 0.45 * ((w_so / w_so0) ** 2 - 1.0)) * (d_g / d_g0)
        p_mot_w_sum = 0.0
        p_inv_w_sum = 0.0
        p_abs_w_sum = 0.0
        for op in duty.operating_points:
            i_q_op = abs(op.torque_nm) / max(0.5 * m_ph * p * psi_f, 1e-6)
            i_rms_op = min(float(el.i_phase_max_arms), i_q_op / math.sqrt(2.0))
            ls = _eval_point_losses(
                cfg=cfg,
                i_rms_a=i_rms_op,
                speed_rpm=float(op.speed_rpm),
                v_dc_v=float(el.v_dc_bus_nominal_v),
                mode=op.mode,
                r_ph_hot=r_ph,
                slot_width_m=w_sb,
                strand_diam_m=d_str,
                n_layers=layers,
                ew_ratio=ew_ratio0,
                p_fe_ref_rated_w=p_fe0,
                p_fe_pwm_w=p_fe_pwm0,
                p_mag_eddy_3d_w=p_mag0 * max(0.3, p_mag_scale),
                p_slv_eddy_2d_w=p_slv0 * max(0.3, p_mag_scale),
                p_fe_scale=p_fe_scale,
            )
            p_abs_op = abs(float(op.torque_nm) * float(op.speed_rpm) * 2.0 * math.pi / 60.0)
            p_mot_w_sum += float(op.weight) * ls["p_motor_loss_w"]
            p_inv_w_sum += float(op.weight) * ls["p_inv_loss_w"]
            p_abs_w_sum += float(op.weight) * p_abs_op

        eta_mot_w = p_abs_w_sum / (p_abs_w_sum + p_mot_w_sum)
        eta_sys_w = p_abs_w_sum / (p_abs_w_sum + p_mot_w_sum + p_inv_w_sum)
        m_eff = (
            m_active * (1.0 + float(duty.housing_mass_overhead_ratio))
            + (p_mot_w_sum / 1e3) * float(duty.mass_equivalence_kg_per_kw_loss)
        )

        # Thermal & demag margins (surrogate scaled from Stage 6.3b baseline)
        i_rated_rms = 180000.0 / (7500.0 * 2.0 * math.pi / 60.0) / (0.5 * m_ph * p * psi_f) / math.sqrt(2.0)
        lr = _eval_point_losses(
            cfg=cfg,
            i_rms_a=i_rated_rms,
            speed_rpm=7500.0,
            v_dc_v=float(el.v_dc_bus_nominal_v),
            mode="drive",
            r_ph_hot=r_ph,
            slot_width_m=w_sb,
            strand_diam_m=d_str,
            n_layers=layers,
            ew_ratio=ew_ratio0,
            p_fe_ref_rated_w=p_fe0,
            p_fe_pwm_w=p_fe_pwm0,
            p_mag_eddy_3d_w=p_mag0 * max(0.3, p_mag_scale),
            p_slv_eddy_2d_w=p_slv0 * max(0.3, p_mag_scale),
            p_fe_scale=p_fe_scale,
        )
        p_cu_rated0 = float(audit_63b["losses_and_bertotti"]["p_cu_dc_rated_w"])
        t_w_est = 60.0 + (tw0 - 60.0) * (lr["p_cu_dc_w"] + lr["p_cu_ac_w"]) / max(p_cu_rated0, 1.0)
        t_m_est = 60.0 + (tm0 - 60.0) * (
            0.5 * (lr["p_fe_fund_w"] / max(p_fe0, 1.0)) + 0.5 * max(0.3, p_mag_scale)
        )
        therm_margin_norm = min(
            (float(wc.max_winding_hotspot_c) - t_w_est) / float(wc.max_winding_hotspot_c),
            (float(pm.t_magnet_max_c) - t_m_est) / float(pm.t_magnet_max_c),
        )
        # CASE-04 opposing field scales inversely with L_d and pole-arc edge concentration
        h_opp_est = h_opp0 * (l_d0 / l_d) * (1.0 + 0.12 * (1.0 - alpha_p))
        demag_margin_norm = (h_k_hot - h_opp_est) / h_k_hot
        combined_margin = min(therm_margin_norm, 0.5 * (demag_margin_norm + 0.25))

        g_vec = [
            m_active - float(reg.max_active_mass_kg),
            k_cu - float(wc.packing_efficiency_max),
            j_cu_cont - float(wc.max_current_density_a_m2),
            1.5 - float(slv_aud.hoop_safety_factor_achieved),
            -float(slv_aud.p_hub_magnet_min_pa) / 1e6,
            t_w_est - float(wc.max_winding_hotspot_c),
            t_m_est - float(pm.t_magnet_max_c),
            0.0 if dq_ok else 1.0,
        ]
        return {
            "feasible": all(v <= 0.0 for v in g_vec),
            "g": g_vec,
            "alpha_p": alpha_p,
            "w_so_m": w_so,
            "split_ratio": split,
            "strand_diam_m": d_str,
            "d_g_m": d_g,
            "h_slot_m": h_slot,
            "w_tooth_m": w_t,
            "w_slot_body_m": w_sb,
            "h_yoke_m": h_y,
            "k_cu": k_cu,
            "j_cu_cont_a_m2": j_cu_cont,
            "psi_f_wb": psi_f,
            "l_d_h": l_d,
            "r_ph_hot_ohm": r_ph,
            "m_active_kg": m_active,
            "m_eff_kg": m_eff,
            "eta_mot_weighted": eta_mot_w,
            "eta_sys_weighted": eta_sys_w,
            "t_w_est_c": t_w_est,
            "t_m_est_c": t_m_est,
            "therm_margin_norm": therm_margin_norm,
            "demag_margin_norm": demag_margin_norm,
            "combined_margin": combined_margin,
            "hoop_sf": float(slv_aud.hoop_safety_factor_achieved),
            "p_hub_min_mpa": float(slv_aud.p_hub_magnet_min_pa) / 1e6,
            "p_mag_eddy_3d_w": p_mag0 * max(0.3, p_mag_scale),
            "p_slv_eddy_2d_w": p_slv0 * max(0.3, p_mag_scale),
            "p_fe_rated_w": lr["p_fe_fund_w"],
            "p_cu_rated_w": lr["p_cu_dc_w"],
            "masses_kg": {
                "stator_iron": m_fe,
                "copper": m_cu,
                "magnet": m_pm,
                "hub": m_hub,
                "sleeve": m_slv,
                "active_total": m_active,
                "rotor_total": masses0["rotor_total"] - masses0["magnet"] - masses0["sleeve"] - masses0["hub"] + m_pm + m_slv + m_hub,
            },
        }

    baseline_pt = _eval_surrogate(1.0, w_so0, split0, d_str0)

    class _ParetoProblem(ElementwiseProblem):
        def __init__(self) -> None:
            super().__init__(
                n_var=4,
                n_obj=3,
                n_ieq_constr=8,
                xl=np.array([0.88, 0.0018, 0.635, 0.00008]),
                xu=np.array([1.00, 0.0032, 0.675, 0.00020]),
            )

        def _evaluate(self, x: np.ndarray, out: dict, *args: object, **kwargs: object) -> None:
            ev = _eval_surrogate(float(x[0]), float(x[1]), float(x[2]), float(x[3]))
            if "m_eff_kg" not in ev:
                out["F"] = [100.0, 0.5, 1.0]
                out["G"] = ev["g"]
                return
            out["F"] = [ev["m_eff_kg"], 1.0 - ev["eta_sys_weighted"], -ev["combined_margin"]]
            out["G"] = ev["g"]

    res = minimize(
        _ParetoProblem(),
        NSGA2(pop_size=40),
        ("n_gen", 35),
        seed=42,
        verbose=False,
    )
    evals = 40 * 35
    x_opt = np.atleast_2d(res.X) if res.X is not None else np.empty((0, 4))
    f_opt = np.atleast_2d(res.F) if res.F is not None else np.empty((0, 3))
    g_opt = np.atleast_2d(res.G) if res.G is not None else np.empty((0, 8))
    feas_mask = np.all(g_opt <= 1e-9, axis=1) if g_opt.size else np.zeros(0, dtype=bool)
    x_feas = x_opt[feas_mask]
    f_feas = f_opt[feas_mask]

    if len(f_feas) == 0:
        raise RuntimeError("NSGA-II Pareto sweep produced 0 feasible solutions.")

    # Select knee point closest to utopian point in min-max normalized objective space
    f_min = np.min(f_feas, axis=0)
    f_rng = np.maximum(np.max(f_feas, axis=0) - f_min, 1e-9)
    f_norm = (f_feas - f_min) / f_rng
    knee_idx = int(np.argmin(np.linalg.norm(f_norm, axis=1)))
    knee_x = x_feas[knee_idx]
    knee_pt = _eval_surrogate(float(knee_x[0]), float(knee_x[1]), float(knee_x[2]), float(knee_x[3]))

    # Plot Pareto front PNG
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.8), dpi=150)
    axes[0].scatter(f_feas[:, 0], (1.0 - f_feas[:, 1]) * 100.0, c=-f_feas[:, 2] * 100.0, cmap="viridis", s=45, edgecolor="k", lw=0.4, label="Pareto front")
    axes[0].scatter([baseline_pt["m_eff_kg"]], [baseline_pt["eta_sys_weighted"] * 100.0], marker="*", s=180, c="#c0392b", zorder=6, label="Stage 6 Baseline (Rank #3)")
    axes[0].scatter([knee_pt["m_eff_kg"]], [knee_pt["eta_sys_weighted"] * 100.0], marker="D", s=90, c="#f39c12", edgecolor="k", zorder=5, label="Selected Pareto Knee")
    axes[0].set_xlabel("Vehicle Effective Mass M_eff [kg]")
    axes[0].set_ylabel("Weighted System Efficiency η_sys [%]")
    axes[0].set_title("M_eff vs. Weighted System Efficiency")
    axes[0].grid(True, linestyle=":", alpha=0.6)
    axes[0].legend(fontsize=8)

    sc = axes[1].scatter(f_feas[:, 0], -f_feas[:, 2] * 100.0, c=(1.0 - f_feas[:, 1]) * 100.0, cmap="plasma", s=45, edgecolor="k", lw=0.4)
    axes[1].scatter([baseline_pt["m_eff_kg"]], [baseline_pt["combined_margin"] * 100.0], marker="*", s=180, c="#c0392b", zorder=6, label="Stage 6 Baseline")
    axes[1].scatter([knee_pt["m_eff_kg"]], [knee_pt["combined_margin"] * 100.0], marker="D", s=90, c="#f39c12", edgecolor="k", zorder=5, label="Pareto Knee")
    cbar = fig.colorbar(sc, ax=axes[1])
    cbar.set_label("η_sys [%]")
    axes[1].set_xlabel("Vehicle Effective Mass M_eff [kg]")
    axes[1].set_ylabel("Normalized Thermal/Demag Margin [%]")
    axes[1].set_title("M_eff vs. Margin Trade-Off")
    axes[1].grid(True, linestyle=":", alpha=0.6)
    axes[1].legend(fontsize=8)
    fig.suptitle(f"FE_S13_Rear_MGU_v2 — Stage 7.1 NSGA-II Pareto Front ({len(f_feas)} feasible / {evals} evals)")
    fig.tight_layout()
    pareto_png = root / DEFAULT_PARETO_PNG_PATH
    fig.savefig(pareto_png, dpi=150)
    plt.close(fig)

    # Direct 2D nonlinear GetDP FEA + LPTN confirmation on selected Pareto knee point
    print(
        f"  -> Pareto knee: alpha_p={knee_pt['alpha_p']:.3f}, w_so={knee_pt['w_so_m']*1e3:.2f} mm, "
        f"split={knee_pt['split_ratio']:.4f} (D_g={knee_pt['d_g_m']*1e3:.2f} mm), d_str={knee_pt['strand_diam_m']*1e3:.3f} mm"
    )
    print("  -> Running direct 2D nonlinear GetDP FEA + LPTN confirmation on Pareto knee...")
    bh_csv = resolve_catalog_csvs(root, cfg.stator_steel.catalog_id)["bh"]
    k_st = float(cfg.stator_steel.stacking_factor_kst)
    b2_nu, h_table, bg_table = _build_bh_nu_table(bh_csv, k_st)
    br_hot = float(pm.remanence_br_tmax_t)
    mu_r_pm = float(pm.recoil_permeability_mu_r or 1.05)
    # Apply pole-arc fundamental equivalence cleanly to Br_eff if alpha_p < 1.0
    br_knee_eff = br_hot * ((1.0 - 0.14 * (1.0 - knee_pt["alpha_p"])) if knee_pt["alpha_p"] < 0.999 else 1.0)

    cand_knee = CandidateMeshGeometry(
        pole_pairs=p,
        num_slots=qs,
        coil_span_slots=int(g["coil_span_slots"]),
        turns_per_coil=n_c,
        parallel_paths=a_p,
        airgap_diameter_m=float(knee_pt["d_g_m"]),
        stack_length_m=l_stk,
        stator_outer_diameter_m=od_core,
        slot_height_m=float(knee_pt["h_slot_m"]),
        tooth_width_m=float(knee_pt["w_tooth_m"]),
        slot_opening_m=float(knee_pt["w_so_m"]),
        stator_yoke_thickness_m=float(knee_pt["h_yoke_m"]),
        magnet_thickness_m=h_m0,
        rotor_sleeve_thickness_m=t_sl0,
        mechanical_airgap_m=g_mech0,
        rotor_hub_thickness_m=h_hub0,
        tooth_tip_height_m=0.0012,
    )

    with tempfile.TemporaryDirectory() as td:
        knee_msh = Path(td) / "knee_sector.msh"
        cfg_mesh_eval = cfg.model_copy(
            update={
                "regulatory_envelope": cfg.regulatory_envelope.model_copy(
                    update={"mechanical_airgap_min_m": 0.00085}
                )
            }
        )
        res_msh = generate_motor_mesh(cfg_mesh_eval, cand_knee, knee_msh, full_domain=False, for_moving_band=True, refinement_factor=1.0)
        knee_meta = {
            "sector_symmetry": res_msh.sector_symmetry,
            "slot_count_in_mesh": res_msh.slot_count_in_mesh,
            "stator_mb_segments": res_msh.stator_mb_segments,
            "radii_m": res_msh.radii_m,
            "magnet_segments": res_msh.magnet_segments,
        }
        knee_areas = _compute_layer_areas_from_msh(knee_msh, res_msh.slot_count_in_mesh)
        knee_phases = build_winding_phase_map(cand_knee, m_ph, res_msh.sector_symmetry)
        l_ew_knee = float(
            estimate_end_winding_rl(
                num_slots=qs,
                pole_pairs=p,
                num_phases=el.num_phases,
                coil_span_slots=int(g["coil_span_slots"]),
                turns_per_coil=n_c,
                coils_per_slot_layers=layers,
                parallel_paths=a_p,
                airgap_diameter_m=float(knee_pt["d_g_m"]),
                slot_height_m=float(knee_pt["h_slot_m"]),
                stack_length_m=l_stk,
                end_winding_overhang_m=float(cfg.rotor_core_and_shaft.overhang_length_m),
                a_cu_turn_m2=float(knee_pt["k_cu"]) * float(knee_pt["w_slot_body_m"]) * float(knee_pt["h_slot_m"]) / (layers * n_c),
                temp_c=float(wc.max_winding_hotspot_c),
                winding_type=cfg.machine_topology.winding_type,
                flux_direction=cfg.machine_topology.flux_direction,
            ).l_ew_phase_h
        )
        bt_knee = _make_base_task(
            cfg, cand_knee, knee_meta, knee_msh, b2_nu, h_table, bg_table, knee_areas, knee_phases, l_ew_knee
        )
        r_knee_oc = _solve_worker(dict(bt_knee, shift_nodes=0, i_d_pk_a=0.0, i_q_pk_a=0.0, temp_c=200.0, br_t=br_knee_eff))
        r_knee_rt = _solve_worker(dict(bt_knee, shift_nodes=0, i_d_pk_a=0.0, i_q_pk_a=256.9, temp_c=200.0, br_t=br_knee_eff))
        r_knee_pk = _solve_worker(
            dict(bt_knee, shift_nodes=0, i_d_pk_a=0.0, i_q_pk_a=540.0, temp_c=200.0, br_t=br_knee_eff, export_iron_h=True, min_saturated_b_t=1.8)
        )
        r_knee_dm = _solve_worker(
            dict(bt_knee, shift_nodes=0, i_d_pk_a=-897.3, i_q_pk_a=0.0, temp_c=200.0, br_t=br_knee_eff, extract_demag=True, return_magnet_elements=True)
        )
        assert r_knee_dm.fields is not None and r_knee_dm.fields.mag_elems is not None
        dm_stats_knee = evaluate_patch_demag_stats(r_knee_dm.fields.mag_elems, br_knee_eff, mu_r_pm)

    # Confirm knee point with 11-node coupled LPTN
    lptn_knee = _build_stage6_lptn_params(
        cfg,
        cand_json,
        p_contact_hot_pa=p_contact_hot_sh,
        d_g_m=float(knee_pt["d_g_m"]),
        w_slot_body_m=float(knee_pt["w_slot_body_m"]),
        h_slot_m=float(knee_pt["h_slot_m"]),
        w_tooth_m=float(knee_pt["w_tooth_m"]),
        h_yoke_m=float(knee_pt["h_yoke_m"]),
        k_cu_net=float(knee_pt["k_cu"]),
        masses_override=knee_pt["masses_kg"],
    )
    slot_frac = 1.0 - (ew_ratio0 / (1.0 + ew_ratio0))
    ew_frac = 1.0 - slot_frac
    loss_knee = LptnLossInputs(
        p_cu_slot_bottom_ref_w=0.5 * slot_frac * float(knee_pt["p_cu_rated_w"]),
        p_cu_slot_top_ref_w=0.5 * slot_frac * float(knee_pt["p_cu_rated_w"]),
        p_cu_ew_de_ref_w=0.5 * ew_frac * float(knee_pt["p_cu_rated_w"]),
        p_cu_ew_nde_ref_w=0.5 * ew_frac * float(knee_pt["p_cu_rated_w"]),
        t_cu_ref_c=float(wc.max_winding_hotspot_c),
        p_fe_yoke_w=0.45 * (float(knee_pt["p_fe_rated_w"]) + p_fe_pwm0),
        p_fe_teeth_w=0.55 * (float(knee_pt["p_fe_rated_w"]) + p_fe_pwm0),
        p_rotor_sleeve_w=float(knee_pt["p_slv_eddy_2d_w"]),
        p_rotor_magnet_w=float(knee_pt["p_mag_eddy_3d_w"]),
        p_rotor_hub_w=8.0,
        p_windage_w=14.0,
        p_bearing_total_w=145.0,
        speed_rpm=7500.0,
    )
    ss_knee = solve_lptn_steady_state(
        lptn_knee, loss_knee, br_temp_coef_pct_per_k=float(pm.temp_coef_br_pct_per_k), t_mag_ref_c=200.0
    )

    delta_m_eff = baseline_pt["m_eff_kg"] - knee_pt["m_eff_kg"]
    delta_eta_pct = (knee_pt["eta_sys_weighted"] - baseline_pt["eta_sys_weighted"]) * 100.0
    adopt_knee = bool(
        delta_m_eff > 0.5
        and delta_eta_pct > 0.15
        and ss_knee.passed
        and (r_knee_pk.material_law_audit and r_knee_pk.material_law_audit["passed"])
    )
    print(
        f"  -> Knee FEA confirm: psi_d={r_knee_oc.psi_d_2d_wb:.5f} Wb | T_rated={r_knee_rt.t_arkkio_nm:.1f} N·m | "
        f"T_peak={r_knee_pk.t_arkkio_nm:.1f} N·m | (B,H) pass={bool(r_knee_pk.material_law_audit and r_knee_pk.material_law_audit['passed'])} | "
        f"LPTN Tw={ss_knee.t_winding_hotspot_c:.1f}°C, Tm={ss_knee.t_magnet_c:.1f}°C | adopt_knee={adopt_knee}"
    )

    return {
        "runtime_s": float(time.perf_counter() - t0),
        "evaluations": int(evals),
        "feasible_pareto_count": int(len(f_feas)),
        "baseline_surrogate": {k: v for k, v in baseline_pt.items() if k not in ("g", "masses_kg")},
        "knee_surrogate": {k: v for k, v in knee_pt.items() if k not in ("g", "masses_kg")},
        "knee_delta_vs_baseline": {
            "m_eff_kg_saved": float(delta_m_eff),
            "eta_sys_weighted_gain_pct_pts": float(delta_eta_pct),
        },
        "knee_direct_fea_confirm": {
            "mesh_triangles": int(res_msh.total_triangles),
            "min_sicn_global": float(res_msh.min_sicn_global),
            "psi_d_noload_wb": float(r_knee_oc.psi_d_2d_wb),
            "t_rated_arkkio_nm": float(r_knee_rt.t_arkkio_nm),
            "t_peak_arkkio_nm": float(r_knee_pk.t_arkkio_nm),
            "peak_material_law_audit": r_knee_pk.material_law_audit,
            "case04_h_opp_patch_a_m": float(dm_stats_knee["h_opp_patch_a_m"]),
            "case04_hk_margin_pct": float((h_k_hot - dm_stats_knee["h_opp_patch_a_m"]) / h_k_hot * 100.0),
            "lptn_tw_c": float(ss_knee.t_winding_hotspot_c),
            "lptn_tm_c": float(ss_knee.t_magnet_c),
            "lptn_passed": bool(ss_knee.passed),
        },
        "design_decision": "ADOPT_KNEE" if adopt_knee else "RETAIN_STAGE6_BASELINE",
        "pareto_front_png": str(DEFAULT_PARETO_PNG_PATH),
    }


# =============================================================================
# Workstream 2: Full-Envelope Efficiency Map from docs/flux_map_lut.csv
# =============================================================================


def run_workstream_2_efficiency_map(
    root: Path,
    cfg: DesignRequirements,
    cand_json: dict[str, Any],
    audit_63b: dict[str, Any],
    *,
    p_mag_eddy_3d_override_w: float | None = None,
) -> dict[str, Any]:
    """Generate full-envelope efficiency CSV + 2-panel PNG and score mission OPs."""
    print("[7.1-W2] Generating full-envelope MTPA/FW efficiency map from docs/flux_map_lut.csv...")
    g = cand_json["geom"]
    el = cfg.electrical_operating_limits
    wc = cfg.winding_and_cooling
    reg = cfg.regulatory_envelope
    duty = cfg.duty_cycle_and_objectives
    m_ph = int(el.num_phases)
    p = int(g["pole_pairs"])
    layers = int(wc.coils_per_slot_layers or 2)
    r_ph_hot = float(cand_json["r_phase_hot_ohm"])
    i_max_pk = park_rms_to_peak(float(el.i_phase_max_arms))
    w_sb = float(g["slot_body_width_m"])
    d_str = float(wc.strand_or_bar_height_m or 0.0001)
    ew_ratio = float(cfg.rotor_core_and_shaft.overhang_length_m) / float(g["stack_length_m"])
    p_fe0 = float(audit_63b["losses_and_bertotti"]["p_fe_rated_w"])
    p_fe_pwm0 = float(audit_63b["losses_and_bertotti"]["p_fe_pwm_w"])
    mp3d_path = root / DEFAULT_3D_MULTIPHYSICS_JSON_PATH
    if p_mag_eddy_3d_override_w is not None:
        p_mag0 = float(p_mag_eddy_3d_override_w)
        p_mag_source = "override"
    elif mp3d_path.is_file():
        mp3d = json.loads(mp3d_path.read_text(encoding="utf-8"))
        p_mag0 = float(mp3d["eddy_3d_reaction_shielding"]["verified_3d_p_mag_pwm_w"])
        p_mag_source = "3d_getdp_helmholtz_handoff"
    else:
        p_mag0 = float(audit_63b["pwm_av_eddy"]["p_mag_eddy_3d_factored_w"])
        p_mag_source = "stage6_3b_resistance_limited"
    p_slv0 = float(audit_63b["pwm_av_eddy"]["p_sleeve_eddy_2d_w"])
    r_ds_hot = (float(el.inverter_loss_model.r_ds_on_ohm) * 1.45) if el.inverter_loss_model else 0.0

    _, id_grid, iq_grid, pd_by_t, pq_by_t = load_flux_map_lut(root / DEFAULT_FLUX_MAP_CSV_PATH)
    pd_hot = pd_by_t[200.0]
    pq_hot = pq_by_t[200.0]
    cl_csv_path = resolve_catalog_csvs(root, cfg.stator_steel.catalog_id)["core_loss"]
    with cl_csv_path.open("r", encoding="utf-8", newline="") as f_cl:
        max_csv_freq_hz = max(float(r["frequency_hz"]) for r in csv.DictReader(f_cl))
    _, v_ph_min_pk = svpwm_voltage_limits(
        float(el.v_dc_bus_min_v), float(el.inverter_modulation_index_max), wc.winding_connection
    )
    _, v_ph_nom_pk = svpwm_voltage_limits(
        float(el.v_dc_bus_nominal_v), float(el.inverter_modulation_index_max), wc.winding_connection
    )
    t_rated_ref = float(duty.continuous_active_power_w) / (float(reg.base_speed_rpm) * 2.0 * math.pi / 60.0)
    rated_ref_pt = solve_lut_mtpa_fw_trajectory(
        id_grid_a=id_grid,
        iq_grid_a=iq_grid,
        psi_d_grid_wb=pd_hot,
        psi_q_grid_wb=pq_hot,
        speed_rpm=float(reg.base_speed_rpm),
        target_torque_nm=t_rated_ref,
        v_ph_avail_pk_v=v_ph_min_pk,
        i_max_pk_a=i_max_pk,
        r_phase_ohm=r_ph_hot,
        pole_pairs=p,
        num_phases=el.num_phases,
    )
    psi_ref_wb = math.hypot(rated_ref_pt.psi_d_wb, rated_ref_pt.psi_q_wb)

    speeds = np.arange(500.0, float(reg.max_operating_speed_rpm) + 1.0, 500.0)
    torques_drv = np.arange(15.0, 450.1, 15.0)
    torques_reg = np.arange(-450.0, -14.9, 15.0)
    all_torques = np.concatenate([torques_reg, torques_drv])

    csv_rows: list[dict[str, Any]] = []
    eta_m_grid = np.full((len(torques_drv), len(speeds)), np.nan, dtype=float)
    eta_s_grid = np.full((len(torques_drv), len(speeds)), np.nan, dtype=float)

    for j, spd in enumerate(speeds):
        om_m = float(spd) * 2.0 * math.pi / 60.0
        for tq in all_torques:
            mode = "drive" if tq >= 0.0 else "regen"
            pt = solve_lut_mtpa_fw_trajectory(
                id_grid_a=id_grid,
                iq_grid_a=iq_grid,
                psi_d_grid_wb=pd_hot,
                psi_q_grid_wb=pq_hot,
                speed_rpm=float(spd),
                target_torque_nm=float(tq),
                v_ph_avail_pk_v=v_ph_min_pk if mode == "drive" else v_ph_nom_pk,
                i_max_pk_a=i_max_pk,
                r_phase_ohm=r_ph_hot,
                pole_pairs=p,
                num_phases=el.num_phases,
                n_grid_search=41,
            )
            if not pt.feasible:
                continue
            i_rms = math.hypot(pt.i_d_pk_a, pt.i_q_pk_a) / math.sqrt(2.0)
            v_dc_eval = float(el.v_dc_bus_min_v) if mode == "drive" else float(el.v_dc_bus_nominal_v)
            ls = _eval_point_losses(
                cfg=cfg,
                i_rms_a=i_rms,
                speed_rpm=float(spd),
                v_dc_v=v_dc_eval,
                mode=mode,
                r_ph_hot=r_ph_hot,
                slot_width_m=w_sb,
                strand_diam_m=d_str,
                n_layers=layers,
                ew_ratio=ew_ratio,
                p_fe_ref_rated_w=p_fe0,
                p_fe_pwm_w=p_fe_pwm0,
                p_mag_eddy_3d_w=p_mag0,
                p_slv_eddy_2d_w=p_slv0,
                psi_mag_wb=math.hypot(pt.psi_d_wb, pt.psi_q_wb),
                psi_ref_wb=psi_ref_wb,
            )
            p_mech = float(tq) * om_m
            eta_m, eta_s = _efficiency_from_losses(p_mech, ls["p_motor_loss_w"], ls["p_inv_loss_w"], mode)
            if mode == "regen" and (eta_m <= 0.0 or eta_s <= 0.0):
                # Very low speed / high torque braking: losses exceed shaft input power (dissipative, not net regen)
                continue
            assert 0.0 < eta_m < 1.0, f"Invalid motor eta={eta_m} at spd={spd}, tq={tq}"
            assert 0.0 < eta_s < 1.0, f"Invalid system eta={eta_s} at spd={spd}, tq={tq}"
            if mode == "drive":
                i_idx = int(np.searchsorted(torques_drv, tq - 1e-9))
                eta_m_grid[i_idx, j] = eta_m
                eta_s_grid[i_idx, j] = eta_s
            csv_rows.append({
                "speed_rpm": float(spd),
                "torque_nm": float(tq),
                "mode": mode,
                "v_dc_v": v_dc_eval,
                "p_mech_w": float(p_mech),
                "i_d_pk_a": float(pt.i_d_pk_a),
                "i_q_pk_a": float(pt.i_q_pk_a),
                "i_rms_a": float(i_rms),
                "regime": pt.regime,
                "p_cu_dc_w": ls["p_cu_dc_w"],
                "p_cu_ac_w": ls["p_cu_ac_w"],
                "p_fe_fund_w": ls["p_fe_fund_w"],
                "p_fe_pwm_w": ls["p_fe_pwm_w"],
                "p_mag_eddy_w": ls["p_mag_eddy_w"],
                "p_slv_eddy_w": ls["p_slv_eddy_w"],
                "p_windage_w": ls["p_windage_w"],
                "p_bearing_w": ls["p_bearing_w"],
                "p_motor_loss_w": ls["p_motor_loss_w"],
                "p_inv_loss_w": ls["p_inv_loss_w"],
                "eta_motor": eta_m,
                "eta_system": eta_s,
                "core_loss_freq_extrapolated": bool((p * float(spd) / 60.0) > max_csv_freq_hz),
            })

    eff_csv = root / DEFAULT_EFF_MAP_CSV_PATH
    eff_csv.parent.mkdir(parents=True, exist_ok=True)
    with eff_csv.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(csv_rows[0].keys()))
        w.writeheader()
        w.writerows(csv_rows)

    # Score all 6 mission operating points at V_dc_min (620 V) and V_dc_nom (820 V)
    def _score_mission(v_dc_v: float, build_factor_ratio: float = 1.0) -> dict[str, Any]:
        _, v_ph_pk = svpwm_voltage_limits(v_dc_v, float(el.inverter_modulation_index_max), wc.winding_connection)
        op_rows: list[dict[str, Any]] = []
        p_abs_w = 0.0
        p_mot_w = 0.0
        p_inv_w = 0.0
        for op in duty.operating_points:
            pt = solve_lut_mtpa_fw_trajectory(
                id_grid_a=id_grid,
                iq_grid_a=iq_grid,
                psi_d_grid_wb=pd_hot,
                psi_q_grid_wb=pq_hot,
                speed_rpm=float(op.speed_rpm),
                target_torque_nm=float(op.torque_nm),
                v_ph_avail_pk_v=v_ph_pk,
                i_max_pk_a=i_max_pk,
                r_phase_ohm=r_ph_hot,
                pole_pairs=p,
                num_phases=el.num_phases,
            )
            i_rms = math.hypot(pt.i_d_pk_a, pt.i_q_pk_a) / math.sqrt(2.0)
            ls = _eval_point_losses(
                cfg=cfg,
                i_rms_a=i_rms,
                speed_rpm=float(op.speed_rpm),
                v_dc_v=v_dc_v,
                mode=op.mode,
                r_ph_hot=r_ph_hot,
                slot_width_m=w_sb,
                strand_diam_m=d_str,
                n_layers=layers,
                ew_ratio=ew_ratio,
                p_fe_ref_rated_w=p_fe0,
                p_fe_pwm_w=p_fe_pwm0,
                p_mag_eddy_3d_w=p_mag0,
                p_slv_eddy_2d_w=p_slv0,
                build_factor_ratio=build_factor_ratio,
                psi_mag_wb=math.hypot(pt.psi_d_wb, pt.psi_q_wb),
                psi_ref_wb=psi_ref_wb,
            )
            p_mech = float(op.torque_nm) * float(op.speed_rpm) * 2.0 * math.pi / 60.0
            eta_m, eta_s = _efficiency_from_losses(p_mech, ls["p_motor_loss_w"], ls["p_inv_loss_w"], op.mode)
            p_abs_w += float(op.weight) * abs(p_mech)
            p_mot_w += float(op.weight) * ls["p_motor_loss_w"]
            p_inv_w += float(op.weight) * ls["p_inv_loss_w"]
            op_rows.append({
                "point_id": op.point_id,
                "speed_rpm": float(op.speed_rpm),
                "torque_nm": float(op.torque_nm),
                "mode": op.mode,
                "weight": float(op.weight),
                "feasible": bool(pt.feasible),
                "regime": pt.regime,
                "i_rms_a": float(i_rms),
                "p_motor_loss_w": ls["p_motor_loss_w"],
                "p_inv_loss_w": ls["p_inv_loss_w"],
                "eta_motor": eta_m,
                "eta_system": eta_s,
                "core_loss_freq_extrapolated": bool((p * float(op.speed_rpm) / 60.0) > max_csv_freq_hz),
            })
        return {
            "v_dc_v": float(v_dc_v),
            "build_factor_ratio": float(build_factor_ratio),
            "all_feasible": all(r["feasible"] for r in op_rows),
            "p_motor_loss_weighted_w": float(p_mot_w),
            "p_inv_loss_weighted_w": float(p_inv_w),
            "eta_motor_weighted": float(p_abs_w / (p_abs_w + p_mot_w)),
            "eta_system_weighted": float(p_abs_w / (p_abs_w + p_mot_w + p_inv_w)),
            "points": op_rows,
        }

    mission_620v = _score_mission(float(el.v_dc_bus_min_v))
    mission_820v = _score_mission(float(el.v_dc_bus_nominal_v))
    mission_820v_bf15 = _score_mission(float(el.v_dc_bus_nominal_v), build_factor_ratio=1.5 / float(cfg.stator_steel.core_loss_build_factor))

    # Cross-check mission 620 V currents against Stage 6.3b lap duty-cycle LUT currents when present
    lut_cur_63b = audit_63b.get("lptn_fea_closure", {}).get("duty_cycle_lut_currents")
    if isinstance(lut_cur_63b, list) and lut_cur_63b:
        ref_by_id = {str(item["point_id"]): float(item["i_phase_rms_a"]) for item in lut_cur_63b}
        max_rel_diff_pct = 0.0
        for row in mission_620v["points"]:
            pid = str(row["point_id"])
            if pid in ref_by_id and ref_by_id[pid] > 0.0:
                rel_pct = abs(float(row["i_rms_a"]) - ref_by_id[pid]) / ref_by_id[pid] * 100.0
                max_rel_diff_pct = max(max_rel_diff_pct, rel_pct)
        duty_cur_xcheck = {
            "checked": True,
            "max_rel_diff_pct": float(max_rel_diff_pct),
            "passed": bool(max_rel_diff_pct <= 2.0),
        }
    else:
        duty_cur_xcheck = {
            "checked": False,
            "max_rel_diff_pct": None,
            "passed": None,
        }

    # Plot 2-panel efficiency map PNG
    sweep = dc_bus_voltage_sweep_from_config(cfg)
    env_curves = compute_lut_torque_power_envelope(
        id_grid_a=id_grid,
        iq_grid_a=iq_grid,
        psi_d_grid_wb=pd_hot,
        psi_q_grid_wb=pq_hot,
        r_phase_ohm=r_ph_hot,
        pole_pairs=p,
        num_phases=el.num_phases,
        v_dc_voltages_v=sweep,
        inverter_modulation_index_max=float(el.inverter_modulation_index_max),
        i_phase_max_arms=float(el.i_phase_max_arms),
        i_phase_cont_arms=float(el.i_phase_cont_arms),
        max_operating_speed_rpm=float(reg.max_operating_speed_rpm),
        winding_connection=wc.winding_connection,
        r_ds_on_ohm=r_ds_hot,
    )
    levels = [80, 85, 90, 92, 94, 95, 96, 97, 97.5, 98, 98.5, 99]
    xx, yy = np.meshgrid(speeds, torques_drv)
    fig, axes = plt.subplots(1, 2, figsize=(13.0, 5.2), dpi=160, sharey=True)
    for ax, grid, ttl, eta_w in (
        (axes[0], eta_m_grid * 100.0, "Motor Efficiency η_motor [%] (V_dc = 620 V)", mission_820v["eta_motor_weighted"] * 100.0),
        (axes[1], eta_s_grid * 100.0, "System Efficiency η_motor+inv [%] (V_dc = 620 V)", mission_820v["eta_system_weighted"] * 100.0),
    ):
        cf = ax.contourf(xx, yy, grid, levels=levels, cmap="RdYlGn", extend="both")
        cs = ax.contour(xx, yy, grid, levels=levels, colors="k", linewidths=0.45, alpha=0.65)
        ax.clabel(cs, fmt="%.1f", fontsize=7, inline=True)
        for c in env_curves:
            if c.mode == "drive" and c.rating == "peak" and c.label in ("V_dc_min", "V_dc_nom"):
                ls = "-" if c.label == "V_dc_min" else "--"
                ax.plot(c.speeds_rpm, c.torques_nm, color="#111111", linestyle=ls, lw=1.6, label=f"{c.label} ({c.v_dc_v:.0f} V) peak")
            if c.mode == "drive" and c.rating == "continuous" and c.label == "V_dc_nom":
                ax.plot(c.speeds_rpm, c.torques_nm, color="#2980b9", linestyle=":", lw=1.3, label="Cont. (820 V)")
        for op in duty.operating_points:
            if op.mode == "drive":
                ax.scatter([op.speed_rpm], [op.torque_nm], c="#111111", marker="o", s=45, zorder=6)
                ax.annotate(op.point_id.split("_")[0], (op.speed_rpm, op.torque_nm), xytext=(4, 4), textcoords="offset points", fontsize=7)
            else:
                ax.scatter([op.speed_rpm], [abs(op.torque_nm)], c="#ffffff", edgecolor="#111111", marker="s", s=45, lw=1.2, zorder=6)
                ax.annotate(f"{op.point_id.split('_')[0]}(R)", (op.speed_rpm, abs(op.torque_nm)), xytext=(4, 4), textcoords="offset points", fontsize=7)
        ax.set_xlabel("Speed [rpm]")
        ax.set_title(f"{ttl}\nMission-weighted @ 820 V: {eta_w:.2f}%")
        ax.set_xlim(0, float(reg.max_operating_speed_rpm))
        ax.set_ylim(0, 465)
        ax.grid(True, linestyle=":", alpha=0.45)
        fig.colorbar(cf, ax=ax, shrink=0.92, label="%")
    axes[0].set_ylabel("Torque [N·m]")
    axes[0].legend(loc="upper right", fontsize=7.5, framealpha=0.9)
    fig.suptitle(
        f"FE_S13_Rear_MGU_v2 — Stage 7.1 Flux-Map Efficiency Maps (T = 200 °C, 240-Row LUT, P_mag,3D = {p_mag0:.1f} W @ 7.5 krpm)"
    )
    fig.tight_layout()
    eff_png = root / DEFAULT_EFF_MAP_PNG_PATH
    fig.savefig(eff_png, dpi=160)
    plt.close(fig)

    print(
        f"  -> Exported {len(csv_rows)} feasible pts | P_mag,3D={p_mag0:.2f} W ({p_mag_source}) | "
        f"Mission 820 V: η_mot={mission_820v['eta_motor_weighted']*100:.2f}%, "
        f"η_sys={mission_820v['eta_system_weighted']*100:.2f}% | all_feas_620V={mission_620v['all_feasible']}, 820V={mission_820v['all_feasible']}"
    )
    return {
        "csv_path": str(DEFAULT_EFF_MAP_CSV_PATH),
        "png_path": str(DEFAULT_EFF_MAP_PNG_PATH),
        "p_mag_eddy_ref_w": float(p_mag0),
        "p_mag_eddy_source": p_mag_source,
        "core_loss_csv_max_freq_hz": float(max_csv_freq_hz),
        "duty_cycle_current_crosscheck": duty_cur_xcheck,
        "feasible_grid_points": len(csv_rows),
        "peak_motor_eta": float(max(r["eta_motor"] for r in csv_rows)),
        "peak_system_eta": float(max(r["eta_system"] for r in csv_rows)),
        "mission_620v": mission_620v,
        "mission_820v": mission_820v,
        "mission_820v_bf15": mission_820v_bf15,
    }


# =============================================================================
# Workstream 3: DFM Tolerance Stack-Up & Eccentricity Sensitivity
# =============================================================================


def _parse_getdp_elements_b_with_verts(
    path: Path,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Parse GetDP ``OnElementsOf`` triangle table -> (elem_ids, verts_xy, bx, by).

    ``verts_xy`` has shape ``(M, 3, 2)`` in deformed coordinates.
    """
    eids: list[int] = []
    verts: list[list[list[float]]] = []
    bxs: list[float] = []
    bys: list[float] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        vals = [float(v) for v in s.split()]
        # Format Table OnElementsOf Triangle (23 cols):
        # 2 elem_tag x1 y1 z1 x2 y2 z2 x3 y3 z3 t0 t1 t2 bx1 by1 bz1 bx2 by2 bz2 bx3 by3 bz3
        if len(vals) >= 23 and int(vals[0]) == 2:
            x1, y1 = vals[2], vals[3]
            x2, y2 = vals[5], vals[6]
            x3, y3 = vals[8], vals[9]
            two_area = abs((x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1))
            if two_area <= 0.0:
                continue
            eids.append(int(vals[1]))
            verts.append([[x1, y1], [x2, y2], [x3, y3]])
            bxs.append((vals[14] + vals[17] + vals[20]) / 3.0)
            bys.append((vals[15] + vals[18] + vals[21]) / 3.0)
    if not eids:
        raise RuntimeError(f"No triangle elements parsed from {path}")
    return (
        np.asarray(eids, dtype=int),
        np.asarray(verts, dtype=float),
        np.asarray(bxs, dtype=float),
        np.asarray(bys, dtype=float),
    )


def _solve_full360_eccentricity_fea(
    *,
    base_full_msh: Path,
    full_meta: dict[str, Any],
    eccentricity_m: float,
    b2_nu: list[tuple[float, float]],
    br_t: float,
    mu_r_pm: float,
    stack_len: float,
) -> dict[str, Any]:
    """Run live full-360° nonlinear GetDP FEA with smooth radial fluid-airgap eccentricity deformation.

    Computes signed ``(Fx, Fy)`` and ``|F|`` via ``maxwell_stress_eggshell_force_n()``
    using DEFORMED triangle vertex coordinates and UNDEFORMED-radius weights from
    ``eggshell_nodal_weights_from_radius()`` across all three air-gap layers
    (``rotor_airgap``, ``moving_band``, ``stator_airgap``).
    """
    r_sl_out = float(full_meta["radii_m"]["r_sl_out"])
    r_mb_rotor = float(full_meta["radii_m"]["r_mb_rotor"])
    r_ag_in = float(full_meta["radii_m"]["r_mb_stator"])
    r_bs_in = float(full_meta["radii_m"]["r_bore_sleeve_in"])
    n_slots_dom = int(full_meta["slot_count_in_mesh"])
    n_mag_dom = len(full_meta["magnet_segments"])

    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        msh_conn = td_path / "full_conn.msh"
        build_full360_connected_mesh(base_full_msh, full_meta, 0, msh_conn)
        c_nodes, c_elems = _read_msh_v22(msh_conn)

        # Smooth +x rigid shift of rotor distributed linearly across the fluid airgap
        orig_xy = {nid: (x, y) for nid, x, y, _ in c_nodes}
        orig_r_by_nid = {nid: math.hypot(x, y) for nid, (x, y) in orig_xy.items()}
        def_nodes: list[tuple[int, float, float, float]] = []
        xy_map: dict[int, tuple[float, float]] = {}
        for nid, x, y, z in c_nodes:
            r = orig_r_by_nid[nid]
            if r <= r_sl_out + 1e-12:
                xn = x + eccentricity_m
            elif r < r_bs_in - 1e-12:
                alpha = (r_bs_in - r) / (r_bs_in - r_sl_out)
                xn = x + alpha * eccentricity_m
            else:
                xn = x
            def_nodes.append((nid, xn, y, z))
            xy_map[nid] = (xn, y)

        # Build element ID -> connectivity map matching _write_msh_v22 (1-indexed)
        elem_conn_by_id = {
            idx: conn
            for idx, (etype, _tags, conn) in enumerate(c_elems, start=1)
            if etype == 2
        }

        # Verify zero inverted (sign-flipped) triangles & positive element quality across airgap + moving band
        inverted = 0
        min_ag_qual = 1.0
        for etype, tags, conn in c_elems:
            if etype == 2:
                ox1, oy1 = orig_xy[conn[0]]
                ox2, oy2 = orig_xy[conn[1]]
                ox3, oy3 = orig_xy[conn[2]]
                orig_area2 = (ox2 - ox1) * (oy3 - oy1) - (ox3 - ox1) * (oy2 - oy1)
                x1, y1 = xy_map[conn[0]]
                x2, y2 = xy_map[conn[1]]
                x3, y3 = xy_map[conn[2]]
                area2 = (x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1)
                if orig_area2 * area2 <= 0.0:
                    inverted += 1
                if tags and tags[0] in (TAG_ROTOR_AIRGAP, TAG_STATOR_AIRGAP, TAG_MOVING_BAND):
                    l2 = (
                        (x2 - x1) ** 2 + (y2 - y1) ** 2
                        + (x3 - x2) ** 2 + (y3 - y2) ** 2
                        + (x1 - x3) ** 2 + (y1 - y3) ** 2
                    )
                    q = (2.0 * math.sqrt(3.0) * abs(area2)) / max(l2, 1e-24)
                    min_ag_qual = min(min_ag_qual, q)
        if inverted > 0:
            raise RuntimeError(f"Eccentricity mesh deformation produced {inverted} inverted triangles.")

        msh_ecc = td_path / "full_ecc.msh"
        _write_msh_v22(msh_ecc, def_nodes, c_elems)

        nu0 = 1.0 / MU_0
        nu_pm = 1.0 / (MU_0 * mu_r_pm)
        hc_mag = br_t / (MU_0 * mu_r_pm)
        hc_lines = [
            f"  hc[Region[{int(seg['physical_tag'])}]] = Vector[{hc_mag * math.cos(math.radians(float(seg['m_global_angle_deg']))):.10e}, "
            f"{hc_mag * math.sin(math.radians(float(seg['m_global_angle_deg']))):.10e}, 0.];"
            for seg in full_meta["magnet_segments"]
        ]
        extra_air_print_lines = [
            '      Print[ b, OnElementsOf RotorAirgap, Format Table, File "ag_rotor_b.txt" ];',
            '      Print[ b, OnElementsOf MovingBand, Format Table, File "ag_mb_b.txt" ];',
        ]
        pro_text = _build_full360_pro_text(
            in_end=TAG_SLOT_LAYER_IN_BASE + n_slots_dom - 1,
            out_end=TAG_SLOT_LAYER_OUT_BASE + n_slots_dom - 1,
            mag_end=TAG_MAGNET_BASE + n_mag_dom - 1,
            b2_nu=b2_nu,
            nu0=nu0,
            nu_pm=nu_pm,
            hc_lines=hc_lines,
            jz_lines=[],
            max_it=45,
            it_tol=1e-6,
            relax=0.7,
            mag_print_lines=extra_air_print_lines,
            export_iron_h=True,
        )
        # Drop Jz Galerkin term for no-load eccentricity UMP solve
        pro_text = pro_text.replace("      Galerkin { [ -Jz[], {a} ]; In CoilsAll; Jacobian Vol; Integration Int_Mag; }\n", "")
        pro_path = td_path / "full_ecc.pro"
        pro_path.write_text(pro_text, encoding="utf-8")

        t0 = time.perf_counter()
        proc = subprocess.run(
            ["getdp", str(pro_path), "-msh", str(msh_ecc), "-solve", "MagSta_nl", "-pos", "Out", "-v", "3"],
            cwd=td,
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode != 0:
            raise RuntimeError(f"Full-360 eccentricity GetDP failed: {proc.stdout[-500:]}\n{proc.stderr[-500:]}")

        # Material-law check on solver-exported iron (B, H)
        _, _, _, fe_bx, fe_by = _parse_getdp_elements_b(td_path / "fe_b.txt")
        _, _, _, fe_hx, fe_hy = _parse_getdp_elements_b(td_path / "fe_h.txt")
        mat_audit = check_bh_material_law(
            np.hypot(fe_bx, fe_by).tolist(),
            np.hypot(fe_hx, fe_hy).tolist(),
            [b2 for b2, _ in b2_nu],
            [nu for _, nu in b2_nu],
            max_rel_err_pct=1.0,
        )

        # Eggshell Maxwell stress UMP in global frame using DEFORMED vertices & UNDEFORMED-radius weights
        air_layers_spec = (
            ("rotor_airgap", td_path / "ag_rotor_b.txt", r_sl_out, r_mb_rotor),
            ("moving_band", td_path / "ag_mb_b.txt", r_mb_rotor, r_ag_in),
            ("stator_airgap", td_path / "ag_b.txt", r_ag_in, r_bs_in),
        )
        by_air_layer: dict[str, dict[str, Any]] = {}
        for layer_name, table_path, r_rot_side, r_sta_side in air_layers_spec:
            eids, verts_xy, bx, by = _parse_getdp_elements_b_with_verts(table_path)
            undef_r = np.empty((len(eids), 3), dtype=float)
            for row_i, eid in enumerate(eids):
                conn = elem_conn_by_id[int(eid)]
                # Match each reported vertex to its node ID inside conn (handles any vertex reordering)
                remaining = list(conn)
                for v_i in range(3):
                    vx, vy = float(verts_xy[row_i, v_i, 0]), float(verts_xy[row_i, v_i, 1])
                    best_nid = min(
                        remaining,
                        key=lambda nid: math.hypot(xy_map[nid][0] - vx, xy_map[nid][1] - vy),
                    )
                    dist = math.hypot(xy_map[best_nid][0] - vx, xy_map[best_nid][1] - vy)
                    if dist >= 1e-9:
                        raise RuntimeError(
                            f"Eggshell vertex mismatch in {layer_name} elem {eid}: dist={dist:.3e} m"
                        )
                    undef_r[row_i, v_i] = orig_r_by_nid[best_nid]
                    remaining.remove(best_nid)
            weights = eggshell_nodal_weights_from_radius(undef_r, r_rot_side, r_sta_side)
            lfx, lfy, lfmag = maxwell_stress_eggshell_force_n(stack_len, verts_xy, weights, bx, by)
            by_air_layer[layer_name] = {
                "fx_n": float(lfx),
                "fy_n": float(lfy),
                "ump_mag_n": float(lfmag),
                "r_in_m": float(r_rot_side),
                "r_out_m": float(r_sta_side),
                "n_elements": int(len(eids)),
            }

        fx = float(by_air_layer["stator_airgap"]["fx_n"])
        fy = float(by_air_layer["stator_airgap"]["fy_n"])
        fmag = float(by_air_layer["stator_airgap"]["ump_mag_n"])
        abs_fxs = [abs(by_air_layer[k]["fx_n"]) for k in ("rotor_airgap", "moving_band", "stator_airgap")]
        if abs(eccentricity_m) == 0.0:
            layer_spread_pct = 0.0
        else:
            layer_spread_pct = (max(abs_fxs) - min(abs_fxs)) / max(float(np.mean(abs_fxs)), 1e-9) * 100.0

        return {
            "eccentricity_m": float(eccentricity_m),
            "inverted_triangles": inverted,
            "min_airgap_quality": float(min_ag_qual),
            "fx_n": fx,
            "fy_n": fy,
            "ump_mag_n": fmag,
            "by_air_layer": by_air_layer,
            "layer_fx_spread_pct": float(layer_spread_pct),
            "material_law_audit": asdict(mat_audit),
            "solve_time_s": float(time.perf_counter() - t0),
        }


def run_workstream_3_dfm_tolerance(
    root: Path,
    cfg: DesignRequirements,
    cand_json: dict[str, Any],
    ckpt_63a: dict[str, Any],
    audit_63b: dict[str, Any],
    mission_820v: dict[str, Any],
    mission_820v_bf15: dict[str, Any],
) -> dict[str, Any]:
    """Run live 2D FEA + analytical DFM tolerance stack-up & eccentricity checks."""
    print("[7.1-W3] Running DFM tolerance corners (Br_min, ±2° mag angle, ±10% ecc FEA, build_factor=1.5)...")
    cand_path = root / DEFAULT_CANDIDATE_PATH
    cand = load_candidate_geometry(cand_path)
    meta_all = json.loads((root / DEFAULT_METADATA_PATH).read_text(encoding="utf-8"))
    sector_meta = meta_all["sector"]
    full_meta = meta_all["full_360"]
    base_sector_msh = root / DEFAULT_SECTOR_MSH_PATH
    base_full_msh = root / DEFAULT_FULL_MSH_PATH

    g = cand_json["geom"]
    el = cfg.electrical_operating_limits
    pm = cfg.permanent_magnet
    wc = cfg.winding_and_cooling
    k_st = float(cfg.stator_steel.stacking_factor_kst)
    mu_r_pm = float(pm.recoil_permeability_mu_r or 1.05)
    br_hot = float(pm.remanence_br_tmax_t)
    br_min = 0.97 * br_hot  # -3.0% tolerance band
    l_stk = float(cand.stack_length_m)

    bh_csv = resolve_catalog_csvs(root, cfg.stator_steel.catalog_id)["bh"]
    b2_nu, h_table, bg_table = _build_bh_nu_table(bh_csv, k_st)
    l_ew_h = _compute_l_ew_h(cfg, cand, cand_path)
    sec_areas = _compute_layer_areas_from_msh(base_sector_msh, int(sector_meta["slot_count_in_mesh"]))
    sec_phases = build_winding_phase_map(cand, el.num_phases, int(sector_meta["sector_symmetry"]))
    bt = _make_base_task(cfg, cand, sector_meta, base_sector_msh, b2_nu, h_table, bg_table, sec_areas, sec_phases, l_ew_h)

    n_sb_slot = int(sector_meta["stator_mb_segments"]) // int(sector_meta["slot_count_in_mesh"])
    shifts_5 = [i * (n_sb_slot // 5) for i in range(5)]
    i_pk = park_rms_to_peak(float(el.i_phase_max_arms))  # 537.4 A_pk
    i_rt = 256.9

    # 1. Br_min (-3%) and 2. Magnet orientation ±2° (rotated Halbach metadata copies)
    def _rotated_meta(angle_offset_deg: float) -> dict[str, Any]:
        segs = []
        for seg in sector_meta["magnet_segments"]:
            sc = dict(seg)
            sc["m_global_angle_deg"] = float(seg["m_global_angle_deg"]) + angle_offset_deg
            segs.append(sc)
        m2 = dict(sector_meta)
        m2["magnet_segments"] = segs
        return m2

    cases_spec = [
        ("nom_rt", sector_meta, br_hot, i_rt),
        ("nom_pk", sector_meta, br_hot, i_pk),
        ("brmin_rt", sector_meta, br_min, i_rt),
        ("brmin_pk", sector_meta, br_min, i_pk),
        ("ang_p2_rt", _rotated_meta(+2.0), br_hot, i_rt),
        ("ang_p2_pk", _rotated_meta(+2.0), br_hot, i_pk),
        ("ang_m2_rt", _rotated_meta(-2.0), br_hot, i_rt),
        ("ang_m2_pk", _rotated_meta(-2.0), br_hot, i_pk),
    ]
    raw: dict[str, list[Any]] = {name: [] for name, *_ in cases_spec}
    with ProcessPoolExecutor(max_workers=min(10, os.cpu_count() or 4)) as ex:
        futs = {}
        for name, meta_c, br_c, iq_c in cases_spec:
            for sh in shifts_5:
                futs[ex.submit(_solve_worker, dict(bt, sector_meta=meta_c, shift_nodes=sh, i_d_pk_a=0.0, i_q_pk_a=iq_c, temp_c=200.0, br_t=br_c))] = name
        for fut in as_completed(futs):
            raw[futs[fut]].append(fut.result())

    def _agg(name: str) -> dict[str, float]:
        runs = raw[name]
        ts = [r.t_arkkio_nm for r in runs]
        return {
            "t_avg_nm": float(np.mean(ts)),
            "t_rip_nm": float(max(ts) - min(ts)),
            "t_rip_pct": float((max(ts) - min(ts)) / max(abs(float(np.mean(ts))), 1e-6) * 100.0),
        }

    s_nom_rt, s_nom_pk = _agg("nom_rt"), _agg("nom_pk")
    s_brm_rt, s_brm_pk = _agg("brmin_rt"), _agg("brmin_pk")
    s_p2_rt, s_p2_pk = _agg("ang_p2_rt"), _agg("ang_p2_pk")
    s_m2_rt, s_m2_pk = _agg("ang_m2_rt"), _agg("ang_m2_pk")

    br_drop_rt_pct = max(0.0, (s_nom_rt["t_avg_nm"] - s_brm_rt["t_avg_nm"]) / s_nom_rt["t_avg_nm"] * 100.0)
    br_drop_pk_pct = max(0.0, (s_nom_pk["t_avg_nm"] - s_brm_pk["t_avg_nm"]) / s_nom_pk["t_avg_nm"] * 100.0)
    ang_var_rt_pct = max(
        abs(s_p2_rt["t_avg_nm"] - s_nom_rt["t_avg_nm"]),
        abs(s_m2_rt["t_avg_nm"] - s_nom_rt["t_avg_nm"]),
    ) / s_nom_rt["t_avg_nm"] * 100.0
    ang_var_pk_pct = max(
        abs(s_p2_pk["t_avg_nm"] - s_nom_pk["t_avg_nm"]),
        abs(s_m2_pk["t_avg_nm"] - s_nom_pk["t_avg_nm"]),
    ) / s_nom_pk["t_avg_nm"] * 100.0

    # 3. Live full-360° eggshell eccentricity UMP FEA sweep (0, +5%, +10%, -10% g_mech) + analytical cross-check
    g_mech = float(g["mechanical_airgap_m"])
    e_10pct = 0.10 * g_mech
    e_5pct = 0.05 * g_mech
    ecc_shifts = [
        ("0pct", 0.0),
        ("p5pct", e_5pct),
        ("p10pct", e_10pct),
        ("m10pct", -e_10pct),
    ]
    ecc_results: dict[str, dict[str, Any]] = {}
    with ProcessPoolExecutor(max_workers=4) as ex:
        ecc_futs = {
            ex.submit(
                _solve_full360_eccentricity_fea,
                base_full_msh=base_full_msh,
                full_meta=full_meta,
                eccentricity_m=e_val,
                b2_nu=b2_nu,
                br_t=br_hot,
                mu_r_pm=mu_r_pm,
                stack_len=l_stk,
            ): key
            for key, e_val in ecc_shifts
        }
        for fut in as_completed(ecc_futs):
            ecc_results[ecc_futs[fut]] = fut.result()

    ecc_fea_0 = ecc_results["0pct"]
    ecc_fea_p5 = ecc_results["p5pct"]
    ecc_fea_p10 = ecc_results["p10pct"]
    ecc_fea_m10 = ecc_results["m10pct"]

    # Eggshell 5-point physics verification
    zero_shift_ok = all(
        abs(ecc_fea_0["by_air_layer"][ln]["fx_n"]) < 1.0
        and ecc_fea_0["by_air_layer"][ln]["ump_mag_n"] < 1.0
        for ln in ("rotor_airgap", "moving_band", "stator_airgap")
    )
    fx_p5 = float(ecc_fea_p5["fx_n"])
    fx_p10 = float(ecc_fea_p10["fx_n"])
    fy_p10 = float(ecc_fea_p10["fy_n"])
    fx_m10 = float(ecc_fea_m10["fx_n"])
    pull_towards_narrowed_gap_ok = (fx_p5 > 0.0) and (fx_p10 > 0.0) and (abs(fy_p10) < 0.05 * abs(fx_p10))
    sign_flip_err = abs(fx_p10 + fx_m10) / max(abs(fx_p10), 1e-6)
    sign_flip_ok = (fx_m10 < 0.0) and (sign_flip_err < 0.02)
    linearity_ratio = fx_p10 / fx_p5 if abs(fx_p5) > 1e-9 else float("inf")
    small_shift_linearity_ok = 1.90 <= linearity_ratio <= 2.10
    layer_spread_pct = float(ecc_fea_p10["layer_fx_spread_pct"])
    layer_agreement_ok = layer_spread_pct < 2.0
    ecc_verification = {
        "zero_shift_ok": bool(zero_shift_ok),
        "pull_towards_narrowed_gap_ok": bool(pull_towards_narrowed_gap_ok),
        "sign_flip_ok": bool(sign_flip_ok),
        "sign_flip_rel_err": float(sign_flip_err),
        "small_shift_linearity_ratio": float(linearity_ratio),
        "small_shift_linearity_ok": bool(small_shift_linearity_ok),
        "layer_agreement_spread_pct": layer_spread_pct,
        "layer_agreement_ok": bool(layer_agreement_ok),
        "all_passed": bool(
            zero_shift_ok
            and pull_towards_narrowed_gap_ok
            and sign_flip_ok
            and small_shift_linearity_ok
            and layer_agreement_ok
        ),
    }

    b_g1_hot = float(cand_json["b_g1_hot_t"])
    g_mag_eff = g_mech + float(g["rotor_sleeve_thickness_m"])
    ump_ana_5 = analytical_eccentricity_ump_n(
        airgap_diameter_m=float(g["airgap_diameter_m"]),
        stack_length_m=l_stk,
        b_gap_pk_t=b_g1_hot,
        g_mag_m=g_mag_eff,
        eccentricity_m=e_5pct,
        magnet_thickness_m=float(g["magnet_thickness_m"]),
        magnet_recoil_mu_r=mu_r_pm,
        g_mech_m=g_mech,
    )
    ump_ana_10 = analytical_eccentricity_ump_n(
        airgap_diameter_m=float(g["airgap_diameter_m"]),
        stack_length_m=l_stk,
        b_gap_pk_t=b_g1_hot,
        g_mag_m=g_mag_eff,
        eccentricity_m=e_10pct,
        magnet_thickness_m=float(g["magnet_thickness_m"]),
        magnet_recoil_mu_r=mu_r_pm,
        g_mech_m=g_mech,
    )
    fea_ump_10_mag = float(ecc_fea_p10["ump_mag_n"])
    fea_to_ana_ratio = fea_ump_10_mag / max(float(ump_ana_10), 1e-9)
    fea_to_ana_band = [0.5, 2.0]
    fea_vs_ana_flagged = not (fea_to_ana_band[0] <= fea_to_ana_ratio <= fea_to_ana_band[1])
    fea_vs_ana_note = (
        f"FEA/analytical ratio={fea_to_ana_ratio:.2f} "
        f"({'OUTSIDE' if fea_vs_ana_flagged else 'within'} order-of-magnitude band [{fea_to_ana_band[0]:.1f}, {fea_to_ana_band[1]:.1f}]; "
        "reported separately — no max(FEA, analytical) substitution)."
    )
    print(
        f"  -> Full-360° eggshell UMP Fx [R/MB/S] (N): "
        f"0um={[round(ecc_fea_0['by_air_layer'][k]['fx_n'], 2) for k in ('rotor_airgap', 'moving_band', 'stator_airgap')]} | "
        f"+62.5um={[round(ecc_fea_p5['by_air_layer'][k]['fx_n'], 2) for k in ('rotor_airgap', 'moving_band', 'stator_airgap')]} | "
        f"+125um={[round(ecc_fea_p10['by_air_layer'][k]['fx_n'], 2) for k in ('rotor_airgap', 'moving_band', 'stator_airgap')]} | "
        f"-125um={[round(ecc_fea_m10['by_air_layer'][k]['fx_n'], 2) for k in ('rotor_airgap', 'moving_band', 'stator_airgap')]} | "
        f"ana_125um={ump_ana_10:.1f} N (ratio={fea_to_ana_ratio:.2f}) | checks_pass={ecc_verification['all_passed']}"
    )

    # Parallel-path unbalance (a = 2, 6-ph star_isolated) at 7,500 rpm & 22,000 rpm
    r_ph_hot = float(cand_json["r_phase_hot_ohm"])
    l_d_fea = float(ckpt_63a["flux_map"]["l_d_fea_200c_h"])
    e_ph_rms_7k5 = float(ckpt_63a["noload"]["back_emf_phase_22krpm"]["fund_pk"]) * (7500.0 / 22000.0) / math.sqrt(2.0)
    e_ph_rms_22k = float(ckpt_63a["noload"]["back_emf_phase_22krpm"]["fund_pk"]) / math.sqrt(2.0)
    pp_7k5_10 = evaluate_parallel_path_eccentricity_unbalance(
        e_phase_rms_v=e_ph_rms_7k5,
        eccentricity_fraction=0.10,
        r_branch_ohm=2.0 * r_ph_hot,
        x_branch_ohm=2.0 * (2.0 * math.pi * 500.0) * l_d_fea,
        parallel_paths=2,
        i_phase_cont_arms=float(el.i_phase_cont_arms),
        num_phases=el.num_phases,
        winding_connection=wc.winding_connection,
    )
    pp_22k_10 = evaluate_parallel_path_eccentricity_unbalance(
        e_phase_rms_v=e_ph_rms_22k,
        eccentricity_fraction=0.10,
        r_branch_ohm=2.0 * r_ph_hot,
        x_branch_ohm=2.0 * (2.0 * math.pi * (4 * 22000.0 / 60.0)) * l_d_fea,
        parallel_paths=2,
        i_phase_cont_arms=float(el.i_phase_cont_arms),
        num_phases=el.num_phases,
        winding_connection=wc.winding_connection,
    )
    # Effective radial gap eccentricity fraction eps_eff = e_10pct / g_eff (with 13 mm magnet)
    g_eff_tot = g_mag_eff + float(g["magnet_thickness_m"]) / mu_r_pm
    eps_mag_10 = e_10pct / g_eff_tot
    pp_22k_eff = evaluate_parallel_path_eccentricity_unbalance(
        e_phase_rms_v=e_ph_rms_22k,
        eccentricity_fraction=eps_mag_10,
        r_branch_ohm=2.0 * r_ph_hot,
        x_branch_ohm=2.0 * (2.0 * math.pi * (4 * 22000.0 / 60.0)) * l_d_fea,
        parallel_paths=2,
        i_phase_cont_arms=float(el.i_phase_cont_arms),
        num_phases=el.num_phases,
        winding_connection=wc.winding_connection,
    )

    # 4. Upper-bound core_loss_build_factor = 1.50 (vs nominal 1.20)
    bf_nom = float(cfg.stator_steel.core_loss_build_factor)
    bf_hi = 1.50
    bf_ratio = bf_hi / bf_nom
    eta_drop_pct = max(0.0, (mission_820v["eta_motor_weighted"] - mission_820v_bf15["eta_motor_weighted"]) * 100.0)
    p_fe_rated = float(audit_63b["losses_and_bertotti"]["p_fe_rated_w"])
    p_fe_pwm = float(audit_63b["losses_and_bertotti"]["p_fe_pwm_w"])
    ew_ratio = float(cfg.rotor_core_and_shaft.overhang_length_m) / l_stk
    slot_frac = 1.0 - (ew_ratio / (1.0 + ew_ratio))
    ew_frac = 1.0 - slot_frac
    lptn_p = _build_stage6_lptn_params(cfg, cand_json, p_contact_hot_pa=float(cand_json["p_contact_stator_housing_hot_pa"]))
    p_cu_rt = float(audit_63b["losses_and_bertotti"]["p_cu_dc_rated_w"])
    ss_bf15 = solve_lptn_steady_state(
        lptn_p,
        LptnLossInputs(
            p_cu_slot_bottom_ref_w=0.5 * slot_frac * p_cu_rt,
            p_cu_slot_top_ref_w=0.5 * slot_frac * p_cu_rt,
            p_cu_ew_de_ref_w=0.5 * ew_frac * p_cu_rt,
            p_cu_ew_nde_ref_w=0.5 * ew_frac * p_cu_rt,
            t_cu_ref_c=float(wc.max_winding_hotspot_c),
            p_fe_yoke_w=0.45 * (p_fe_rated + p_fe_pwm) * bf_ratio,
            p_fe_teeth_w=0.55 * (p_fe_rated + p_fe_pwm) * bf_ratio,
            p_rotor_sleeve_w=float(audit_63b["pwm_av_eddy"]["p_sleeve_eddy_2d_w"]),
            p_rotor_magnet_w=float(audit_63b["pwm_av_eddy"]["p_mag_eddy_3d_factored_w"]),
            p_rotor_hub_w=8.0,
            p_windage_w=14.0,
            p_bearing_total_w=145.0,
            speed_rpm=7500.0,
        ),
        br_temp_coef_pct_per_k=float(pm.temp_coef_br_pct_per_k),
        t_mag_ref_c=200.0,
    )

    return {
        "br_min_vs_nom": {
            "br_nom_t": br_hot,
            "br_min_t": br_min,
            "rated": s_brm_rt,
            "peak": s_brm_pk,
            "nom_rated": s_nom_rt,
            "nom_peak": s_nom_pk,
            "drop_rated_pct": float(br_drop_rt_pct),
            "drop_peak_pct": float(br_drop_pk_pct),
        },
        "magnet_angle_pm2deg": {
            "plus2_rated": s_p2_rt,
            "minus2_rated": s_m2_rt,
            "plus2_peak": s_p2_pk,
            "minus2_peak": s_m2_pk,
            "max_torque_var_rated_pct": float(ang_var_rt_pct),
            "max_torque_var_peak_pct": float(ang_var_pk_pct),
        },
        "eccentricity_10pct": {
            "g_mech_m": g_mech,
            "eccentricity_10pct_m": e_10pct,
            "eccentricity_eff_mag_fraction": float(eps_mag_10),
            "fea_full360_0pct": ecc_fea_0,
            "fea_full360_p5pct": ecc_fea_p5,
            "fea_full360_10pct": ecc_fea_p10,
            "fea_full360_m10pct": ecc_fea_m10,
            "fea_ump_10pct_fx_n": fx_p10,
            "fea_ump_10pct_fy_n": fy_p10,
            "fea_ump_10pct_mag_n": fea_ump_10_mag,
            "analytical_ump_5pct_n": float(ump_ana_5),
            "analytical_ump_10pct_n": float(ump_ana_10),
            "fea_to_analytical_ratio_10pct": float(fea_to_ana_ratio),
            "fea_to_analytical_band": fea_to_ana_band,
            "fea_vs_analytical_discrepancy_flagged": bool(fea_vs_ana_flagged),
            "fea_vs_analytical_note": fea_vs_ana_note,
            "verification_checks": ecc_verification,
        },
        "parallel_path_unbalance": {
            "unpaired_raw_10pct_7k5rpm": asdict(pp_7k5_10),
            "unpaired_raw_10pct_22krpm": asdict(pp_22k_10),
            "magnetic_gap_eff_22krpm": asdict(pp_22k_eff),
            "emf_unbalance_eff_pct": float(2.0 * eps_mag_10 * 100.0),
            "mitigation_note": "Opposite-pole series pairing (0°+180° in branch 1, 90°+270° in branch 2) cancels 1st-order static eccentricity EMF unbalance.",
        },
        "upper_build_factor": {
            "build_factor_nominal": bf_nom,
            "build_factor_upper": bf_hi,
            "eta_motor_nom": float(mission_820v["eta_motor_weighted"]),
            "eta_motor_bf15": float(mission_820v_bf15["eta_motor_weighted"]),
            "eta_drop_pct_pts": float(eta_drop_pct),
            "lptn_180kw_tw_c": float(ss_bf15.t_winding_hotspot_c),
            "lptn_180kw_tm_c": float(ss_bf15.t_magnet_c),
            "lptn_passed": bool(ss_bf15.passed),
        },
    }


def _render_tolerance_md(payload: dict[str, Any]) -> str:
    w1 = payload["pareto"]
    w2 = payload["efficiency_map"]
    w3 = payload["dfm_tolerance"]
    dfm = payload["dfm_summary"]
    brm = w3["br_min_vs_nom"]
    ang = w3["magnet_angle_pm2deg"]
    ecc = w3["eccentricity_10pct"]
    pp = w3["parallel_path_unbalance"]
    bf = w3["upper_build_factor"]
    kf = w1["knee_direct_fea_confirm"]

    lines = [
        "# Prompt 7.1 — Pareto Sensitivity, Flux-Map Efficiency & DFM Tolerance Audit",
        "",
        f"**Project:** `FE_S13_Rear_MGU_v2` | **Design Decision:** **`{w1['design_decision']}`**",
        "",
        "## 1. Stage-6-Calibrated NSGA-II Pareto Sweep & Knee FEA Confirmation",
        "",
        f"- **Sweep:** `pymoo` NSGA-II (`{w1['evaluations']}` evals, **`{w1['feasible_pareto_count']}`** feasible Pareto points) over `(alpha_p, w_so, split_ratio, d_strand)`.",
        f"- **Baseline (Rank `#3`):** `M_eff = {w1['baseline_surrogate']['m_eff_kg']:.2f} kg`, `η_sys = {w1['baseline_surrogate']['eta_sys_weighted']*100:.2f}%`, `T_w = {w1['baseline_surrogate']['t_w_est_c']:.1f} °C`.",
        f"- **Pareto Knee:** `alpha_p={w1['knee_surrogate']['alpha_p']:.3f}`, `w_so={w1['knee_surrogate']['w_so_m']*1e3:.2f} mm`, `split={w1['knee_surrogate']['split_ratio']:.4f}` (`D_g={w1['knee_surrogate']['d_g_m']*1e3:.2f} mm`), `d_str={w1['knee_surrogate']['strand_diam_m']*1e3:.3f} mm` → `M_eff = {w1['knee_surrogate']['m_eff_kg']:.2f} kg` (`Δ={w1['knee_delta_vs_baseline']['m_eff_kg_saved']:+.2f} kg`), `η_sys = {w1['knee_surrogate']['eta_sys_weighted']*100:.2f}%` (`Δ={w1['knee_delta_vs_baseline']['eta_sys_weighted_gain_pct_pts']:+.2f}%`).",
        f"- **Direct 2D FEA + LPTN Knee Confirmation:** `{kf['mesh_triangles']:,}` tris (`minSICN={kf['min_sicn_global']:.3f}`), `ψ_d={kf['psi_d_noload_wb']:.5f} Wb`, `T_rated={kf['t_rated_arkkio_nm']:.1f} N·m`, `T_peak={kf['t_peak_arkkio_nm']:.1f} N·m`, `(B,H)` pass=`{kf['peak_material_law_audit']['passed']}`, `CASE-04 H_k margin={kf['case04_hk_margin_pct']:+.1f}%`, LPTN `T_w={kf['lptn_tw_c']:.1f} °C` / `T_m={kf['lptn_tm_c']:.1f} °C` (pass=`{kf['lptn_passed']}`).",
        f"- **Plot:** `docs/pareto_front.png`",
        "",
        "## 2. Full-Envelope Efficiency Map Summary",
        "",
        f"- **Feasible Map Points (`docs/efficiency_map_data.csv`):** `{w2['feasible_grid_points']}` | Peak `η_motor = {w2['peak_motor_eta']*100:.2f}%`, Peak `η_system = {w2['peak_system_eta']*100:.2f}%`.",
        f"- **Mission-Weighted @ `V_dc_min = 620 V`:** `all_feasible = {w2['mission_620v']['all_feasible']}`, `η_motor = {w2['mission_620v']['eta_motor_weighted']*100:.2f}%`, `η_system = {w2['mission_620v']['eta_system_weighted']*100:.2f}%`.",
        f"- **Mission-Weighted @ `V_dc_nom = 820 V`:** `all_feasible = {w2['mission_820v']['all_feasible']}`, `η_motor = {w2['mission_820v']['eta_motor_weighted']*100:.2f}%`, `η_system = {w2['mission_820v']['eta_system_weighted']*100:.2f}%`.",
        f"- **Plot:** `docs/efficiency_map.png`",
        "",
        "## 3. DFM Tolerance Stack-Up & Eccentricity Sensitivity",
        "",
        "| Corner / Metric | Measured Result | Notes |",
        "|---|---|---|",
        f"| Magnet `Br_min` (`-3.0%`: `{brm['br_min_t']:.4f} T` vs `{brm['br_nom_t']:.4f} T`) | Rated drop **`{brm['drop_rated_pct']:.2f}%`**, Peak drop **`{brm['drop_peak_pct']:.2f}%`** | Live GetDP sector FEA (5 steps) |",
        f"| Magnet orientation `±2.0°` | Rated `ΔT = {ang['max_torque_var_rated_pct']:.2f}%`, Peak `ΔT = {ang['max_torque_var_peak_pct']:.2f}%` | Ripple rated `+2°/-2°`: `{ang['plus2_rated']['t_rip_pct']:.2f}% / {ang['minus2_rated']['t_rip_pct']:.2f}%` |",
        f"| `+10% g_mech` (`{ecc['eccentricity_10pct_m']*1e3:.3f} mm`) Static Ecc. UMP (Eggshell FEA) | **`Fx={ecc['fea_ump_10pct_fx_n']:+.1f} N`**, `Fy={ecc['fea_ump_10pct_fy_n']:+.2f} N`, `|F|={ecc['fea_ump_10pct_mag_n']:.1f} N` | `0` inverted tris, `min_q={ecc['fea_full360_10pct']['min_airgap_quality']:.3f}`, `(B,H)` err `{ecc['fea_full360_10pct']['material_law_audit']['max_rel_err_pct']:.2e}%` |",
        f"| `+10% g_mech` Analytical UMP Cross-Check | **`{ecc['analytical_ump_10pct_n']:.1f} N`** (`+5%`: `{ecc['analytical_ump_5pct_n']:.1f} N`) | {ecc['fea_vs_analytical_note']} |",
        f"| Parallel-path unbalance (`a = 2`, effective magnetic `ε = {ecc['eccentricity_eff_mag_fraction']*100:.2f}%`) | EMF unbalance **`{pp['emf_unbalance_eff_pct']:.2f}%`**, `I_circ = {pp['magnetic_gap_eff_22krpm']['i_circ_rms_a']:.2f} A_rms` (`{pp['magnetic_gap_eff_22krpm']['circ_to_cont_ratio']*100:.2f}%` of branch `I_cont`) | {pp['mitigation_note']} |",
        f"| Upper-bound `core_loss_build_factor` (`{bf['build_factor_upper']:.2f}` vs `{bf['build_factor_nominal']:.2f}`) | `η_motor` drop **`{bf['eta_drop_pct_pts']:.3f}%` pts** (`{bf['eta_motor_nom']*100:.2f}% → {bf['eta_motor_bf15']*100:.2f}%`) | LPTN `180 kW`: `T_w={bf['lptn_180kw_tw_c']:.1f} °C`, `T_m={bf['lptn_180kw_tm_c']:.1f} °C` (pass=`{bf['lptn_passed']}`) |",
        "",
        "### Full-360° Eggshell UMP Cross-Check (No-Load, 200 °C Rotor, Signed `Fx` / `Fy`)",
        "",
        "| Shift (`µm`) | Rotor Airgap `Fx / Fy` (N) | Moving Band `Fx / Fy` (N) | Stator Airgap `Fx / Fy` (N) | Layer Spread (%) |",
        "| :--- | :---: | :---: | :---: | :---: |",
        *[
            (
                f"| `{label}` (`{ecc[key]['eccentricity_m']*1e6:+.1f}` µm) "
                f"| `{ecc[key]['by_air_layer']['rotor_airgap']['fx_n']:+.2f} / {ecc[key]['by_air_layer']['rotor_airgap']['fy_n']:+.2f}` "
                f"| `{ecc[key]['by_air_layer']['moving_band']['fx_n']:+.2f} / {ecc[key]['by_air_layer']['moving_band']['fy_n']:+.2f}` "
                f"| `{ecc[key]['by_air_layer']['stator_airgap']['fx_n']:+.2f} / {ecc[key]['by_air_layer']['stator_airgap']['fy_n']:+.2f}` "
                f"| `{ecc[key]['layer_fx_spread_pct']:.2f}%` |"
            )
            for label, key in (
                ("0%", "fea_full360_0pct"),
                ("+5%", "fea_full360_p5pct"),
                ("+10%", "fea_full360_10pct"),
                ("-10%", "fea_full360_m10pct"),
            )
        ],
        "",
        f"- **Eggshell Checks:** `all_passed={ecc['verification_checks']['all_passed']}` "
        f"(zero-shift=`{ecc['verification_checks']['zero_shift_ok']}`, "
        f"pull-towards-gap=`{ecc['verification_checks']['pull_towards_narrowed_gap_ok']}`, "
        f"sign-flip=`{ecc['verification_checks']['sign_flip_ok']}`, "
        f"linearity ratio=`{ecc['verification_checks']['small_shift_linearity_ratio']:.3f}`, "
        f"layer spread=`{ecc['verification_checks']['layer_agreement_spread_pct']:.2f}%`).",
        "",
        "### Report-Ready `DfmToleranceSummary` Fields",
        "",
        "```json",
        json.dumps(dfm, indent=2),
        "```",
        "",
        "![Pareto Front](pareto_front.png)",
        "",
        "![Efficiency Map](efficiency_map.png)",
        "",
    ]
    return "\n".join(lines)


def run_prompt_7_1(project_root: Path | str | None = None) -> dict[str, Any]:
    """Execute complete Prompt 7.1 pipeline and write all Stage 7.1 artifacts."""
    t_start = time.perf_counter()
    root = Path(project_root).resolve() if project_root is not None else PROJECT_ROOT
    cfg = load_design_requirements(root / DEFAULT_CONFIG_PATH)
    cand_json = json.loads((root / DEFAULT_CANDIDATE_PATH).read_text(encoding="utf-8"))
    ckpt_63a = json.loads((root / DEFAULT_CHECKPOINT_JSON_PATH).read_text(encoding="utf-8"))
    audit_63b = json.loads((root / DEFAULT_63B_JSON_PATH).read_text(encoding="utf-8"))

    w1 = run_workstream_1_pareto(root, cfg, cand_json, ckpt_63a, audit_63b)
    w2 = run_workstream_2_efficiency_map(root, cfg, cand_json, audit_63b)
    w3 = run_workstream_3_dfm_tolerance(root, cfg, cand_json, ckpt_63a, audit_63b, w2["mission_820v"], w2["mission_820v_bf15"])

    dfm_model = DfmToleranceSummary(
        br_min_torque_drop_pct=round(max(w3["br_min_vs_nom"]["drop_rated_pct"], w3["br_min_vs_nom"]["drop_peak_pct"]), 4),
        magnet_angle_2deg_torque_var_pct=round(max(w3["magnet_angle_pm2deg"]["max_torque_var_rated_pct"], w3["magnet_angle_pm2deg"]["max_torque_var_peak_pct"]), 4),
        eccentricity_10pct_ump_n=round(w3["eccentricity_10pct"]["fea_ump_10pct_mag_n"], 2),
        parallel_path_emf_unbalance_pct=round(w3["parallel_path_unbalance"]["emf_unbalance_eff_pct"], 4),
        upper_build_factor_efficiency_drop_pct=round(w3["upper_build_factor"]["eta_drop_pct_pts"], 4),
        pareto_candidate_count=int(w1["evaluations"]),
        pareto_notes=f"NSGA-II ({w1['feasible_pareto_count']} feasible); decision={w1['design_decision']}",
    )
    payload: dict[str, Any] = {
        "project_name": cfg.project_metadata.project_name,
        "runtime_s": float(time.perf_counter() - t_start),
        "pareto": w1,
        "efficiency_map": w2,
        "dfm_tolerance": w3,
        "dfm_summary": dfm_model.model_dump(),
    }

    json_path = root / DEFAULT_STAGE71_JSON_PATH
    json_path.parent.mkdir(parents=True, exist_ok=True)
    json_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

    md_path = root / DEFAULT_TOLERANCE_MD_PATH
    md_path.write_text(_render_tolerance_md(payload), encoding="utf-8")

    print(f"\n=== PROMPT 7.1 COMPLETE ({payload['runtime_s']:.1f} s) ===")
    print(f"Decision: {w1['design_decision']} | Pareto feasible: {w1['feasible_pareto_count']}/{w1['evaluations']}")
    print(f"Efficiency: η_mot={w2['mission_820v']['eta_motor_weighted']*100:.2f}%, η_sys={w2['mission_820v']['eta_system_weighted']*100:.2f}% (all_feas 620V={w2['mission_620v']['all_feasible']})")
    print(f"DFM summary: {dfm_model.model_dump()}")
    return payload


def main(argv: list[str] | None = None) -> int:
    del argv
    res = run_prompt_7_1()
    ok = bool(
        res["efficiency_map"]["mission_620v"]["all_feasible"]
        and res["efficiency_map"]["mission_820v"]["all_feasible"]
        and res["dfm_tolerance"]["eccentricity_10pct"]["fea_full360_10pct"]["material_law_audit"]["passed"]
        and res["dfm_tolerance"]["eccentricity_10pct"]["verification_checks"]["all_passed"]
        and res["dfm_tolerance"]["upper_build_factor"]["lptn_passed"]
    )
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
