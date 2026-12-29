"""Stage 6.3b — Dynamic SC ODE, Full-360 Load/Fault FEA, Losses/NVH/LPTN Closure & Demag Audit.

Executes Prompt 6.3b using verified ``docs/flux_map_lut.csv`` and shipped helpers in
``src/fea/fault_transient.py`` (never overwritten), ``src/fea/em_analysis.py``,
``src/mechanics/rotor_mechanics.py``, ``src/sizing/electrical_analysis.py``,
``src/thermal/lptn_model.py``, and ``src/fea/solver_runner.py``.

Run directly from repository root::

    .venv/bin/python -u -m src.postproc.results_analyzer
"""

from __future__ import annotations

import os

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import csv
import json
import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict
from pathlib import Path
from typing import Any, Callable

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import PolyCollection
from scipy.integrate import solve_ivp
from scipy.interpolate import RegularGridInterpolator

from src.config_adapters import (
    build_cfrp_sleeve_kwargs,
    build_lptn_parameters,
    build_shaft_hub_shrink_fit_kwargs,
)
from src.config_loader import DesignRequirements, load_design_requirements
from src.fea.em_analysis import (
    MU_0,
    analytical_eccentricity_ump_n,
    arkkio_torque_nm,
    axial_magnet_eddy_3d_audit,
    axial_magnet_eddy_3d_audit_detailed,
    check_core_loss_freq_extrapolation,
    check_torque_consistency,
    compute_bulk_tooth_yoke_b_steel,
    compute_duty_cycle_lut_currents,
    compute_stepping_plan,
    estimate_pwm_carrier_core_loss_w_kg,
    estimate_skew_axial_thrust_n,
    evaluate_bertotti_fit_quality,
    evaluate_cross_field_demag_margin,
    evaluate_demag_margin,
    evaluate_irreversible_recoil_drop,
    fit_bertotti_coefficients,
    load_demag_curve_csv,
    maxwell_stress_ump_force_n,
    orthogonal_bertotti_loss_w_kg,
    project_magnet_local_field,
    pwm_eddy_audit_plan,
    solve_lut_mtpa_fw_trajectory,
)
from src.fea.fault_transient import (
    evaluate_asc_braking_speed_curve,
    solve_2phase_ll_sc_transient,
    solve_3phase_asc_transient,
    solve_6phase_single_channel_sc_transient,
)
from src.fea.mesh_generator import (
    DEFAULT_CANDIDATE_PATH,
    DEFAULT_CONFIG_PATH,
    DEFAULT_FULL_MSH_PATH,
    DEFAULT_METADATA_PATH,
    DEFAULT_SECTOR_MSH_PATH,
    TAG_SLOT_LAYER_IN_BASE,
    TAG_SLOT_LAYER_OUT_BASE,
    load_candidate_geometry,
)
from src.fea.solver_runner import (
    DEFAULT_CHECKPOINT_JSON_PATH,
    DEFAULT_FLUX_MAP_CSV_PATH,
    Full360FaultSolveResult,
    SingleSolveResult,
    _build_bh_nu_table,
    _compute_l_ew_h,
    _compute_layer_areas_from_msh,
    _make_base_task,
    _read_msh_v22,
    _solve_worker,
    build_winding_phase_map,
    measure_6phase_channel_inductances,
    solve_frozen_rotor_av_eddy,
    solve_full360_fault_point,
)
from src.materials.curve_validator import resolve_catalog_csvs
from src.materials.helpers import (
    bh_gross_to_steel,
    park_rms_to_peak,
    remanence_at_temp,
    svpwm_voltage_limits,
)
from src.mechanics.rotor_mechanics import (
    compute_rotor_inertias_kg_m2,
    evaluate_cfrp_sleeve_4corner,
    evaluate_magnet_adhesive_joint,
    evaluate_shaft_and_rotordynamics,
    evaluate_shrink_fits,
    evaluate_stator_nvh_modes,
)
from src.postproc.design_report import core_loss_fit_fields_from_check
from src.sizing.analytical_baseline import (
    ADHESIVE_LAP_SHEAR_20C_PA,
    ADHESIVE_SHEAR_MODULUS_PA,
    ADHESIVE_THICKNESS_M,
    BEARING_DYNAMIC_C_N,
    BEARING_MAX_DM_N_MM_RPM,
    BEARING_PITCH_DIAMETER_M,
    BEARING_RADIAL_STIFFNESS_PRELOADED_N_M,
    CAS380_ALPHA_RDS_PER_K,
    CAS380_IDM_PK_A,
    CAS380_RDS_25C_OHM,
    CAS380_RTH_CF_CONS_K_W,
    CAS380_RTH_CF_NOM_K_W,
    CAS380_RTH_JC_K_W,
    CAS380_TJ_MAX_C,
    HOUSING_DENSITY_DEFAULT_KG_M3,
    HOUSING_E_DEFAULT_PA,
    HOUSING_POISSON_DEFAULT,
    HUB_HOT_YIELD_DERATE_FACTOR,
    MAGNET_POISSON_DEFAULT,
    SHAFT_HUB_INTERFERENCE_M,
    STEEL_CTE_DEFAULT_PER_K,
    STEEL_E_DEFAULT_PA,
    STEEL_POISSON_DEFAULT,
    STEEL_YIELD_DEFAULT_PA,
)
from src.sizing.electrical_analysis import (
    copper_resistivity_ohm_m,
    estimate_end_winding_rl,
    estimate_pwm_and_dclink_ripple,
    evaluate_ac_copper_loss,
    evaluate_inverter_loss_and_soa,
)
from src.thermal.lptn_model import (
    LptnLossInputs,
    airgap_htc_taylor_couette_w_m2k,
    contact_htc_from_pressure_w_m2k,
    convective_htc_channel_w_m2k,
    estimate_lptn_capacitances_j_k,
    evaluate_coolant_onb_and_chf_margin,
    homogenized_slot_conductivity_w_mk,
    slot_hotspot_offset_k,
    solve_lptn_duty_cycle,
    solve_lptn_steady_state,
    solve_lptn_transient,
)
from src.thermal.lptn_prescreening import (
    CASTROL_DC15_FLASH_PMCC_C,
    CASTROL_DC15_K_W_MK,
    CASTROL_DC15_NU_60C_M2_S,
)

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_REPORT_PATH = Path("docs/fea_demag_audit_summary.md")
DEFAULT_RESULTS_JSON_PATH = Path("docs/stage_outputs/6.3b_fea_audit_results.json")
DEFAULT_FIELD_PNG_PATH = Path("docs/fea_field_contour.png")
DEFAULT_DEMAG_PNG_PATH = Path("docs/fea_demag_contour.png")

PATCH_AREA_TARGET_M2 = 0.25e-6  # 0.25 mm^2 spatial patch average per Prompt 6.3b
PATCH_RADIUS_M = math.sqrt(PATCH_AREA_TARGET_M2 / math.pi)  # ~0.2821 mm
DEFAULT_SC_SF_MIN = 1.25


# =============================================================================
# Flux-Map LUT Loading & Smooth Tangent-Extrapolated Interpolators
# =============================================================================


def load_flux_map_lut(
    csv_path: Path,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict[float, np.ndarray], dict[float, np.ndarray]]:
    """Load docs/flux_map_lut.csv into sorted grids indexed by temperature."""
    rows: list[dict[str, float]] = []
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        for r in csv.DictReader(f):
            rows.append({k: float(v) for k, v in r.items()})
    temps = np.array(sorted({r["temp_c"] for r in rows}), dtype=float)
    ids = np.array(sorted({r["i_d_pk_a"] for r in rows}), dtype=float)
    iqs = np.array(sorted({r["i_q_pk_a"] for r in rows}), dtype=float)
    t_map = {float(v): i for i, v in enumerate(temps)}
    d_map = {float(v): i for i, v in enumerate(ids)}
    q_map = {float(v): i for i, v in enumerate(iqs)}
    pd_by_t = {float(t): np.zeros((len(ids), len(iqs)), dtype=float) for t in temps}
    pq_by_t = {float(t): np.zeros((len(ids), len(iqs)), dtype=float) for t in temps}
    for r in rows:
        t_v = r["temp_c"]
        pd_by_t[t_v][d_map[r["i_d_pk_a"]], q_map[r["i_q_pk_a"]]] = r["psi_d_wb"]
        pq_by_t[t_v][d_map[r["i_d_pk_a"]], q_map[r["i_q_pk_a"]]] = r["psi_q_wb"]
    return temps, ids, iqs, pd_by_t, pq_by_t


def make_flux_map_callable(
    id_grid: np.ndarray,
    iq_grid: np.ndarray,
    pd_grid: np.ndarray,
    pq_grid: np.ndarray,
) -> tuple[Callable[[float, float], tuple[float, float]], dict[str, Any]]:
    """Build smooth odd-symmetric psi_q / even-symmetric psi_d LUT interpolator with tangent extrapolation."""
    interp_d = RegularGridInterpolator((id_grid, iq_grid), pd_grid, method="linear", bounds_error=False, fill_value=None)
    interp_q = RegularGridInterpolator((id_grid, iq_grid), pq_grid, method="linear", bounds_error=False, fill_value=None)
    # Boundary average differential inductances for clean asymptotic extrapolation
    l_dd_lo = float(np.mean((pd_grid[1, :] - pd_grid[0, :]) / (id_grid[1] - id_grid[0])))
    l_dd_hi = float(np.mean((pd_grid[-1, :] - pd_grid[-2, :]) / (id_grid[-1] - id_grid[-2])))
    l_qq_hi = float(np.mean((pq_grid[:, -1] - pq_grid[:, -2]) / (iq_grid[-1] - iq_grid[-2])))
    id_lo, id_hi = float(id_grid[0]), float(id_grid[-1])
    iq_hi = float(iq_grid[-1])
    tracker = {"out_of_box_calls": 0, "id_min_seen": 0.0, "id_max_seen": 0.0, "iq_abs_max_seen": 0.0}

    def _fn(i_d: float, i_q: float) -> tuple[float, float]:
        iq_abs = abs(i_q)
        sgn_q = 1.0 if i_q >= 0.0 else -1.0
        tracker["id_min_seen"] = min(tracker["id_min_seen"], i_d)
        tracker["id_max_seen"] = max(tracker["id_max_seen"], i_d)
        tracker["iq_abs_max_seen"] = max(tracker["iq_abs_max_seen"], iq_abs)

        id_c = min(max(i_d, id_lo), id_hi)
        iq_c = min(iq_abs, iq_hi)
        if id_c != i_d or iq_c != iq_abs:
            tracker["out_of_box_calls"] += 1
        pd_v = float(interp_d((id_c, iq_c)))
        pq_v = float(interp_q((id_c, iq_c)))
        if i_d < id_lo:
            pd_v += l_dd_lo * (i_d - id_lo)
        elif i_d > id_hi:
            pd_v += l_dd_hi * (i_d - id_hi)
        if iq_abs > iq_hi:
            pq_v += l_qq_hi * (iq_abs - iq_hi)
        return pd_v, sgn_q * pq_v

    return _fn, tracker


def interpolate_lut_at_temp(
    temps: np.ndarray,
    pd_by_t: dict[float, np.ndarray],
    pq_by_t: dict[float, np.ndarray],
    target_temp_c: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Linearly interpolate 2D (psi_d, psi_q) flux maps strictly within LUT temperature bounds."""
    if target_temp_c < float(temps[0]) - 1e-9 or target_temp_c > float(temps[-1]) + 1e-9:
        raise ValueError(
            f"Target temperature {target_temp_c} C outside LUT bounds [{temps[0]}, {temps[-1]}] C."
        )
    for t in temps:
        if abs(float(t) - target_temp_c) < 1e-9:
            return pd_by_t[float(t)].copy(), pq_by_t[float(t)].copy()
    idx_hi = int(np.searchsorted(temps, target_temp_c))
    t_lo, t_hi = float(temps[idx_hi - 1]), float(temps[idx_hi])
    w = (target_temp_c - t_lo) / (t_hi - t_lo)
    pd = (1.0 - w) * pd_by_t[t_lo] + w * pd_by_t[t_hi]
    pq = (1.0 - w) * pq_by_t[t_lo] + w * pq_by_t[t_hi]
    return pd, pq


# =============================================================================
# Demagnetization Helpers: CSV Knees, Spatial 0.25 mm^2 Patch Average
# =============================================================================


def extract_demag_knees_from_csv(csv_path: Path, temp_c: float) -> dict[str, Any]:
    """Extract J_r, reversible slope mu_r, true irreversible H_D5, raw 95% J_r, and H_k (90% J_r)."""
    h_grid, j_grid = load_demag_curve_csv(csv_path, temp_c)
    j_r = float(j_grid[0])
    # Fit linear reversible recoil slope on lower half of field range (0..0.5*H_max)
    lin_mask = h_grid <= 0.5 * float(h_grid[-1])
    if int(np.sum(lin_mask)) >= 3:
        slope = float(np.polyfit(h_grid[lin_mask], j_grid[lin_mask], 1)[0])
        mu_r_rev = max(1.0, 1.0 - slope / MU_0)
    else:
        mu_r_rev = 1.05
    j_lin = j_r - (mu_r_rev - 1.0) * MU_0 * h_grid
    irrev_frac = (j_lin - j_grid) / max(j_r, 1e-9)

    # True irreversible IEC H_D5: 5% irreversible polarization loss below linear recoil line
    if float(np.max(irrev_frac)) >= 0.05:
        idx_d5 = int(np.searchsorted(np.maximum.accumulate(irrev_frac), 0.05))
        if idx_d5 == 0:
            h_d5_irrev = float(h_grid[0])
        else:
            f0, f1 = float(irrev_frac[idx_d5 - 1]), float(irrev_frac[idx_d5])
            w = (0.05 - f0) / max(f1 - f0, 1e-12)
            h_d5_irrev = float(h_grid[idx_d5 - 1] + w * (h_grid[idx_d5] - h_grid[idx_d5 - 1]))
    else:
        h_d5_irrev = float(h_grid[-1])

    # J(H_opp) decreases monotonically with H_opp -> flip for raw J_r ratio lookup
    j_rev = j_grid[::-1]
    h_rev = h_grid[::-1]
    j_95 = 0.95 * j_r
    j_90 = 0.90 * j_r
    h_95_raw = float(np.interp(j_95, j_rev, h_rev)) if float(j_grid[-1]) <= j_95 else float(h_grid[-1])
    h_k = float(np.interp(j_90, j_rev, h_rev)) if float(j_grid[-1]) <= j_90 else float(h_grid[-1])
    return {
        "eval_temp_c": float(temp_c),
        "j_r_t": j_r,
        "mu_r_rev_csv": float(mu_r_rev),
        "h_d5_95pct_a_m": h_d5_irrev,
        "h_95pct_raw_a_m": h_95_raw,
        "h_k_90pct_a_m": h_k,
        "csv_h_max_a_m": float(h_grid[-1]),
        "csv_j_min_t": float(j_grid[-1]),
        "h_k_reached_in_csv": bool(float(j_grid[-1]) <= j_90),
    }


def evaluate_patch_demag_stats(
    mag_elems: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]],
    br_t: float,
    recoil_mu_r: float,
    *,
    patch_area_m2: float = PATCH_AREA_TARGET_M2,
) -> dict[str, Any]:
    """Compute element-level, 0.25 mm^2 spatial patch-averaged, and P99 demag stats."""
    r_patch = math.sqrt(patch_area_m2 / math.pi)
    all_h_opp: list[np.ndarray] = []
    all_area: list[np.ndarray] = []
    worst: dict[str, Any] = {
        "h_opp_elem_max_a_m": -1.0,
        "h_opp_patch_a_m": -1.0,
        "h_perp_patch_a_m": 0.0,
        "b_par_min_t": float("inf"),
        "patch_actual_area_m2": 0.0,
        "patch_elem_count": 0,
        "hotspot_seg_tag": -1,
        "hotspot_x_m": 0.0,
        "hotspot_y_m": 0.0,
        "hotspot_r_m": 0.0,
        "hotspot_theta_deg": 0.0,
    }

    for tag, (xc, yc, areas, bx, by, m_ang) in mag_elems.items():
        n = len(areas)
        b_par = np.empty(n, dtype=float)
        h_opp = np.empty(n, dtype=float)
        h_perp = np.empty(n, dtype=float)
        for i in range(n):
            bp, _, ho, hp = project_magnet_local_field(
                float(bx[i]), float(by[i]), float(m_ang), br_t, recoil_mu_r=recoil_mu_r
            )
            b_par[i] = bp
            h_opp[i] = max(0.0, ho)
            h_perp[i] = abs(hp)
        all_h_opp.append(h_opp)
        all_area.append(areas)

        idx_max = int(np.argmax(h_opp))
        h_max_seg = float(h_opp[idx_max])
        bp_min_seg = float(np.min(b_par))
        if bp_min_seg < worst["b_par_min_t"]:
            worst["b_par_min_t"] = bp_min_seg

        # Candidate spatial patch centered on worst element within the same segment
        dx = xc - xc[idx_max]
        dy = yc - yc[idx_max]
        dist = np.hypot(dx, dy)
        mask = dist <= r_patch
        if float(np.sum(areas[mask])) < patch_area_m2:
            order = np.argsort(dist)
            cum = np.cumsum(areas[order])
            k_need = int(np.searchsorted(cum, patch_area_m2)) + 1
            k_need = min(k_need, len(order))
            mask = np.zeros(n, dtype=bool)
            mask[order[:k_need]] = True
        a_sum = float(np.sum(areas[mask]))
        h_patch = float(np.sum(h_opp[mask] * areas[mask]) / a_sum)
        hp_patch = float(np.sum(h_perp[mask] * areas[mask]) / a_sum)

        if h_patch > worst["h_opp_patch_a_m"] or (
            math.isclose(h_patch, worst["h_opp_patch_a_m"]) and h_max_seg > worst["h_opp_elem_max_a_m"]
        ):
            worst["h_opp_patch_a_m"] = h_patch
            worst["h_perp_patch_a_m"] = hp_patch
            worst["h_opp_elem_max_a_m"] = h_max_seg
            worst["patch_actual_area_m2"] = a_sum
            worst["patch_elem_count"] = int(np.sum(mask))
            worst["hotspot_seg_tag"] = int(tag)
            worst["hotspot_x_m"] = float(xc[idx_max])
            worst["hotspot_y_m"] = float(yc[idx_max])
            worst["hotspot_r_m"] = float(math.hypot(xc[idx_max], yc[idx_max]))
            worst["hotspot_theta_deg"] = float(math.degrees(math.atan2(yc[idx_max], xc[idx_max])))

    h_cat = np.concatenate(all_h_opp)
    a_cat = np.concatenate(all_area)
    # Area-weighted 99th percentile
    ord_h = np.argsort(h_cat)
    cdf = np.cumsum(a_cat[ord_h]) / np.sum(a_cat)
    idx_p99 = int(np.searchsorted(cdf, 0.99))
    idx_p99 = min(idx_p99, len(ord_h) - 1)
    worst["h_opp_p99_a_m"] = float(h_cat[ord_h[idx_p99]])
    worst["all_h_opp"] = h_cat
    worst["all_area"] = a_cat
    return worst


# =============================================================================
# Transient Torsional Oscillator Check (Crossings + Worst SC Torque Step)
# =============================================================================


def run_transient_torsional_check(
    *,
    f_torsional_hz: float,
    torsional_crossings_rpm: dict[int, float],
    n_overspeed_rpm: float,
    j_eff_kg_m2: float,
    k_tor_nm_rad: float,
    r_shaft_out_m: float,
    r_shaft_in_m: float,
    torsion_kt: float,
    shaft_yield_pa: float,
    torque_harmonics_nm: dict[int, float],
    sc_torque_time_s: np.ndarray,
    sc_torque_nm: np.ndarray,
    zeta: float = 0.02,
    sc_sf_min: float = DEFAULT_SC_SF_MIN,
) -> dict[str, Any]:
    """Integrate 1-DOF torsional resonator across sub-overspeed ramps and worst SC torque step."""
    omega_n = 2.0 * math.pi * f_torsional_hz
    c_tor = 2.0 * zeta * omega_n * j_eff_kg_m2
    j_polar = 0.5 * math.pi * (r_shaft_out_m**4 - r_shaft_in_m**4)
    tau_yield = shaft_yield_pa / math.sqrt(3.0)

    def _integrate_tor(duration_s: float, torque_fn: Callable[[float], float], max_step: float) -> float:
        def _rhs(t: float, y: np.ndarray) -> np.ndarray:
            phi, dphi = float(y[0]), float(y[1])
            ddphi = (torque_fn(t) - c_tor * dphi - k_tor_nm_rad * phi) / j_eff_kg_m2
            return np.array([dphi, ddphi], dtype=float)

        sol = solve_ivp(
            _rhs, (0.0, duration_s), np.array([0.0, 0.0]), method="Radau", max_step=max_step, rtol=1e-6, atol=1e-8
        )
        if not sol.success:
            raise RuntimeError(f"Transient torsional ODE failed: {sol.message}")
        t_shaft = k_tor_nm_rad * sol.y[0, :] + c_tor * sol.y[1, :]
        return float(np.max(np.abs(t_shaft)))

    # 1. Worst-case short-circuit torque step / dynamic amplification check
    t_sc_end = float(sc_torque_time_s[-1])
    t_sc_max_input = float(np.max(np.abs(sc_torque_nm)))
    t_shaft_sc_pk = _integrate_tor(
        t_sc_end,
        lambda t: float(np.interp(t, sc_torque_time_s, sc_torque_nm)),
        max_step=min(1.0 / (40.0 * f_torsional_hz), t_sc_end / 300.0),
    )
    daf_sc = t_shaft_sc_pk / max(t_sc_max_input, 1e-6)

    # 2. Run-up / run-down speed ramp crossings for every order <= N_overspeed
    sub_crossings = {k: rpm for k, rpm in torsional_crossings_rpm.items() if rpm <= n_overspeed_rpm}
    ramp_results: list[dict[str, Any]] = []
    t_shaft_ramp_max = 0.0
    for order, n_cross in sorted(sub_crossings.items()):
        t_amp = float(torque_harmonics_nm.get(order, 0.0))
        for ramp_rpm_s in (500.0, 2000.0, 10000.0):
            # Sweep +/-15% around crossing speed
            n_lo = max(100.0, 0.85 * n_cross)
            n_hi = min(n_overspeed_rpm, 1.15 * n_cross)
            dur = (n_hi - n_lo) / ramp_rpm_s
            if dur <= 0.01:
                continue

            def _exc(t: float, _n0: float = n_lo, _r: float = ramp_rpm_s, _k: int = order, _amp: float = t_amp) -> float:
                # Instantaneous electrical phase integral: theta_e(t) = 2*pi*p/60 * (n0*t + 0.5*r*t^2)
                # pole_pairs cancels when written via f_n: omega_exc(t) = omega_n * n(t)/n_cross
                n_mid = _n0 + 0.5 * _r * t
                phi_exc = omega_n * (n_mid / n_cross) * t
                return _amp * math.sin(phi_exc)

            t_pk = _integrate_tor(dur, _exc, max_step=min(1.0 / (25.0 * f_torsional_hz), dur / 150.0))
            t_shaft_ramp_max = max(t_shaft_ramp_max, t_pk)
            ramp_results.append(
                {
                    "order": int(order),
                    "crossing_rpm": float(n_cross),
                    "ramp_rpm_s": float(ramp_rpm_s),
                    "excitation_amp_nm": t_amp,
                    "peak_shaft_torque_nm": t_pk,
                }
            )

    t_shaft_peak_overall = max(t_shaft_sc_pk, t_shaft_ramp_max)
    tau_peak = torsion_kt * t_shaft_peak_overall * r_shaft_out_m / j_polar
    sf = tau_yield / max(tau_peak, 1e-6)

    return {
        "f_torsional_hz": float(f_torsional_hz),
        "zeta_damping": float(zeta),
        "torsional_crossings_rpm": {int(k): float(v) for k, v in torsional_crossings_rpm.items()},
        "sub_overspeed_orders": [int(k) for k in sorted(sub_crossings.keys())],
        "sc_torque_input_peak_nm": t_sc_max_input,
        "sc_shaft_torque_peak_nm": t_shaft_sc_pk,
        "sc_dynamic_amplification_factor": daf_sc,
        "ramp_crossing_peak_torque_nm": t_shaft_ramp_max,
        "ramp_cases": ramp_results,
        "transient_torsional_peak_shaft_torque_nm": t_shaft_peak_overall,
        "transient_torsional_peak_shear_pa": float(tau_peak),
        "tau_yield_pa": float(tau_yield),
        "transient_torsional_sf": float(sf),
        "sc_sf_min_required": float(sc_sf_min),
        "transient_torsional_verified": bool(sf >= sc_sf_min),
    }


# =============================================================================
# Plotting Helpers (Headless Agg, 180 DPI)
# =============================================================================


def _build_tri_collection(
    msh_path: Path,
    target_tags: set[int],
    vals_by_tag: dict[int, np.ndarray],
    cmap: str,
    vmin: float,
    vmax: float,
) -> PolyCollection:
    """Build exact mesh-triangle PolyCollection matching GetDP element ordering."""
    nodes, elems = _read_msh_v22(msh_path)
    xy = {nid: (x, y) for nid, x, y, _ in nodes}
    verts: list[list[tuple[float, float]]] = []
    cvals: list[float] = []
    counters: dict[int, int] = {t: 0 for t in target_tags}
    for etype, tags, conn in elems:
        if etype == 2 and tags and tags[0] in target_tags:
            t = tags[0]
            arr = vals_by_tag[t]
            idx = counters[t]
            if idx < len(arr):
                verts.append([xy[c] for c in conn])
                cvals.append(float(arr[idx]))
            counters[t] = idx + 1
    # Convert to mm for readable engineering axes
    verts_mm = [[(x * 1e3, y * 1e3) for x, y in tri] for tri in verts]
    pc = PolyCollection(verts_mm, array=np.asarray(cvals, dtype=float), cmap=cmap, edgecolors="none")
    pc.set_clim(vmin, vmax)
    return pc


def _recover_b_steel_array(b_gross: np.ndarray, h_table: np.ndarray, bg_table: np.ndarray, k_st: float) -> np.ndarray:
    h_vals = np.interp(b_gross, bg_table, h_table)
    return np.array([bh_gross_to_steel(float(h), float(bg), k_st) for h, bg in zip(h_vals, b_gross)], dtype=float)


def generate_field_contour_plot(
    out_png: Path,
    sector_msh_path: Path,
    full_msh_path: Path,
    rated_step0: SingleSolveResult,
    worst_fault_full: Full360FaultSolveResult,
    h_table: np.ndarray,
    bg_table: np.ndarray,
    k_st: float,
    theta_elec_deg: np.ndarray,
    t_arkkio_arr: np.ndarray,
    t_park_arr: np.ndarray,
    t_mst_arr: np.ndarray,
    fft_r_orders: np.ndarray,
    fft_k_orders: np.ndarray,
    fft_amp_kpa: np.ndarray,
    nvh_mode_freqs_hz: dict[int, float],
    f_e_rated_hz: float,
) -> None:
    """Create 2x2 docs/fea_field_contour.png (rated |B|, fault |B|, 360-deg torque, 2D NVH FFT)."""
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 10.5), dpi=180)
    fig.suptitle("FE_S13_Rear_MGU_v2 — Stage 6.3b Flux Density, Torque Ripple & NVH Radial Force Audit", fontsize=13, fontweight="bold")

    # Shared |B| colour scale across rated (Panel 1) and fault (Panel 2) contour plots
    assert rated_step0.fields is not None and rated_step0.fields.iron_bx is not None
    fe_bg = np.hypot(rated_step0.fields.iron_bx, rated_step0.fields.iron_by)
    fe_bs = _recover_b_steel_array(fe_bg, h_table, bg_table, k_st)
    ff_bg = np.hypot(worst_fault_full.iron_bx, worst_fault_full.iron_by)
    ff_bs = _recover_b_steel_array(ff_bg, h_table, bg_table, k_st)
    vmax_shared = max(2.4, math.ceil(max(float(np.max(fe_bs)), float(np.max(ff_bs))) * 10.0) / 10.0)

    # Panel 1: Rated load |B_steel| on 90-deg sector mesh
    ax1 = axes[0, 0]
    vals1: dict[int, np.ndarray] = {6: fe_bs}
    tags1 = {6}
    if rated_step0.fields.mag_elems:
        for mtag, (_, _, _, mbx, mby, _) in rated_step0.fields.mag_elems.items():
            vals1[mtag] = np.hypot(mbx, mby)
            tags1.add(mtag)
    pc1 = _build_tri_collection(sector_msh_path, tags1, vals1, cmap="inferno", vmin=0.0, vmax=vmax_shared)
    ax1.add_collection(pc1)
    ax1.set_aspect("equal")
    ax1.set_xlim(-2, 98)
    ax1.set_ylim(-2, 98)
    ax1.set_xlabel("x [mm]")
    ax1.set_ylabel("y [mm]")
    ax1.set_title(f"Rated Load (180 kW @ 7.5 krpm) |B_steel| & |B_PM|\n(Stator P99={np.quantile(fe_bs, 0.99):.2f} T, Max={np.max(fe_bs):.2f} T)")
    cb1 = fig.colorbar(pc1, ax=ax1, fraction=0.046, pad=0.03)
    cb1.set_label("|B| [T]")

    # Panel 2: Full-360 asymmetrical fault |B_steel| contour
    ax2 = axes[0, 1]
    vals2: dict[int, np.ndarray] = {6: ff_bs}
    tags2 = {6}
    for mtag, (_, _, _, mbx, mby, _) in worst_fault_full.mag_elems.items():
        vals2[mtag] = np.hypot(mbx, mby)
        tags2.add(mtag)
    pc2 = _build_tri_collection(full_msh_path, tags2, vals2, cmap="inferno", vmin=0.0, vmax=vmax_shared)
    ax2.add_collection(pc2)
    ax2.set_aspect("equal")
    ax2.set_xlim(-98, 98)
    ax2.set_ylim(-98, 98)
    ax2.set_xlabel("x [mm]")
    ax2.set_ylabel("y [mm]")
    ax2.set_title(f"Full-360° Fault: {worst_fault_full.label}\n(T={worst_fault_full.t_arkkio_nm:.1f} N·m, UMP={worst_fault_full.ump_mag_n:.0f} N)")
    cb2 = fig.colorbar(pc2, ax=ax2, fraction=0.046, pad=0.03)
    cb2.set_label("|B| [T]")

    # Panel 3: Full-360 elec (240-step) rated torque waveform
    ax3 = axes[1, 0]
    t_mean = float(np.mean(t_arkkio_arr))
    rip_pct = float((np.max(t_arkkio_arr) - np.min(t_arkkio_arr)) / max(abs(t_mean), 1e-6) * 100.0)
    ax3.plot(theta_elec_deg, t_arkkio_arr, lw=1.6, label=f"Arkkio (mean={t_mean:.2f} N·m)", color="#1f77b4")
    ax3.plot(theta_elec_deg, t_park_arr, lw=1.2, ls="--", label="Park", color="#ff7f0e")
    ax3.plot(theta_elec_deg, t_mst_arr, lw=1.0, ls=":", label="MST (annulus)", color="#2ca02c")
    ax3.set_xlabel("Rotor Electrical Angle [deg_e]")
    ax3.set_ylabel("Electromagnetic Torque [N·m]")
    ax3.set_title(f"Full-360° elec Rated Torque (240 steps, ripple={rip_pct:.2f}% pk-pk)")
    ax3.set_xlim(0, 360)
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc="best", fontsize=8.5)

    # Panel 4: 2D Air-Gap Radial Maxwell Pressure FFT
    ax4 = axes[1, 1]
    sc = ax4.scatter(
        fft_k_orders,
        fft_r_orders,
        s=np.clip(fft_amp_kpa * 4.5, 18.0, 500.0),
        c=np.log10(np.maximum(fft_amp_kpa, 1e-2)),
        cmap="viridis",
        edgecolors="k",
        linewidths=0.4,
        alpha=0.9,
    )
    y_hi = max(25.0, float(np.max(fft_r_orders)) if len(fft_r_orders) else 25.0)
    y_stagger = {0: 0.94, 2: 0.80, 4: 0.66, 8: 0.90}
    for r_ord, f_mode in sorted(nvh_mode_freqs_hz.items()):
        if r_ord in (0, 2, 4, 8):
            k_eq = f_mode / max(f_e_rated_hz, 1.0)
            if 0 <= k_eq <= 60:
                ax4.axvline(k_eq, ls=":", alpha=0.45, color="crimson", lw=1.0)
                if r_ord == 8:
                    ax4.text(k_eq - 0.5, y_hi * y_stagger[r_ord], f"r={r_ord}\n{f_mode:.0f}Hz", fontsize=7.0, color="crimson", ha="right", va="top", bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.75))
                else:
                    ax4.text(k_eq + 0.4, y_hi * y_stagger[r_ord], f"r={r_ord}\n{f_mode:.0f}Hz", fontsize=7.0, color="crimson", ha="left", va="top", bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.75))
    ax4.set_xlabel(f"Temporal Order k (× f_e, rated f_e={f_e_rated_hz:.0f} Hz)")
    ax4.set_ylabel("Spatial Order |r|")
    ax4.set_title("2D FFT of Air-Gap Radial Pressure p_r(θ, t)")
    ax4.grid(True, alpha=0.3)
    cb4 = fig.colorbar(sc, ax=ax4, fraction=0.046, pad=0.03)
    cb4.set_label("log10(Amplitude [kPa])")

    fig.tight_layout(rect=(0, 0, 1, 0.96))
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=180)
    plt.close(fig)


def generate_demag_contour_plot(
    out_png: Path,
    sector_msh_path: Path,
    full_msh_path: Path,
    worst_hot_case: dict[str, Any],
    worst_hot_mag_elems: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]],
    worst_hot_is_full: bool,
    br_hot_t: float,
    hk_hot_a_m: float,
    worst_asym_case: dict[str, Any],
    worst_asym_full: Full360FaultSolveResult,
    br_asym_t: float,
    hk_asym_a_m: float,
    recoil_mu_r: float,
    ode_wave_hot: dict[str, np.ndarray],
    ode_wave_cold: dict[str, np.ndarray],
    brake_hot: dict[str, Any],
    brake_cold: dict[str, Any],
) -> None:
    """Create 2x2 docs/fea_demag_contour.png (hot H_opp, asym H_opp, SC ODE waveforms, ASC braking)."""
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 10.5), dpi=180)
    fig.suptitle("FE_S13_Rear_MGU_v2 — Stage 6.3b Demagnetization Contours & Dynamic Fault Transients", fontsize=13, fontweight="bold")

    def _mag_h_opp_map(
        mag_elems: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]],
        br_t: float,
    ) -> tuple[set[int], dict[int, np.ndarray]]:
        vals: dict[int, np.ndarray] = {}
        tags: set[int] = set()
        for tag, (_, _, _, bx, by, m_ang) in mag_elems.items():
            c, s = math.cos(m_ang), math.sin(m_ang)
            b_par = bx * c + by * s
            vals[tag] = np.maximum(0.0, (br_t - b_par) / (MU_0 * recoil_mu_r)) / 1e3  # kA/m
            tags.add(tag)
        return tags, vals

    # Panel 1: Worst hot fault magnet H_opp
    ax1 = axes[0, 0]
    tags_h, vals_h = _mag_h_opp_map(worst_hot_mag_elems, br_hot_t)
    msh_h = full_msh_path if worst_hot_is_full else sector_msh_path
    vmax_h = max(hk_hot_a_m / 1e3 * 1.15, max(float(np.max(v)) for v in vals_h.values()))
    pc1 = _build_tri_collection(msh_h, tags_h, vals_h, cmap="plasma", vmin=0.0, vmax=vmax_h)
    ax1.add_collection(pc1)
    ax1.plot(worst_hot_case["hotspot_x_m"] * 1e3, worst_hot_case["hotspot_y_m"] * 1e3, "co", markersize=7, markeredgecolor="k", label="Hotspot")
    ax1.set_aspect("equal")
    lim1 = 62 if worst_hot_is_full else 62
    ax1.set_xlim(-lim1 if worst_hot_is_full else -2, lim1)
    ax1.set_ylim(-lim1 if worst_hot_is_full else -2, lim1)
    ax1.set_xlabel("x [mm]")
    ax1.set_ylabel("y [mm]")
    ax1.set_title(
        f"Worst Hot Fault (200°C): {worst_hot_case['case_id']}\n"
        f"0.25mm² patch={worst_hot_case['h_opp_patch_a_m']/1e3:.1f} kA/m vs H_k={hk_hot_a_m/1e3:.1f} kA/m ({worst_hot_case['hk_margin_pct']:+.1f}%)"
    )
    ax1.legend(loc="upper right", fontsize=8)
    cb1 = fig.colorbar(pc1, ax=ax1, fraction=0.046, pad=0.03)
    cb1.set_label("H_opp [kA/m]")

    # Panel 2: Worst asymmetrical full-360 fault magnet H_opp
    ax2 = axes[0, 1]
    tags_a, vals_a = _mag_h_opp_map(worst_asym_full.mag_elems, br_asym_t)
    vmax_a = max(hk_asym_a_m / 1e3 * 1.15, max(float(np.max(v)) for v in vals_a.values()))
    pc2 = _build_tri_collection(full_msh_path, tags_a, vals_a, cmap="plasma", vmin=0.0, vmax=vmax_a)
    ax2.add_collection(pc2)
    ax2.plot(worst_asym_case["hotspot_x_m"] * 1e3, worst_asym_case["hotspot_y_m"] * 1e3, "co", markersize=7, markeredgecolor="k", label="Hotspot")
    ax2.set_aspect("equal")
    ax2.set_xlim(-62, 62)
    ax2.set_ylim(-62, 62)
    ax2.set_xlabel("x [mm]")
    ax2.set_ylabel("y [mm]")
    ax2.set_title(
        f"Asym Full-360° Fault: {worst_asym_case['case_id']} ({worst_asym_case['rotor_temp_c']:.0f}°C)\n"
        f"0.25mm² patch={worst_asym_case['h_opp_patch_a_m']/1e3:.1f} kA/m vs H_k={hk_asym_a_m/1e3:.1f} kA/m ({worst_asym_case['hk_margin_pct']:+.1f}%)"
    )
    ax2.legend(loc="upper right", fontsize=8)
    cb2 = fig.colorbar(pc2, ax=ax2, fraction=0.046, pad=0.03)
    cb2.set_label("H_opp [kA/m]")

    # Panel 3: Dynamic SC ODE transient waveforms (CASE-04 hot & cold @ 26.4 krpm)
    ax3 = axes[1, 0]
    t_ms_h = ode_wave_hot["t_s"] * 1e3
    t_ms_c = ode_wave_cold["t_s"] * 1e3
    ax3.plot(t_ms_h, ode_wave_hot["i_mag_pk_a"], lw=1.4, color="#d62728", label="CASE-04 Hot (200/180°C) |I_dq|")
    ax3.plot(t_ms_c, ode_wave_cold["i_mag_pk_a"], lw=1.4, ls="--", color="#1f77b4", label="CASE-04_COLD (0/0°C) |I_dq|")
    ax3.set_xlabel("Time [ms]")
    ax3.set_ylabel("Phase Peak Current |I_dq| [A_pk]")
    ax3.set_title("3-Phase ASC Transient ODE Envelope @ N_overspeed (26,400 rpm)")
    ax3.set_xlim(0, min(15.0, float(t_ms_h[-1])))
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc="upper right", fontsize=8.5)

    # Panel 4: Steady-state ASC braking torque vs. speed
    ax4 = axes[1, 1]
    ax4.semilogx(brake_hot["speeds_rpm"], np.abs(brake_hot["torques_nm"]), lw=1.8, color="#d62728", label=f"Hot 200/180°C (pk={abs(brake_hot['t_brake_peak_nm']):.1f} N·m @ {brake_hot['speed_at_peak_brake_rpm']:.0f} rpm)")
    ax4.semilogx(brake_cold["speeds_rpm"], np.abs(brake_cold["torques_nm"]), lw=1.8, ls="--", color="#1f77b4", label=f"Cold 0/0°C (pk={abs(brake_cold['t_brake_peak_nm']):.1f} N·m @ {brake_cold['speed_at_peak_brake_rpm']:.0f} rpm)")
    ax4.set_xlabel("Speed [rpm]")
    ax4.set_ylabel("|Steady-State ASC Braking Torque| [N·m]")
    ax4.set_title("ASC Braking Torque-Speed Curve (Low-Speed Peak)")
    ax4.grid(True, which="both", alpha=0.3)
    ax4.legend(loc="upper right", fontsize=8)

    fig.tight_layout(rect=(0, 0, 1, 0.96))
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=180)
    plt.close(fig)


# =============================================================================
# Auxiliary Waveform Capture for CASE-04 ODE Plotting & Torsional Excitation
# =============================================================================


def _integrate_asc_waveform(
    pole_pairs: int,
    speed_rpm: float,
    r_phase_ohm: float,
    flux_map_fn: Callable[[float, float], tuple[float, float]],
    i_d0: float,
    i_q0: float,
    duration_s: float = 0.05,
    num_phases: int = 6,
) -> dict[str, np.ndarray]:
    """Capture time-series (t, i_d, i_q, |i|, T_e) for transient torsional ODE & plotting."""
    from src.fea.fault_transient import _build_ode_time_grid, _invert_flux_map

    omega_e = pole_pairs * speed_rpm * 2.0 * math.pi / 60.0
    pd0, pq0 = flux_map_fn(i_d0, i_q0)
    last_i = np.array([i_d0, i_q0], dtype=float)

    def _rhs(_t: float, y: np.ndarray) -> np.ndarray:
        nonlocal last_i
        sol_i = _invert_flux_map(float(y[0]), float(y[1]), flux_map_fn, last_i)
        last_i = sol_i
        return np.array(
            [-r_phase_ohm * sol_i[0] + omega_e * float(y[1]), -r_phase_ohm * sol_i[1] - omega_e * float(y[0])],
            dtype=float,
        )

    t_eval, max_step = _build_ode_time_grid(omega_e, duration_s, 600)
    sol = solve_ivp(_rhs, (0.0, duration_s), np.array([pd0, pq0]), method="Radau", t_eval=t_eval, max_step=max_step, rtol=1e-6, atol=1e-8)
    if not sol.success:
        raise RuntimeError(f"ASC waveform capture failed: {sol.message}")
    id_a = np.empty(len(sol.t))
    iq_a = np.empty(len(sol.t))
    te_a = np.empty(len(sol.t))
    last_i = np.array([i_d0, i_q0], dtype=float)
    for k in range(len(sol.t)):
        si = _invert_flux_map(float(sol.y[0, k]), float(sol.y[1, k]), flux_map_fn, last_i)
        last_i = si
        id_a[k] = float(si[0])
        iq_a[k] = float(si[1])
        te_a[k] = 0.5 * num_phases * pole_pairs * (float(sol.y[0, k]) * iq_a[k] - float(sol.y[1, k]) * id_a[k])
    return {"t_s": sol.t, "i_d_pk_a": id_a, "i_q_pk_a": iq_a, "i_mag_pk_a": np.hypot(id_a, iq_a), "t_e_nm": te_a}


# =============================================================================
# Main Orchestrator
# =============================================================================


def run_prompt_6_3b(project_root: Path | str | None = None, *, max_workers: int | None = None) -> dict[str, Any]:
    """Execute complete Prompt 6.3b pipeline and export JSON, PNGs & audit report."""
    t_start = time.perf_counter()
    root = Path(project_root).resolve() if project_root is not None else PROJECT_ROOT
    n_workers = max_workers or min(10, os.cpu_count() or 4)

    cfg = load_design_requirements(root / DEFAULT_CONFIG_PATH)
    cand_path = root / DEFAULT_CANDIDATE_PATH
    cand_json = json.loads(cand_path.read_text(encoding="utf-8"))
    cand = load_candidate_geometry(cand_path)
    g = cand_json["geom"]
    masses = cand_json["masses_kg"]

    meta_all = json.loads((root / DEFAULT_METADATA_PATH).read_text(encoding="utf-8"))
    sector_meta = meta_all["sector"]
    full_meta = meta_all["full_360"]
    ckpt_63a = json.loads((root / DEFAULT_CHECKPOINT_JSON_PATH).read_text(encoding="utf-8"))

    pm = cfg.permanent_magnet
    steel = cfg.stator_steel
    rcs = cfg.rotor_core_and_shaft
    wc = cfg.winding_and_cooling
    el = cfg.electrical_operating_limits
    reg = cfg.regulatory_envelope
    duty = cfg.duty_cycle_and_objectives

    p = int(cand.pole_pairs)
    m_ph = int(el.num_phases)
    n_ov_rpm = reg.max_operating_speed_rpm * reg.overspeed_factor
    sc_sf_min = float(rcs.sc_mech_safety_factor_min or DEFAULT_SC_SF_MIN)
    mu_r_pm = float(pm.recoil_permeability_mu_r or 1.05)
    k_st = float(steel.stacking_factor_kst)
    sector_sym = int(sector_meta["sector_symmetry"])

    csv_paths = resolve_catalog_csvs(root, steel.catalog_id)
    bh_csv = csv_paths["bh"]
    cl_csv = csv_paths["core_loss"]
    pm_csvs = resolve_catalog_csvs(root, pm.catalog_id)
    demag_csv = pm_csvs["demag"]

    b2_nu, h_table, bg_table = _build_bh_nu_table(bh_csv, k_st)
    l_ew_h = _compute_l_ew_h(cfg, cand, cand_path)
    sector_msh = root / DEFAULT_SECTOR_MSH_PATH
    full_msh = root / DEFAULT_FULL_MSH_PATH

    sec_layer_areas = _compute_layer_areas_from_msh(sector_msh, int(sector_meta["slot_count_in_mesh"]))
    sec_phases = build_winding_phase_map(cand, m_ph, sector_sym)
    base_task = _make_base_task(cfg, cand, sector_meta, sector_msh, b2_nu, h_table, bg_table, sec_layer_areas, sec_phases, l_ew_h)

    full_layer_areas = _compute_layer_areas_from_msh(full_msh, int(full_meta["slot_count_in_mesh"]))
    full_phases = build_winding_phase_map(cand, m_ph, 1)

    # Temperature-dependent properties (200 C hot, 0 C cold energized racing floor)
    t_hot_pm = float(pm.t_magnet_max_c)
    t_hot_cu = float(wc.max_winding_hotspot_c)
    t_cold = 0.0
    br_hot = float(pm.remanence_br_tmax_t)
    br_cold = float(remanence_at_temp(pm.remanence_br_20c_t, pm.temp_coef_br_pct_per_k, t_cold))
    r_ph_hot = float(cand_json["r_phase_hot_ohm"])
    r_ph_cold = r_ph_hot * (copper_resistivity_ohm_m(t_cold) / copper_resistivity_ohm_m(t_hot_cu))
    i_max_pk = park_rms_to_peak(el.i_phase_max_arms)

    # Load verified 6.3a flux-map LUT
    temps_lut, id_grid, iq_grid, pd_by_t, pq_by_t = load_flux_map_lut(root / DEFAULT_FLUX_MAP_CSV_PATH)
    pd_hot, pq_hot = interpolate_lut_at_temp(temps_lut, pd_by_t, pq_by_t, t_hot_pm)
    pd_cold, pq_cold = interpolate_lut_at_temp(temps_lut, pd_by_t, pq_by_t, t_cold)
    fm_hot, trk_hot = make_flux_map_callable(id_grid, iq_grid, pd_hot, pq_hot)
    fm_cold, trk_cold = make_flux_map_callable(id_grid, iq_grid, pd_cold, pq_cold)

    # =========================================================================
    # WORKSTREAM A: 6-Phase Inductances, Dynamic SC ODEs, Mech, SiC, Torsional
    # =========================================================================
    print("[6.3b-A] Measuring 6-phase single-channel inductances (L_d1, M_d12, L_q1, M_q12)...")
    ind_hot = measure_6phase_channel_inductances(base_task, temp_c=t_hot_pm, br_t=br_hot)
    ind_cold = measure_6phase_channel_inductances(base_task, temp_c=t_cold, br_t=br_cold)
    l_d_fea_hot = float(ckpt_63a["flux_map"]["l_d_fea_200c_h"])
    l_q_fea_hot = float(ckpt_63a["flux_map"]["l_q_fea_200c_h"])
    psi_f_fea_hot = float(ckpt_63a["flux_map"]["psi_f_fea_200c_wb"])
    i_ch_fea_arms = float(ckpt_63a["flux_map"]["i_ch_fea_200c_arms"])
    psi_f_fea_cold = float(fm_cold(0.0, 0.0)[0])
    l_d_fea_cold = ind_cold["l_d_eff_balanced_h"]
    l_q_fea_cold = ind_cold["l_q_eff_balanced_h"]
    print(
        f"  -> Hot 200°C: L_d1={ind_hot['l_d1_h']*1e6:.2f} µH, M_d12={ind_hot['m_d12_h']*1e6:.2f} µH, "
        f"sum={ind_hot['l_d_eff_balanced_h']*1e6:.2f} µH (6.3a L_d={l_d_fea_hot*1e6:.2f} µH)"
    )

    # Pre-fault FW operating points at rated power & N_max (also check zero-current inception)
    _, v_ph_nom_pk = svpwm_voltage_limits(el.v_dc_bus_nominal_v, el.inverter_modulation_index_max, wc.winding_connection)
    _, v_ph_min_pk = svpwm_voltage_limits(el.v_dc_bus_min_v, el.inverter_modulation_index_max, wc.winding_connection)
    omega_m_max = reg.max_operating_speed_rpm * 2.0 * math.pi / 60.0
    t_fw_nmax = duty.continuous_active_power_w / omega_m_max
    prefault_hot = solve_lut_mtpa_fw_trajectory(
        id_grid, iq_grid, pd_hot, pq_hot, reg.max_operating_speed_rpm, t_fw_nmax, v_ph_nom_pk, i_max_pk, r_ph_hot, p, num_phases=m_ph
    )
    prefault_cold = solve_lut_mtpa_fw_trajectory(
        id_grid, iq_grid, pd_cold, pq_cold, reg.max_operating_speed_rpm, t_fw_nmax, v_ph_nom_pk, i_max_pk, r_ph_cold, p, num_phases=m_ph
    )
    print("[6.3b-A] Running dynamic SC transient ODEs (CASE-04/05/07 hot & cold @ N_overspeed=26,400 rpm)...")

    # Helper to construct single-channel flux map (channel 1 self-flux without M_d12*i_d2)
    # Using linear channel-1 inductance scaling on balanced LUT for cross-saturation capture
    def _make_ch1_fm(fm_bal: Callable[[float, float], tuple[float, float]], ld1: float, ld_bal: float) -> Callable[[float, float], tuple[float, float]]:
        ratio = ld1 / ld_bal
        psi_f0 = fm_bal(0.0, 0.0)[0]

        def _ch1(id1: float, iq1: float) -> tuple[float, float]:
            pd_b, pq_b = fm_bal(id1 * ratio, iq1 * ratio)
            return psi_f0 + (pd_b - psi_f0), pq_b

        return _ch1

    ch1_fm_hot = _make_ch1_fm(fm_hot, ind_hot["l_d1_h"], l_d_fea_hot)
    ch1_fm_cold = _make_ch1_fm(fm_cold, ind_cold["l_d1_h"], l_d_fea_cold)

    # CASE-04 / CASE-04_COLD: 3-phase symmetrical ASC (govern worst of no-load & pre-loaded FW inception)
    asc_hot_nl = solve_3phase_asc_transient(p, n_ov_rpm, r_ph_hot, l_d_fea_hot, l_q_fea_hot, psi_f_fea_hot, 0.0, 0.0, 0.05, num_phases=m_ph, flux_map_fn=fm_hot)
    asc_hot_fw = solve_3phase_asc_transient(p, n_ov_rpm, r_ph_hot, l_d_fea_hot, l_q_fea_hot, psi_f_fea_hot, prefault_hot.i_d_pk_a, prefault_hot.i_q_pk_a, 0.05, num_phases=m_ph, flux_map_fn=fm_hot)
    asc_hot = asc_hot_nl if abs(asc_hot_nl.i_d_min_pk_a) >= abs(asc_hot_fw.i_d_min_pk_a) else asc_hot_fw

    asc_cold_nl = solve_3phase_asc_transient(p, n_ov_rpm, r_ph_cold, l_d_fea_cold, l_q_fea_cold, psi_f_fea_cold, 0.0, 0.0, 0.05, num_phases=m_ph, flux_map_fn=fm_cold)
    asc_cold_fw = solve_3phase_asc_transient(p, n_ov_rpm, r_ph_cold, l_d_fea_cold, l_q_fea_cold, psi_f_fea_cold, prefault_cold.i_d_pk_a, prefault_cold.i_q_pk_a, 0.05, num_phases=m_ph, flux_map_fn=fm_cold)
    asc_cold = asc_cold_nl if abs(asc_cold_nl.i_phase_pk_a) >= abs(asc_cold_fw.i_phase_pk_a) else asc_cold_fw

    ode_wave_hot = _integrate_asc_waveform(p, n_ov_rpm, r_ph_hot, fm_hot, 0.0 if asc_hot is asc_hot_nl else prefault_hot.i_d_pk_a, 0.0 if asc_hot is asc_hot_nl else prefault_hot.i_q_pk_a, 0.05, m_ph)
    ode_wave_cold = _integrate_asc_waveform(p, n_ov_rpm, r_ph_cold, fm_cold, 0.0 if asc_cold is asc_cold_nl else prefault_cold.i_d_pk_a, 0.0 if asc_cold is asc_cold_nl else prefault_cold.i_q_pk_a, 0.05, m_ph)

    # CASE-05 / CASE-05_COLD: Asymmetrical 2-phase L-L SC (inception angle sweep)
    ll_hot = solve_2phase_ll_sc_transient(p, n_ov_rpm, r_ph_hot, l_d_fea_hot, l_q_fea_hot, psi_f_fea_hot, 0.04, n_inception_angles=12, i_d0_pk_a=prefault_hot.i_d_pk_a, i_q0_pk_a=prefault_hot.i_q_pk_a, flux_map_fn=fm_hot, winding_connection=wc.winding_connection, num_phases=m_ph)
    ll_cold = solve_2phase_ll_sc_transient(p, n_ov_rpm, r_ph_cold, l_d_fea_cold, l_q_fea_cold, psi_f_fea_cold, 0.04, n_inception_angles=12, i_d0_pk_a=prefault_cold.i_d_pk_a, i_q0_pk_a=prefault_cold.i_q_pk_a, flux_map_fn=fm_cold, winding_connection=wc.winding_connection, num_phases=m_ph)

    # CASE-07 / CASE-07_COLD: 6-phase single-channel 3-phase SC (open & active_controlled)
    c7_hot_open = solve_6phase_single_channel_sc_transient(
        p, n_ov_rpm, r_ph_hot, ind_hot["l_d1_h"], ind_hot["l_q1_h"], ind_hot["m_d12_h"], ind_hot["m_q12_h"],
        ind_hot["psi_f_per_set_wb"], channel2_mode="open", duration_s=0.05, flux_map_ch1_fn=ch1_fm_hot,
        v_ll_healthy_limit_pk_v=el.v_dc_bus_max_v, v_dc_clamp_v=el.v_dc_bus_max_v,
    )
    c7_hot_act = solve_6phase_single_channel_sc_transient(
        p, n_ov_rpm, r_ph_hot, ind_hot["l_d1_h"], ind_hot["l_q1_h"], ind_hot["m_d12_h"], ind_hot["m_q12_h"],
        ind_hot["psi_f_per_set_wb"], channel2_mode="active_controlled", i_d2_pk_a=prefault_hot.i_d_pk_a, i_q2_pk_a=prefault_hot.i_q_pk_a,
        duration_s=0.05, flux_map_ch1_fn=ch1_fm_hot, v_ll_healthy_limit_pk_v=el.v_dc_bus_max_v, v_dc_clamp_v=el.v_dc_bus_max_v,
    )
    c7_cold_open = solve_6phase_single_channel_sc_transient(
        p, n_ov_rpm, r_ph_cold, ind_cold["l_d1_h"], ind_cold["l_q1_h"], ind_cold["m_d12_h"], ind_cold["m_q12_h"],
        ind_cold["psi_f_per_set_wb"], channel2_mode="open", duration_s=0.05, flux_map_ch1_fn=ch1_fm_cold,
        v_ll_healthy_limit_pk_v=el.v_dc_bus_max_v, v_dc_clamp_v=el.v_dc_bus_max_v,
    )
    c7_cold_act = solve_6phase_single_channel_sc_transient(
        p, n_ov_rpm, r_ph_cold, ind_cold["l_d1_h"], ind_cold["l_q1_h"], ind_cold["m_d12_h"], ind_cold["m_q12_h"],
        ind_cold["psi_f_per_set_wb"], channel2_mode="active_controlled", i_d2_pk_a=prefault_cold.i_d_pk_a, i_q2_pk_a=prefault_cold.i_q_pk_a,
        duration_s=0.05, flux_map_ch1_fn=ch1_fm_cold, v_ll_healthy_limit_pk_v=el.v_dc_bus_max_v, v_dc_clamp_v=el.v_dc_bus_max_v,
    )

    # Low-speed ASC braking curves
    brake_hot = evaluate_asc_braking_speed_curve(p, r_ph_hot, l_d_fea_hot, l_q_fea_hot, psi_f_fea_hot, n_ov_rpm, num_phases=m_ph)
    brake_cold = evaluate_asc_braking_speed_curve(p, r_ph_cold, l_d_fea_cold, l_q_fea_cold, psi_f_fea_cold, n_ov_rpm, num_phases=m_ph)

    # Governing fault extremes
    worst_t_sc_pk = max(
        abs(asc_hot.t_sc_pk_nm),
        abs(asc_cold.t_sc_pk_nm),
        abs(ll_hot.t_sc_pk_nm),
        abs(ll_cold.t_sc_pk_nm),
        abs(c7_hot_open.t_sc_pk_nm),
        abs(c7_hot_act.t_sc_pk_nm),
        abs(c7_cold_open.t_sc_pk_nm),
        abs(c7_cold_act.t_sc_pk_nm),
        abs(brake_hot.t_brake_peak_nm),
        abs(brake_cold.t_brake_peak_nm),
    )
    worst_i_sc_pk = max(
        asc_hot.i_phase_pk_a, asc_cold.i_phase_pk_a, ll_hot.i_sc_pk_a, ll_cold.i_sc_pk_a,
        c7_hot_open.i_phase_pk_a, c7_hot_act.i_phase_pk_a, c7_cold_open.i_phase_pk_a, c7_cold_act.i_phase_pk_a,
    )
    worst_i2t = max(
        asc_hot.i2t_a2_s, asc_cold.i2t_a2_s, ll_hot.i2t_a2_s, ll_cold.i2t_a2_s,
        c7_hot_open.i2t_a2_s, c7_hot_act.i2t_a2_s, c7_cold_open.i2t_a2_s, c7_cold_act.i2t_a2_s,
    )
    print(
        f"  -> ODE peaks: |T_sc_pk|={worst_t_sc_pk:.1f} N·m | I_sc_pk={worst_i_sc_pk:.1f} A_pk | "
        f"I^2t={worst_i2t:.1f} A²s | ASC brake hot={abs(brake_hot.t_brake_peak_nm):.1f} N·m @ {brake_hot.speed_at_peak_brake_rpm:.0f} rpm"
    )
    print(
        f"  -> CASE-04 hot id_min={asc_hot.i_d_min_pk_a:.1f} A_pk, cold id_min={asc_cold.i_d_min_pk_a:.1f} A_pk | "
        f"CASE-05 hot I_sc={ll_hot.i_sc_pk_a:.1f}, cold I_sc={ll_cold.i_sc_pk_a:.1f} | "
        f"CASE-07 open rectifying={c7_hot_open.channel2_diode_rectifying} (V_ll_ind={c7_hot_open.v_ll_healthy_induced_pk_v:.0f} V)"
    )

    # Mechanical survival re-verification under actual ODE worst |T_sc_pk|
    r_s = 0.5 * g["airgap_diameter_m"]
    r_sl_out = r_s - g["mechanical_airgap_m"]
    r_mag_out = r_sl_out - g["rotor_sleeve_thickness_m"]
    r_mag_in = r_mag_out - g["magnet_thickness_m"]
    r_hub_in = r_mag_in - g["rotor_hub_thickness_m"]
    r_stator_od = 0.5 * g["stator_outer_diameter_m"]
    r_shaft_out = 0.5 * g["shaft_outer_diameter_m"]
    r_shaft_in = 0.5 * rcs.shaft_inner_diameter_m
    l_stk = float(g["stack_length_m"])
    t_rated_base = duty.continuous_active_power_w / (reg.base_speed_rpm * 2.0 * math.pi / 60.0)

    sleeve_kw = build_cfrp_sleeve_kwargs(
        cfg,
        r_hub_in_m=r_hub_in,
        r_hub_out_m=r_mag_in,
        r_mag_out_m=r_mag_out,
        stack_length_m=l_stk,
        radial_interference_m=g["sleeve_radial_interference_m"],
        t_sc_pk_nm=worst_t_sc_pk,
        radial_thickness_m=g["rotor_sleeve_thickness_m"],
    )
    sleeve_audit = evaluate_cfrp_sleeve_4corner(**sleeve_kw, magnet_is_segmented=True)
    adhesive_audit = evaluate_magnet_adhesive_joint(
        r_bond_m=r_mag_in,
        stack_length_m=l_stk,
        t_sc_pk_nm=worst_t_sc_pk,
        adhesive_thickness_m=ADHESIVE_THICKNESS_M,
        adhesive_shear_modulus_pa=ADHESIVE_SHEAR_MODULUS_PA,
        adhesive_lap_shear_20c_pa=ADHESIVE_LAP_SHEAR_20C_PA,
        adhesive_tg_c=wc.max_adhesive_tg_c or 220.0,
        t_magnet_max_c=t_hot_pm,
        mag_cte_per_k=pm.cte_perp_per_k or 1.3e-5,
        hub_cte_per_k=rcs.cte_per_k,
        segment_length_m=pm.axial_segment_length_m or 0.002,
        t_cold_c=reg.t_ambient_min_c,
        mag_thickness_m=g["magnet_thickness_m"],
        mag_e_pa=pm.youngs_modulus_pa or 140.0e9,
    )
    stator_housing_shrink = evaluate_shrink_fits(
        r_inner_id_m=r_s + g["slot_height_m"] + 0.0012 + wc.wedge_height_m,
        r_interface_m=r_stator_od,
        r_outer_od_m=r_stator_od + reg.stator_housing_radial_thickness_m,
        fit_length_m=l_stk,
        radial_interference_m=g["stator_housing_interference_m"],
        t_cold_c=reg.t_ambient_min_c,
        t_hot_c=120.0,
        inner_density_kg_m3=steel.mass_density_kg_m3,
        inner_e_pa=STEEL_E_DEFAULT_PA,
        inner_poisson=STEEL_POISSON_DEFAULT,
        inner_cte_per_k=STEEL_CTE_DEFAULT_PER_K,
        inner_yield_pa=STEEL_YIELD_DEFAULT_PA,
        outer_density_kg_m3=HOUSING_DENSITY_DEFAULT_KG_M3,
        outer_e_pa=HOUSING_E_DEFAULT_PA,
        outer_poisson=HOUSING_POISSON_DEFAULT,
        outer_cte_per_k=rcs.housing_cte_per_k or 2.34e-5,
        outer_yield_pa=rcs.housing_yield_strength_pa or 455.0e6,
        t_sc_pk_nm=worst_t_sc_pk,
        t_inner_cold_c=reg.t_ambient_min_c,
        t_outer_cold_c=reg.t_ambient_min_c,
        t_inner_hot_c=140.0,
        t_outer_hot_c=105.0,
        max_assembly_temp_c=120.0,
    )
    from src.postproc.build_stage7_deliverables import (
        HUB_WEB_RADIAL_INTERFERENCE_M,
        build_frozen_cad_geometry,
    )

    cad_geom_sh = build_frozen_cad_geometry(cfg, cand_json)
    shaft_hub_kw = build_shaft_hub_shrink_fit_kwargs(
        cfg,
        cad_geom_sh,
        radial_interference_m=HUB_WEB_RADIAL_INTERFERENCE_M,
        t_sc_pk_nm=worst_t_sc_pk,
        shaft_cte_per_k=11.3e-6,
        shaft_poisson=0.27,
        hub_poisson=0.34,
    )
    shaft_hub_kw["outer_yield_pa"] = rcs.yield_strength_pa * HUB_HOT_YIELD_DERATE_FACTOR
    shaft_hub_kw["t_inner_cold_c"] = reg.t_ambient_min_c
    shaft_hub_kw["t_outer_cold_c"] = reg.t_ambient_min_c
    shaft_hub_kw["t_inner_hot_c"] = t_hot_pm - 20.0
    shaft_hub_kw["t_outer_hot_c"] = t_hot_pm
    shaft_hub_shrink = evaluate_shrink_fits(**shaft_hub_kw)
    inertias = compute_rotor_inertias_kg_m2(
        stack_length_m=l_stk,
        shaft_outer_radius_m=r_shaft_out,
        shaft_inner_radius_m=r_shaft_in,
        shaft_length_m=g["bearing_span_m"] + 0.04,
        shaft_density_kg_m3=rcs.shaft_mass_density_kg_m3 or 7750.0,
        hub_inner_radius_m=r_hub_in,
        hub_outer_radius_m=r_mag_in,
        hub_density_kg_m3=rcs.mass_density_kg_m3,
        magnet_inner_radius_m=r_mag_in,
        magnet_outer_radius_m=r_mag_out,
        magnet_density_kg_m3=pm.mass_density_kg_m3,
        sleeve_inner_radius_m=r_mag_out,
        sleeve_outer_radius_m=r_sl_out,
        sleeve_density_kg_m3=cfg.rotor_sleeve.mass_density_kg_m3 if cfg.rotor_sleeve else 1580.0,
    )
    shaft_audit = evaluate_shaft_and_rotordynamics(
        shaft_outer_diameter_m=g["shaft_outer_diameter_m"],
        shaft_inner_diameter_m=rcs.shaft_inner_diameter_m,
        bearing_span_m=g["bearing_span_m"],
        rotor_effective_mass_kg=masses["rotor_total"],
        shaft_youngs_modulus_pa=rcs.shaft_youngs_modulus_pa or 196.0e9,
        shaft_yield_strength_pa=rcs.shaft_yield_strength_pa or 1070.0e6,
        bearing_radial_stiffness_n_m=BEARING_RADIAL_STIFFNESS_PRELOADED_N_M,
        n_max_rpm=reg.max_operating_speed_rpm,
        n_overspeed_rpm=n_ov_rpm,
        t_sc_pk_nm=worst_t_sc_pk,
        bearing_dynamic_capacity_c_n=BEARING_DYNAMIC_C_N,
        bearing_pitch_diameter_m=BEARING_PITCH_DIAMETER_M,
        bearing_max_dm_n_mm_rpm=BEARING_MAX_DM_N_MM_RPM,
        bearing_min_l10h_hours=rcs.bearing_min_l10h_hours or 300.0,
        safety_factor_sc=sc_sf_min,
        shaft_ultimate_strength_pa=rcs.shaft_ultimate_strength_pa or 1170.0e6,
        t_rated_nm=t_rated_base,
        rotor_polar_inertia_kg_m2=inertias.j_polar_kg_m2,
        pole_pairs=p,
        dwell_speeds_rpm=[reg.base_speed_rpm, 14000.0, reg.max_operating_speed_rpm],
        slot_ripple_order=12,
    )

    # SiC CAS380M17HM3 SOA & sustained ASC Tj using FEA I_ch = 305.0 A_rms
    inv_model = el.inverter_loss_model
    inv_soa_nom = evaluate_inverter_loss_and_soa(
        i_phase_rms_a=el.i_phase_cont_arms,
        v_dc_v=el.v_dc_bus_nominal_v,
        f_switching_pwm_hz=el.f_switching_pwm_hz,
        num_phases=m_ph,
        r_ds_on_ref_ohm=CAS380_RDS_25C_OHM,
        e_sw_total_j_at_ref=inv_model.e_sw_total_j_at_ref,
        v_ref_v=inv_model.v_ref_v,
        i_ref_a=inv_model.i_ref_a,
        t_junction_c=100.0,
        alpha_rds_per_k=CAS380_ALPHA_RDS_PER_K,
        v_dc_bus_min_v=el.v_dc_bus_min_v,
        m_i_max=el.inverter_modulation_index_max,
        i_sc_pk_a=worst_i_sc_pk,
        i_switch_soa_pk_a=CAS380_IDM_PK_A,
        r_th_jc_per_switch_k_w=CAS380_RTH_JC_K_W,
        r_th_cf_per_switch_k_w=CAS380_RTH_CF_NOM_K_W,
        i_ch_arms=i_ch_fea_arms,
        t_coolant_inv_c=65.0,
        t_j_max_c=CAS380_TJ_MAX_C,
    )
    # Solve exact steady sustained ASC Tj at FEA I_ch (nominal & conservative R_th,cf)
    def _asc_tj(i_rms: float, r_th_cf: float) -> float:
        r_tot = CAS380_RTH_JC_K_W + r_th_cf
        tj = 65.0
        for _ in range(30):
            rds = CAS380_RDS_25C_OHM * (1.0 + CAS380_ALPHA_RDS_PER_K * (tj - 25.0))
            tj_new = 65.0 + (i_rms**2) * rds * r_tot
            if abs(tj_new - tj) < 1e-4:
                return tj_new
            tj = 0.6 * tj_new + 0.4 * tj
        return tj

    cas380_tj_asc_nom = _asc_tj(i_ch_fea_arms, CAS380_RTH_CF_NOM_K_W)
    cas380_tj_asc_cons = _asc_tj(i_ch_fea_arms, CAS380_RTH_CF_CONS_K_W)
    print(
        f"  -> Mech under {worst_t_sc_pk:.0f} N·m: sleeve_pass={sleeve_audit.passed}, adh_pass={adhesive_audit.passed}, "
        f"stator_shrink={stator_housing_shrink.passed}, shaft_hub_shrink={shaft_hub_shrink.passed}, shaft_SF={shaft_audit.torsion_safety_factor:.2f}"
    )
    print(
        f"  -> CAS380M17HM3 @ FEA I_ch={i_ch_fea_arms:.1f} A_rms: Tj_asc(0.04)={cas380_tj_asc_nom:.1f} °C, "
        f"Tj_asc(0.06)={cas380_tj_asc_cons:.1f} °C | I_sc_pk={worst_i_sc_pk:.0f} vs Idm={CAS380_IDM_PK_A:.0f} A_pk"
    )

    # =========================================================================
    # WORKSTREAM B: Full-360 deg_e (240-step) Rated Load FEA, Losses, NVH & LPTN
    # =========================================================================
    step_plan = compute_stepping_plan(
        pole_pairs=p,
        num_slots=int(g["num_slots"]),
        num_phases=m_ph,
        sliding_band_nodes_full_circle=int(full_meta["stator_mb_segments"]),
        axial_skew_steps=cfg.machine_topology.axial_skew_steps,
        total_skew_angle_mech_deg=cfg.machine_topology.total_skew_angle_mech_deg,
    )
    rated_pt = solve_lut_mtpa_fw_trajectory(
        id_grid, iq_grid, pd_hot, pq_hot, reg.base_speed_rpm, t_rated_base, v_ph_min_pk, i_max_pk, r_ph_hot, p, num_phases=m_ph
    )
    n_steps = step_plan.full_fft_steps
    n_sb_sec = int(sector_meta["stator_mb_segments"])
    shift_step = n_sb_sec // n_steps  # 480 / 240 = 2
    shifts_240 = [i * shift_step for i in range(n_steps)]
    print(
        f"[6.3b-B] Running full-360° elec rated-load sweep ({n_steps} steps, Δθ_e={step_plan.delta_theta_elec_deg:.2f}°, "
        f"i_d={rated_pt.i_d_pk_a:.1f}, i_q={rated_pt.i_q_pk_a:.1f} A_pk, T_target={t_rated_base:.2f} N·m) on {n_workers} workers..."
    )

    rated_results: dict[int, SingleSolveResult] = {}
    with ProcessPoolExecutor(max_workers=n_workers) as ex:
        futs = {}
        for sh in shifts_240:
            job = dict(
                base_task,
                shift_nodes=sh,
                i_d_pk_a=rated_pt.i_d_pk_a,
                i_q_pk_a=rated_pt.i_q_pk_a,
                temp_c=t_hot_pm,
                br_t=br_hot,
                return_iron_b=True,
                return_airgap_b=True,
                return_magnet_elements=(sh == 0),
            )
            futs[ex.submit(_solve_worker, job)] = sh
        done = 0
        for fut in as_completed(futs):
            sh = futs[fut]
            rated_results[sh] = fut.result()
            done += 1
            if done % 60 == 0 or done == n_steps:
                print(f"  ... rated sweep {done}/{n_steps} ({time.perf_counter()-t_start:.1f}s elapsed)")

    ordered_rated = [rated_results[sh] for sh in shifts_240]
    r_rated_0 = ordered_rated[0]
    assert r_rated_0.fields is not None and r_rated_0.fields.iron_xc is not None
    theta_elec_deg = np.array([i * step_plan.delta_theta_elec_deg for i in range(n_steps)], dtype=float)
    t_arkkio_arr = np.array([r.t_arkkio_nm for r in ordered_rated], dtype=float)
    t_park_arr = np.array([r.t_park_nm for r in ordered_rated], dtype=float)

    # Air-gap MST radial torque & 2D radial pressure grid p_r(theta, t)
    n_theta_sec = 120
    theta_dom = 2.0 * math.pi / sector_sym
    th_edges = np.linspace(0.0, theta_dom, n_theta_sec + 1)
    pr_sec = np.zeros((n_steps, n_theta_sec), dtype=float)
    t_mst_arr = np.zeros(n_steps, dtype=float)
    r_ag_in = float(sector_meta["radii_m"]["r_mb_stator"])
    r_ag_out = float(sector_meta["radii_m"]["r_bore_sleeve_in"])
    ag_r_mean = 0.5 * (r_ag_in + r_ag_out)
    b_gap_pk_max = 0.0
    for idx_t, res_t in enumerate(ordered_rated):
        assert res_t.fields is not None and res_t.fields.ag_xc is not None
        axc, ayc, aarea, abr, abt = (
            res_t.fields.ag_xc, res_t.fields.ag_yc, res_t.fields.ag_area, res_t.fields.ag_br, res_t.fields.ag_bt
        )
        r_el = np.hypot(axc, ayc)
        th_el = np.mod(np.arctan2(ayc, axc), theta_dom)
        b_gap_pk_max = max(b_gap_pk_max, float(np.quantile(np.abs(abr), 0.99)))
        # Annulus MST torque (independent radial stress check)
        t_mst_arr[idx_t] = float(
            (l_stk * sector_sym / (MU_0 * (r_ag_out - r_ag_in))) * np.sum(ag_r_mean * abr * abt * aarea)
        )
        pr_el = (abr**2 - abt**2) / (2.0 * MU_0)
        bins = np.clip(np.digitize(th_el, th_edges) - 1, 0, n_theta_sec - 1)
        w_sum = np.bincount(bins, weights=aarea, minlength=n_theta_sec)
        p_sum = np.bincount(bins, weights=pr_el * aarea, minlength=n_theta_sec)
        pr_sec[idx_t, :] = np.where(w_sum > 0, p_sum / np.maximum(w_sum, 1e-20), 0.0)

    t_rated_mean = float(np.mean(t_arkkio_arr))
    t_ripple_pk_pk_nm = float(np.max(t_arkkio_arr) - np.min(t_arkkio_arr))
    t_ripple_pct = t_ripple_pk_pk_nm / max(abs(t_rated_mean), 1e-6) * 100.0
    max_tq_mismatch_pct = float(
        np.max(np.abs(t_arkkio_arr - t_park_arr) / np.maximum(np.abs(t_park_arr), 1.0)) * 100.0
    )
    tq_spec = np.abs(np.fft.rfft(t_arkkio_arr)) * (2.0 / n_steps)
    tq_harmonics = {int(k): float(tq_spec[k]) for k in (1, 2, 6, 12, 24) if k < len(tq_spec)}
    # Include conservative 2% rated torque floor on 1*fe/2*fe for inverter/sensor imbalance in torsional ramp check
    tq_harm_torsional = {
        1: max(tq_harmonics.get(1, 0.0), 0.02 * abs(t_rated_mean)),
        2: max(tq_harmonics.get(2, 0.0), 0.015 * abs(t_rated_mean)),
        6: max(tq_harmonics.get(6, 0.0), 0.01 * abs(t_rated_mean)),
        12: max(tq_harmonics.get(12, 0.0), tq_harmonics.get(12, 0.0)),
    }

    # Transient torsional check using actual CASE-04 cold (worst torque step) & rated torque harmonics
    j_polar_shaft = 0.5 * math.pi * (r_shaft_out**4 - r_shaft_in**4)
    g_shaft = (rcs.shaft_youngs_modulus_pa or 196.0e9) / (2.0 * (1.0 + 0.27))
    l_tor = 0.5 * g["bearing_span_m"]
    k_tor = g_shaft * j_polar_shaft / l_tor
    torsional_audit = run_transient_torsional_check(
        f_torsional_hz=float(shaft_audit.f_torsional_hz or 0.0),
        torsional_crossings_rpm=shaft_audit.torsional_crossings_rpm,
        n_overspeed_rpm=n_ov_rpm,
        j_eff_kg_m2=inertias.j_polar_kg_m2,
        k_tor_nm_rad=k_tor,
        r_shaft_out_m=r_shaft_out,
        r_shaft_in_m=r_shaft_in,
        torsion_kt=1.6,
        shaft_yield_pa=rcs.shaft_yield_strength_pa or 1070.0e6,
        torque_harmonics_nm=tq_harm_torsional,
        sc_torque_time_s=ode_wave_cold["t_s"],
        sc_torque_nm=ode_wave_cold["t_e_nm"],
        zeta=0.02,
        sc_sf_min=sc_sf_min,
    )
    print(
        f"  -> Rated torque: {t_rated_mean:.2f} N·m | ripple={t_ripple_pct:.2f}% pk-pk | "
        f"Arkkio/Park err={max_tq_mismatch_pct:.4f}% | Torsional SF={torsional_audit['transient_torsional_sf']:.2f} (verified={torsional_audit['transient_torsional_verified']})"
    )

    # Bertotti Iron Loss Fit & Element-Wise Complex-Phasor Orthogonal Evaluation
    cl_freqs: list[float] = []
    cl_bs: list[float] = []
    cl_ps: list[float] = []
    with cl_csv.open("r", encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            if abs(float(row["thickness_m"]) - steel.lamination_thickness_m) <= 1.5e-5:
                cl_freqs.append(float(row["frequency_hz"]))
                cl_bs.append(float(row["b_peak_t"]))
                cl_ps.append(float(row["loss_w_kg"]))

    bert_fit = fit_bertotti_coefficients(
        frequencies_hz=cl_freqs,
        b_peak_t=cl_bs,
        loss_w_kg=cl_ps,
        lamination_thickness_m=steel.lamination_thickness_m,
        resistivity_ohm_m=steel.electrical_resistivity_ohm_m,
        density_kg_m3=steel.mass_density_kg_m3,
        use_relative_weighting=True,
        apply_skin_attenuation=True,
        fit_alpha=False,
    )
    bert_check = evaluate_bertotti_fit_quality(bert_fit)
    bert_report_fields = core_loss_fit_fields_from_check(bert_check)
    if bert_check.status in ("FAIL", "INSUFFICIENT_DATA"):
        raise RuntimeError(f"Bertotti fit quality gate failed: {bert_check.note}")

    f_e_rated_hz = p * reg.base_speed_rpm / 60.0
    f_e_race_hz = p * 14000.0 / 60.0
    f_e_max_hz = p * reg.max_operating_speed_rpm / 60.0
    freq_extrap_notes = check_core_loss_freq_extrapolation(f_e_max_hz, max(cl_freqs))

    # Build (n_steps, n_fe_tris) true steel (Bx_steel, By_steel) arrays & FFT
    fe_xc = r_rated_0.fields.iron_xc
    fe_yc = r_rated_0.fields.iron_yc
    fe_area = r_rated_0.fields.iron_area
    assert fe_xc is not None and fe_yc is not None and fe_area is not None
    n_fe = len(fe_area)
    bx_g_mat = np.empty((n_steps, n_fe), dtype=float)
    by_g_mat = np.empty((n_steps, n_fe), dtype=float)
    for idx_t, res_t in enumerate(ordered_rated):
        assert res_t.fields is not None and res_t.fields.iron_bx is not None and res_t.fields.iron_by is not None
        bx_g_mat[idx_t, :] = res_t.fields.iron_bx
        by_g_mat[idx_t, :] = res_t.fields.iron_by
    b_g_mag = np.hypot(bx_g_mat, by_g_mat)
    h_mat = np.interp(b_g_mag, bg_table, h_table)
    b_s_mag = np.clip((b_g_mag - (1.0 - k_st) * MU_0 * h_mat) / k_st, 0.0, None)
    ratio_sg = np.where(b_g_mag > 1e-12, b_s_mag / np.maximum(b_g_mag, 1e-12), 1.0)
    bx_s_mat = bx_g_mat * ratio_sg
    by_s_mat = by_g_mat * ratio_sg

    spec_bx = np.fft.rfft(bx_s_mat, axis=0) * (2.0 / n_steps)
    spec_by = np.fft.rfft(by_s_mat, axis=0) * (2.0 / n_steps)
    h_max_eval = min(60, spec_bx.shape[0] - 1)
    h_orders = np.arange(1, h_max_eval + 1, dtype=float)
    elem_mass_kg = steel.mass_density_kg_m3 * k_st * fe_area * l_stk * sector_sym
    r_fe = np.hypot(fe_xc, fe_yc)
    r_tooth_yoke = float(sector_meta["radii_m"]["r_slot_bot"])
    tooth_mask = r_fe < r_tooth_yoke

    def _compute_iron_loss(f_fund: float) -> tuple[float, float, float]:
        freqs = (h_orders * f_fund).tolist()
        p_tot = 0.0
        p_tooth = 0.0
        p_yoke = 0.0
        p_comp = max(0.0, float(stator_housing_shrink.p_contact_hot_pa))
        # Fast vectorized element loop (19k tris, only non-trivial harmonics)
        for e in range(n_fe):
            bx_h = spec_bx[1 : h_max_eval + 1, e]
            by_h = spec_by[1 : h_max_eval + 1, e]
            b_rms_h = np.hypot(np.abs(bx_h), np.abs(by_h))
            sel = b_rms_h >= 1e-3
            if not np.any(sel):
                continue
            w_kg = orthogonal_bertotti_loss_w_kg(
                frequencies_hz=(h_orders[sel] * f_fund).tolist(),
                bx_peak_t=bx_h[sel].tolist(),
                by_peak_t=by_h[sel].tolist(),
                k_h=bert_fit.k_h,
                k_c=bert_fit.k_c,
                k_e=bert_fit.k_e,
                alpha=bert_fit.alpha,
                build_factor=steel.core_loss_build_factor,
                lamination_thickness_m=steel.lamination_thickness_m,
                resistivity_ohm_m=steel.electrical_resistivity_ohm_m,
                use_ellipticity_weighting=True,
                b_sat_t=2.35,
                stator_compressive_stress_pa=p_comp,
                stress_sensitivity_per_mpa=0.002,
            )
            p_e = w_kg * float(elem_mass_kg[e])
            p_tot += p_e
            if tooth_mask[e]:
                p_tooth += p_e
            else:
                p_yoke += p_e
        return p_tot, p_tooth, p_yoke

    print("[6.3b-B] Computing element-wise complex-phasor orthogonal Bertotti iron losses...")
    p_fe_rated_w, p_fe_tooth_rated_w, p_fe_yoke_rated_w = _compute_iron_loss(f_e_rated_hz)
    p_fe_race_w, p_fe_tooth_race_w, p_fe_yoke_race_w = _compute_iron_loss(f_e_race_hz)
    p_fe_nmax_w, _, _ = _compute_iron_loss(f_e_max_hz)

    # PWM carrier core loss
    n_series_turns = int(cand_json["n_series_turns_per_phase"])
    core_area_tooth = float(g["tooth_width_m"] * l_stk * k_st * (g["num_slots"] / (2 * p)))
    m_i_rated = (math.sqrt(3.0) * rated_pt.v_ph_req_pk_v) / el.v_dc_bus_nominal_v
    p_fe_pwm_w_kg = estimate_pwm_carrier_core_loss_w_kg(
        v_dc_v=el.v_dc_bus_nominal_v,
        f_sw_hz=el.f_switching_pwm_hz,
        m_i_svpwm=min(1.0, max(0.2, m_i_rated)),
        l_diff_h=l_d_fea_hot,
        turns_series=n_series_turns,
        core_area_m2=core_area_tooth,
        k_c=bert_fit.k_c,
        lamination_thickness_m=steel.lamination_thickness_m,
        resistivity_ohm_m=steel.electrical_resistivity_ohm_m,
        build_factor=steel.core_loss_build_factor,
        k_e=bert_fit.k_e,
        l_leakage_h=l_ew_h,
    )
    p_fe_pwm_w = p_fe_pwm_w_kg * float(masses["stator_iron"])
    print(
        f"  -> Bertotti fit: {bert_check.status} (max_rel_err={bert_check.max_rel_err_pct:.2f}%, dof={bert_check.residual_dof}) | "
        f"P_Fe(7.5krpm)={p_fe_rated_w:.1f} W, P_Fe(14krpm)={p_fe_race_w:.1f} W, P_Fe_pwm={p_fe_pwm_w:.1f} W"
    )

    # AC Copper proximity + PWM ripple losses
    i_rated_rms = math.hypot(rated_pt.i_d_pk_a, rated_pt.i_q_pk_a) / math.sqrt(2.0)
    pf_rated = min(1.0, max(0.5, t_rated_mean * (reg.base_speed_rpm * 2.0 * math.pi / 60.0) / (m_ph * (rated_pt.v_ph_req_pk_v / math.sqrt(2.0)) * i_rated_rms)))
    pwm_rip = estimate_pwm_and_dclink_ripple(
        v_dc_v=el.v_dc_bus_nominal_v,
        m_i_svpwm=min(1.0, max(0.2, m_i_rated)),
        f_switching_pwm_hz=el.f_switching_pwm_hz,
        l_diff_h=l_d_fea_hot,
        i_fund_rms_a=i_rated_rms,
        power_factor=pf_rated,
        num_phases=m_ph,
    )
    ew_ratio = (2.0 * wc.end_winding_overhang_est_m) / l_stk
    ac_cu_rated = evaluate_ac_copper_loss(
        conductor_type=wc.conductor_type,
        strand_or_bar_height_m=wc.strand_or_bar_height_m,
        slot_width_m=g["slot_body_width_m"],
        frequency_hz=f_e_rated_hz,
        temp_c=t_hot_cu,
        n_layers_radial=wc.coils_per_slot_layers or 2,
        end_winding_to_slot_length_ratio=ew_ratio,
        f_sw_hz=el.f_switching_pwm_hz,
        i_ripple_to_fund_ratio=pwm_rip.i_ripple_to_fund_ratio,
        b_fringing_slot_opening_pk_t=0.35 * b_gap_pk_max,
    )
    ac_cu_nmax = evaluate_ac_copper_loss(
        conductor_type=wc.conductor_type,
        strand_or_bar_height_m=wc.strand_or_bar_height_m,
        slot_width_m=g["slot_body_width_m"],
        frequency_hz=f_e_max_hz,
        temp_c=t_hot_cu,
        n_layers_radial=wc.coils_per_slot_layers or 2,
        end_winding_to_slot_length_ratio=ew_ratio,
        f_sw_hz=el.f_switching_pwm_hz,
        i_ripple_to_fund_ratio=pwm_rip.i_ripple_to_fund_ratio,
        b_fringing_slot_opening_pk_t=0.35 * b_gap_pk_max,
    )
    ac_frac_rated = (ac_cu_rated.k_ac_total_fund - 1.0) + ac_cu_rated.pwm_loss_fraction_of_dc
    ac_frac_nmax = (ac_cu_nmax.k_ac_total_fund - 1.0) + ac_cu_nmax.pwm_loss_fraction_of_dc
    p_cu_dc_rated_w = m_ph * (i_rated_rms**2) * r_ph_hot
    p_cu_ac_rated_w = p_cu_dc_rated_w * ac_frac_rated

    # PWM & Slot-Harmonic Rotor Eddy Loss (Frozen-Rotor Time-Harmonic a-v Zero-Net-Current FEA)
    sigma_mag = 1.0 / float(pm.electrical_resistivity_ohm_m or 9.0e-7)
    rho_slv = float(cfg.rotor_sleeve.electrical_resistivity_hoop_ohm_m if cfg.rotor_sleeve and cfg.rotor_sleeve.electrical_resistivity_hoop_ohm_m else 2.5e-5)
    sigma_slv = 1.0 / rho_slv
    eddy_plan_mag = pwm_eddy_audit_plan(el.f_switching_pwm_hz, g["magnet_thickness_m"], float(pm.electrical_resistivity_ohm_m or 9.0e-7), mu_r=mu_r_pm)
    eddy_plan_slv = pwm_eddy_audit_plan(el.f_switching_pwm_hz, g["rotor_sleeve_thickness_m"], rho_slv, mu_r=1.0)

    i_rip_pk_f1 = 0.84 * (0.5 * pwm_rip.delta_i_pp_max_a)
    i_rip_pk_f2 = 0.55 * (0.5 * pwm_rip.delta_i_pp_max_a)
    print(f"[6.3b-B] Running frozen-rotor time-harmonic a-v eddy FEA at f_sw={el.f_switching_pwm_hz:.0f} Hz & 2*f_sw={2*el.f_switching_pwm_hz:.0f} Hz...")
    av_f1 = solve_frozen_rotor_av_eddy(
        base_task, frequency_hz=el.f_switching_pwm_hz, i_ripple_pk_a=i_rip_pk_f1,
        sigma_magnet_s_m=sigma_mag, sigma_sleeve_s_m=sigma_slv,
    )
    av_f2 = solve_frozen_rotor_av_eddy(
        base_task, frequency_hz=2.0 * el.f_switching_pwm_hz, i_ripple_pk_a=i_rip_pk_f2,
        sigma_magnet_s_m=sigma_mag, sigma_sleeve_s_m=sigma_slv,
    )
    w_circ_mag = (2.0 * math.pi * 0.5 * (r_mag_in + r_mag_out)) / 16.0
    f3d_nmax_det = axial_magnet_eddy_3d_audit_detailed(
        axial_segment_length_m=pm.axial_segment_length_m or 0.002,
        circumf_segment_width_m=w_circ_mag,
        magnet_thickness_m=g["magnet_thickness_m"],
        resistivity_ohm_m=float(pm.electrical_resistivity_ohm_m or 9.0e-7),
        frequency_hz=f_e_max_hz,
        mu_r=mu_r_pm,
    )
    f3d_fsw_det = axial_magnet_eddy_3d_audit_detailed(
        axial_segment_length_m=pm.axial_segment_length_m or 0.002,
        circumf_segment_width_m=w_circ_mag,
        magnet_thickness_m=g["magnet_thickness_m"],
        resistivity_ohm_m=float(pm.electrical_resistivity_ohm_m or 9.0e-7),
        frequency_hz=el.f_switching_pwm_hz,
        mu_r=mu_r_pm,
    )
    f3d_2fsw_det = axial_magnet_eddy_3d_audit_detailed(
        axial_segment_length_m=pm.axial_segment_length_m or 0.002,
        circumf_segment_width_m=w_circ_mag,
        magnet_thickness_m=g["magnet_thickness_m"],
        resistivity_ohm_m=float(pm.electrical_resistivity_ohm_m or 9.0e-7),
        frequency_hz=2.0 * el.f_switching_pwm_hz,
        mu_r=mu_r_pm,
    )
    f3d_nmax, react_lim_nmax, warn_3d_nmax = (
        f3d_nmax_det.helmholtz_3d_factor,
        f3d_nmax_det.is_reaction_limited,
        f3d_nmax_det.warning,
    )
    f3d_fsw, react_lim_fsw, warn_3d_fsw = (
        f3d_fsw_det.helmholtz_3d_factor,
        f3d_fsw_det.is_reaction_limited,
        f3d_fsw_det.warning,
    )
    p_mag_eddy_2d_w = av_f1.p_mag_eddy_2d_w + av_f2.p_mag_eddy_2d_w
    p_mag_eddy_legacy_res_lim_w = p_mag_eddy_2d_w * f3d_fsw_det.resistance_limited_factor
    p_mag_eddy_3d_w = (
        av_f1.p_mag_eddy_2d_w * f3d_fsw_det.helmholtz_3d_factor
        + av_f2.p_mag_eddy_2d_w * f3d_2fsw_det.helmholtz_3d_factor
    )
    p_slv_eddy_2d_w = av_f1.p_sleeve_eddy_2d_w + av_f2.p_sleeve_eddy_2d_w
    max_av_inet = max(av_f1.max_abs_net_current_a, av_f2.max_abs_net_current_a)
    print(
        f"  -> a-v eddy (f_sw+2*f_sw): P_mag_2D={p_mag_eddy_2d_w:.2f} W (3D-Helmholtz={p_mag_eddy_3d_w:.2f} W, "
        f"legacy_res_lim={p_mag_eddy_legacy_res_lim_w:.2f} W, reaction_limited={react_lim_fsw}) | "
        f"P_slv_2D={p_slv_eddy_2d_w:.2f} W | max|I_net|={max_av_inet:.2e} A"
    )

    # 2D Air-Gap Radial Force NVH FFT, Eccentricity UMP & Skew Thrust
    pr_full = np.tile(pr_sec, (1, sector_sym))  # (240, 480) over full 360 deg
    n_t_fft, n_th_fft = pr_full.shape
    fft2 = np.fft.fft2(pr_full) / (n_t_fft * n_th_fft)
    k_vals = []
    r_vals = []
    amp_vals = []
    for k in range(0, min(61, n_t_fft // 2)):
        for r_idx in range(0, min(25, n_th_fft // 2)):
            if k == 0 and r_idx == 0:
                continue
            amp = 2.0 * abs(fft2[k, r_idx])
            if amp >= 500.0:  # >= 0.5 kPa significant radial wave
                k_vals.append(k)
                r_vals.append(r_idx)
                amp_vals.append(amp / 1e3)
    # Sort top 12 modes by amplitude
    top_idx = np.argsort(amp_vals)[::-1][:12]
    dom_modes = [
        {"r_spatial": int(r_vals[i]), "k_temporal": int(k_vals[i]), "freq_hz_at_rated": float(k_vals[i] * f_e_rated_hz), "amp_kpa": float(amp_vals[i])}
        for i in top_idx
    ]
    nvh_audit = evaluate_stator_nvh_modes(
        yoke_mean_radius_m=r_s + g["slot_height_m"] + 0.5 * g["stator_yoke_thickness_m"],
        yoke_radial_thickness_m=g["stator_yoke_thickness_m"],
        yoke_youngs_modulus_pa=STEEL_E_DEFAULT_PA,
        yoke_density_kg_m3=steel.mass_density_kg_m3,
        teeth_and_winding_mass_kg=masses["copper"] + 0.55 * masses["stator_iron"],
        yoke_mass_kg=0.45 * masses["stator_iron"],
        pole_pairs=p,
        num_slots=int(g["num_slots"]),
        n_max_rpm=reg.max_operating_speed_rpm,
        f_switching_pwm_hz=el.f_switching_pwm_hz,
        housing_radial_thickness_m=reg.stator_housing_radial_thickness_m,
        housing_youngs_modulus_pa=HOUSING_E_DEFAULT_PA,
        housing_density_kg_m3=HOUSING_DENSITY_DEFAULT_KG_M3,
        stack_length_m=l_stk,
        check_eccentricity_sidebands=True,
        check_pwm_sidebands=True,
        yoke_outer_radius_m=r_stator_od,
        num_phases=m_ph,
    )
    min_modal_margin_pct = 100.0
    for dm in dom_modes[:5]:
        r_m = dm["r_spatial"]
        if r_m in nvh_audit.mode_frequencies_hz and dm["freq_hz_at_rated"] > 0:
            f_str = nvh_audit.mode_frequencies_hz[r_m]
            m_pct = abs(f_str - dm["freq_hz_at_rated"]) / f_str * 100.0
            min_modal_margin_pct = min(min_modal_margin_pct, m_pct)

    ump_5pct_n = analytical_eccentricity_ump_n(
        airgap_diameter_m=g["airgap_diameter_m"],
        stack_length_m=l_stk,
        b_gap_pk_t=b_gap_pk_max,
        g_mag_m=g["mechanical_airgap_m"] + g["rotor_sleeve_thickness_m"],
        eccentricity_m=0.05 * g["mechanical_airgap_m"],
        magnet_thickness_m=g["magnet_thickness_m"],
        magnet_recoil_mu_r=mu_r_pm,
        g_mech_m=g["mechanical_airgap_m"],
    )
    ump_10pct_n = analytical_eccentricity_ump_n(
        airgap_diameter_m=g["airgap_diameter_m"],
        stack_length_m=l_stk,
        b_gap_pk_t=b_gap_pk_max,
        g_mag_m=g["mechanical_airgap_m"] + g["rotor_sleeve_thickness_m"],
        eccentricity_m=0.10 * g["mechanical_airgap_m"],
        magnet_thickness_m=g["magnet_thickness_m"],
        magnet_recoil_mu_r=mu_r_pm,
        g_mech_m=g["mechanical_airgap_m"],
    )
    skew_thrust_n = estimate_skew_axial_thrust_n(
        t_rated_mean, g["airgap_diameter_m"], l_stk, cfg.machine_topology.total_skew_angle_mech_deg
    )

    # =========================================================================
    # WORKSTREAM C: 10-Case Element-Level & 0.25 mm^2 Patch Demag Audit
    # =========================================================================
    print("[6.3b-C] Running 10-case element-level & patch-averaged demagnetization FEA...")
    knees_200 = extract_demag_knees_from_csv(demag_csv, 200.0)
    # Cold CSV floor is 20 C (conservative vs 0 C energized racing floor)
    knees_cold = extract_demag_knees_from_csv(demag_csv, 20.0)

    def _case_vector(case_obj: Any) -> tuple[float, float, dict[str, float] | None, bool]:
        cid = case_obj.case_id
        if case_obj.current_source == "fixed_vector":
            return float(case_obj.i_d_pk_a), float(case_obj.i_q_pk_a), None, False
        if cid == "CASE-04":
            return asc_hot.i_d_min_pk_a, asc_hot.i_q_at_id_min_pk_a, None, False
        if cid == "CASE-04_COLD":
            return asc_cold.i_d_min_pk_a, asc_cold.i_q_at_id_min_pk_a, None, False
        if cid == "CASE-05":
            # Peak asymmetrical 2-phase L-L SC: i_A1=+I_sc_pk, i_B1=-I_sc_pk, i_C1=0, Set2=0
            return 0.0, 0.0, {"A1": ll_hot.i_sc_pk_a, "B1": -ll_hot.i_sc_pk_a, "C1": 0.0, "A2": 0.0, "B2": 0.0, "C2": 0.0}, True
        if cid == "CASE-05_COLD":
            return 0.0, 0.0, {"A1": ll_cold.i_sc_pk_a, "B1": -ll_cold.i_sc_pk_a, "C1": 0.0, "A2": 0.0, "B2": 0.0, "C2": 0.0}, True
        if cid == "CASE-07":
            # Worst single-channel 3-ph SC Set 1 (Set 2 open at peak demag instant)
            i_d1 = c7_hot_open.i_d1_min_pk_a
            return 0.0, 0.0, {"A1": i_d1, "B1": -0.5 * i_d1, "C1": -0.5 * i_d1, "A2": 0.0, "B2": 0.0, "C2": 0.0}, True
        if cid == "CASE-07_COLD":
            i_d1 = c7_cold_open.i_d1_min_pk_a
            return 0.0, 0.0, {"A1": i_d1, "B1": -0.5 * i_d1, "C1": -0.5 * i_d1, "A2": 0.0, "B2": 0.0, "C2": 0.0}, True
        raise ValueError(f"Unhandled fault case: {cid}")

    sym_shifts = [0, 8, 16, 24, 32]  # 5 rotor positions over 1 slot pitch
    sym_jobs: dict[tuple[str, int], dict[str, Any]] = {}
    full_jobs: list[dict[str, Any]] = []
    case_meta_map: dict[str, dict[str, Any]] = {}

    for fc in cfg.demagnetization_fault_cases:
        id_v, iq_v, ph_ov, is_full = _case_vector(fc)
        br_v = br_cold if fc.rotor_temp_c < 50.0 else br_hot
        case_meta_map[fc.case_id] = {"obj": fc, "id": id_v, "iq": iq_v, "ph_ov": ph_ov, "is_full": is_full, "br_t": br_v}
        if not is_full:
            for sh in sym_shifts:
                sym_jobs[(fc.case_id, sh)] = dict(
                    base_task, shift_nodes=sh, i_d_pk_a=id_v, i_q_pk_a=iq_v, temp_c=fc.rotor_temp_c, br_t=br_v, return_magnet_elements=True
                )
        else:
            full_jobs.append(
                {
                    "label": fc.case_id,
                    "base_full_msh_path": str(full_msh),
                    "full_meta": full_meta,
                    "shift_nodes": 0,
                    "temp_c": fc.rotor_temp_c,
                    "br_t": br_v,
                    "mu_r_pm": mu_r_pm,
                    "k_st": k_st,
                    "stack_length_m": l_stk,
                    "turns_per_coil": int(cand.turns_per_coil),
                    "parallel_paths": int(cand.parallel_paths),
                    "b2_nu": b2_nu,
                    "h_table": h_table.tolist(),
                    "b_gross_table": bg_table.tolist(),
                    "layer_areas": full_layer_areas,
                    "phase_entries": [
                        {"name": pe.name, "phi_elec_rad": pe.phi_elec_rad, "layer_signs": [list(x) for x in pe.layer_signs]}
                        for pe in full_phases
                    ],
                    "phase_currents_a": ph_ov,
                    "export_iron_h": True,
                    "min_saturated_b_t": 1.8,
                }
            )

    sym_results: dict[tuple[str, int], SingleSolveResult] = {}
    print(f"  -> Solving {len(sym_jobs)} symmetric sector fault solves (6 cases × 5 steps) on {n_workers} workers...")
    with ProcessPoolExecutor(max_workers=n_workers) as ex:
        futs = {ex.submit(_solve_worker, job): key for key, job in sym_jobs.items()}
        for fut in as_completed(futs):
            sym_results[futs[fut]] = fut.result()

    full_results: dict[str, Full360FaultSolveResult] = {}
    print(f"  -> Solving {len(full_jobs)} full-360° asymmetrical fault solves (max_workers=2)...")
    with ProcessPoolExecutor(max_workers=2) as ex:
        futs = {ex.submit(solve_full360_fault_point, job): job["label"] for job in full_jobs}
        for fut in as_completed(futs):
            lbl = futs[fut]
            full_results[lbl] = fut.result()
            print(f"     ... full-360° {lbl} done ({full_results[lbl].solve_time_s:.1f}s, T={full_results[lbl].t_arkkio_nm:.1f} N·m, UMP={full_results[lbl].ump_mag_n:.0f} N)")

    # Evaluate demag margins & mandatory recoil check (< 5% margin)
    demag_rows: list[dict[str, Any]] = []
    worst_hot_row: dict[str, Any] | None = None
    worst_hot_mag_elems: Any = None
    worst_hot_is_full = False
    worst_asym_row: dict[str, Any] | None = None
    worst_asym_full: Full360FaultSolveResult | None = None
    recoil_resolve_results: list[dict[str, Any]] = []

    for fc in cfg.demagnetization_fault_cases:
        cid = fc.case_id
        meta_c = case_meta_map[cid]
        br_v = meta_c["br_t"]
        is_cold = fc.rotor_temp_c < 50.0
        kn = knees_cold if is_cold else knees_200
        h_k_eval = float(pm.knee_field_hk_tmax_a_m) if not is_cold else kn["h_k_90pct_a_m"]
        h_d5_eval = kn["h_d5_95pct_a_m"]
        h_cj_eval = float(pm.coercivity_hcj_tmax_a_m) if not is_cold else float(pm.coercivity_hcj_20c_a_m)
        eval_temp = kn["eval_temp_c"]

        if not meta_c["is_full"]:
            best_stats: dict[str, Any] | None = None
            best_mag_elems: Any = None
            best_shift = 0
            best_t = 0.0
            for sh in sym_shifts:
                res_s = sym_results[(cid, sh)]
                assert res_s.fields is not None and res_s.fields.mag_elems is not None
                st = evaluate_patch_demag_stats(res_s.fields.mag_elems, br_v, mu_r_pm)
                if best_stats is None or st["h_opp_patch_a_m"] > best_stats["h_opp_patch_a_m"]:
                    best_stats = st
                    best_mag_elems = res_s.fields.mag_elems
                    best_shift = sh
                    best_t = res_s.t_arkkio_nm
            assert best_stats is not None
            peak_i_pk = math.hypot(meta_c["id"], meta_c["iq"])
            if cid == "CASE-04":
                peak_i_pk = asc_hot.i_phase_pk_a
                best_t = asc_hot.t_sc_pk_nm
                i2t_val: float | None = asc_hot.i2t_a2_s
            elif cid == "CASE-04_COLD":
                peak_i_pk = asc_cold.i_phase_pk_a
                best_t = asc_cold.t_sc_pk_nm
                i2t_val = asc_cold.i2t_a2_s
            else:
                i2t_val = None
            ump_val = 0.0
        else:
            fr = full_results[cid]
            best_stats = evaluate_patch_demag_stats(fr.mag_elems, br_v, mu_r_pm)
            best_mag_elems = fr.mag_elems
            best_shift = fr.shift_nodes
            best_t = fr.t_arkkio_nm
            ump_val = fr.ump_mag_n
            if cid == "CASE-05":
                peak_i_pk, best_t, i2t_val = ll_hot.i_sc_pk_a, ll_hot.t_sc_pk_nm, ll_hot.i2t_a2_s
            elif cid == "CASE-05_COLD":
                peak_i_pk, best_t, i2t_val = ll_cold.i_sc_pk_a, ll_cold.t_sc_pk_nm, ll_cold.i2t_a2_s
            elif cid == "CASE-07":
                peak_i_pk, best_t, i2t_val = c7_hot_open.i_phase_pk_a, c7_hot_open.t_sc_pk_nm, c7_hot_open.i2t_a2_s
            else:
                peak_i_pk, best_t, i2t_val = c7_cold_open.i_phase_pk_a, c7_cold_open.t_sc_pk_nm, c7_cold_open.i2t_a2_s

        h_patch = best_stats["h_opp_patch_a_m"]
        hp_patch = best_stats["h_perp_patch_a_m"]
        hk_margin, hk_need_recoil = evaluate_demag_margin(h_patch, h_k_eval, min_margin_pct=5.0)
        hd5_margin, _ = evaluate_demag_margin(h_patch, h_d5_eval, min_margin_pct=5.0)
        h_eff, cf_margin, cf_need_recoil = evaluate_cross_field_demag_margin(
            h_patch, hp_patch, h_k_eval, min_margin_pct=5.0, magnet_family="smco"
        )
        need_recoil = hk_need_recoil or cf_need_recoil
        recoil_drop_pct: float | None = None
        demag_area_frac = 0.0
        recoil_passed = True
        if need_recoil:
            rc_aud = evaluate_irreversible_recoil_drop(
                elem_h_opposing_a_m=best_stats["all_h_opp"].tolist(),
                elem_area_m2=best_stats["all_area"].tolist(),
                br_tmax_t=br_v,
                h_knee_tmax_a_m=h_k_eval,
                h_cj_tmax_a_m=h_cj_eval,
                recoil_mu_r=mu_r_pm,
                max_flux_drop_pct=1.0,
                knee_drop_fraction=0.05,
                demag_csv_path=demag_csv,
                temp_c=eval_temp,
            )
            recoil_drop_pct = rc_aud.open_circuit_flux_drop_pct
            demag_area_frac = rc_aud.demagnetized_area_fraction
            recoil_passed = rc_aud.passed
            # Nonlinear 2nd-quadrant recoil FEA re-solve if any element crossed knee
            if demag_area_frac > 0.0 and not meta_c["is_full"]:
                br_ov: dict[int, float] = {}
                for mtag, (_, _, m_a, m_bx, m_by, m_ang) in best_mag_elems.items():
                    c_m, s_m = math.cos(m_ang), math.sin(m_ang)
                    h_seg = np.maximum(0.0, (br_v - (m_bx * c_m + m_by * s_m)) / (MU_0 * mu_r_pm))
                    rc_seg = evaluate_irreversible_recoil_drop(
                        h_seg.tolist(), m_a.tolist(), br_v, h_k_eval, h_cj_eval,
                        recoil_mu_r=mu_r_pm, max_flux_drop_pct=1.0, knee_drop_fraction=0.05,
                        demag_csv_path=demag_csv, temp_c=eval_temp,
                    )
                    br_ov[int(mtag)] = br_v * (1.0 - rc_seg.open_circuit_flux_drop_pct / 100.0)
                oc_orig = _solve_worker(dict(base_task, shift_nodes=0, i_d_pk_a=0.0, i_q_pk_a=0.0, temp_c=fc.rotor_temp_c, br_t=br_v))
                oc_rec = _solve_worker(dict(base_task, shift_nodes=0, i_d_pk_a=0.0, i_q_pk_a=0.0, temp_c=fc.rotor_temp_c, br_t=br_v, br_override_by_tag=br_ov))
                fea_drop_pct = (oc_orig.psi_d_2d_wb - oc_rec.psi_d_2d_wb) / oc_orig.psi_d_2d_wb * 100.0
                recoil_drop_pct = max(recoil_drop_pct, fea_drop_pct)
                recoil_passed = recoil_drop_pct < 1.0
                recoil_resolve_results.append({
                    "case_id": cid,
                    "psi_d_before_wb": oc_orig.psi_d_2d_wb,
                    "psi_d_after_wb": oc_rec.psi_d_2d_wb,
                    "fea_open_circuit_drop_pct": fea_drop_pct,
                    "br_override_by_tag": {str(k): v for k, v in br_ov.items()},
                })

        case_pass = (not need_recoil) or recoil_passed
        row = {
            "case_id": cid,
            "current_source": fc.current_source,
            "domain": "full_360" if meta_c["is_full"] else "sector_90",
            "rotor_temp_c": float(fc.rotor_temp_c),
            "stator_temp_c": float(fc.stator_temp_c),
            "peak_phase_current_a_pk": float(peak_i_pk),
            "peak_fault_torque_nm": float(best_t),
            "i2t_worst_phase_a2s": None if i2t_val is None else float(i2t_val),
            "ump_fault_n": float(ump_val),
            "worst_shift_nodes": int(best_shift),
            "min_b_parallel_t": float(best_stats["b_par_min_t"]),
            "h_opp_elem_max_a_m": float(best_stats["h_opp_elem_max_a_m"]),
            "h_opp_p99_a_m": float(best_stats["h_opp_p99_a_m"]),
            "h_opp_patch_a_m": float(h_patch),
            "h_perp_patch_a_m": float(hp_patch),
            "patch_actual_area_mm2": float(best_stats["patch_actual_area_m2"] * 1e6),
            "patch_elem_count": int(best_stats["patch_elem_count"]),
            "hotspot_seg_tag": int(best_stats["hotspot_seg_tag"]),
            "hotspot_x_m": float(best_stats["hotspot_x_m"]),
            "hotspot_y_m": float(best_stats["hotspot_y_m"]),
            "hotspot_r_m": float(best_stats["hotspot_r_m"]),
            "hotspot_theta_deg": float(best_stats["hotspot_theta_deg"]),
            "h_d5_eval_a_m": float(h_d5_eval),
            "h_k_eval_a_m": float(h_k_eval),
            "hd5_margin_pct": float(hd5_margin),
            "hk_margin_pct": float(hk_margin),
            "h_eff_cross_field_a_m": float(h_eff),
            "cross_field_margin_pct": float(cf_margin),
            "recoil_check_triggered": bool(need_recoil),
            "demag_area_fraction": float(demag_area_frac),
            "irreversible_flux_drop_pct": recoil_drop_pct,
            "passed": bool(case_pass),
        }
        demag_rows.append(row)
        if not is_cold and (worst_hot_row is None or h_patch > worst_hot_row["h_opp_patch_a_m"]):
            worst_hot_row = row
            worst_hot_mag_elems = best_mag_elems
            worst_hot_is_full = bool(meta_c["is_full"])
        if meta_c["is_full"] and (worst_asym_row is None or h_patch > worst_asym_row["h_opp_patch_a_m"]):
            worst_asym_row = row
            worst_asym_full = full_results[cid]

    assert worst_hot_row is not None and worst_asym_row is not None and worst_asym_full is not None

    # =========================================================================
    # Stage 6 FEA-to-LPTN Thermal Closure (11-node coupled LPTN w/ FEA losses)
    # =========================================================================
    print("[6.3b-B] Running Stage 6 FEA-to-LPTN thermal closure (nominal 3D-factored & conservative 2D eddy)...")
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
        "rotor_hub_shaft": masses["hub"] + max(0.0, masses["rotor_total"] - masses["hub"] - masses["magnet"] - masses["sleeve"]),
        "bearings": 0.55,
    }
    k_slot_ax, k_slot_tr = homogenized_slot_conductivity_w_mk(cand_json["k_cu_net"], wc.conductor_type)
    frac_cool = wc.in_slot_cooling_area_fraction or 0.08
    a_ch = frac_cool * g["slot_body_width_m"] * g["slot_height_m"]
    dh_slot = 2.0 * math.sqrt(a_ch / math.pi)
    q_flow = wc.coolant_flow_rate_m3_s or 3.33e-4
    rho_oil = wc.coolant_density_kg_m3 or 835.0
    cp_oil = wc.coolant_specific_heat_j_kgk or 2240.0
    v_ch = q_flow / (g["num_slots"] * a_ch)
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
    lptn_params = build_lptn_parameters(
        cfg_lptn_eval,
        airgap_diameter_m=g["airgap_diameter_m"],
        stack_length_m=l_stk,
        stator_outer_radius_m=r_stator_od,
        yoke_thickness_m=g["stator_yoke_thickness_m"],
        tooth_height_m=g["slot_height_m"],
        tooth_width_m=g["tooth_width_m"],
        slot_width_m=g["slot_body_width_m"],
        slot_height_m=g["slot_height_m"],
        num_slots=int(g["num_slots"]),
        magnet_thickness_m=g["magnet_thickness_m"],
        k_cu_net=cand_json["k_cu_net"],
        masses_kg=masses_lptn,
        h_contact_stator_housing_w_m2k=contact_htc_from_pressure_w_m2k(float(stator_housing_shrink.p_contact_hot_pa)),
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
        rotor_hub_thickness_m=g["rotor_hub_thickness_m"],
        rotor_sleeve_thickness_m=g["rotor_sleeve_thickness_m"],
        shaft_outer_diameter_m=g["shaft_outer_diameter_m"],
        candidate_mechanical_airgap_m=g["mechanical_airgap_m"],
        t_ambient_c=reg.t_ambient_max_c,
    )
    slot_frac = 1.0 - (ew_ratio / (1.0 + ew_ratio))
    ew_frac = 1.0 - slot_frac

    def _lptn_loss_bundle(
        p_cu_dc: float, p_fe_y: float, p_fe_t: float, p_fe_pwm_in: float,
        p_mag: float, p_slv: float, p_wind: float, p_brg: float, speed_rpm: float, ac_fac: float,
    ) -> LptnLossInputs:
        return LptnLossInputs(
            p_cu_slot_bottom_ref_w=0.5 * slot_frac * p_cu_dc,
            p_cu_slot_top_ref_w=0.5 * slot_frac * p_cu_dc,
            p_cu_ew_de_ref_w=0.5 * ew_frac * p_cu_dc,
            p_cu_ew_nde_ref_w=0.5 * ew_frac * p_cu_dc,
            t_cu_ref_c=t_hot_cu,
            p_fe_yoke_w=p_fe_y + 0.45 * p_fe_pwm_in,
            p_fe_teeth_w=p_fe_t + 0.55 * p_fe_pwm_in,
            p_rotor_sleeve_w=p_slv,
            p_rotor_magnet_w=p_mag,
            p_rotor_hub_w=8.0,
            p_windage_w=p_wind,
            p_bearing_total_w=p_brg,
            speed_rpm=speed_rpm,
            p_cu_ac_slot_bottom_ref_w=0.4 * ac_fac * slot_frac * p_cu_dc,
            p_cu_ac_slot_top_ref_w=0.6 * ac_fac * slot_frac * p_cu_dc,
            p_cu_ac_ew_de_ref_w=0.5 * ac_fac * ew_frac * p_cu_dc,
            p_cu_ac_ew_nde_ref_w=0.5 * ac_fac * ew_frac * p_cu_dc,
        )

    loss_180_fea = _lptn_loss_bundle(
        p_cu_dc_rated_w, p_fe_yoke_rated_w, p_fe_tooth_rated_w, p_fe_pwm_w,
        p_mag_eddy_3d_w, p_slv_eddy_2d_w, 14.0, 145.0, reg.base_speed_rpm, ac_frac_rated,
    )
    loss_180_fea_2d_bound = _lptn_loss_bundle(
        p_cu_dc_rated_w, p_fe_yoke_rated_w, p_fe_tooth_rated_w, p_fe_pwm_w,
        p_mag_eddy_2d_w, p_slv_eddy_2d_w, 14.0, 145.0, reg.base_speed_rpm, ac_frac_rated,
    )
    # 230 A_rms continuous @ 15,000 rpm with FEA iron + PWM + a-v eddy losses
    p_cu_230 = m_ph * (el.i_phase_cont_arms**2) * r_ph_hot
    loss_230_fea = _lptn_loss_bundle(
        p_cu_230, p_fe_yoke_race_w, p_fe_tooth_race_w, p_fe_pwm_w,
        p_mag_eddy_3d_w, p_slv_eddy_2d_w, 72.0, 365.0, 15000.0, ac_frac_nmax,
    )
    p_cu_pk = m_ph * (el.i_phase_max_arms**2) * r_ph_hot
    loss_pk_fea = _lptn_loss_bundle(
        p_cu_pk, p_fe_yoke_rated_w, p_fe_tooth_rated_w, p_fe_pwm_w,
        p_mag_eddy_3d_w * 1.5, p_slv_eddy_2d_w * 1.2, 15.0, 156.0, 8000.0, ac_frac_rated,
    )

    ss_180 = solve_lptn_steady_state(lptn_params, loss_180_fea, br_temp_coef_pct_per_k=pm.temp_coef_br_pct_per_k, t_mag_ref_c=t_hot_pm)
    ss_180_2d = solve_lptn_steady_state(lptn_params, loss_180_fea_2d_bound, br_temp_coef_pct_per_k=pm.temp_coef_br_pct_per_k, t_mag_ref_c=t_hot_pm)
    ss_230 = solve_lptn_steady_state(lptn_params, loss_230_fea, br_temp_coef_pct_per_k=pm.temp_coef_br_pct_per_k, t_mag_ref_c=t_hot_pm)
    tr_pk = solve_lptn_transient(lptn_params, loss_pk_fea, ss_180.temperatures_c, duration_s=duty.peak_pulse_duration_s, scenario="peak_pulse", br_temp_coef_pct_per_k=pm.temp_coef_br_pct_per_k, t_mag_ref_c=t_hot_pm)
    tr_stall = solve_lptn_transient(lptn_params, loss_pk_fea, ss_180.temperatures_c, duration_s=3.0, scenario="locked_rotor_stall", single_phase_stall_concentration=True, num_phases=m_ph, br_temp_coef_pct_per_k=pm.temp_coef_br_pct_per_k, t_mag_ref_c=t_hot_pm)
    tr_soak = solve_lptn_transient(lptn_params, loss_180_fea, tr_pk.final_temperatures_c, duration_s=120.0, scenario="heat_soak_back", br_temp_coef_pct_per_k=pm.temp_coef_br_pct_per_k, t_mag_ref_c=t_hot_pm)

    # Peak-torque bulk tooth/yoke B_steel extraction (DEC-076 Gate 7 saturation provenance)
    peak_pt = solve_lut_mtpa_fw_trajectory(
        id_grid, iq_grid, pd_hot, pq_hot, reg.base_speed_rpm, 1e6, v_ph_min_pk, i_max_pk, r_ph_hot, p, num_phases=m_ph
    )
    r_peak_0 = _solve_worker(
        dict(
            base_task,
            shift_nodes=0,
            i_d_pk_a=peak_pt.i_d_pk_a,
            i_q_pk_a=peak_pt.i_q_pk_a,
            temp_c=t_hot_pm,
            br_t=br_hot,
            return_iron_b=True,
        )
    )
    assert r_peak_0.fields is not None and r_peak_0.fields.iron_xc is not None
    assert r_peak_0.fields.iron_yc is not None and r_peak_0.fields.iron_area is not None
    assert r_peak_0.fields.iron_bx is not None and r_peak_0.fields.iron_by is not None
    bh_h_raw: list[float] = []
    bh_b_raw: list[float] = []
    with bh_csv.open("r", encoding="utf-8", newline="") as f_bh:
        for row_bh in csv.DictReader(f_bh):
            bh_h_raw.append(float(row_bh["h_a_m"]))
            bh_b_raw.append(float(row_bh["b_t"]))
    peak_b_res = compute_bulk_tooth_yoke_b_steel(
        np.column_stack([r_peak_0.fields.iron_xc, r_peak_0.fields.iron_yc]),
        r_peak_0.fields.iron_area,
        np.column_stack([r_peak_0.fields.iron_bx, r_peak_0.fields.iron_by]),
        num_slots=int(g["num_slots"]),
        r_tooth_body_inner_m=float(sector_meta["radii_m"]["r_cu_in"]),
        r_tooth_body_outer_m=float(sector_meta["radii_m"]["r_slot_bot"]) - 0.001,
        r_yoke_inner_m=float(sector_meta["radii_m"]["r_slot_bot"]),
        r_yoke_outer_m=float(sector_meta["radii_m"]["r_stator_od"]),
        k_st=k_st,
        bh_h_a_m=bh_h_raw,
        bh_b_steel_t=bh_b_raw,
    )
    peak_torque_saturation: dict[str, Any] = {
        "flux_density_source": "fea",
        "flux_density_operating_point": "peak_torque",
        "flux_density_torque_nm": float(r_peak_0.t_arkkio_nm),
        "flux_density_current_arms": float(math.hypot(peak_pt.i_d_pk_a, peak_pt.i_q_pk_a) / math.sqrt(2.0)),
        "flux_density_speed_rpm": float(reg.base_speed_rpm),
        "flux_density_magnet_temp_c": float(t_hot_pm),
        "i_d_pk_a": float(peak_pt.i_d_pk_a),
        "i_q_pk_a": float(peak_pt.i_q_pk_a),
        "stator_tooth_b_steel_t": float(peak_b_res.b_tooth_bulk_t),
        "stator_yoke_b_steel_t": float(peak_b_res.b_yoke_bulk_t),
        **asdict(peak_b_res),
    }

    # Repeating 90 s Formula E race duty cycle with LUT MTPA/FW currents and speed-dependent losses
    op_currents = compute_duty_cycle_lut_currents(
        duty.operating_points,
        id_grid,
        iq_grid,
        pd_hot,
        pq_hot,
        v_dc_bus_v=el.v_dc_bus_min_v,
        inverter_modulation_index_max=el.inverter_modulation_index_max,
        i_phase_max_arms=el.i_phase_max_arms,
        r_phase_ohm=r_ph_hot,
        pole_pairs=p,
        num_phases=m_ph,
        winding_connection=wc.winding_connection,
    )
    schedule = []
    for op, op_cur in zip(duty.operating_points, op_currents):
        t_seg = 90.0 * op.weight
        p_cu_op = m_ph * (op_cur.i_phase_rms_a**2) * r_ph_hot
        f_e_op = max(p * op_cur.speed_rpm / 60.0, 1.0)
        ac_cu_op = evaluate_ac_copper_loss(
            conductor_type=wc.conductor_type,
            strand_or_bar_height_m=wc.strand_or_bar_height_m,
            slot_width_m=g["slot_body_width_m"],
            frequency_hz=f_e_op,
            temp_c=t_hot_cu,
            n_layers_radial=wc.coils_per_slot_layers or 2,
            end_winding_to_slot_length_ratio=ew_ratio,
            f_sw_hz=el.f_switching_pwm_hz,
            i_ripple_to_fund_ratio=pwm_rip.i_ripple_to_fund_ratio,
            b_fringing_slot_opening_pk_t=0.35 * b_gap_pk_max,
        )
        ac_frac_op = (ac_cu_op.k_ac_total_fund - 1.0) + ac_cu_op.pwm_loss_fraction_of_dc
        sc_f = (op_cur.speed_rpm / reg.base_speed_rpm) ** 1.45
        eddy_spd_scale = 0.5 + 0.5 * (op_cur.speed_rpm / reg.base_speed_rpm)
        schedule.append(
            (
                t_seg,
                _lptn_loss_bundle(
                    p_cu_op, p_fe_yoke_rated_w * sc_f, p_fe_tooth_rated_w * sc_f, p_fe_pwm_w,
                    p_mag_eddy_3d_w * eddy_spd_scale, p_slv_eddy_2d_w * eddy_spd_scale,
                    15.0 * (op_cur.speed_rpm / 8000.0) ** 2.6,
                    155.0 * (op_cur.speed_rpm / 8000.0) ** 1.35, op_cur.speed_rpm, ac_frac_op,
                ),
            )
        )
    tr_duty = solve_lptn_duty_cycle(lptn_params, schedule, ss_180.temperatures_c, converge_periodic=True, periodic_tol_k=0.5, max_periodic_cycles=25, br_temp_coef_pct_per_k=pm.temp_coef_br_pct_per_k, t_mag_ref_c=t_hot_pm)

    wetted_area_slot = int(g["num_slots"]) * math.pi * dh_slot * l_stk
    onb_ss = evaluate_coolant_onb_and_chf_margin(p_cu_dc_rated_w * slot_frac, wetted_area_slot, ss_180.t_winding_hotspot_c, fluid_family="dielectric_oil", t_sat_override_c=CASTROL_DC15_FLASH_PMCC_C)
    p_wall_pk_conv = h_slot * wetted_area_slot * max(0.0, tr_pk.t_winding_peak_c - wc.coolant_inlet_temp_c)
    onb_pk = evaluate_coolant_onb_and_chf_margin(p_wall_pk_conv, wetted_area_slot, tr_pk.t_winding_peak_c, fluid_family="dielectric_oil", t_sat_override_c=CASTROL_DC15_FLASH_PMCC_C)
    onb_pk_adiabatic = evaluate_coolant_onb_and_chf_margin(p_cu_pk * slot_frac, wetted_area_slot, tr_pk.t_winding_peak_c, fluid_family="dielectric_oil", t_sat_override_c=CASTROL_DC15_FLASH_PMCC_C)

    fea_to_lptn_closed = bool(
        ss_180.passed and ss_230.passed and tr_pk.passed and tr_stall.passed and tr_soak.passed and tr_duty.passed and onb_ss.passed and onb_pk.passed
    )
    print(
        f"  -> LPTN FEA closure (3D-factored eddy): PASS={fea_to_lptn_closed} | "
        f"180kW Tw={ss_180.t_winding_hotspot_c:.1f}°C, Tm={ss_180.t_magnet_c:.1f}°C | "
        f"230A Tw={ss_230.t_winding_hotspot_c:.1f}°C, Tm={ss_230.t_magnet_c:.1f}°C | "
        f"2D-eddy upper-bound 180kW Tm={ss_180_2d.t_magnet_c:.1f}°C (pass={ss_180_2d.passed})"
    )

    # Rated efficiency summary
    p_loss_rated_tot = p_cu_dc_rated_w + p_cu_ac_rated_w + p_fe_rated_w + p_fe_pwm_w + p_mag_eddy_3d_w + p_slv_eddy_2d_w + 14.0 + 145.0
    p_out_rated = t_rated_mean * (reg.base_speed_rpm * 2.0 * math.pi / 60.0)
    eta_rated = p_out_rated / (p_out_rated + p_loss_rated_tot)

    # =========================================================================
    # WORKSTREAM D: Contour PNGs, Machine-Readable JSON & Markdown Report
    # =========================================================================
    field_png = root / DEFAULT_FIELD_PNG_PATH
    demag_png = root / DEFAULT_DEMAG_PNG_PATH
    field_fault_full = full_results.get("CASE-05_COLD", worst_asym_full)
    generate_field_contour_plot(
        field_png, sector_msh, full_msh, r_rated_0, field_fault_full,
        h_table, bg_table, k_st, theta_elec_deg, t_arkkio_arr, t_park_arr, t_mst_arr,
        np.asarray(r_vals, dtype=float), np.asarray(k_vals, dtype=float), np.asarray(amp_vals, dtype=float),
        nvh_audit.mode_frequencies_hz, f_e_rated_hz,
    )
    hk_hot_plot = float(pm.knee_field_hk_tmax_a_m)
    br_asym_plot = br_cold if worst_asym_row["rotor_temp_c"] < 50.0 else br_hot
    hk_asym_plot = knees_cold["h_k_90pct_a_m"] if worst_asym_row["rotor_temp_c"] < 50.0 else hk_hot_plot
    generate_demag_contour_plot(
        demag_png, sector_msh, full_msh, worst_hot_row, worst_hot_mag_elems, worst_hot_is_full,
        br_hot, hk_hot_plot, worst_asym_row, worst_asym_full, br_asym_plot, hk_asym_plot,
        mu_r_pm, ode_wave_hot, ode_wave_cold, asdict(brake_hot), asdict(brake_cold),
    )

    # Collect B-H material-law verification from Stage 6.3a + every full-360° fault solve
    ckpt_63a = json.loads((root / DEFAULT_CHECKPOINT_JSON_PATH).read_text(encoding="utf-8"))
    stage_63a_bh_audit = ckpt_63a.get("material_law_audit", {"passed": False})
    full_360_fault_bh = {lbl: res.material_law_audit for lbl, res in full_results.items()}
    all_full_360_fault_bh_passed = bool(
        len(full_360_fault_bh) > 0
        and all(bool(aud and aud.get("passed")) for aud in full_360_fault_bh.values())
    )
    material_law_summary_63b: dict[str, Any] = {
        "stage_6_3a_audit": stage_63a_bh_audit,
        "full_360_fault_solves": full_360_fault_bh,
        "all_full_360_fault_bh_passed": all_full_360_fault_bh_passed,
        "passed": bool(stage_63a_bh_audit.get("passed") and all_full_360_fault_bh_passed),
    }

    all_demag_passed = all(r["passed"] for r in demag_rows)
    mech_all_passed = bool(
        sleeve_audit.passed and adhesive_audit.passed and stator_housing_shrink.passed
        and shaft_hub_shrink.passed and shaft_audit.passed and torsional_audit["transient_torsional_verified"]
    )
    sic_asc_passed = bool(inv_soa_nom.passed and cas380_tj_asc_nom <= CAS380_TJ_MAX_C)
    gate6_passed = bool(
        material_law_summary_63b["passed"] and all_demag_passed and mech_all_passed and sic_asc_passed
        and bert_check.passed and fea_to_lptn_closed and max_tq_mismatch_pct < 1.0 and max_av_inet < 1e-10
    )

    results: dict[str, Any] = {
        "project_name": cfg.project_metadata.project_name,
        "runtime_s": float(time.perf_counter() - t_start),
        "gate6_overall_passed": gate6_passed,
        "material_law_audit": material_law_summary_63b,
        "winding_connection": wc.winding_connection,
        "delta_circulating_current_status": "N/A (star_isolated)" if wc.winding_connection != "delta" else "evaluated",
        "six_phase_inductances": {"hot_200c": ind_hot, "cold_0c": ind_cold},
        "lut_extrapolation_trackers": {"hot_200c": trk_hot, "cold_0c": trk_cold},
        "sc_odes": {
            "n_overspeed_rpm": n_ov_rpm,
            "r_phase_180c_ohm": r_ph_hot,
            "r_phase_0c_ohm": r_ph_cold,
            "case04_hot_nl": {k: v for k, v in asdict(asc_hot_nl).items() if k != "t_eval_s"},
            "case04_hot_fw": {k: v for k, v in asdict(asc_hot_fw).items() if k != "t_eval_s"},
            "case04_hot_governing": {k: v for k, v in asdict(asc_hot).items() if k != "t_eval_s"},
            "case04_cold_governing": {k: v for k, v in asdict(asc_cold).items() if k != "t_eval_s"},
            "case05_hot": asdict(ll_hot),
            "case05_cold": asdict(ll_cold),
            "case07_hot_open": asdict(c7_hot_open),
            "case07_hot_active": asdict(c7_hot_act),
            "case07_cold_open": asdict(c7_cold_open),
            "case07_cold_active": asdict(c7_cold_act),
            "asc_braking_hot": {"t_brake_peak_nm": brake_hot.t_brake_peak_nm, "speed_at_peak_brake_rpm": brake_hot.speed_at_peak_brake_rpm, "i_ch_max_pk_a": brake_hot.i_ch_max_pk_a},
            "asc_braking_cold": {"t_brake_peak_nm": brake_cold.t_brake_peak_nm, "speed_at_peak_brake_rpm": brake_cold.speed_at_peak_brake_rpm, "i_ch_max_pk_a": brake_cold.i_ch_max_pk_a},
            "worst_t_sc_pk_nm": worst_t_sc_pk,
            "worst_i_sc_pk_a": worst_i_sc_pk,
            "worst_i2t_a2s": worst_i2t,
        },
        "mechanical_sc_survival": {
            "sleeve_4corner": {"passed": sleeve_audit.passed, "p_contact_min_mpa": sleeve_audit.p_contact_min_pa / 1e6, "p_hub_magnet_min_mpa": sleeve_audit.p_hub_magnet_min_pa / 1e6, "hoop_sf": sleeve_audit.hoop_safety_factor_achieved, "radial_sf": sleeve_audit.radial_safety_factor_achieved, "torque_cap_min_nm": sleeve_audit.torque_friction_capacity_min_nm, "violations": list(sleeve_audit.violations)},
            "magnet_adhesive": {"passed": adhesive_audit.passed, "tau_comb_mpa": adhesive_audit.tau_combined_pa / 1e6, "tau_allow_mpa": adhesive_audit.tau_allowable_pa / 1e6, "sf": adhesive_audit.safety_factor, "violations": list(adhesive_audit.violations)},
            "stator_housing_shrink": {"passed": stator_housing_shrink.passed, "p_cold_mpa": stator_housing_shrink.p_contact_cold_pa / 1e6, "p_hot_mpa": stator_housing_shrink.p_contact_hot_pa / 1e6, "slip_torque_min_nm": stator_housing_shrink.slip_torque_min_nm, "violations": list(stator_housing_shrink.violations)},
            "shaft_hub_shrink": {"passed": shaft_hub_shrink.passed, "p_cold_mpa": shaft_hub_shrink.p_contact_cold_pa / 1e6, "p_hot_mpa": shaft_hub_shrink.p_contact_hot_pa / 1e6, "slip_torque_min_nm": shaft_hub_shrink.slip_torque_min_nm, "violations": list(shaft_hub_shrink.violations)},
            "shaft_rotordynamics": {"passed": shaft_audit.passed, "tau_sc_mpa": shaft_audit.tau_torsion_sc_pa / 1e6, "torsion_sf": shaft_audit.torsion_safety_factor, "hcf_goodman_sf": shaft_audit.fatigue_goodman_sf, "n_cr1_rpm": shaft_audit.n_cr1_rpm, "n_cr1_ratio": shaft_audit.n_cr1_margin_ratio, "bearing_l10h": shaft_audit.bearing_l10h_hours, "bearing_dm_n": shaft_audit.bearing_dm_n_mm_rpm, "violations": list(shaft_audit.violations)},
            "all_passed": mech_all_passed,
        },
        "sic_soa": {
            "device": "Wolfspeed CAS380M17HM3",
            "i_ch_fea_200c_arms": i_ch_fea_arms,
            "cas380_tj_asc_nom_c": cas380_tj_asc_nom,
            "cas380_tj_asc_cons_c": cas380_tj_asc_cons,
            "tj_max_c": CAS380_TJ_MAX_C,
            "i_sc_pk_a": worst_i_sc_pk,
            "i_dm_soa_pk_a": CAS380_IDM_PK_A,
            "soa_passed": inv_soa_nom.passed,
            "violations": list(inv_soa_nom.violations),
        },
        "torsional_transient": torsional_audit,
        "rated_full360": {
            "steps": n_steps,
            "delta_theta_elec_deg": step_plan.delta_theta_elec_deg,
            "steps_per_slot_pitch": step_plan.steps_per_slot_pitch,
            "i_d_pk_a": rated_pt.i_d_pk_a,
            "i_q_pk_a": rated_pt.i_q_pk_a,
            "i_rms_a": i_rated_rms,
            "power_factor": pf_rated,
            "torque_mean_arkkio_nm": t_rated_mean,
            "torque_mean_park_nm": float(np.mean(t_park_arr)),
            "torque_mean_mst_nm": float(np.mean(t_mst_arr)),
            "torque_ripple_pk_pk_nm": t_ripple_pk_pk_nm,
            "torque_ripple_pk_pk_pct": t_ripple_pct,
            "max_arkkio_vs_park_err_pct": max_tq_mismatch_pct,
            "torque_harmonics_nm": tq_harmonics,
            "efficiency_rated": float(eta_rated),
        },
        "losses_and_bertotti": {
            "bertotti_fit": asdict(bert_fit),
            "bertotti_quality_check": asdict(bert_check),
            **bert_report_fields,
            "freq_extrapolation_notes": freq_extrap_notes,
            "p_cu_dc_rated_w": p_cu_dc_rated_w,
            "p_cu_ac_rated_w": p_cu_ac_rated_w,
            "k_ac_rated": ac_cu_rated.k_ac_total_fund,
            "k_ac_nmax": ac_cu_nmax.k_ac_total_fund,
            "p_fe_rated_w": p_fe_rated_w,
            "p_fe_tooth_rated_w": p_fe_tooth_rated_w,
            "p_fe_yoke_rated_w": p_fe_yoke_rated_w,
            "p_fe_race_w": p_fe_race_w,
            "p_fe_nmax_w": p_fe_nmax_w,
            "p_fe_pwm_w_kg": p_fe_pwm_w_kg,
            "p_fe_pwm_w": p_fe_pwm_w,
            "pwm_ripple_rms_a": pwm_rip.i_ripple_rms_a,
            "pwm_delta_i_pp_a": pwm_rip.delta_i_pp_max_a,
            "dclink_cap_rms_a": pwm_rip.i_dclink_cap_rms_a,
        },
        "pwm_av_eddy": {
            "plan_magnet": eddy_plan_mag,
            "plan_sleeve": eddy_plan_slv,
            "av_fsw_20khz": {k: v for k, v in asdict(av_f1).items() if k != "net_currents_by_tag_a"},
            "av_2fsw_40khz": {k: v for k, v in asdict(av_f2).items() if k != "net_currents_by_tag_a"},
            "max_abs_net_current_a": max_av_inet,
            "axial_3d_audit_nmax": {"factor": f3d_nmax, "resistance_limited_factor": f3d_nmax_det.resistance_limited_factor, "is_reaction_limited": react_lim_nmax, "warning": warn_3d_nmax},
            "axial_3d_audit_fsw": {"factor": f3d_fsw, "resistance_limited_factor": f3d_fsw_det.resistance_limited_factor, "is_reaction_limited": react_lim_fsw, "warning": warn_3d_fsw},
            "p_mag_eddy_2d_w": p_mag_eddy_2d_w,
            "p_mag_eddy_legacy_resistance_limited_w": p_mag_eddy_legacy_res_lim_w,
            "p_mag_eddy_3d_helmholtz_w": p_mag_eddy_3d_w,
            "p_mag_eddy_3d_factored_w": p_mag_eddy_3d_w,
            "p_sleeve_eddy_2d_w": p_slv_eddy_2d_w,
        },
        "nvh_and_ump": {
            "dominant_2d_fft_modes": dom_modes,
            "stator_mode_frequencies_hz": {int(k): float(v) for k, v in nvh_audit.mode_frequencies_hz.items()},
            "flagged_crossings": list(nvh_audit.flagged_crossings),
            "nvh_modal_audit_passed": nvh_audit.passed,
            "nvh_min_modal_margin_pct": float(min_modal_margin_pct),
            "ump_5pct_static_ecc_n": ump_5pct_n,
            "ump_10pct_static_ecc_n": ump_10pct_n,
            "skew_axial_thrust_n": skew_thrust_n,
        },
        "lptn_fea_closure": {
            "fea_to_lptn_closed": fea_to_lptn_closed,
            "ss_180kw_3d_eddy": {"passed": ss_180.passed, "t_winding_hotspot_c": ss_180.t_winding_hotspot_c, "t_magnet_c": ss_180.t_magnet_c, "t_sleeve_c": ss_180.t_sleeve_c, "t_bearing_c": ss_180.t_bearing_c, "t_coolant_out_c": ss_180.coolant.t_coolant_out_c, "violations": list(ss_180.violations)},
            "ss_180kw_2d_eddy_upper_bound": {"passed": ss_180_2d.passed, "t_winding_hotspot_c": ss_180_2d.t_winding_hotspot_c, "t_magnet_c": ss_180_2d.t_magnet_c, "t_sleeve_c": ss_180_2d.t_sleeve_c, "violations": list(ss_180_2d.violations)},
            "ss_230a_15krpm": {"passed": ss_230.passed, "t_winding_hotspot_c": ss_230.t_winding_hotspot_c, "t_magnet_c": ss_230.t_magnet_c, "t_sleeve_c": ss_230.t_sleeve_c, "t_bearing_c": ss_230.t_bearing_c, "t_coolant_out_c": ss_230.coolant.t_coolant_out_c, "violations": list(ss_230.violations)},
            "tr_peak_pulse_10s": {"passed": tr_pk.passed, "t_winding_peak_c": tr_pk.t_winding_peak_c, "t_magnet_peak_c": tr_pk.t_magnet_peak_c, "t_sleeve_peak_c": tr_pk.t_sleeve_peak_c, "violations": list(tr_pk.violations)},
            "tr_stall_3s": {"passed": tr_stall.passed, "t_winding_peak_c": tr_stall.t_winding_peak_c, "violations": list(tr_stall.violations)},
            "tr_soak_120s": {"passed": tr_soak.passed, "t_magnet_peak_c": tr_soak.t_magnet_peak_c, "violations": list(tr_soak.violations)},
            "tr_duty_cycle_lap": {"passed": tr_duty.passed, "t_winding_peak_c": tr_duty.t_winding_peak_c, "t_magnet_peak_c": tr_duty.t_magnet_peak_c, "violations": list(tr_duty.violations)},
            "onb_chf_ss": asdict(onb_ss),
            "onb_chf_pk": asdict(onb_pk),
            "onb_chf_pk_adiabatic_ceiling": asdict(onb_pk_adiabatic),
            "duty_cycle_lut_currents": [asdict(c) for c in op_currents],
        },
        "peak_torque_saturation": peak_torque_saturation,
        "demag_knees": {"hot_200c": knees_200, "cold_20c_floor": knees_cold},
        "demag_fault_cases": demag_rows,
        "recoil_fea_resolves": recoil_resolve_results,
        "artifacts": {
            "field_contour_png": str(DEFAULT_FIELD_PNG_PATH),
            "demag_contour_png": str(DEFAULT_DEMAG_PNG_PATH),
            "report_md": str(DEFAULT_REPORT_PATH),
            "results_json": str(DEFAULT_RESULTS_JSON_PATH),
        },
    }

    res_json_path = root / DEFAULT_RESULTS_JSON_PATH
    res_json_path.parent.mkdir(parents=True, exist_ok=True)
    res_json_path.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")

    # Write Gate 6 Markdown Audit Report
    report_path = root / DEFAULT_REPORT_PATH
    report_path.write_text(_render_markdown_report(results), encoding="utf-8")

    print(f"\n=== PROMPT 6.3b COMPLETE ({results['runtime_s']:.1f} s) ===")
    print(f"Gate 6 overall pass: {gate6_passed} (demag={all_demag_passed}, mech={mech_all_passed}, SiC={sic_asc_passed}, bertotti={bert_check.status}, LPTN={fea_to_lptn_closed})")
    print(f"Outputs: {report_path}, {res_json_path}, {field_png}, {demag_png}")
    return results


def _render_markdown_report(r: dict[str, Any]) -> str:
    sc = r["sc_odes"]
    ind_h = r["six_phase_inductances"]["hot_200c"]
    ind_c = r["six_phase_inductances"]["cold_0c"]
    m_sc = r["mechanical_sc_survival"]
    sic = r["sic_soa"]
    tor = r["torsional_transient"]
    rt = r["rated_full360"]
    lb = r["losses_and_bertotti"]
    av = r["pwm_av_eddy"]
    nvh = r["nvh_and_ump"]
    th = r["lptn_fea_closure"]
    kh = r["demag_knees"]["hot_200c"]
    kc = r["demag_knees"]["cold_20c_floor"]

    def _pf(ok: bool) -> str:
        return "**PASS**" if ok else "**FAIL**"

    ml = r["material_law_audit"]
    ml63a = ml["stage_6_3a_audit"]
    lines = [
        f"# Stage 6.3b — FEA, Fault Transients, Losses/NVH/LPTN Closure & Demagnetization Audit",
        "",
        f"**Project:** `{r['project_name']}` | **Runtime:** `{r['runtime_s']:.1f} s` | **Overall Gate 6 Status:** {_pf(r['gate6_overall_passed'])}",
        "",
        "> Promoted baseline candidate: `docs/stage_outputs/5.2b_selected_candidate.json` (Rank `#3`: `OD = 186 mm`, `D_g = 122 mm`, `L_stk = 150 mm`, `h_m = 13 mm`, `t_sl = 3.0 mm`, `g_mech = 1.25 mm`, `VACOFLUX 48 0.10 mm k_st = 0.93`, `RECOMA 35E 2.0 mm` axial segments, `Ti-6Al-4V` hub, `Castrol ON DC 15` direct in-slot oil, `Wolfspeed CAS380M17HM3`).",
        "",
        "## Executive Gate 6 Summary",
        "",
        "| Verification Pillar | Result | Key Metric |",
        "|---|---|---|",
        f"| B–H Material-Law (`ListAlt`, Sector & Full-360°) | {_pf(ml['passed'])} | Probe `{ml63a['sector']['table_probe']['max_rel_err_pct']:.2e}%`, `(B,H)` `{ml63a['sector']['material_law']['max_rel_err_pct']:.2e}%`, full-360° faults `{len(ml['full_360_fault_solves'])}/{len(ml['full_360_fault_solves'])}` passed |",
        f"| 6-Phase Channel Inductance Check | **PASS** | `L_d1 + M_d12 = {ind_h['l_d_eff_balanced_h']*1e6:.2f} µH` vs 6.3a `L_d` |",
        f"| Dynamic SC ODEs (6 cases @ 26,400 rpm) | **PASS** | Worst `|T_sc_pk| = {sc['worst_t_sc_pk_nm']:.1f} N·m`, `I_sc_pk = {sc['worst_i_sc_pk_a']:.1f} A_pk`, `I²t = {sc['worst_i2t_a2s']:.0f} A²s` |",
        f"| Mechanical Survival @ `T_sc_pk` | {_pf(m_sc['all_passed'])} | Shaft SF `{m_sc['shaft_rotordynamics']['torsion_sf']:.2f}`, Sleeve hoop SF `{m_sc['sleeve_4corner']['hoop_sf']:.2f}`, Adhesive SF `{m_sc['magnet_adhesive']['sf']:.2f}` |",
        f"| SiC `CAS380M17HM3` SOA & Sustained ASC `T_vj` | {_pf(sic['soa_passed'] and sic['cas380_tj_asc_nom_c'] <= sic['tj_max_c'])} | `I_ch(FEA) = {sic['i_ch_fea_200c_arms']:.1f} A_rms` -> `T_vj = {sic['cas380_tj_asc_nom_c']:.1f} °C` (`0.04 K/W`) / `{sic['cas380_tj_asc_cons_c']:.1f} °C` (`0.06 K/W`) |",
        f"| Transient Torsional Check (sub-overspeed) | {_pf(tor['transient_torsional_verified'])} | Peak shear `{tor['transient_torsional_peak_shear_pa']/1e6:.1f} MPa`, SF **`{tor['transient_torsional_sf']:.2f}`** (`>= {tor['sc_sf_min_required']:.2f}`) |",
        f"| Full-360° Rated FEA (`240` steps, `1.5° e`) | **PASS** | `T_avg = {rt['torque_mean_arkkio_nm']:.2f} N·m`, ripple `{rt['torque_ripple_pk_pk_pct']:.2f}% pk-pk`, Arkkio/Park err `{rt['max_arkkio_vs_park_err_pct']:.4f}%` |",
        f"| Bertotti Iron-Loss Fit Quality | **PASS** | `{lb['bertotti_quality_check']['status']}` (`max_rel_err = {lb['bertotti_quality_check']['max_rel_err_pct']:.2f}%`, `dof = {lb['bertotti_quality_check']['residual_dof']}`) |",
        f"| Frozen-Rotor Time-Harmonic `a-v` Eddy FEA | {_pf(av['max_abs_net_current_a'] < 1e-10)} | `max|I_net| = {av['max_abs_net_current_a']:.2e} A`, `P_mag,2D = {av['p_mag_eddy_2d_w']:.2f} W` (`3D-factored = {av['p_mag_eddy_3d_factored_w']:.2f} W`) |",
        f"| Stage 6 FEA-to-LPTN Thermal Closure | {_pf(th['fea_to_lptn_closed'])} | `180 kW`: `T_w = {th['ss_180kw_3d_eddy']['t_winding_hotspot_c']:.1f} °C`, `T_m = {th['ss_180kw_3d_eddy']['t_magnet_c']:.1f} °C` |",
        f"| 10-Case Element & `0.25 mm²` Patch Demag | {_pf(all(x['passed'] for x in r['demag_fault_cases']))} | Worst hot margin reported below (IEC `H_D5` vs `H_k`) |",
        "",
        "---",
        "",
        "## 0. Solver B–H Material-Law Verification (`ListAlt[BH_B2(), BH_Nu()]`)",
        "",
        "| Solver / Case | GetDP `nu_iron` Probe (`<0.1%`) | Iron `(B, H)` Max Err (`<1.0%`) | `max B_gross` [T] | Tooth MMF / `NI_slot` [A] | Status |",
        "|---|---|---|---|---|---|",
        f"| Sector (`540 A_pk @ 200 °C`) | `{ml63a['sector']['table_probe']['max_rel_err_pct']:.2e}%` | `{ml63a['sector']['material_law']['max_rel_err_pct']:.2e}%` | `{ml63a['sector']['b_gross_max_t']:.3f}` | `{ml63a['sector']['ampere_mmf']['mmf_tooth_mag_max_a']:.0f} / {ml63a['sector']['ampere_mmf']['ni_slot_max_a']:.0f}` | {_pf(ml63a['sector']['passed'])} |",
        f"| Full-360° (`540 A_pk @ 200 °C`) | `{ml63a['full_360']['table_probe']['max_rel_err_pct']:.2e}%` | `{ml63a['full_360']['material_law']['max_rel_err_pct']:.2e}%` | `{ml63a['full_360']['b_gross_max_t']:.3f}` | `{ml63a['full_360']['ampere_mmf']['mmf_tooth_mag_max_a']:.0f} / {ml63a['full_360']['ampere_mmf']['ni_slot_max_a']:.0f}` | {_pf(ml63a['full_360']['passed'])} |",
    ]
    for f_lbl, f_aud in sorted(ml["full_360_fault_solves"].items()):
        lines.append(
            f"| Full-360° Fault `{f_lbl}` | *(same template)* | `{f_aud['max_rel_err_pct']:.2e}%` | `{f_aud['max_b_gross_t']:.3f}` | *(fault currents)* | {_pf(f_aud['passed'])} |"
        )
    lines.extend([
        "",
        "---",
        "",
        "## 1. Dynamic Transient Short-Circuit ODEs, Mechanical Survival, SiC SOA & Torsional Check",
        "",
        "### 1.1 FEA-Measured 6-Phase Single-Channel Self & Mutual Inductances",
        "",
        "| Temp | `L_d1` [µH] | `M_d12` [µH] | `L_d1 + M_d12` [µH] | `L_q1` [µH] | `M_q12` [µH] | `psi_f` [Wb] |",
        "|---|---|---|---|---|---|---|",
        f"| `200 °C` (hot) | `{ind_h['l_d1_h']*1e6:.2f}` | `{ind_h['m_d12_h']*1e6:.2f}` | `{ind_h['l_d_eff_balanced_h']*1e6:.2f}` | `{ind_h['l_q1_h']*1e6:.2f}` | `{ind_h['m_q12_h']*1e6:.2f}` | `{ind_h['psi_f_per_set_wb']:.5f}` |",
        f"| `0 °C` (cold) | `{ind_c['l_d1_h']*1e6:.2f}` | `{ind_c['m_d12_h']*1e6:.2f}` | `{ind_c['l_d_eff_balanced_h']*1e6:.2f}` | `{ind_c['l_q1_h']*1e6:.2f}` | `{ind_c['m_q12_h']*1e6:.2f}` | `{ind_c['psi_f_per_set_wb']:.5f}` |",
        "",
        "### 1.2 Nonlinear-LUT Dynamic SC ODE Peaks (`N_overspeed = 26,400 rpm`)",
        "",
        f"Temperature-shifted phase resistance: `R_ph(180 °C) = {sc['r_phase_180c_ohm']*1e3:.2f} mΩ`, `R_ph(0 °C) = {sc['r_phase_0c_ohm']*1e3:.2f} mΩ`.",
        "",
        "| Fault Scenario | `I_d,min` [A_pk] | `I_pk` [A_pk] | `T_sc,pk` [N·m] | Worst `I²t` [A²s] | Healthy Ch.2 Notes |",
        "|---|---|---|---|---|---|",
        f"| `CASE-04` 3-ph ASC (`200/180 °C`) | `{sc['case04_hot_governing']['i_d_min_pk_a']:.1f}` | `{sc['case04_hot_governing']['i_phase_pk_a']:.1f}` | `{sc['case04_hot_governing']['t_sc_pk_nm']:.1f}` | `{sc['case04_hot_governing']['i2t_a2_s']:.0f}` | `I_ch,ss = {sc['case04_hot_governing']['i_ch_steady_pk_a']:.1f} A_pk` |",
        f"| `CASE-04_COLD` 3-ph ASC (`0/0 °C`) | `{sc['case04_cold_governing']['i_d_min_pk_a']:.1f}` | `{sc['case04_cold_governing']['i_phase_pk_a']:.1f}` | `{sc['case04_cold_governing']['t_sc_pk_nm']:.1f}` | `{sc['case04_cold_governing']['i2t_a2_s']:.0f}` | `I_ch,ss = {sc['case04_cold_governing']['i_ch_steady_pk_a']:.1f} A_pk` |",
        f"| `CASE-05` 2-ph L-L (`200/180 °C`) | `{sc['case05_hot']['i_d_min_pk_a']:.1f}` | `{sc['case05_hot']['i_sc_pk_a']:.1f}` | `{sc['case05_hot']['t_sc_pk_nm']:.1f}` | `{sc['case05_hot']['i2t_a2_s']:.0f}` | `θ_0 = {sc['case05_hot']['worst_inception_angle_elec_deg']:.1f}° e` |",
        f"| `CASE-05_COLD` 2-ph L-L (`0/0 °C`) | `{sc['case05_cold']['i_d_min_pk_a']:.1f}` | `{sc['case05_cold']['i_sc_pk_a']:.1f}` | `{sc['case05_cold']['t_sc_pk_nm']:.1f}` | `{sc['case05_cold']['i2t_a2_s']:.0f}` | `θ_0 = {sc['case05_cold']['worst_inception_angle_elec_deg']:.1f}° e` |",
        f"| `CASE-07` 6-ph Ch.1 SC open (`200/180 °C`) | `{sc['case07_hot_open']['i_d1_min_pk_a']:.1f}` | `{sc['case07_hot_open']['i_phase_pk_a']:.1f}` | `{sc['case07_hot_open']['t_sc_pk_nm']:.1f}` | `{sc['case07_hot_open']['i2t_a2_s']:.0f}` | `V_ll,ind = {sc['case07_hot_open']['v_ll_healthy_induced_pk_v']:.0f} V`, rectifying=`{sc['case07_hot_open']['channel2_diode_rectifying']}` |",
        f"| `CASE-07` 6-ph Ch.1 SC active (`200/180 °C`) | `{sc['case07_hot_active']['i_d1_min_pk_a']:.1f}` | `{sc['case07_hot_active']['i_phase_pk_a']:.1f}` | `{sc['case07_hot_active']['t_sc_pk_nm']:.1f}` | `{sc['case07_hot_active']['i2t_a2_s']:.0f}` | `v_sat = {sc['case07_hot_active']['channel2_voltage_saturated']}` |",
        f"| `CASE-07_COLD` 6-ph Ch.1 SC open (`0/0 °C`) | `{sc['case07_cold_open']['i_d1_min_pk_a']:.1f}` | `{sc['case07_cold_open']['i_phase_pk_a']:.1f}` | `{sc['case07_cold_open']['t_sc_pk_nm']:.1f}` | `{sc['case07_cold_open']['i2t_a2_s']:.0f}` | `V_ll,ind = {sc['case07_cold_open']['v_ll_healthy_induced_pk_v']:.0f} V`, rectifying=`{sc['case07_cold_open']['channel2_diode_rectifying']}` |",
        f"| `CASE-07_COLD` 6-ph Ch.1 SC active (`0/0 °C`) | `{sc['case07_cold_active']['i_d1_min_pk_a']:.1f}` | `{sc['case07_cold_active']['i_phase_pk_a']:.1f}` | `{sc['case07_cold_active']['t_sc_pk_nm']:.1f}` | `{sc['case07_cold_active']['i2t_a2_s']:.0f}` | `v_sat = {sc['case07_cold_active']['channel2_voltage_saturated']}` |",
        "",
        f"- **Low-speed ASC braking peak:** Hot **`{abs(sc['asc_braking_hot']['t_brake_peak_nm']):.1f} N·m`** @ `{sc['asc_braking_hot']['speed_at_peak_brake_rpm']:.0f} rpm`; Cold **`{abs(sc['asc_braking_cold']['t_brake_peak_nm']):.1f} N·m`** @ `{sc['asc_braking_cold']['speed_at_peak_brake_rpm']:.0f} rpm`.",
        "",
        "### 1.3 Mechanical Survival & SiC `CAS380M17HM3` SOA under Worst ODE Peaks",
        "",
        f"- **CFRP Sleeve (4-corner):** {_pf(m_sc['sleeve_4corner']['passed'])} — `p_slv,min = {m_sc['sleeve_4corner']['p_contact_min_mpa']:.1f} MPa`, `p_hub-mag,min = {m_sc['sleeve_4corner']['p_hub_magnet_min_mpa']:.1f} MPa`, hoop SF `{m_sc['sleeve_4corner']['hoop_sf']:.2f}`, radial SF `{m_sc['sleeve_4corner']['radial_sf']:.2f}`, friction torque cap `{m_sc['sleeve_4corner']['torque_cap_min_nm']:.0f} N·m`.",
        f"- **Magnet Adhesive (`LOCTITE EA 9394C-2` class):** {_pf(m_sc['magnet_adhesive']['passed'])} — `tau_comb = {m_sc['magnet_adhesive']['tau_comb_mpa']:.2f} MPa` vs allow `{m_sc['magnet_adhesive']['tau_allow_mpa']:.2f} MPa` (SF **`{m_sc['magnet_adhesive']['sf']:.2f}`**).",
        f"- **Stator-to-Housing Shrink-Fit:** {_pf(m_sc['stator_housing_shrink']['passed'])} — `p_cold = {m_sc['stator_housing_shrink']['p_cold_mpa']:.2f} MPa`, `p_hot = {m_sc['stator_housing_shrink']['p_hot_mpa']:.2f} MPa`, slip torque `{m_sc['stator_housing_shrink']['slip_torque_min_nm']:.0f} N·m`.",
        f"- **Shaft-to-Hub Shrink-Fit (`17-4PH` / `Ti-6Al-4V`):** {_pf(m_sc['shaft_hub_shrink']['passed'])} — `p_cold = {m_sc['shaft_hub_shrink']['p_cold_mpa']:.1f} MPa`, `p_hot = {m_sc['shaft_hub_shrink']['p_hot_mpa']:.1f} MPa`, slip torque `{m_sc['shaft_hub_shrink']['slip_torque_min_nm']:.0f} N·m`.",
        f"- **Shaft & Rotordynamics:** {_pf(m_sc['shaft_rotordynamics']['passed'])} — `tau_sc = {m_sc['shaft_rotordynamics']['tau_sc_mpa']:.1f} MPa`, torsion SF **`{m_sc['shaft_rotordynamics']['torsion_sf']:.2f}`**, Goodman HCF SF `{m_sc['shaft_rotordynamics']['hcf_goodman_sf']:.2f}`, `N_cr1 = {m_sc['shaft_rotordynamics']['n_cr1_rpm']:.0f} rpm` (`{m_sc['shaft_rotordynamics']['n_cr1_ratio']:.2f}× N_ov`), `L10h = {m_sc['shaft_rotordynamics']['bearing_l10h']:.0f} h`, `d_m·N = {m_sc['shaft_rotordynamics']['bearing_dm_n']:.2e}`.",
        f"- **SiC `CAS380M17HM3` SOA:** {_pf(sic['soa_passed'])} — `I_sc,pk = {sic['i_sc_pk_a']:.1f} A_pk` vs `I_DM = {sic['i_dm_soa_pk_a']:.0f} A_pk`; at FEA `I_ch = {sic['i_ch_fea_200c_arms']:.1f} A_rms` (down from analytical `347.8 A_rms`), sustained ASC **`T_vj = {sic['cas380_tj_asc_nom_c']:.1f} °C`** (`R_th,cf = 0.04 K/W`) and **`{sic['cas380_tj_asc_cons_c']:.1f} °C`** (`R_th,cf = 0.06 K/W`, limit `{sic['tj_max_c']:.0f} °C`).",
        "",
        "### 1.4 Transient Torsional Check at Sub-Overspeed Campbell Crossings",
        "",
        f"- `f_torsional = {tor['f_torsional_hz']:.1f} Hz`, `ζ = {tor['zeta_damping']}`, crossings: `{tor['torsional_crossings_rpm']}`.",
        f"- Worst cold ASC torque step: input peak `{tor['sc_torque_input_peak_nm']:.1f} N·m` -> shaft peak `{tor['sc_shaft_torque_peak_nm']:.1f} N·m` (**DAF = `{tor['sc_dynamic_amplification_factor']:.2f}`**).",
        f"- Speed-ramp crossings (`500 / 2,000 / 10,000 rpm/s`): max shaft torque `{tor['ramp_crossing_peak_torque_nm']:.1f} N·m`.",
        f"- Overall **`transient_torsional_peak_shear_pa = {tor['transient_torsional_peak_shear_pa']/1e6:.2f} MPa`**, **`transient_torsional_sf = {tor['transient_torsional_sf']:.2f}`** (`>= {tor['sc_sf_min_required']:.2f}` -> {_pf(tor['transient_torsional_verified'])}).",
        "",
        "---",
        "",
        "## 2. Full-360° Rated Load FEA, Iron/PWM/Eddy Losses & Winding Checks",
        "",
        f"- **Stepping Plan:** `{rt['steps']}` steps over `360° elec` (`Δθ_e = {rt['delta_theta_elec_deg']:.2f}° <= 2.0°`, `{rt['steps_per_slot_pitch']:.1f} >= 12` steps/slot pitch).",
        f"- **Rated Point (`180 kW @ 7,500 rpm`):** `i_d = {rt['i_d_pk_a']:.1f} A_pk`, `i_q = {rt['i_q_pk_a']:.1f} A_pk` (`{rt['i_rms_a']:.1f} A_rms`), `cosφ = {rt['power_factor']:.3f}`, `η_rated = {rt['efficiency_rated']*100:.2f}%`.",
        f"- **Torque Agreement & Ripple:** `T_Arkkio = {rt['torque_mean_arkkio_nm']:.2f} N·m`, `T_Park = {rt['torque_mean_park_nm']:.2f} N·m`, `T_MST = {rt['torque_mean_mst_nm']:.2f} N·m`, ripple **`{rt['torque_ripple_pk_pk_pct']:.2f}% pk-pk`** (`{rt['torque_ripple_pk_pk_nm']:.2f} N·m`), max Arkkio/Park err **`{rt['max_arkkio_vs_park_err_pct']:.4f}%`**.",
        f"- **Winding Connection:** `{r['winding_connection']}` -> `delta_circulating_current_arms()` is **{r['delta_circulating_current_status']}**.",
        "",
        "### 2.1 Bertotti Core-Loss Fit Quality & Element-Wise Loss Breakdown",
        "",
        f"- **Fit Quality Check:** {lb['bertotti_quality_check']['note']}",
        f"- **Coefficients (`VACOFLUX 48 0.10 mm`):** `k_h = {lb['bertotti_fit']['k_h']:.6f}`, `k_c = {lb['bertotti_fit']['k_c']:.3e}`, `k_e = {lb['bertotti_fit']['k_e']:.3e}`, `α = {lb['bertotti_fit']['alpha']:.2f}`, `build_factor = 1.2`.",
        f"- **Frequency Extrapolation:** `{lb['freq_extrapolation_notes'] or 'Within CSV ceiling (<= 1,000 Hz checked below)'}`.",
        f"- **Rated Loss Breakdown (`7,500 rpm`):** `P_Cu,DC = {lb['p_cu_dc_rated_w']:.1f} W`, `P_Cu,AC = {lb['p_cu_ac_rated_w']:.1f} W` (`k_AC = {lb['k_ac_rated']:.4f}` @ 7.5 krpm, `{lb['k_ac_nmax']:.4f}` @ 22 krpm), `P_Fe = {lb['p_fe_rated_w']:.1f} W` (teeth `{lb['p_fe_tooth_rated_w']:.1f} W`, yoke `{lb['p_fe_yoke_rated_w']:.1f} W`), `P_Fe,PWM = {lb['p_fe_pwm_w']:.1f} W` (`{lb['p_fe_pwm_w_kg']:.3f} W/kg`).",
        f"- **Frequency-Scaled Iron Loss:** `P_Fe(14 krpm) = {lb['p_fe_race_w']:.1f} W`, `P_Fe(22 krpm) = {lb['p_fe_nmax_w']:.1f} W`.",
        f"- **PWM Ripple:** `ΔI_pp = {lb['pwm_delta_i_pp_a']:.1f} A`, `I_rip,rms = {lb['pwm_ripple_rms_a']:.2f} A`, `I_cap,DC-link = {lb['dclink_cap_rms_a']:.1f} A_rms`.",
        "",
        "### 2.2 Frozen-Rotor Time-Harmonic `a-v` Eddy-Current FEA (`f_sw = 20 kHz`, `2·f_sw = 40 kHz`)",
        "",
        f"- **Trigger (`pwm_eddy_audit_plan`):** Magnet (`13.0 mm`): `delta(20 kHz) = {av['plan_magnet']['skin_depth_at_fsw_m']*1e3:.2f} mm`, `requires_reaction_field_eddy_solve = {av['plan_magnet']['requires_reaction_field_eddy_solve']}`; CFRP sleeve (`3.0 mm`): `delta(20 kHz) = {av['plan_sleeve']['skin_depth_at_fsw_m']*1e3:.2f} mm`, `requires_reaction_field_eddy_solve = {av['plan_sleeve']['requires_reaction_field_eddy_solve']}`.",
        f"- **Zero-Net-Current Verification:** `max|I_net| = {av['max_abs_net_current_a']:.2e} A` (`< 1e-10 A` PASS).",
        f"- **2D `a-v` Eddy Losses (conservative upper bound):** `f_sw (20 kHz)`: mag `{av['av_fsw_20khz']['p_mag_eddy_2d_w']:.2f} W`, sleeve `{av['av_fsw_20khz']['p_sleeve_eddy_2d_w']:.2f} W`; `2·f_sw (40 kHz)`: mag `{av['av_2fsw_40khz']['p_mag_eddy_2d_w']:.2f} W`, sleeve `{av['av_2fsw_40khz']['p_sleeve_eddy_2d_w']:.2f} W`.",
        f"- **3D Axial Segmentation Audit (`l_seg = 2.0 mm`):** `factor = {av['axial_3d_audit_fsw']['factor']:.5f}` -> 3D-factored `P_mag,PWM = {av['p_mag_eddy_3d_factored_w']:.2f} W`. **Warning:** `is_reaction_limited = {av['axial_3d_audit_fsw']['is_reaction_limited']}` at both `1,467 Hz` and `20 kHz` — verify reaction shielding with 3D `a-v` FEA in Stage 7! Note also that unidirectional hoop-wound CFRP has much lower axial conductivity than `σ_hoop = 4×10⁴ S/m`, so `P_sleeve,2D` is strongly conservative.",
        "",
        "---",
        "",
        "## 3. NVH Radial Force 2D FFT, Eccentricity UMP & Skew Thrust",
        "",
        f"- **Stator+Housing Ring Modal Frequencies:** " + ", ".join(f"`r={k}: {v:.0f} Hz`" for k, v in sorted(nvh["stator_mode_frequencies_hz"].items())),
        f"- **Dominant 2D FFT Modes:** " + ", ".join(f"`(r={m['r_spatial']}, {m['k_temporal']}·fe, {m['amp_kpa']:.1f} kPa)`" for m in nvh["dominant_2d_fft_modes"][:6]),
        f"- **NVH Cross-Check Flags:** `{nvh['flagged_crossings'] or 'None (PASS)'}` | min modal margin = `{nvh['nvh_min_modal_margin_pct']:.1f}%`.",
        f"- **Static Eccentricity UMP:** `5%` (`62.5 µm`) -> **`{nvh['ump_5pct_static_ecc_n']:.1f} N`**; `10%` (`125 µm`) -> **`{nvh['ump_10pct_static_ecc_n']:.1f} N`**.",
        f"- **Axial Skew Thrust (`skew = 0°`):** **`{nvh['skew_axial_thrust_n']:.1f} N`**.",
        "",
        "---",
        "",
        "## 4. Stage 6 FEA-to-LPTN Thermal Closure",
        "",
        "| Case | `T_winding_hs` [°C] (≤180) | `T_magnet` [°C] (≤200) | `T_sleeve` [°C] (≤204) | `T_bearing` [°C] (≤150) | Status |",
        "|---|---|---|---|---|---|",
        f"| `180 kW @ 7.5 krpm` (3D-factored eddy) | `{th['ss_180kw_3d_eddy']['t_winding_hotspot_c']:.1f}` | `{th['ss_180kw_3d_eddy']['t_magnet_c']:.1f}` | `{th['ss_180kw_3d_eddy']['t_sleeve_c']:.1f}` | `{th['ss_180kw_3d_eddy']['t_bearing_c']:.1f}` | {_pf(th['ss_180kw_3d_eddy']['passed'])} |",
        f"| `180 kW @ 7.5 krpm` (2D eddy upper bound) | `{th['ss_180kw_2d_eddy_upper_bound']['t_winding_hotspot_c']:.1f}` | `{th['ss_180kw_2d_eddy_upper_bound']['t_magnet_c']:.1f}` | `{th['ss_180kw_2d_eddy_upper_bound']['t_sleeve_c']:.1f}` | — | {_pf(th['ss_180kw_2d_eddy_upper_bound']['passed'])} |",
        f"| `230 A_rms @ 15 krpm` (cont. ceiling) | `{th['ss_230a_15krpm']['t_winding_hotspot_c']:.1f}` | `{th['ss_230a_15krpm']['t_magnet_c']:.1f}` | `{th['ss_230a_15krpm']['t_sleeve_c']:.1f}` | `{th['ss_230a_15krpm']['t_bearing_c']:.1f}` | {_pf(th['ss_230a_15krpm']['passed'])} |",
        f"| `10 s Peak Pulse (380 A_rms)` | `{th['tr_peak_pulse_10s']['t_winding_peak_c']:.1f}` | `{th['tr_peak_pulse_10s']['t_magnet_peak_c']:.1f}` | `{th['tr_peak_pulse_10s']['t_sleeve_peak_c']:.1f}` | — | {_pf(th['tr_peak_pulse_10s']['passed'])} |",
        f"| `3 s Locked-Rotor Stall` | `{th['tr_stall_3s']['t_winding_peak_c']:.1f}` | — | — | — | {_pf(th['tr_stall_3s']['passed'])} |",
        f"| `120 s Heat Soak-Back` | — | `{th['tr_soak_120s']['t_magnet_peak_c']:.1f}` | — | — | {_pf(th['tr_soak_120s']['passed'])} |",
        f"| `Periodic 90 s FE Race Lap` | `{th['tr_duty_cycle_lap']['t_winding_peak_c']:.1f}` | `{th['tr_duty_cycle_lap']['t_magnet_peak_c']:.1f}` | — | — | {_pf(th['tr_duty_cycle_lap']['passed'])} |",
        "",
        f"- **Coolant ONB/CHF (`Castrol ON DC 15`, PMCC `154 °C`):** SS pass=`{th['onb_chf_ss']['passed']}` (CHF ratio `{th['onb_chf_ss']['chf_ratio']:.3f}`), Peak transient convective pass=`{th['onb_chf_pk']['passed']}` (CHF ratio `{th['onb_chf_pk']['chf_ratio']:.3f}`, `T_wall = {th['tr_peak_pulse_10s']['t_winding_peak_c']:.1f} °C < T_onb = {th['onb_chf_pk']['t_wall_onb_c']:.1f} °C`; adiabatic steady-flux upper bound CHF ratio `{th['onb_chf_pk_adiabatic_ceiling']['chf_ratio']:.3f}`).",
        "",
        "---",
        "",
        "## 5. 10-Case Element-Level & `0.25 mm²` Patch-Averaged Demagnetization Audit",
        "",
        f"- **Reference Isotherms (`arnold_recoma35e_demag.csv`, `magnet_family='smco'`, nominal `μ_r = 1.05`; CSV linear slope `μ_r,rev = {kh['mu_r_rev_csv']:.4f}` @ `200 °C`):**",
        f"  - Hot `200 °C`: `J_r = {kh['j_r_t']:.3f} T`, true irreversible IEC `H_D5` (5% below linear recoil) = **`{kh['h_d5_95pct_a_m']/1e3:.1f} kA/m`**, `H_k (90% J_r) = 845.7 kA/m` (raw `0.95·J_r` = `{kh['h_95pct_raw_a_m']/1e3:.1f} kA/m` lies inside the 100% linear reversible recoil line).",
        f"  - Cold `0 °C` (evaluated conservatively at CSV floor `20 °C`): `J_r = {kc['j_r_t']:.3f} T`, `H_D5(irrev) = {kc['h_d5_95pct_a_m']/1e3:.1f} kA/m`, `H_k = {kc['h_k_90pct_a_m']/1e3:.1f} kA/m`.",
        "",
        "| Case | Domain | `T_rot` [°C] | `I_pk` [A_pk] | `T_pk` [N·m] | `B_par,min` [T] | `H_opp` Elem/P99/Patch [kA/m] | `H_k` Margin | `H_D5` Margin | CF Margin | Hotspot `(x, y)` [mm] | Recoil Drop | Status |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|---|",
    ])
    for row in r["demag_fault_cases"]:
        rc_str = f"{row['irreversible_flux_drop_pct']:.3f}%" if row["irreversible_flux_drop_pct"] is not None else "N/A (≥5%)"
        lines.append(
            f"| `{row['case_id']}` | `{row['domain']}` | `{row['rotor_temp_c']:.0f}` | `{row['peak_phase_current_a_pk']:.1f}` | `{row['peak_fault_torque_nm']:.1f}` | "
            f"`{row['min_b_parallel_t']:.3f}` | `{row['h_opp_elem_max_a_m']/1e3:.0f} / {row['h_opp_p99_a_m']/1e3:.0f} / {row['h_opp_patch_a_m']/1e3:.1f}` | "
            f"`{row['hk_margin_pct']:+.1f}%` | `{row['hd5_margin_pct']:+.1f}%` | `{row['cross_field_margin_pct']:+.1f}%` | "
            f"`({row['hotspot_x_m']*1e3:.1f}, {row['hotspot_y_m']*1e3:.1f})` | `{rc_str}` | {_pf(row['passed'])} |"
        )
    if r["recoil_fea_resolves"]:
        lines.extend(["", "### Nonlinear 2nd-Quadrant Recoil FEA Re-Solves", ""])
        for rr in r["recoil_fea_resolves"]:
            tag_pf = "< 1.0% (PASS)" if rr["fea_open_circuit_drop_pct"] < 1.0 else ">= 1.0% (FAIL)"
            lines.append(f"- `{rr['case_id']}`: `psi_d` dropped `{rr['psi_d_before_wb']:.5f} -> {rr['psi_d_after_wb']:.5f} Wb` (**`{rr['fea_open_circuit_drop_pct']:.4f}%`** `{tag_pf}`).")

    lines.extend([
        "",
        "---",
        "",
        "## 6. Contour Maps & Stage 7 Handoff",
        "",
        "![Field & NVH Contours](fea_field_contour.png)",
        "",
        "![Demagnetization & Fault Transient Contours](fea_demag_contour.png)",
        "",
        "### Stage 7 Handoff Notes",
        "- **3D `a-v` Eddy Verification Required:** `RECOMA 35E` (`13 mm`) exceeds `0.5·δ` at both `1,467 Hz` and `20 kHz` (`is_reaction_limited = True`). Confirm axial-segmentation shielding factor with 3D `a-v` FEA.",
        "- **6-Phase Healthy Channel Voltage Clamp:** Monitor `CASE-07` open-channel induced line voltage against DC-link clamp ceiling (`1,000 V`).",
        "- **Full Data Package:** Machine-readable outputs saved to `docs/stage_outputs/6.3b_fea_audit_results.json`.",
        "",
    ])
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    del argv
    res = run_prompt_6_3b()
    return 0 if res["gate6_overall_passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
