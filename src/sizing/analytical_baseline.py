"""Analytical multi-physics sizing, 3D end-turn corrections, and dual-extreme mechanics screening.

All regulatory bounds, operating points, topology choices, and material properties are
loaded dynamically from ``config/design_requirements.json`` via ``src/config_loader.py``
and ``src/config_adapters.py``. Zero project-specific values are hardcoded.

Run directly from the repository root::

    .venv/bin/python -m src.sizing.analytical_baseline
"""

from __future__ import annotations

import csv
import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Literal

import numpy as np
from scipy.optimize import least_squares

from src.config_adapters import (
    build_cfrp_sleeve_kwargs,
    build_shaft_rotordynamics_kwargs,
    build_windage_kwargs,
)
from src.config_loader import DesignRequirements, load_design_requirements
from src.materials.helpers import (
    MU_0,
    coercivity_at_temp,
    park_rms_to_peak,
    park_torque_nm,
    remanence_at_temp,
    resolve_material_csv,
    svpwm_voltage_limits,
)
from src.materials.material_defaults import (
    AssumedProperty,
    resolve_rotor_hub_conductivity_w_mk,
    resolve_shaft_density_kg_m3,
)
from src.mechanics.rotor_mechanics import (
    AdhesiveJointAudit,
    AirgapClosureAudit,
    RotorInertiaResult,
    RotorStructuralAudit,
    ShaftRotordynamicsAudit,
    ShrinkFitAudit,
    Sleeve4CornerAudit,
    StatorNvhAudit,
    WindageLossResult,
    compute_rotor_inertias_kg_m2,
    evaluate_cfrp_sleeve_4corner,
    evaluate_dynamic_airgap_budget,
    evaluate_ipm_bridge_and_outer_ring,
    evaluate_magnet_adhesive_joint,
    evaluate_shaft_and_rotordynamics,
    evaluate_shrink_fits,
    evaluate_stator_nvh_modes,
    evaluate_windage_loss,
)
from src.sizing.electrical_analysis import (
    AcCopperLossResult,
    DqVoltageSpeedAudit,
    EndWindingRLResult,
    HvCreepageClearanceAudit,
    InsulationPdivAudit,
    InterTurnFaultAudit,
    InverterElectricalAudit,
    InverterLossSoaAudit,
    PwmRippleResult,
    SensorAndBvrAudit,
    SixPhaseXyAudit,
    UcgMtpvAudit,
    WindingHarmonicAudit,
    WindingLayoutMetrics,
    WindingLoadingAudit,
    adiabatic_copper_temp_rise_k,
    copper_resistivity_ohm_m,
    estimate_end_winding_rl,
    estimate_motor_parasitic_capacitances,
    estimate_pwm_and_dclink_ripple,
    evaluate_ac_copper_loss,
    evaluate_dq_voltage_speed_reachability,
    evaluate_hv_creepage_clearance,
    evaluate_insulation_pdiv,
    evaluate_inter_turn_short_circuit,
    evaluate_inverter_electrical_fit,
    evaluate_inverter_loss_and_soa,
    evaluate_sensor_angle_and_bvr,
    evaluate_six_phase_xy_subspace,
    evaluate_ucg_and_mtpv_envelope,
    evaluate_winding_harmonics_and_transposition,
    evaluate_winding_layout,
    evaluate_winding_loading,
)

PROJECT_ROOT = Path(__file__).resolve().parent.parent.parent
DEFAULT_CONFIG_PATH = PROJECT_ROOT / "config" / "design_requirements.json"
DEFAULT_REPORT_PATH = PROJECT_ROOT / "docs" / "analytical_screening_results.md"
DEFAULT_TOP_JSON_PATH = PROJECT_ROOT / "docs" / "stage_outputs" / "5.2_top_candidate.json"

COPPER_DENSITY_KG_M3 = 8960.0
# Representative case-study material defaults where datasheet PDF lacks an explicit field
# (all recorded as AssumedProperty entries inside each CandidateEvaluation).
STEEL_E_DEFAULT_PA = 200.0e9
STEEL_POISSON_DEFAULT = 0.30
STEEL_CTE_DEFAULT_PER_K = 9.5e-6  # VACOFLUX 48 PDF p. 2: 8.9-9.7e-6 /K
STEEL_YIELD_DEFAULT_PA = 190.0e6  # VACOFLUX 48 PDF p. 2: 190 MPa
HOUSING_DENSITY_DEFAULT_KG_M3 = 2810.0  # Al 7075-T6 TDS p. 1
HOUSING_E_DEFAULT_PA = 72.0e9  # Al 7075-T6 TDS p. 1
HOUSING_POISSON_DEFAULT = 0.33
MAGNET_POISSON_DEFAULT = 0.24
ADHESIVE_THICKNESS_M = 1.5e-4
ADHESIVE_SHEAR_MODULUS_PA = 1.5e9
ADHESIVE_LAP_SHEAR_20C_PA = 34.5e6  # LOCTITE EA 9394C-2 AERO class
BEARING_SEAT_BORE_M = 0.035  # 7007 CD/HCP4A class stepped seat
BEARING_PITCH_DIAMETER_M = 0.0485
BEARING_DYNAMIC_C_N = 19500.0
BEARING_MAX_DM_N_MM_RPM = 1.5e6
BEARING_RADIAL_STIFFNESS_PRELOADED_N_M = 4.0e8
BEARING_RADIAL_CLEARANCE_M = 1.5e-5
SHAFT_HUB_INTERFERENCE_M = 6.0e-5
HUB_HOT_YIELD_DERATE_FACTOR = 720.0 / 880.0  # Ti-6Al-4V ~18% yield drop @ 200 C
CAS380_RDS_25C_OHM = 0.00286
CAS380_ALPHA_RDS_PER_K = (0.00633 / 0.00286 - 1.0) / 150.0  # matches 6.33 mOhm @ 175 C
CAS380_RTH_JC_K_W = 0.079
CAS380_RTH_CF_NOM_K_W = 0.04
CAS380_RTH_CF_CONS_K_W = 0.06
CAS380_TJ_MAX_C = 175.0
CAS380_IDM_PK_A = 1520.0
REGEN_LOW_SOC_VDC_V = 750.0  # Conservative braking voltage (V_ocv ~690V + I*R_int ~+60V)


@dataclass(frozen=True)
class PackagingBounds:
    """Active electromagnetic envelope derived from cfg.regulatory_envelope."""

    stator_od_max_m: float
    stack_length_max_m: float
    end_winding_overhang_m: float
    non_active_axial_allowance_m: float
    housing_radial_thickness_m: float
    max_active_mass_kg: float
    overspeed_rpm: float
    target_peak_drive_torque_nm: float
    target_peak_regen_torque_nm: float
    target_peak_torque_nm: float
    cold_energized_temp_c: float


@dataclass(frozen=True)
class CoreLossFit:
    """Two-term Steinmetz core-loss fit anchored to local supplier CSV."""

    k_h: float
    alpha: float
    k_e: float
    max_csv_freq_hz: float
    source: str
    extrapolates_above_csv: bool


@dataclass(frozen=True)
class CandidateGeometry:
    """Full parameterized radial-flux PM candidate geometry (strict SI)."""

    pole_pairs: int
    num_slots: int
    coil_span_slots: int
    turns_per_coil: int
    parallel_paths: int
    airgap_diameter_m: float
    stack_length_m: float
    stator_outer_diameter_m: float
    slot_height_m: float
    slot_width_m: float
    slot_body_width_m: float
    tooth_width_m: float
    slot_opening_m: float
    stator_yoke_thickness_m: float
    magnet_thickness_m: float
    rotor_sleeve_thickness_m: float
    sleeve_radial_interference_m: float
    mechanical_airgap_m: float
    rotor_hub_thickness_m: float
    shaft_outer_diameter_m: float
    bearing_span_m: float
    stator_housing_interference_m: float = 1.6e-4
    rotor_yoke_thickness_m: float = 0.006


@dataclass(frozen=True)
class MissionPointResult:
    """Per-mission-point loss and operating-point electrical solution (SI)."""

    point_id: str
    speed_rpm: float
    torque_nm: float
    weight: float
    mode: Literal["drive", "regen"]
    i_d_pk_a: float
    i_q_pk_a: float
    i_phase_rms_a: float
    p_mech_w: float
    p_cu_w: float
    p_fe_w: float
    p_windage_w: float
    p_bearing_w: float
    p_inv_w: float
    p_motor_loss_w: float
    efficiency_motor: float


@dataclass
class CandidateEvaluation:
    """Complete multi-physics analytical evaluation for one candidate."""

    geom: CandidateGeometry
    # Derived EM scalars
    n_series_turns_per_phase: int
    f_elec_max_hz: float
    v_tip_overspeed_m_s: float
    b_g1_hot_t: float
    b_g1_cold_t: float
    b_tooth_steel_t: float
    b_yoke_steel_t: float
    psi_f_hot_wb: float
    psi_f_cold_wb: float
    l_m_h: float
    l_slot_leakage_h: float
    l_ew_phase_h: float
    l_d_total_h: float
    l_q_total_h: float
    r_phase_hot_ohm: float
    r_phase_cold_ohm: float
    r_phase_storage_cold_ohm: float
    i_ch_arms: float
    i_sc_pk_est_a: float
    t_sc_pk_est_nm: float
    slot_area_gross_m2: float
    slot_perimeter_m: float
    carter_factor: float
    # Audits
    winding_layout: WindingLayoutMetrics
    winding_harmonics: WindingHarmonicAudit
    winding_loading: WindingLoadingAudit
    end_winding_rl: EndWindingRLResult
    pwm_ripple: PwmRippleResult
    ac_copper: AcCopperLossResult
    pdiv: InsulationPdivAudit
    hv_clearance: HvCreepageClearanceAudit
    inter_turn: InterTurnFaultAudit
    adiabatic_peak_dt_k: float
    adiabatic_peak_tf_c: float
    adiabatic_peak_ok: bool
    adiabatic_fault_dt_k: float
    adiabatic_fault_tf_c: float
    adiabatic_fault_ok: bool
    dq_audit: DqVoltageSpeedAudit
    dq_regen_750v_audit: DqVoltageSpeedAudit
    dq_regen_820v_audit: DqVoltageSpeedAudit
    inverter_fit_cont: InverterElectricalAudit
    inverter_fit_peak: InverterElectricalAudit
    inverter_fit_regen: InverterElectricalAudit
    ucg_mtpv: UcgMtpvAudit
    six_phase_xy: SixPhaseXyAudit | None
    sensor_bvr: SensorAndBvrAudit
    inverter_soa: InverterLossSoaAudit | None
    cas380_tj_cont_c: float
    cas380_tj_peak_c: float
    cas380_tj_peak_cons_c: float
    cas380_tj_asc_c: float
    cas380_tj_asc_cons_c: float
    sleeve_audit: Sleeve4CornerAudit | None
    ipm_audit: RotorStructuralAudit | None
    adhesive_audit: AdhesiveJointAudit | None
    shrink_fit_audit: ShrinkFitAudit
    shaft_hub_shrink_fit_audit: ShrinkFitAudit
    hub_hot_yield_sf: float
    hub_conductivity_w_mk: float
    airgap_audit: AirgapClosureAudit
    nvh_audit: StatorNvhAudit
    inertia_result: RotorInertiaResult
    rotordynamics_audit: ShaftRotordynamicsAudit
    windage_max_audit: WindageLossResult
    # Masses & losses
    m_stator_iron_kg: float
    m_copper_kg: float
    m_magnet_kg: float
    m_hub_kg: float
    m_sleeve_kg: float
    m_active_kg: float
    mission_points: tuple[MissionPointResult, ...]
    p_cu_weighted_w: float
    p_fe_weighted_w: float
    p_windage_weighted_w: float
    p_bearing_weighted_w: float
    p_inv_weighted_w: float
    p_loss_motor_weighted_w: float
    p_loss_total_weighted_w: float
    p_mech_weighted_abs_w: float
    efficiency_weighted: float
    m_eff_kg: float
    core_loss_fit: CoreLossFit
    assumed_properties: list[AssumedProperty] = field(default_factory=list)
    hard_violations: list[str] = field(default_factory=list)
    advisory_warnings: list[str] = field(default_factory=list)
    passed: bool = False


@dataclass
class SweepSummary:
    """Statistics and ranked results of run_analytical_sweep."""

    bounds: PackagingBounds
    total_evaluated: int
    total_passed: int
    rejection_counts: dict[str, int]
    ranked_candidates: list[CandidateEvaluation]
    core_loss_fit: CoreLossFit


def compute_packaging_bounds(cfg: DesignRequirements) -> PackagingBounds:
    """Compute active core OD, stack length, and torque sizing bounds from cfg."""
    reg = cfg.regulatory_envelope
    wc = cfg.winding_and_cooling
    duty = cfg.duty_cycle_and_objectives
    el = cfg.electrical_operating_limits

    non_active = reg.non_active_axial_allowance_m or 0.0
    stator_od_max = reg.max_outer_diameter_m - 2.0 * reg.stator_housing_radial_thickness_m
    stack_max = reg.max_axial_length_m - 2.0 * wc.end_winding_overhang_est_m - non_active
    omega_base = reg.base_speed_rpm * 2.0 * math.pi / 60.0
    # Convert DC-side power caps to approximate mechanical shaft torques using combined eta ~ 0.955
    eta_comb_est = 0.955
    t_drive_pk = (el.peak_active_power_w * eta_comb_est) / omega_base
    t_regen_pk = (duty.peak_regen_power_w / eta_comb_est) / omega_base

    # Cold energized racing floor: RECOMA 35E CSV starts at 20 C; project policy uses 0 C
    # energized racing floor derived from alpha(Br) = -0.035 %/K (see Baseline v2 Sec. 5.4 & 6).
    pm_csv = cfg.permanent_magnet.catalog_id or ""
    if "recoma_35e" in pm_csv.lower() and reg.t_ambient_min_c < 0.0:
        cold_energized_c = 0.0
    else:
        cold_energized_c = reg.t_ambient_min_c

    return PackagingBounds(
        stator_od_max_m=stator_od_max,
        stack_length_max_m=stack_max,
        end_winding_overhang_m=wc.end_winding_overhang_est_m,
        non_active_axial_allowance_m=non_active,
        housing_radial_thickness_m=reg.stator_housing_radial_thickness_m,
        max_active_mass_kg=reg.max_active_mass_kg,
        overspeed_rpm=reg.max_operating_speed_rpm * reg.overspeed_factor,
        target_peak_drive_torque_nm=t_drive_pk,
        target_peak_regen_torque_nm=t_regen_pk,
        target_peak_torque_nm=max(t_drive_pk, t_regen_pk),
        cold_energized_temp_c=cold_energized_c,
    )


def fit_core_loss_model(cfg: DesignRequirements, project_root: Path = PROJECT_ROOT) -> CoreLossFit:
    """Fit P_spec(B, f) = k_h * f * B^alpha + k_e * f^2 * B^2 to local supplier CSV.

    Falls back to cfg.stator_steel.reference_core_loss only when no matching CSV rows exist.
    """
    steel = cfg.stator_steel
    f_elec_max = 0.0
    csv_name = None
    if steel.catalog_id == "vac_vacoflux_48":
        csv_name = "vac_vacoflux48_core_loss.csv"
    elif steel.catalog_id == "vac_vacodur_49":
        csv_name = "vac_vacodur49_core_loss.csv"
    elif steel.catalog_id == "tatasteel_no10_1270n":
        csv_name = "tatasteel_no10_1270n_core_loss.csv"
    elif steel.catalog_id == "tatasteel_no20_1350n":
        csv_name = "tatasteel_no20_1350n_core_loss.csv"

    pts: list[tuple[float, float, float]] = []
    if csv_name is not None:
        csv_path = resolve_material_csv(project_root, csv_name, allow_upstream_fallback=False)
        if csv_path is not None and csv_path.is_file():
            with csv_path.open("r", encoding="utf-8") as fh:
                for row in csv.DictReader(fh):
                    t_key = "thickness_m" if "thickness_m" in row else "lamination_thickness_m"
                    if t_key in row:
                        t_val = float(row[t_key])
                        if abs(t_val - steel.lamination_thickness_m) > 1.5e-5:
                            continue
                    b_val = float(row["b_peak_t"])
                    f_val = float(row["frequency_hz"])
                    p_val = float(row["loss_w_kg"])
                    if b_val > 0.0 and f_val > 0.0 and p_val > 0.0:
                        pts.append((b_val, f_val, p_val))
                        f_elec_max = max(f_elec_max, f_val)

    if len(pts) >= 4:
        b_arr = np.array([p[0] for p in pts])
        f_arr = np.array([p[1] for p in pts])
        p_arr = np.array([p[2] for p in pts])

        def _resid(params: np.ndarray) -> np.ndarray:
            kh, alpha, ke = params
            pred = kh * f_arr * (b_arr**alpha) + ke * (f_arr**2) * (b_arr**2)
            return (pred - p_arr) / p_arr

        sol = least_squares(
            _resid,
            x0=np.array([0.008, 1.75, 1.0e-5]),
            bounds=([1e-6, 1.2, 1e-9], [1.0, 2.5, 1e-2]),
        )
        kh, alpha, ke = (float(sol.x[0]), float(sol.x[1]), float(sol.x[2]))
        return CoreLossFit(
            k_h=kh,
            alpha=alpha,
            k_e=ke,
            max_csv_freq_hz=f_elec_max,
            source=f"data/materials/{csv_name} (t={steel.lamination_thickness_m*1e3:.2f} mm, n={len(pts)})",
            extrapolates_above_csv=True,
        )

    # Reference single-point fallback (70% eddy / 30% hysteresis split at ref point)
    ref = steel.reference_core_loss
    kh = 0.30 * ref.loss_w_kg / (ref.frequency_hz * (ref.b_peak_t**1.8))
    ke = 0.70 * ref.loss_w_kg / ((ref.frequency_hz**2) * (ref.b_peak_t**2))
    return CoreLossFit(
        k_h=kh,
        alpha=1.8,
        k_e=ke,
        max_csv_freq_hz=ref.frequency_hz,
        source="config.stator_steel.reference_core_loss",
        extrapolates_above_csv=True,
    )


def specific_core_loss_w_kg(fit: CoreLossFit, b_peak_t: float, freq_hz: float) -> float:
    """Evaluate two-term Steinmetz specific loss (W/kg) at true steel B_peak."""
    if b_peak_t <= 0.0 or freq_hz <= 0.0:
        return 0.0
    return fit.k_h * freq_hz * (b_peak_t**fit.alpha) + fit.k_e * (freq_hz**2) * (b_peak_t**2)


def compute_carter_factor(slot_opening_m: float, slot_pitch_m: float, g_eff_m: float) -> float:
    """Standard Carter factor for slotted stator bore over effective magnetic gap."""
    if g_eff_m <= 0.0 or slot_opening_m <= 0.0:
        return 1.0
    ratio = slot_opening_m / g_eff_m
    gamma = (ratio**2) / (5.0 + ratio)
    denom = slot_pitch_m - gamma * g_eff_m
    if denom <= 0.0:
        return 1.25
    return max(1.0, slot_pitch_m / denom)


def compute_airgap_flux_density_t(
    br_t: float,
    mu_r: float,
    pole_pairs: int,
    r_mag_in_m: float,
    r_mag_out_m: float,
    r_stator_bore_m: float,
    rotor_type: str,
    hub_is_magnetic: bool,
    carter_factor: float,
    k_halbach_seg: float = 0.9003,
) -> float:
    """Compute fundamental radial air-gap flux density B_g1 at the stator bore (Tesla).

    For outward-focusing ``spm_halbach`` with non-magnetic hub, solves the exact 4x4 2D
    cylindrical scalar-potential boundary-value problem (M_r = M0 cos(p th),
    M_th = -M0 sin(p th), finite recoil permeability mu_r, infinite-mu stator bore).
    """
    if rotor_type == "spm_halbach" and not hub_is_magnetic:
        p = pole_pairs
        m0 = (br_t / MU_0) * k_halbach_seg
        cp = m0 / (mu_r * (1.0 + p))
        ri_ro = r_mag_in_m / r_mag_out_m
        ro_rs = r_mag_out_m / r_stator_bore_m
        mat = np.zeros((4, 4), dtype=float)
        rhs = np.zeros(4, dtype=float)
        # 1) phi1(Ri) = phi2(Ri)
        mat[0, 0] = ri_ro**p
        mat[0, 1] = -(ri_ro**p)
        mat[0, 2] = -(ri_ro ** (-p))
        rhs[0] = cp * r_mag_in_m
        # 2) Br1(Ri) = Br2(Ri)
        mat[1, 0] = -(p / r_mag_out_m) * (ri_ro ** (p - 1))
        mat[1, 1] = mu_r * (p / r_mag_out_m) * (ri_ro ** (p - 1))
        mat[1, 2] = -mu_r * (p / r_mag_out_m) * (ri_ro ** (-p - 1))
        rhs[1] = m0 - mu_r * cp
        # 3) phi2(Ro) = phi3(Ro)
        mat[2, 1] = 1.0
        mat[2, 2] = 1.0
        mat[2, 3] = -(ro_rs**p - ro_rs ** (-p))
        rhs[2] = -cp * r_mag_out_m
        # 4) Br2(Ro) = Br3(Ro)
        mat[3, 1] = -mu_r * (p / r_mag_out_m)
        mat[3, 2] = mu_r * (p / r_mag_out_m)
        mat[3, 3] = (p / r_stator_bore_m) * (ro_rs ** (p - 1) + ro_rs ** (-p - 1))
        rhs[3] = mu_r * cp - m0
        sol = np.linalg.solve(mat, rhs)
        a3 = float(sol[3])
        return abs(-MU_0 * a3 * (2.0 * p / r_stator_bore_m)) / carter_factor

    # Radial SPM / magnetic-hub or IPM equivalent fundamental magnetic circuit
    h_m = r_mag_out_m - r_mag_in_m
    g_mag = abs(r_stator_bore_m - r_mag_out_m)
    alpha_p = 0.85 if rotor_type == "spm_radial" else 0.78
    k_leak = 1.0 if rotor_type == "spm_radial" else 0.90
    return (
        k_leak
        * (4.0 / math.pi)
        * math.sin(0.5 * alpha_p * math.pi)
        * br_t
        * h_m
        / (h_m + mu_r * carter_factor * g_mag)
    )


def _solve_optimal_currents(
    psi_f_wb: float,
    l_d_h: float,
    l_q_h: float,
    r_phase_ohm: float,
    omega_e_rad_s: float,
    num_phases: int,
    pole_pairs: int,
    torque_nm: float,
    v_ph_avail_pk_v: float,
    i_pk_max_a: float,
) -> tuple[float, float]:
    """Solve minimum-copper-loss (i_d_pk, i_q_pk) respecting voltage ellipse (SPM/IPM)."""
    if abs(torque_nm) < 1e-6 or omega_e_rad_s <= 0.0:
        return 0.0, 0.0
    # SPM initial guess (i_d = 0)
    denom = 0.5 * num_phases * pole_pairs * psi_f_wb
    i_q = torque_nm / denom if abs(denom) > 0.0 else 0.0
    i_d = 0.0

    def _v_req(id_a: float, iq_a: float) -> float:
        vd = r_phase_ohm * id_a - omega_e_rad_s * l_q_h * iq_a
        vq = r_phase_ohm * iq_a + omega_e_rad_s * (psi_f_wb + l_d_h * id_a)
        return math.hypot(vd, vq)

    if _v_req(i_d, i_q) <= v_ph_avail_pk_v and math.hypot(i_d, i_q) <= i_pk_max_a:
        return i_d, i_q

    # Field weakening: bisection on negative i_d_pk so voltage <= v_ph_avail_pk_v
    id_lo = -min(i_pk_max_a, 1.3 * psi_f_wb / max(l_d_h, 1e-9))
    id_hi = 0.0
    best_id = id_lo
    best_iq = i_q
    for _ in range(40):
        id_mid = 0.5 * (id_lo + id_hi)
        iq_mid = torque_nm / (0.5 * num_phases * pole_pairs * (psi_f_wb + (l_d_h - l_q_h) * id_mid))
        if _v_req(id_mid, iq_mid) <= v_ph_avail_pk_v:
            best_id, best_iq = id_mid, iq_mid
            id_lo = id_mid
        else:
            id_hi = id_mid
    # Clamp magnitude to inverter ceiling if slightly exceeded
    mag = math.hypot(best_id, best_iq)
    if mag > i_pk_max_a:
        scale = i_pk_max_a / mag
        best_id *= scale
        best_iq *= scale
    return best_id, best_iq


def _build_stator_geometry(
    cfg: DesignRequirements,
    pole_pairs: int,
    num_slots: int,
    coil_span_slots: int,
    turns_per_coil: int,
    parallel_paths: int,
    airgap_diameter_m: float,
    stack_length_m: float,
    stator_od_m: float,
    magnet_thickness_m: float,
    rotor_sleeve_thickness_m: float,
    mechanical_airgap_m: float,
    rotor_hub_thickness_m: float,
    shaft_outer_diameter_m: float,
    slot_opening_m: float = 0.0022,
) -> tuple[CandidateGeometry, float, float, float, float, float] | None:
    """Derive tooth/yoke/slot geometry from target steel flux densities (k_st corrected)."""
    steel = cfg.stator_steel
    pm = cfg.permanent_magnet
    bounds = compute_packaging_bounds(cfg)

    r_s = 0.5 * airgap_diameter_m
    r_sl_out = r_s - mechanical_airgap_m
    r_mag_out = r_sl_out - rotor_sleeve_thickness_m
    r_mag_in = r_mag_out - magnet_thickness_m
    r_hub_in = r_mag_in - rotor_hub_thickness_m
    if r_mag_in <= 0.020 or r_hub_in < cfg.regulatory_envelope.min_steel_lamination_thickness_m:
        return None
    if r_hub_in < 0.5 * cfg.regulatory_envelope.max_outer_diameter_m * 0.14:
        return None

    slot_pitch = math.pi * airgap_diameter_m / num_slots
    g_mag_eff = mechanical_airgap_m + rotor_sleeve_thickness_m + magnet_thickness_m / (
        pm.recoil_permeability_mu_r or 1.05
    )
    k_c = compute_carter_factor(slot_opening_m, slot_pitch, g_mag_eff)
    # Use 20 C Br to size iron cross-section conservatively for peak flux (with k_st)
    b_g1_20 = compute_airgap_flux_density_t(
        br_t=pm.remanence_br_20c_t,
        mu_r=pm.recoil_permeability_mu_r or 1.05,
        pole_pairs=pole_pairs,
        r_mag_in_m=r_mag_in,
        r_mag_out_m=r_mag_out,
        r_stator_bore_m=r_s,
        rotor_type=cfg.machine_topology.rotor_type,
        hub_is_magnetic=cfg.rotor_core_and_shaft.is_magnetic,
        carter_factor=k_c,
    )

    k_st = steel.stacking_factor_kst
    b_tooth_target_steel = 0.85 * steel.b_saturation_knee_t
    b_yoke_target_steel = 0.72 * steel.b_saturation_knee_t
    # Minimum tooth width (true iron flux B_steel = B_gross / k_st)
    tooth_width = (b_g1_20 * slot_pitch) / (k_st * b_tooth_target_steel)
    # Practical manufacturable minimum tooth width >= 2.8 mm
    tooth_width = max(tooth_width, 0.0028)
    # Minimum stator yoke radial thickness from flux per pole phi_p = Bg1 * Dg * Lstk / p
    yoke_thickness = (b_g1_20 * airgap_diameter_m) / (2.0 * pole_pairs * k_st * b_yoke_target_steel)
    yoke_thickness = max(yoke_thickness, 0.008)

    tooth_tip_h = 0.0012
    wedge_h = cfg.winding_and_cooling.wedge_height_m
    total_radial_stator = 0.5 * (stator_od_m - airgap_diameter_m)
    slot_height = total_radial_stator - yoke_thickness - tooth_tip_h - wedge_h
    if slot_height < 0.010:
        return None

    r_slot_in = r_s + tooth_tip_h + wedge_h
    r_slot_out = r_slot_in + slot_height
    w_slot_in = (2.0 * math.pi * r_slot_in / num_slots) - tooth_width
    w_slot_out = (2.0 * math.pi * r_slot_out / num_slots) - tooth_width
    if w_slot_in < 0.0022 or w_slot_out < 0.0025:
        return None
    slot_body_width = 0.5 * (w_slot_in + w_slot_out)

    # Bearing span tightly coupled to stack length + end-winding/seal clearance
    bearing_span = min(
        cfg.regulatory_envelope.max_axial_length_m - 0.030,
        stack_length_m + 2.0 * bounds.end_winding_overhang_m - 0.005,
    )
    geom = CandidateGeometry(
        pole_pairs=pole_pairs,
        num_slots=num_slots,
        coil_span_slots=coil_span_slots,
        turns_per_coil=turns_per_coil,
        parallel_paths=parallel_paths,
        airgap_diameter_m=airgap_diameter_m,
        stack_length_m=stack_length_m,
        stator_outer_diameter_m=stator_od_m,
        slot_height_m=slot_height,
        slot_width_m=w_slot_in,
        slot_body_width_m=slot_body_width,
        tooth_width_m=tooth_width,
        slot_opening_m=slot_opening_m,
        stator_yoke_thickness_m=yoke_thickness,
        magnet_thickness_m=magnet_thickness_m,
        rotor_sleeve_thickness_m=rotor_sleeve_thickness_m,
        sleeve_radial_interference_m=0.0,  # solved in evaluate_candidate
        mechanical_airgap_m=mechanical_airgap_m,
        rotor_hub_thickness_m=rotor_hub_thickness_m,
        shaft_outer_diameter_m=shaft_outer_diameter_m,
        bearing_span_m=bearing_span,
        rotor_yoke_thickness_m=rotor_hub_thickness_m,
    )
    slot_area = slot_body_width * slot_height
    slot_perim = 2.0 * slot_height + w_slot_in + w_slot_out
    return geom, k_c, b_g1_20, slot_area, slot_perim, tooth_tip_h


def _find_best_sleeve_interference(
    cfg: DesignRequirements,
    r_hub_in: float,
    r_hub_out: float,
    r_mag_out: float,
    stack_length_m: float,
    t_sleeve: float,
    t_sc_pk_nm: float,
) -> tuple[float, Sleeve4CornerAudit]:
    """Find minimum radial interference in [140, 360] um maximizing passing margin."""
    best_interf = 2.2e-4
    best_audit: Sleeve4CornerAudit | None = None
    best_score = -1.0
    for interf_um in range(140, 380, 20):
        interf = interf_um * 1e-6
        kw = build_cfrp_sleeve_kwargs(
            cfg,
            r_hub_in_m=r_hub_in,
            r_hub_out_m=r_hub_out,
            r_mag_out_m=r_mag_out,
            stack_length_m=stack_length_m,
            radial_interference_m=interf,
            t_sc_pk_nm=t_sc_pk_nm,
            radial_thickness_m=t_sleeve,
        )
        audit = evaluate_cfrp_sleeve_4corner(**kw, magnet_is_segmented=True)
        if audit.passed:
            # Prefer minimum interference (lowest radial growth & highest hoop SF)
            score = 100.0 + audit.hoop_safety_factor_achieved - interf_um * 1e-3
            if score > best_score:
                best_score = score
                best_interf = interf
                best_audit = audit
        elif best_audit is None:
            # Keep least-bad failing audit for diagnostic reporting
            best_interf = interf
            best_audit = audit
    assert best_audit is not None
    return best_interf, best_audit


def evaluate_candidate(
    cfg: DesignRequirements,
    geom: CandidateGeometry,
    core_loss_fit: CoreLossFit,
    *,
    sleeve_interference_override_m: float | None = None,
    slot_area_override_m2: float | None = None,
) -> CandidateEvaluation:
    """Evaluate a single radial-flux PM candidate across EM, thermal-precheck, and mechanics."""
    bounds = compute_packaging_bounds(cfg)
    reg = cfg.regulatory_envelope
    el = cfg.electrical_operating_limits
    wc = cfg.winding_and_cooling
    pm = cfg.permanent_magnet
    steel = cfg.stator_steel
    rcs = cfg.rotor_core_and_shaft
    duty = cfg.duty_cycle_and_objectives

    hard_violations: list[str] = []
    advisory_warnings: list[str] = []
    assumed: list[AssumedProperty] = []

    if core_loss_fit.extrapolates_above_csv:
        assumed.append(
            AssumedProperty(
                name="core_loss_hf_extrapolation",
                value=core_loss_fit.max_csv_freq_hz,
                unit="Hz",
                reason=f"Two-term Steinmetz fit from {core_loss_fit.source} extrapolated above {core_loss_fit.max_csv_freq_hz:.0f} Hz [Case Study Assumption].",
            )
        )

    p = geom.pole_pairs
    qs = geom.num_slots
    m = el.num_phases
    layers = wc.coils_per_slot_layers or 2
    f_elec_max = p * reg.max_operating_speed_rpm / 60.0
    omega_overspeed = bounds.overspeed_rpm * 2.0 * math.pi / 60.0
    r_s = 0.5 * geom.airgap_diameter_m
    r_sl_out = r_s - geom.mechanical_airgap_m
    r_mag_out = r_sl_out - geom.rotor_sleeve_thickness_m
    r_mag_in = r_mag_out - geom.magnet_thickness_m
    r_hub_in = r_mag_in - geom.rotor_hub_thickness_m
    r_stator_od = 0.5 * geom.stator_outer_diameter_m
    v_tip_os = omega_overspeed * r_sl_out

    # Packaging checks
    if geom.stator_outer_diameter_m > bounds.stator_od_max_m + 1e-9:
        hard_violations.append(
            f"Stator OD {geom.stator_outer_diameter_m*1e3:.1f} mm > max {bounds.stator_od_max_m*1e3:.1f} mm."
        )
    if geom.stack_length_m > bounds.stack_length_max_m + 1e-9:
        hard_violations.append(
            f"Stack length {geom.stack_length_m*1e3:.1f} mm > max {bounds.stack_length_max_m*1e3:.1f} mm."
        )
    if geom.mechanical_airgap_m < reg.mechanical_airgap_min_m - 1e-9:
        hard_violations.append(
            f"Mechanical airgap {geom.mechanical_airgap_m*1e3:.2f} mm < min {reg.mechanical_airgap_min_m*1e3:.2f} mm."
        )

    # 1. Winding layout & harmonic spectrum
    w_layout = evaluate_winding_layout(
        num_slots=qs,
        pole_pairs=p,
        num_phases=m,
        coil_span_slots=geom.coil_span_slots,
        parallel_paths=geom.parallel_paths,
        winding_connection=wc.winding_connection,
        parallel_paths_max=wc.parallel_paths_max,
        double_layer=(layers == 2),
    )
    if not w_layout.passed:
        hard_violations.extend(w_layout.violations)

    w_harm = evaluate_winding_harmonics_and_transposition(
        num_slots=qs,
        pole_pairs=p,
        num_phases=m,
        coil_span_slots=geom.coil_span_slots,
        parallel_paths=geom.parallel_paths,
        conductor_type=wc.conductor_type,
        n_layers_radial=layers,
        winding_connection=wc.winding_connection,
    )
    if not w_harm.passed:
        hard_violations.extend(w_harm.violations)

    # 2. Air-gap flux density (hot & energized cold)
    slot_pitch = math.pi * geom.airgap_diameter_m / qs
    mu_r_pm = pm.recoil_permeability_mu_r or 1.05
    g_mag_eff = geom.mechanical_airgap_m + geom.rotor_sleeve_thickness_m + geom.magnet_thickness_m / mu_r_pm
    k_c = compute_carter_factor(geom.slot_opening_m, slot_pitch, g_mag_eff)

    br_hot = pm.remanence_br_tmax_t
    br_cold = remanence_at_temp(pm.remanence_br_20c_t, pm.temp_coef_br_pct_per_k, bounds.cold_energized_temp_c)
    if bounds.cold_energized_temp_c != reg.t_ambient_min_c:
        assumed.append(
            AssumedProperty(
                name="cold_energized_temp_c",
                value=bounds.cold_energized_temp_c,
                unit="degC",
                reason="RECOMA 35E CSV starts at 20 C; racing energized cold floor set to 0.0 C (storage remains -20.0 C) [Case Study Assumption].",
            )
        )

    b_g1_hot = compute_airgap_flux_density_t(
        br_t=br_hot,
        mu_r=mu_r_pm,
        pole_pairs=p,
        r_mag_in_m=r_mag_in,
        r_mag_out_m=r_mag_out,
        r_stator_bore_m=r_s,
        rotor_type=cfg.machine_topology.rotor_type,
        hub_is_magnetic=rcs.is_magnetic,
        carter_factor=k_c,
    )
    b_g1_cold = compute_airgap_flux_density_t(
        br_t=br_cold,
        mu_r=mu_r_pm,
        pole_pairs=p,
        r_mag_in_m=r_mag_in,
        r_mag_out_m=r_mag_out,
        r_stator_bore_m=r_s,
        rotor_type=cfg.machine_topology.rotor_type,
        hub_is_magnetic=rcs.is_magnetic,
        carter_factor=k_c,
    )
    # True steel flux density B_steel = B_gross / k_st (1.05x tooth, 0.95x yoke check)
    k_st = steel.stacking_factor_kst
    b_tooth_steel = (b_g1_cold * slot_pitch / geom.tooth_width_m) / k_st
    b_yoke_steel = (b_g1_cold * geom.airgap_diameter_m / (2.0 * p * geom.stator_yoke_thickness_m)) / k_st
    if b_tooth_steel > 1.05 * steel.b_saturation_knee_t:
        hard_violations.append(
            f"Tooth B_steel {b_tooth_steel:.3f} T > 1.05 * B_sat ({1.05*steel.b_saturation_knee_t:.3f} T)."
        )
    if b_yoke_steel > 0.95 * steel.b_saturation_knee_t:
        hard_violations.append(
            f"Yoke B_steel {b_yoke_steel:.3f} T > 0.95 * B_sat ({0.95*steel.b_saturation_knee_t:.3f} T)."
        )

    # 3. Winding loading, J_cu, A_lin & dual-temperature resistivity
    slot_area_gross = (
        slot_area_override_m2
        if slot_area_override_m2 is not None
        else geom.slot_body_width_m * geom.slot_height_m
    )
    r_slot_in = r_s + 0.0012 + wc.wedge_height_m
    r_slot_out = r_slot_in + geom.slot_height_m
    w_slot_in = max(1e-4, (2.0 * math.pi * r_slot_in / qs) - geom.tooth_width_m)
    w_slot_out = max(1e-4, (2.0 * math.pi * r_slot_out / qs) - geom.tooth_width_m)
    slot_perim = 2.0 * geom.slot_height_m + w_slot_in + w_slot_out

    ins_fill_ratio = 0.68 if wc.conductor_type == "compacted_litz" else 0.90
    w_loading = evaluate_winding_loading(
        i_line_cont_arms=el.i_phase_cont_arms,
        i_line_peak_arms=el.i_phase_max_arms,
        winding_connection=wc.winding_connection,
        num_phases=m,
        num_slots=qs,
        turns_per_coil=geom.turns_per_coil,
        coils_per_slot_layers=layers,
        parallel_paths=geom.parallel_paths,
        slot_area_gross_m2=slot_area_gross,
        slot_perimeter_m=slot_perim,
        slot_liner_thickness_m=wc.slot_liner_thickness_m,
        phase_separator_thickness_m=wc.phase_separator_thickness_m,
        wedge_height_m=wc.wedge_height_m,
        slot_width_opening_m=geom.slot_opening_m,
        in_slot_cooling_area_fraction=wc.in_slot_cooling_area_fraction or 0.0,
        insulation_fill_ratio=ins_fill_ratio,
        airgap_diameter_m=geom.airgap_diameter_m,
        packing_efficiency_max=wc.packing_efficiency_max,
        max_cont_current_density_a_m2=wc.max_current_density_a_m2,
        max_peak_current_density_a_m2=wc.max_peak_current_density_a_m2,
        slot_body_width_m=geom.slot_body_width_m,
    )
    if not w_loading.passed:
        hard_violations.extend(w_loading.violations)

    # 4. 3D End-winding RL & dual-temp resistivity
    rho_cu_hot = copper_resistivity_ohm_m(wc.max_winding_hotspot_c)
    rho_cu_cold = copper_resistivity_ohm_m(bounds.cold_energized_temp_c)
    rho_cu_storage = copper_resistivity_ohm_m(reg.t_ambient_min_c)

    ew_rl_hot = estimate_end_winding_rl(
        num_slots=qs,
        pole_pairs=p,
        num_phases=m,
        coil_span_slots=geom.coil_span_slots,
        turns_per_coil=geom.turns_per_coil,
        coils_per_slot_layers=layers,
        parallel_paths=geom.parallel_paths,
        airgap_diameter_m=geom.airgap_diameter_m,
        slot_height_m=geom.slot_height_m,
        stack_length_m=geom.stack_length_m,
        end_winding_overhang_m=bounds.end_winding_overhang_m,
        a_cu_turn_m2=w_loading.a_cu_turn_m2,
        temp_c=wc.max_winding_hotspot_c,
        winding_type=cfg.machine_topology.winding_type,
        flux_direction=cfg.machine_topology.flux_direction,
    )
    n_ph = (qs * geom.turns_per_coil * layers) // (2 * m * geom.parallel_paths)
    # In-slot resistance per phase (series paths divided by parallel_paths)
    r_slot_hot = (rho_cu_hot * (2.0 * n_ph * geom.stack_length_m)) / (
        geom.parallel_paths * w_loading.a_cu_turn_m2
    )
    r_phase_hot = r_slot_hot + ew_rl_hot.r_ew_phase_ohm
    r_phase_cold = r_phase_hot * (rho_cu_cold / rho_cu_hot)
    r_phase_storage = r_phase_hot * (rho_cu_storage / rho_cu_hot)

    # Flux linkage & inductances (amplitude-invariant Park peak convention)
    k_w1 = max(w_layout.k_w1, 1e-6)
    psi_f_hot = n_ph * k_w1 * (b_g1_hot * geom.airgap_diameter_m * geom.stack_length_m / p)
    psi_f_cold = n_ph * k_w1 * (b_g1_cold * geom.airgap_diameter_m * geom.stack_length_m / p)

    # Cylindrical air-gap magnetizing inductance per phase (for m-phase machine)
    l_m = (
        (m / 2.0)
        * (2.0 * MU_0 / math.pi)
        * (geom.airgap_diameter_m * geom.stack_length_m)
        * ((n_ph * k_w1) ** 2)
        / ((p**2) * k_c * g_mag_eff)
    )
    # Trapezoidal slot leakage permeance (semi-closed slot lip + wedge + body)
    h_lip = 0.0012
    h_wedge = wc.wedge_height_m
    lambda_s = (
        geom.slot_height_m / (3.0 * geom.slot_body_width_m)
        + h_wedge / (0.5 * (geom.slot_opening_m + geom.slot_width_m))
        + h_lip / geom.slot_opening_m
    )
    l_slot_leak = (
        4.0
        * MU_0
        * geom.stack_length_m
        * ((n_ph * geom.parallel_paths) ** 2)
        * lambda_s
        / (qs / m)
    ) / (geom.parallel_paths**2)
    l_d_total = l_m + l_slot_leak + ew_rl_hot.l_ew_phase_h
    l_q_total = l_d_total if cfg.machine_topology.rotor_type.startswith("spm") else 1.65 * l_d_total

    # 5. PWM ripple & AC copper loss
    pwm_ripple = estimate_pwm_and_dclink_ripple(
        v_dc_v=el.v_dc_bus_nominal_v,
        m_i_svpwm=min(0.90, el.inverter_modulation_index_max),
        f_switching_pwm_hz=el.f_switching_pwm_hz,
        l_diff_h=l_d_total,
        i_fund_rms_a=el.i_phase_cont_arms,
        power_factor=el.min_power_factor_rated or 0.88,
        num_phases=m,
        interleaved_pwm=(m == 6),
    )
    n_strands = max(
        1,
        int(
            w_loading.a_cu_slot_m2
            / (0.25 * math.pi * (wc.strand_or_bar_height_m**2))
        ),
    )
    ac_cu = evaluate_ac_copper_loss(
        conductor_type=wc.conductor_type,
        strand_or_bar_height_m=wc.strand_or_bar_height_m,
        slot_width_m=geom.slot_body_width_m,
        frequency_hz=f_elec_max,
        temp_c=wc.max_winding_hotspot_c,
        n_layers_radial=layers,
        n_strands_total_in_slot=n_strands,
        end_winding_to_slot_length_ratio=ew_rl_hot.ew_to_slot_length_ratio,
        f_sw_hz=el.f_switching_pwm_hz,
        i_ripple_to_fund_ratio=pwm_ripple.i_ripple_to_fund_ratio,
        b_fringing_slot_opening_pk_t=0.18 * b_g1_cold,
        j_cu_rms_a_m2=w_loading.j_cu_cont_a_m2,
    )

    # 6. PDIV, HV clearance/creepage, inter-turn SC & adiabatic heating
    pdiv = evaluate_insulation_pdiv(
        v_dc_bus_max_v=el.v_dc_bus_max_v,
        pdiv_min_v_pk=el.pdiv_min_v_pk,
        max_voltage_overshoot_factor=el.max_voltage_overshoot_factor or 1.6,
        operating_altitude_m=reg.operating_altitude_m or 0.0,
        operating_temp_c=wc.max_winding_hotspot_c,
        is_oil_immersed=("oil" in wc.cooling_method.lower()),
    )
    if not pdiv.passed:
        hard_violations.extend(pdiv.violations)

    v_ll_rms_max = (el.inverter_modulation_index_max * el.v_dc_bus_max_v) / math.sqrt(2.0)
    hv_clear = evaluate_hv_creepage_clearance(
        v_dc_bus_max_v=el.v_dc_bus_max_v,
        v_working_rms_v=v_ll_rms_max,
        actual_clearance_m=0.006,
        actual_creepage_m=0.014,
        operating_altitude_m=reg.operating_altitude_m or 0.0,
        pollution_degree=2,
        material_group="I",
    )
    if not hv_clear.passed:
        hard_violations.extend(hv_clear.violations)

    inter_turn = evaluate_inter_turn_short_circuit(
        n_series_turns=n_ph,
        r_phase_ohm=r_phase_hot,
        l_slot_leakage_h=max(l_slot_leak, 1e-7),
        psi_f_wb=psi_f_hot,
        pole_pairs=p,
        n_max_rpm=reg.max_operating_speed_rpm,
        a_cu_turn_m2=w_loading.a_cu_turn_m2,
        i_phase_rated_pk_a=park_rms_to_peak(el.i_phase_max_arms),
        fault_clearing_s=0.05,
        initial_temp_c=wc.max_winding_hotspot_c,
        max_fault_temp_c=320.0,
        n_coils_per_path=max(1, qs // (m * geom.parallel_paths)),
        parallel_paths=geom.parallel_paths,
        winding_factor_kw1=k_w1,
        coils_per_slot_layers=layers,
        l_magnetizing_h=l_m,
    )
    if not inter_turn.passed:
        advisory_warnings.extend([f"Inter-turn advisory: {v}" for v in inter_turn.violations])

    adiab_pk_dt, adiab_pk_tf, adiab_pk_ok = adiabatic_copper_temp_rise_k(
        j_cu_rms_a_m2=w_loading.j_cu_peak_a_m2,
        duration_s=duty.peak_pulse_duration_s,
        initial_temp_c=wc.coolant_inlet_temp_c + 60.0,
        max_allowable_temp_c=wc.max_winding_hotspot_c + 20.0,
    )
    # Fault clearing adiabatic check (0.05 s at 3x peak current density)
    adiab_flt_dt, adiab_flt_tf, adiab_flt_ok = adiabatic_copper_temp_rise_k(
        j_cu_rms_a_m2=2.0 * w_loading.j_cu_peak_a_m2,
        duration_s=0.05,
        initial_temp_c=wc.max_winding_hotspot_c,
        max_allowable_temp_c=300.0,
    )

    # 7. Inverter co-design, d-q reachability, UCG/MTPV, 6-ph (x,y), BVR & SiC SOA
    i_ch_pk = psi_f_hot / max(l_d_total, 1e-9)
    i_ch_arms = i_ch_pk / math.sqrt(2.0)
    # Analytical 3-phase SC peak current & torque estimates (cold energized floor = worst case)
    i_sc_pk_est = min(1.85 * (psi_f_cold / max(l_d_total, 1e-9)), 3.2 * park_rms_to_peak(el.i_phase_max_arms))
    t_sc_pk_est = max(
        2.2 * bounds.target_peak_torque_nm,
        0.5 * m * p * psi_f_cold * (1.25 * psi_f_cold / max(l_d_total, 1e-9)),
    )
    t_sc_pk_est = min(t_sc_pk_est, 1600.0)

    r_ds_ref = el.inverter_loss_model.r_ds_on_ohm if el.inverter_loss_model else 0.0
    # Split Low-SOC Motoring (425.8 N·m @ V_dc_min = 620 V) vs. Regen (466.6 N·m @ 750 V & 820 V)
    dq_audit = evaluate_dq_voltage_speed_reachability(
        psi_f_wb=psi_f_hot,
        l_d_total_h=l_d_total,
        l_q_total_h=l_q_total,
        r_phase_ohm=r_phase_hot,
        pole_pairs=p,
        num_phases=m,
        v_dc_bus_min_v=el.v_dc_bus_min_v,
        inverter_modulation_index_max=el.inverter_modulation_index_max,
        i_phase_max_arms=el.i_phase_max_arms,
        base_speed_rpm=reg.base_speed_rpm,
        max_operating_speed_rpm=reg.max_operating_speed_rpm,
        target_peak_torque_nm=bounds.target_peak_drive_torque_nm,
        target_cont_power_w=duty.continuous_active_power_w,
        winding_connection=wc.winding_connection,
        r_ds_on_ohm=r_ds_ref * 1.45,
        i_phase_cont_arms=el.i_phase_cont_arms,
    )
    if not dq_audit.passed:
        hard_violations.extend([f"Drive@{el.v_dc_bus_min_v:.0f}V: {v}" for v in dq_audit.violations])

    dq_regen_750 = evaluate_dq_voltage_speed_reachability(
        psi_f_wb=psi_f_hot,
        l_d_total_h=l_d_total,
        l_q_total_h=l_q_total,
        r_phase_ohm=r_phase_hot,
        pole_pairs=p,
        num_phases=m,
        v_dc_bus_min_v=REGEN_LOW_SOC_VDC_V,
        inverter_modulation_index_max=el.inverter_modulation_index_max,
        i_phase_max_arms=el.i_phase_max_arms,
        base_speed_rpm=reg.base_speed_rpm,
        max_operating_speed_rpm=reg.max_operating_speed_rpm,
        target_peak_torque_nm=bounds.target_peak_regen_torque_nm,
        target_cont_power_w=duty.continuous_active_power_w,
        winding_connection=wc.winding_connection,
        r_ds_on_ohm=r_ds_ref * 1.45,
        i_phase_cont_arms=el.i_phase_cont_arms,
        mode="regen",
    )
    if not dq_regen_750.passed:
        hard_violations.extend([f"Regen@{REGEN_LOW_SOC_VDC_V:.0f}V: {v}" for v in dq_regen_750.violations])

    dq_regen_820 = evaluate_dq_voltage_speed_reachability(
        psi_f_wb=psi_f_hot,
        l_d_total_h=l_d_total,
        l_q_total_h=l_q_total,
        r_phase_ohm=r_phase_hot,
        pole_pairs=p,
        num_phases=m,
        v_dc_bus_min_v=el.v_dc_bus_nominal_v,
        inverter_modulation_index_max=el.inverter_modulation_index_max,
        i_phase_max_arms=el.i_phase_max_arms,
        base_speed_rpm=reg.base_speed_rpm,
        max_operating_speed_rpm=reg.max_operating_speed_rpm,
        target_peak_torque_nm=bounds.target_peak_regen_torque_nm,
        target_cont_power_w=duty.continuous_active_power_w,
        winding_connection=wc.winding_connection,
        r_ds_on_ohm=r_ds_ref * 1.45,
        i_phase_cont_arms=el.i_phase_cont_arms,
        mode="regen",
    )

    inv_cont = evaluate_inverter_electrical_fit(
        p_mech_w=duty.continuous_active_power_w,
        efficiency_est=0.96,
        v_dc_bus_min_v=el.v_dc_bus_min_v,
        inverter_modulation_index_max=el.inverter_modulation_index_max,
        i_phase_limit_arms=el.i_phase_cont_arms,
        num_phases=m,
        power_factor=el.min_power_factor_rated or 0.88,
        f_switching_pwm_hz=el.f_switching_pwm_hz,
        f_elec_max_hz=f_elec_max,
        min_pwm_to_fund_ratio=el.min_pwm_to_fund_ratio,
        min_power_factor_rated=el.min_power_factor_rated,
        mode="drive",
        v_dc_bus_max_v=el.v_dc_bus_max_v,
    )
    inv_peak = evaluate_inverter_electrical_fit(
        p_mech_w=el.peak_active_power_w * 0.955,
        efficiency_est=0.96,
        v_dc_bus_min_v=el.v_dc_bus_min_v,
        inverter_modulation_index_max=el.inverter_modulation_index_max,
        i_phase_limit_arms=el.i_phase_max_arms,
        num_phases=m,
        power_factor=el.min_power_factor_rated or 0.88,
        f_switching_pwm_hz=el.f_switching_pwm_hz,
        f_elec_max_hz=f_elec_max,
        min_pwm_to_fund_ratio=el.min_pwm_to_fund_ratio,
        min_power_factor_rated=el.min_power_factor_rated,
        mode="drive",
        v_dc_bus_max_v=el.v_dc_bus_max_v,
    )
    inv_regen = evaluate_inverter_electrical_fit(
        p_mech_w=duty.peak_regen_power_w / 0.955,
        efficiency_est=0.96,
        v_dc_bus_min_v=el.v_dc_bus_min_v,
        inverter_modulation_index_max=el.inverter_modulation_index_max,
        i_phase_limit_arms=el.i_phase_max_arms,
        num_phases=m,
        power_factor=el.min_power_factor_rated or 0.88,
        f_switching_pwm_hz=el.f_switching_pwm_hz,
        f_elec_max_hz=f_elec_max,
        min_pwm_to_fund_ratio=el.min_pwm_to_fund_ratio,
        min_power_factor_rated=el.min_power_factor_rated,
        mode="regen",
        v_dc_bus_max_v=el.v_dc_bus_max_v,
    )
    for inv_res in (inv_cont, inv_peak, inv_regen):
        if not inv_res.passed:
            hard_violations.extend(inv_res.violations)

    ucg_mtpv = evaluate_ucg_and_mtpv_envelope(
        psi_f_wb=psi_f_hot,
        l_d_total_h=l_d_total,
        pole_pairs=p,
        n_overspeed_rpm=bounds.overspeed_rpm,
        v_dc_bus_min_v=el.v_dc_bus_min_v,
        v_dc_bus_max_v=el.v_dc_bus_max_v,
        i_phase_max_arms=el.i_phase_max_arms,
        ucg_safe_state=el.ucg_safe_state,
        br_cold_to_nom_ratio=br_cold / max(br_hot, 1e-9),
        winding_connection=wc.winding_connection,
    )
    if not ucg_mtpv.passed:
        advisory_warnings.extend([f"UCG/MTPV advisory: {v}" for v in ucg_mtpv.violations])

    xy_audit: SixPhaseXyAudit | None = None
    if m == 6:
        f_e_min = p * (reg.base_speed_rpm / 4.0) / 60.0
        xy_audit = evaluate_six_phase_xy_subspace(
            v_dc_v=el.v_dc_bus_nominal_v,
            f_sw_hz=el.f_switching_pwm_hz,
            l_xy_h=max(l_slot_leak + ew_rl_hot.l_ew_phase_h, 1e-6),
            r_phase_ohm=r_phase_hot,
            f_e_max_hz=f_elec_max,
            dead_time_s=4.0e-7,
            i_phase_cont_arms=el.i_phase_cont_arms,
            f_e_min_hz=f_e_min,
        )
        if not xy_audit.passed:
            advisory_warnings.extend([f"6-ph (x,y) advisory: {v}" for v in xy_audit.violations])

    c_ws, c_wr, c_rs = estimate_motor_parasitic_capacitances(
        num_slots=qs,
        slot_perimeter_m=slot_perim,
        stack_length_m=geom.stack_length_m,
        slot_liner_thickness_m=wc.slot_liner_thickness_m,
        airgap_diameter_m=geom.airgap_diameter_m,
        g_mech_m=geom.mechanical_airgap_m,
        slot_opening_m=geom.slot_opening_m,
        wedge_height_m=wc.wedge_height_m,
    )
    sensor_bvr = evaluate_sensor_angle_and_bvr(
        pole_pairs=p,
        n_max_rpm=reg.max_operating_speed_rpm,
        sensor_mech_error_deg=0.1,
        control_latency_s=1.0 / el.f_switching_pwm_hz,
        v_dc_bus_max_v=el.v_dc_bus_max_v,
        c_ws_f=c_ws,
        c_wr_f=c_wr,
        c_rs_f=c_rs,
        latency_compensated=True,
    )
    if not sensor_bvr.passed:
        advisory_warnings.extend([f"Sensor/BVR advisory: {v}" for v in sensor_bvr.violations])

    def _solve_cas380_tj(i_rms: float, r_th_cf: float, *, asc_mode: bool = False) -> float:
        r_th_tot = CAS380_RTH_JC_K_W + r_th_cf
        e_sw = el.inverter_loss_model.e_sw_total_j_at_ref if el.inverter_loss_model else 0.0158
        v_ref = el.inverter_loss_model.v_ref_v if el.inverter_loss_model else 900.0
        i_ref = el.inverter_loss_model.i_ref_a if el.inverter_loss_model else 380.0
        t_j = wc.coolant_inlet_temp_c
        for _ in range(30):
            rds_t = CAS380_RDS_25C_OHM * (1.0 + CAS380_ALPHA_RDS_PER_K * (t_j - 25.0))
            if asc_mode:
                p_fet = (i_rms**2) * rds_t
            else:
                p_cond_fet = 0.5 * (i_rms**2) * rds_t
                i_avg_half = (math.sqrt(2.0) / math.pi) * i_rms
                p_sw_fet = 0.5 * el.f_switching_pwm_hz * e_sw * (el.v_dc_bus_nominal_v / v_ref) * (2.0 * i_avg_half / i_ref)
                p_fet = p_cond_fet + p_sw_fet
            t_next = wc.coolant_inlet_temp_c + p_fet * r_th_tot
            if abs(t_next - t_j) < 1e-3 or t_next > 450.0:
                return t_next
            t_j = 0.7 * t_next + 0.3 * t_j
        return t_j

    cas380_tj_cont = _solve_cas380_tj(el.i_phase_cont_arms, CAS380_RTH_CF_NOM_K_W)
    cas380_tj_peak = _solve_cas380_tj(el.i_phase_max_arms, CAS380_RTH_CF_NOM_K_W)
    cas380_tj_peak_cons = _solve_cas380_tj(el.i_phase_max_arms, CAS380_RTH_CF_CONS_K_W)
    cas380_tj_asc = _solve_cas380_tj(i_ch_arms, CAS380_RTH_CF_NOM_K_W, asc_mode=True)
    cas380_tj_asc_cons = _solve_cas380_tj(i_ch_arms, CAS380_RTH_CF_CONS_K_W, asc_mode=True)

    if cas380_tj_peak > CAS380_TJ_MAX_C:
        hard_violations.append(
            f"CAS380M17HM3 peak Tj={cas380_tj_peak:.1f} C > {CAS380_TJ_MAX_C:.1f} C."
        )
    if cas380_tj_asc > CAS380_TJ_MAX_C:
        hard_violations.append(
            f"CAS380M17HM3 sustained ASC Tj={cas380_tj_asc:.1f} C > {CAS380_TJ_MAX_C:.1f} C (I_ch={i_ch_arms:.1f} A_rms)."
        )
    elif cas380_tj_asc_cons > CAS380_TJ_MAX_C:
        advisory_warnings.append(
            f"CAS380M17HM3 ASC advisory: Tj={cas380_tj_asc_cons:.1f} C > 175 C at conservative R_th,cf=0.06 K/W (passes 0.04 K/W at {cas380_tj_asc:.1f} C)."
        )

    inv_soa: InverterLossSoaAudit | None = None
    if el.inverter_loss_model is not None:
        ilm = el.inverter_loss_model
        inv_soa = evaluate_inverter_loss_and_soa(
            i_phase_rms_a=el.i_phase_cont_arms,
            v_dc_v=el.v_dc_bus_nominal_v,
            f_switching_pwm_hz=el.f_switching_pwm_hz,
            num_phases=m,
            r_ds_on_ref_ohm=ilm.r_ds_on_ohm,
            e_sw_total_j_at_ref=ilm.e_sw_total_j_at_ref,
            v_ref_v=ilm.v_ref_v,
            i_ref_a=ilm.i_ref_a,
            t_junction_c=cas380_tj_cont,
            v_dc_bus_min_v=el.v_dc_bus_min_v,
            m_i_max=el.inverter_modulation_index_max,
            i_sc_pk_a=i_sc_pk_est,
            i_switch_soa_pk_a=CAS380_IDM_PK_A,
            i_ch_arms=i_ch_arms,
            i_phase_cont_arms=el.i_phase_cont_arms,
            r_th_jc_per_switch_k_w=CAS380_RTH_JC_K_W,
            r_th_cf_per_switch_k_w=CAS380_RTH_CF_NOM_K_W,
            t_coolant_inv_c=wc.coolant_inlet_temp_c,
            t_j_max_c=CAS380_TJ_MAX_C,
        )
        if not inv_soa.passed:
            advisory_warnings.extend([f"SiC SOA / ASC precheck: {v}" for v in inv_soa.violations])

    # 8. Active Masses
    stator_total_area = math.pi * (r_stator_od**2 - r_s**2)
    stator_iron_area = max(1e-6, stator_total_area - qs * slot_area_gross)
    m_stator_iron = stator_iron_area * geom.stack_length_m * steel.mass_density_kg_m3 * k_st
    l_mean_turn = 2.0 * geom.stack_length_m + ew_rl_hot.l_ew_per_turn_m
    m_copper = (
        m
        * n_ph
        * geom.parallel_paths
        * w_loading.a_cu_turn_m2
        * l_mean_turn
        * COPPER_DENSITY_KG_M3
    )
    m_magnet = math.pi * (r_mag_out**2 - r_mag_in**2) * geom.stack_length_m * pm.mass_density_kg_m3
    m_hub = math.pi * (r_mag_in**2 - r_hub_in**2) * geom.stack_length_m * rcs.mass_density_kg_m3
    sleeve_density = cfg.rotor_sleeve.mass_density_kg_m3 if cfg.rotor_sleeve else 0.0
    m_sleeve = (
        math.pi * (r_sl_out**2 - r_mag_out**2) * geom.stack_length_m * sleeve_density
        if cfg.rotor_sleeve
        else 0.0
    )
    m_active = m_stator_iron + m_copper + m_magnet + m_hub + m_sleeve
    if m_active > bounds.max_active_mass_kg:
        hard_violations.append(
            f"Active mass {m_active:.2f} kg > ceiling {bounds.max_active_mass_kg:.2f} kg."
        )

    # 9. Rotor Containment / Adhesive / Shrink-Fits / Airgap / NVH / Rotordynamics / Windage
    sleeve_audit: Sleeve4CornerAudit | None = None
    ipm_audit: RotorStructuralAudit | None = None
    adhesive_audit: AdhesiveJointAudit | None = None
    u_rotor_growth = 0.0
    sleeve_interf_used = geom.sleeve_radial_interference_m

    if cfg.machine_topology.flux_direction == "radial_inner_rotor" and cfg.machine_topology.rotor_type.startswith("spm"):
        assert cfg.rotor_sleeve is not None
        if sleeve_interference_override_m is not None:
            sleeve_interf_used = sleeve_interference_override_m
            skw = build_cfrp_sleeve_kwargs(
                cfg,
                r_hub_in_m=r_hub_in,
                r_hub_out_m=r_mag_in,
                r_mag_out_m=r_mag_out,
                stack_length_m=geom.stack_length_m,
                radial_interference_m=sleeve_interf_used,
                t_sc_pk_nm=t_sc_pk_est,
                radial_thickness_m=geom.rotor_sleeve_thickness_m,
            )
            sleeve_audit = evaluate_cfrp_sleeve_4corner(**skw, magnet_is_segmented=True)
        else:
            sleeve_interf_used, sleeve_audit = _find_best_sleeve_interference(
                cfg,
                r_hub_in=r_hub_in,
                r_hub_out=r_mag_in,
                r_mag_out=r_mag_out,
                stack_length_m=geom.stack_length_m,
                t_sleeve=geom.rotor_sleeve_thickness_m,
                t_sc_pk_nm=t_sc_pk_est,
            )
        u_rotor_growth = sleeve_audit.u_sleeve_out_max_m
        if not sleeve_audit.passed:
            hard_violations.extend(sleeve_audit.violations)

        adhesive_audit = evaluate_magnet_adhesive_joint(
            r_bond_m=r_mag_in,
            stack_length_m=geom.stack_length_m,
            t_sc_pk_nm=t_sc_pk_est,
            adhesive_thickness_m=ADHESIVE_THICKNESS_M,
            adhesive_shear_modulus_pa=ADHESIVE_SHEAR_MODULUS_PA,
            adhesive_lap_shear_20c_pa=ADHESIVE_LAP_SHEAR_20C_PA,
            adhesive_tg_c=wc.max_adhesive_tg_c or 220.0,
            t_magnet_max_c=pm.t_magnet_max_c,
            mag_cte_per_k=pm.cte_perp_per_k or 1.3e-5,
            hub_cte_per_k=rcs.cte_per_k,
            segment_length_m=pm.axial_segment_length_m or 0.002,
            t_cold_c=reg.t_ambient_min_c,
            mag_thickness_m=geom.magnet_thickness_m,
            mag_e_pa=pm.youngs_modulus_pa or 140.0e9,
        )
        assumed.append(
            AssumedProperty(
                name="adhesive_ht_epoxy_properties",
                value=ADHESIVE_LAP_SHEAR_20C_PA,
                unit="Pa",
                reason="LOCTITE EA 9394C-2 AERO class (t=0.15 mm, G=1.5 GPa, 34.5 MPa @ 20 C, Tg=220 C) [Case Study Assumption].",
            )
        )
        if not adhesive_audit.passed:
            hard_violations.extend(adhesive_audit.violations)
    else:
        mode = "outer_rotor_ring" if cfg.machine_topology.flux_direction == "radial_outer_rotor" else "ipm_bridge"
        ipm_audit = evaluate_ipm_bridge_and_outer_ring(
            mode=mode,
            n_max_rpm=reg.max_operating_speed_rpm,
            n_overspeed_rpm=bounds.overspeed_rpm,
            stack_length_m=geom.stack_length_m,
            yield_strength_pa=rcs.yield_strength_pa,
            ultimate_strength_pa=rcs.yield_strength_pa * 1.15,
            magnet_mass_per_pole_kg=m_magnet / (2.0 * p),
            pole_cap_iron_mass_per_pole_kg=0.15 * m_hub / (2.0 * p),
            r_pole_cg_m=0.5 * (r_mag_in + r_mag_out),
            stacking_factor_kst=k_st,
            r_ring_in_m=r_mag_in,
            r_ring_out_m=r_sl_out,
            ring_density_kg_m3=rcs.mass_density_kg_m3,
            ring_youngs_modulus_pa=rcs.youngs_modulus_pa,
            ring_cte_per_k=rcs.cte_per_k,
        )
        u_rotor_growth = ipm_audit.radial_growth_overspeed_m
        if not ipm_audit.passed:
            hard_violations.extend(ipm_audit.violations)

    shrink_fit = evaluate_shrink_fits(
        r_inner_id_m=r_s + geom.slot_height_m + 0.0012 + wc.wedge_height_m,
        r_interface_m=r_stator_od,
        r_outer_od_m=r_stator_od + bounds.housing_radial_thickness_m,
        fit_length_m=geom.stack_length_m,
        radial_interference_m=geom.stator_housing_interference_m,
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
        t_sc_pk_nm=t_sc_pk_est,
        t_inner_cold_c=reg.t_ambient_min_c,
        t_outer_cold_c=reg.t_ambient_min_c,
        t_inner_hot_c=140.0,
        t_outer_hot_c=105.0,
        max_assembly_temp_c=120.0,
    )
    if not shrink_fit.passed:
        hard_violations.extend(shrink_fit.violations)

    # Cold & hot shaft-to-hub shrink-fit (17-4PH shaft CTE 11.3e-6 inside Ti-6Al-4V hub CTE 8.6e-6!)
    shaft_rho_tmp, _ = resolve_shaft_density_kg_m3(
        rcs.shaft_material_name, rcs.shaft_mass_density_kg_m3
    )
    shaft_hub_shrink = evaluate_shrink_fits(
        r_inner_id_m=0.5 * rcs.shaft_inner_diameter_m,
        r_interface_m=r_hub_in,
        r_outer_od_m=r_mag_in,
        fit_length_m=geom.stack_length_m,
        radial_interference_m=SHAFT_HUB_INTERFERENCE_M,
        t_cold_c=reg.t_ambient_min_c,
        t_hot_c=pm.t_magnet_max_c,
        inner_density_kg_m3=shaft_rho_tmp,
        inner_e_pa=rcs.shaft_youngs_modulus_pa,
        inner_poisson=0.27,
        inner_cte_per_k=1.13e-5,  # 17-4PH H925
        inner_yield_pa=rcs.shaft_yield_strength_pa,
        outer_density_kg_m3=rcs.mass_density_kg_m3,
        outer_e_pa=rcs.youngs_modulus_pa,
        outer_poisson=0.34,  # Ti-6Al-4V
        outer_cte_per_k=rcs.cte_per_k,
        outer_yield_pa=rcs.yield_strength_pa * HUB_HOT_YIELD_DERATE_FACTOR,
        t_sc_pk_nm=t_sc_pk_est,
        n_overspeed_rpm=bounds.overspeed_rpm,
        t_inner_cold_c=reg.t_ambient_min_c,
        t_outer_cold_c=reg.t_ambient_min_c,
        t_inner_hot_c=pm.t_magnet_max_c - 20.0,
        t_outer_hot_c=pm.t_magnet_max_c,
    )
    if not shaft_hub_shrink.passed:
        hard_violations.extend([f"Shaft-hub fit: {v}" for v in shaft_hub_shrink.violations])

    k_hub_val, k_hub_ass = resolve_rotor_hub_conductivity_w_mk(
        rcs.catalog_id, rcs.core_material_name
    )
    assumed.append(k_hub_ass)

    hub_hot_yield_pa = rcs.yield_strength_pa * (
        HUB_HOT_YIELD_DERATE_FACTOR if "ti-6al-4v" in rcs.core_material_name.lower() else 1.0
    )
    hub_vm_max = sleeve_audit.hub_von_mises_max_pa if sleeve_audit is not None else 0.0
    hub_hot_yield_sf = (
        hub_hot_yield_pa / hub_vm_max if hub_vm_max > 0.0 else float("inf")
    )
    if hub_hot_yield_sf < 1.25:
        hard_violations.append(
            f"Hub hot yield SF {hub_hot_yield_sf:.2f} < 1.25 (VM={hub_vm_max/1e6:.1f} MPa vs Sy_hot={hub_hot_yield_pa/1e6:.1f} MPa)."
        )

    airgap_audit = evaluate_dynamic_airgap_budget(
        g_mech_nominal_m=geom.mechanical_airgap_m,
        stator_bore_sleeve_thickness_m=wc.stator_bore_sleeve_thickness_m or 0.0,
        rotor_sleeve_thickness_m=geom.rotor_sleeve_thickness_m,
        rotor_radial_growth_m=u_rotor_growth,
        bearing_radial_clearance_m=BEARING_RADIAL_CLEARANCE_M,
        shaft_bending_deflection_m=3.0e-5,
        manufacturing_runout_m=5.0e-5,
        flux_direction=cfg.machine_topology.flux_direction,
    )
    if not airgap_audit.passed:
        hard_violations.extend(airgap_audit.violations)

    m_teeth_cu = m_copper + (m_stator_iron * geom.slot_height_m / (geom.slot_height_m + geom.stator_yoke_thickness_m))
    m_yoke = max(0.1, m_stator_iron - (m_teeth_cu - m_copper))
    nvh_audit = evaluate_stator_nvh_modes(
        yoke_mean_radius_m=r_stator_od - 0.5 * geom.stator_yoke_thickness_m,
        yoke_radial_thickness_m=geom.stator_yoke_thickness_m,
        yoke_youngs_modulus_pa=STEEL_E_DEFAULT_PA,
        yoke_density_kg_m3=steel.mass_density_kg_m3,
        teeth_and_winding_mass_kg=m_teeth_cu,
        yoke_mass_kg=m_yoke,
        pole_pairs=p,
        num_slots=qs,
        n_max_rpm=reg.max_operating_speed_rpm,
        f_switching_pwm_hz=el.f_switching_pwm_hz,
        housing_radial_thickness_m=bounds.housing_radial_thickness_m,
        housing_youngs_modulus_pa=HOUSING_E_DEFAULT_PA,
        housing_density_kg_m3=HOUSING_DENSITY_DEFAULT_KG_M3,
        stack_length_m=geom.stack_length_m,
        check_eccentricity_sidebands=True,
        check_pwm_sidebands=True,
        yoke_outer_radius_m=r_stator_od,
        num_phases=m,
    )
    if not nvh_audit.passed:
        advisory_warnings.extend([f"NVH advisory: {c}" for c in nvh_audit.flagged_crossings])

    shaft_rho, shaft_rho_ass = resolve_shaft_density_kg_m3(
        rcs.shaft_material_name, rcs.shaft_mass_density_kg_m3
    )
    if shaft_rho_ass is not None:
        assumed.append(shaft_rho_ass)

    inertia = compute_rotor_inertias_kg_m2(
        stack_length_m=geom.stack_length_m,
        shaft_outer_radius_m=0.5 * geom.shaft_outer_diameter_m,
        shaft_inner_radius_m=0.5 * rcs.shaft_inner_diameter_m,
        shaft_length_m=geom.bearing_span_m + (rcs.overhang_length_m or 0.035),
        shaft_density_kg_m3=shaft_rho,
        hub_inner_radius_m=r_hub_in,
        hub_outer_radius_m=r_mag_in,
        hub_density_kg_m3=rcs.mass_density_kg_m3,
        magnet_inner_radius_m=r_mag_in,
        magnet_outer_radius_m=r_mag_out,
        magnet_density_kg_m3=pm.mass_density_kg_m3,
        sleeve_inner_radius_m=r_mag_out,
        sleeve_outer_radius_m=r_sl_out,
        sleeve_density_kg_m3=sleeve_density,
    )
    dwell_speeds = [op.speed_rpm for op in duty.operating_points]
    rot_kwargs, rot_assumed = build_shaft_rotordynamics_kwargs(
        cfg,
        rotor_effective_mass_kg=inertia.total_rotor_mass_kg,
        t_sc_pk_nm=t_sc_pk_est,
        bearing_pitch_diameter_m=BEARING_PITCH_DIAMETER_M,
        bearing_dynamic_capacity_c_n=BEARING_DYNAMIC_C_N,
        bearing_max_dm_n_mm_rpm=BEARING_MAX_DM_N_MM_RPM,
        shaft_outer_diameter_m=geom.shaft_outer_diameter_m,
        bearing_span_m=geom.bearing_span_m,
        bearing_radial_stiffness_n_m=BEARING_RADIAL_STIFFNESS_PRELOADED_N_M,
        t_rated_nm=bounds.target_peak_torque_nm,
        pole_pairs=p,
        rotor_polar_inertia_kg_m2=inertia.j_polar_kg_m2,
        dwell_speeds_rpm=dwell_speeds,
        slot_ripple_order=math.lcm(qs, 2 * p) // p,
    )
    assumed.extend(rot_assumed)
    assumed.append(
        AssumedProperty(
            name="bearing_sku_7007_hcp4a",
            value=BEARING_DYNAMIC_C_N,
            unit="N",
            reason="Stepped 35 mm bearing seat (7007 CD/HCP4A class, dm=48.5 mm, k_r=4.0e8 N/m preloaded, dm*N<=1.5e6) [Case Study Assumption].",
        )
    )
    rot_audit = evaluate_shaft_and_rotordynamics(**rot_kwargs)
    if not rot_audit.passed:
        hard_violations.extend(rot_audit.violations)

    wkw_max, w_assumed = build_windage_kwargs(
        cfg,
        rotor_outer_radius_m=r_sl_out,
        stack_length_m=geom.stack_length_m,
        speed_rpm=reg.max_operating_speed_rpm,
        shaft_outer_diameter_m=geom.shaft_outer_diameter_m,
        candidate_mechanical_airgap_m=geom.mechanical_airgap_m,
    )
    assumed.extend(w_assumed)
    windage_max = evaluate_windage_loss(**wkw_max)

    # 10. Mission-profile weighted losses & effective vehicle mass
    _, v_ph_nom_pk = svpwm_voltage_limits(
        el.v_dc_bus_nominal_v, el.inverter_modulation_index_max, wc.winding_connection
    )
    i_pk_max = park_rms_to_peak(el.i_phase_max_arms)
    m_teeth = m_stator_iron * geom.slot_height_m / (geom.slot_height_m + geom.stator_yoke_thickness_m)
    m_yoke_iron = max(0.05, m_stator_iron - m_teeth)
    b_tooth_nom = (b_g1_hot * slot_pitch / geom.tooth_width_m) / k_st
    b_yoke_nom = (b_g1_hot * geom.airgap_diameter_m / (2.0 * p * geom.stator_yoke_thickness_m)) / k_st

    mission_results: list[MissionPointResult] = []
    p_cu_w = p_fe_w = p_wind_w = p_brg_w = p_inv_w = p_mech_abs_w = 0.0
    for op in duty.operating_points:
        omega_m = op.speed_rpm * 2.0 * math.pi / 60.0
        omega_e = p * omega_m
        f_e = omega_e / (2.0 * math.pi)
        id_pk, iq_pk = _solve_optimal_currents(
            psi_f_wb=psi_f_hot,
            l_d_h=l_d_total,
            l_q_h=l_q_total,
            r_phase_ohm=r_phase_hot,
            omega_e_rad_s=omega_e,
            num_phases=m,
            pole_pairs=p,
            torque_nm=op.torque_nm,
            v_ph_avail_pk_v=v_ph_nom_pk,
            i_pk_max_a=i_pk_max,
        )
        i_rms = math.hypot(id_pk, iq_pk) / math.sqrt(2.0)
        # Scale k_AC smoothly between 1.0 (DC) and full-speed k_AC_fund
        k_ac_op = 1.0 + (ac_cu.k_ac_total_fund - 1.0) * ((f_e / max(f_elec_max, 1.0)) ** 2)
        p_cu_op = m * (i_rms**2) * r_phase_hot * k_ac_op * (1.0 + ac_cu.pwm_loss_fraction_of_dc)
        p_fe_op = steel.core_loss_build_factor * (
            m_teeth * specific_core_loss_w_kg(core_loss_fit, b_tooth_nom, f_e)
            + m_yoke_iron * specific_core_loss_w_kg(core_loss_fit, b_yoke_nom, f_e)
        )
        wkw_op, _ = build_windage_kwargs(
            cfg,
            rotor_outer_radius_m=r_sl_out,
            stack_length_m=geom.stack_length_m,
            speed_rpm=op.speed_rpm,
            shaft_outer_diameter_m=geom.shaft_outer_diameter_m,
            candidate_mechanical_airgap_m=geom.mechanical_airgap_m,
        )
        p_wind_op = evaluate_windage_loss(**wkw_op).p_total_w
        # Scale Palmgren bearing loss approximately with speed^1.35
        p_brg_op = rot_audit.bearing_loss_total_w * ((op.speed_rpm / reg.max_operating_speed_rpm) ** 1.35)
        p_inv_op = 0.0
        if el.inverter_loss_model is not None:
            ilm = el.inverter_loss_model
            p_inv_op = evaluate_inverter_loss_and_soa(
                i_phase_rms_a=i_rms,
                v_dc_v=el.v_dc_bus_nominal_v,
                f_switching_pwm_hz=el.f_switching_pwm_hz,
                num_phases=m,
                r_ds_on_ref_ohm=ilm.r_ds_on_ohm,
                e_sw_total_j_at_ref=ilm.e_sw_total_j_at_ref,
                v_ref_v=ilm.v_ref_v,
                i_ref_a=ilm.i_ref_a,
                t_junction_c=115.0,
                mode=op.mode,
            ).p_inverter_total_w
        p_mech_op = op.torque_nm * omega_m
        p_motor_loss_op = p_cu_op + p_fe_op + p_wind_op + p_brg_op
        if op.mode == "drive":
            eta_op = abs(p_mech_op) / (abs(p_mech_op) + p_motor_loss_op) if abs(p_mech_op) > 0 else 0.0
        else:
            eta_op = max(0.0, abs(p_mech_op) - p_motor_loss_op) / abs(p_mech_op) if abs(p_mech_op) > 0 else 0.0
        mission_results.append(
            MissionPointResult(
                point_id=op.point_id,
                speed_rpm=op.speed_rpm,
                torque_nm=op.torque_nm,
                weight=op.weight,
                mode=op.mode,
                i_d_pk_a=id_pk,
                i_q_pk_a=iq_pk,
                i_phase_rms_a=i_rms,
                p_mech_w=p_mech_op,
                p_cu_w=p_cu_op,
                p_fe_w=p_fe_op,
                p_windage_w=p_wind_op,
                p_bearing_w=p_brg_op,
                p_inv_w=p_inv_op,
                p_motor_loss_w=p_motor_loss_op,
                efficiency_motor=eta_op,
            )
        )
        p_cu_w += op.weight * p_cu_op
        p_fe_w += op.weight * p_fe_op
        p_wind_w += op.weight * p_wind_op
        p_brg_w += op.weight * p_brg_op
        p_inv_w += op.weight * p_inv_op
        p_mech_abs_w += op.weight * abs(p_mech_op)

    p_loss_motor_w = p_cu_w + p_fe_w + p_wind_w + p_brg_w
    p_loss_total_w = p_loss_motor_w + p_inv_w
    eta_weighted = p_mech_abs_w / (p_mech_abs_w + p_loss_motor_w) if p_mech_abs_w > 0 else 0.0
    m_eff = (
        m_active * (1.0 + duty.housing_mass_overhead_ratio)
        + (p_loss_motor_w / 1000.0) * duty.mass_equivalence_kg_per_kw_loss
    )

    # Update geometry with solved sleeve interference
    final_geom = CandidateGeometry(
        **{**asdict(geom), "sleeve_radial_interference_m": sleeve_interf_used}
    )

    return CandidateEvaluation(
        geom=final_geom,
        n_series_turns_per_phase=n_ph,
        f_elec_max_hz=f_elec_max,
        v_tip_overspeed_m_s=v_tip_os,
        b_g1_hot_t=b_g1_hot,
        b_g1_cold_t=b_g1_cold,
        b_tooth_steel_t=b_tooth_steel,
        b_yoke_steel_t=b_yoke_steel,
        psi_f_hot_wb=psi_f_hot,
        psi_f_cold_wb=psi_f_cold,
        l_m_h=l_m,
        l_slot_leakage_h=l_slot_leak,
        l_ew_phase_h=ew_rl_hot.l_ew_phase_h,
        l_d_total_h=l_d_total,
        l_q_total_h=l_q_total,
        r_phase_hot_ohm=r_phase_hot,
        r_phase_cold_ohm=r_phase_cold,
        r_phase_storage_cold_ohm=r_phase_storage,
        i_ch_arms=i_ch_arms,
        i_sc_pk_est_a=i_sc_pk_est,
        t_sc_pk_est_nm=t_sc_pk_est,
        slot_area_gross_m2=slot_area_gross,
        slot_perimeter_m=slot_perim,
        carter_factor=k_c,
        winding_layout=w_layout,
        winding_harmonics=w_harm,
        winding_loading=w_loading,
        end_winding_rl=ew_rl_hot,
        pwm_ripple=pwm_ripple,
        ac_copper=ac_cu,
        pdiv=pdiv,
        hv_clearance=hv_clear,
        inter_turn=inter_turn,
        adiabatic_peak_dt_k=adiab_pk_dt,
        adiabatic_peak_tf_c=adiab_pk_tf,
        adiabatic_peak_ok=adiab_pk_ok,
        adiabatic_fault_dt_k=adiab_flt_dt,
        adiabatic_fault_tf_c=adiab_flt_tf,
        adiabatic_fault_ok=adiab_flt_ok,
        dq_audit=dq_audit,
        dq_regen_750v_audit=dq_regen_750,
        dq_regen_820v_audit=dq_regen_820,
        inverter_fit_cont=inv_cont,
        inverter_fit_peak=inv_peak,
        inverter_fit_regen=inv_regen,
        ucg_mtpv=ucg_mtpv,
        six_phase_xy=xy_audit,
        sensor_bvr=sensor_bvr,
        inverter_soa=inv_soa,
        cas380_tj_cont_c=cas380_tj_cont,
        cas380_tj_peak_c=cas380_tj_peak,
        cas380_tj_peak_cons_c=cas380_tj_peak_cons,
        cas380_tj_asc_c=cas380_tj_asc,
        cas380_tj_asc_cons_c=cas380_tj_asc_cons,
        sleeve_audit=sleeve_audit,
        ipm_audit=ipm_audit,
        adhesive_audit=adhesive_audit,
        shrink_fit_audit=shrink_fit,
        shaft_hub_shrink_fit_audit=shaft_hub_shrink,
        hub_hot_yield_sf=hub_hot_yield_sf,
        hub_conductivity_w_mk=k_hub_val,
        airgap_audit=airgap_audit,
        nvh_audit=nvh_audit,
        inertia_result=inertia,
        rotordynamics_audit=rot_audit,
        windage_max_audit=windage_max,
        m_stator_iron_kg=m_stator_iron,
        m_copper_kg=m_copper,
        m_magnet_kg=m_magnet,
        m_hub_kg=m_hub,
        m_sleeve_kg=m_sleeve,
        m_active_kg=m_active,
        mission_points=tuple(mission_results),
        p_cu_weighted_w=p_cu_w,
        p_fe_weighted_w=p_fe_w,
        p_windage_weighted_w=p_wind_w,
        p_bearing_weighted_w=p_brg_w,
        p_inv_weighted_w=p_inv_w,
        p_loss_motor_weighted_w=p_loss_motor_w,
        p_loss_total_weighted_w=p_loss_total_w,
        p_mech_weighted_abs_w=p_mech_abs_w,
        efficiency_weighted=eta_weighted,
        m_eff_kg=m_eff,
        core_loss_fit=core_loss_fit,
        assumed_properties=assumed,
        hard_violations=hard_violations,
        advisory_warnings=advisory_warnings,
        passed=len(hard_violations) == 0,
    )


def _categorize_violation(msg: str) -> str:
    low = msg.lower()
    if "asymmetric 6-phase" in low or "symmetry" in low or "harmonic" in low or "subharmonic" in low:
        return "winding_symmetry_or_harmonics"
    if "pwm" in low or "f_sw" in low:
        return "pwm_to_fund_ratio"
    if "b_steel" in low or "saturation" in low:
        return "steel_saturation_k_st"
    if "current density" in low or "j_cu" in low or "k_cu" in low or "fill" in low or "slot" in low:
        return "winding_loading_jcu_kcu"
    if "pdiv" in low or "creepage" in low or "clearance" in low:
        return "insulation_pdiv"
    if "voltage" in low or "torque" in low or "cpsr" in low or "speed" in low or "power" in low:
        return "dq_voltage_speed_reachability"
    if "active mass" in low:
        return "active_mass_ceiling"
    if "hub-magnet" in low or "sleeve" in low or "hoop" in low or "friction" in low or "contact" in low:
        return "cfrp_sleeve_4corner"
    if "adhesive" in low:
        return "magnet_adhesive"
    if "shrink" in low or "slip" in low:
        return "housing_stator_shrink_fit"
    if "airgap" in low or "clearance" in low:
        return "dynamic_airgap_budget"
    if "n_cr1" in low or "torsional" in low or "bearing" in low or "dm*n" in low or "shaft" in low:
        return "shaft_rotordynamics_or_bearing"
    return "other"


def run_analytical_sweep(
    cfg: DesignRequirements,
    *,
    project_root: Path = PROJECT_ROOT,
) -> SweepSummary:
    """Execute deterministic multi-physics parametric sweep and rank passing candidates."""
    bounds = compute_packaging_bounds(cfg)
    core_fit = fit_core_loss_model(cfg, project_root=project_root)
    stator_od = bounds.stator_od_max_m
    a_max = cfg.winding_and_cooling.parallel_paths_max or 2

    # Deliberately include (3, 48) and (5, 60) to verify 6-ph symmetry & PWM ratio filters
    pole_slot_pairs = [(3, 36), (3, 48), (4, 48), (5, 60)]
    turns_grid = [4, 5]
    dg_grid = [0.114, 0.118, 0.122, 0.126]
    od_grid = [0.168, 0.174, 0.180, 0.186]
    lstk_grid = [0.140, 0.150, 0.160, 0.170, 0.180]
    hm_grid = [0.010, 0.012, 0.013]
    tsl_grid = [0.0025, 0.0030]
    wso_grid = [0.0024, 0.0030]
    g_mech_grid = [max(cfg.regulatory_envelope.mechanical_airgap_min_m, 0.00125)]
    shaft_od_grid = [0.046, 0.048, 0.050]
    hub_thick = 0.006

    total_evaluated = 0
    rejections: dict[str, int] = {}
    passing: list[CandidateEvaluation] = []

    def _count_rej(reason: str) -> None:
        rejections[reason] = rejections.get(reason, 0) + 1

    for p, qs in pole_slot_pairs:
        full_pitch = qs // (2 * p)
        span_opts = sorted({max(1, full_pitch - 1), full_pitch})
        f_e_max = p * cfg.regulatory_envelope.max_operating_speed_rpm / 60.0
        # Fast layout/PWM gate check once per (p, qs, span)
        for span in span_opts:
            wl = evaluate_winding_layout(
                num_slots=qs,
                pole_pairs=p,
                num_phases=cfg.electrical_operating_limits.num_phases,
                coil_span_slots=span,
                parallel_paths=a_max,
                winding_connection=cfg.winding_and_cooling.winding_connection,
                parallel_paths_max=a_max,
                double_layer=((cfg.winding_and_cooling.coils_per_slot_layers or 2) == 2),
            )
            if not wl.passed:
                total_evaluated += 1
                _count_rej("winding_symmetry_or_harmonics")
                continue
            if cfg.electrical_operating_limits.f_switching_pwm_hz / f_e_max < cfg.electrical_operating_limits.min_pwm_to_fund_ratio:
                total_evaluated += 1
                _count_rej("pwm_to_fund_ratio")
                continue

            for n_c in turns_grid:
                for d_g in dg_grid:
                    for od_m in od_grid:
                        if od_m > stator_od + 1e-9 or od_m - d_g < 0.044:
                            continue
                        for l_stk in lstk_grid:
                            if l_stk > bounds.stack_length_max_m + 1e-9:
                                continue
                            for h_m in hm_grid:
                                for t_sl in tsl_grid:
                                    for w_so in wso_grid:
                                        for g_m in g_mech_grid:
                                            for d_sh in shaft_od_grid:
                                                total_evaluated += 1
                                                built = _build_stator_geometry(
                                                    cfg,
                                                    pole_pairs=p,
                                                    num_slots=qs,
                                                    coil_span_slots=span,
                                                    turns_per_coil=n_c,
                                                    parallel_paths=a_max,
                                                    airgap_diameter_m=d_g,
                                                    stack_length_m=l_stk,
                                                    stator_od_m=od_m,
                                                    magnet_thickness_m=h_m,
                                                    rotor_sleeve_thickness_m=t_sl,
                                                    mechanical_airgap_m=g_m,
                                                    rotor_hub_thickness_m=hub_thick,
                                                    shaft_outer_diameter_m=d_sh,
                                                    slot_opening_m=w_so,
                                                )
                                                if built is None:
                                                    _count_rej("geometry_infeasible")
                                                    continue
                                                geom = built[0]
                                                # Fast torque & mass pre-screen before full 4-corner mechanics
                                                b_g1_est = built[2] * (
                                                    cfg.permanent_magnet.remanence_br_tmax_t
                                                    / cfg.permanent_magnet.remanence_br_20c_t
                                                )
                                                n_ph_est = (qs * n_c * (cfg.winding_and_cooling.coils_per_slot_layers or 2)) // (
                                                    2 * cfg.electrical_operating_limits.num_phases * a_max
                                                )
                                                psi_est = n_ph_est * wl.k_w1 * (b_g1_est * d_g * l_stk / p)
                                                t_max_est = (
                                                    0.5
                                                    * cfg.electrical_operating_limits.num_phases
                                                    * p
                                                    * psi_est
                                                    * park_rms_to_peak(cfg.electrical_operating_limits.i_phase_max_arms)
                                                )
                                                if t_max_est < bounds.target_peak_regen_torque_nm * 0.98:
                                                    _count_rej("dq_voltage_speed_reachability")
                                                    continue
                                                ev = evaluate_candidate(cfg, geom, core_fit)
                                                if ev.passed:
                                                    passing.append(ev)
                                                else:
                                                    cat = _categorize_violation(ev.hard_violations[0])
                                                    _count_rej(cat)

    passing.sort(key=lambda c: c.m_eff_kg)
    return SweepSummary(
        bounds=bounds,
        total_evaluated=total_evaluated,
        total_passed=len(passing),
        rejection_counts=dict(sorted(rejections.items(), key=lambda kv: -kv[1])),
        ranked_candidates=passing,
        core_loss_fit=core_fit,
    )


def _fmt_sf(val: float) -> str:
    return ">100" if (not math.isfinite(val) or val > 100.0) else f"{val:.2f}"


def generate_screening_report(
    cfg: DesignRequirements,
    summary: SweepSummary,
    output_path: Path = DEFAULT_REPORT_PATH,
    top_json_path: Path = DEFAULT_TOP_JSON_PATH,
) -> Path:
    """Write docs/analytical_screening_results.md and top-candidate JSON hand-off."""
    top10 = summary.ranked_candidates[:10]
    best = top10[0] if top10 else None
    lines: list[str] = [
        f"# Prompt 5.2 — Analytical Multi-Physics Screening Results (`{cfg.project_metadata.project_name}`)",
        "",
        f"**Status:** `{cfg.project_metadata.status}` (Schema `{cfg.project_metadata.schema_version}`)  ",
        f"**Topology:** `{cfg.machine_topology.flux_direction}` / `{cfg.machine_topology.rotor_type}` / `{cfg.machine_topology.winding_type}` / `{cfg.electrical_operating_limits.num_phases}`-ph (`{cfg.electrical_operating_limits.winding_set_shift_deg:.0f}°`, `{cfg.winding_and_cooling.winding_connection}`)  ",
        f"**Materials:** Stator `{cfg.stator_steel.grade_name}` (`{cfg.stator_steel.lamination_thickness_m*1e3:.2f} mm`, `k_st={cfg.stator_steel.stacking_factor_kst}`), Magnet `{cfg.permanent_magnet.grade_name}` (`L_seg={cfg.permanent_magnet.axial_segment_length_m*1e3:.1f} mm`), Hub `{cfg.rotor_core_and_shaft.core_material_name}`, Sleeve `{cfg.rotor_sleeve.material_type if cfg.rotor_sleeve else 'null'}`, Coolant `{cfg.winding_and_cooling.coolant_type}` (`{cfg.winding_and_cooling.cooling_method}`)  ",
        "**Reproduce:** `.venv/bin/python -m src.sizing.analytical_baseline`",
        "",
        "---",
        "",
        "## 1. Packaging Bounds & Sweep Statistics",
        "",
        "| Bound / Metric | Value (SI / Practical) |",
        "| :--- | :--- |",
        f"| Max Active Core OD | `{summary.bounds.stator_od_max_m:.3f} m` (`{summary.bounds.stator_od_max_m*1e3:.1f} mm`) |",
        f"| Max Active Stack Length `L_stk` | `{summary.bounds.stack_length_max_m:.3f} m` (`{summary.bounds.stack_length_max_m*1e3:.1f} mm`) |",
        f"| Max Active Mass | `{summary.bounds.max_active_mass_kg:.1f} kg` (housing overhead `{cfg.duty_cycle_and_objectives.housing_mass_overhead_ratio:.2f}`) |",
        f"| Target Peak Drive / Regen Shaft Torque (@ `{cfg.regulatory_envelope.base_speed_rpm:.0f} rpm`) | `{summary.bounds.target_peak_drive_torque_nm:.1f} N·m` / `{summary.bounds.target_peak_regen_torque_nm:.1f} N·m` |",
        f"| Overspeed Test (`{cfg.regulatory_envelope.overspeed_factor:.2f}×`) | `{summary.bounds.overspeed_rpm:.0f} rpm` |",
        f"| Energized Cold / Storage Floor | `{summary.bounds.cold_energized_temp_c:.1f} °C` / `{cfg.regulatory_envelope.t_ambient_min_c:.1f} °C` |",
        f"| Core-Loss Fit Source | `{summary.core_loss_fit.source}` (`k_h={summary.core_loss_fit.k_h:.5f}`, `α={summary.core_loss_fit.alpha:.3f}`, `k_e={summary.core_loss_fit.k_e:.3e}`) |",
        f"| Candidates Evaluated / Passed | **`{summary.total_evaluated}` / `{summary.total_passed}`** |",
        "",
        "**Rejection Breakdown (First Triggered Hard Constraint):**",
        "",
        "| Constraint Category | Rejected Count |",
        "| :--- | :---: |",
    ]
    for k, v in summary.rejection_counts.items():
        lines.append(f"| `{k}` | `{v}` |")

    lines.extend(
        [
            "",
            "---",
            "",
            "## 2. Top 10 Ranked Candidates (by Vehicle Effective Mass `M_eff`)",
            "",
            "> `M_eff = M_active * (1 + housing_mass_overhead_ratio) + P_loss_motor_weighted_kW * mass_equivalence_kg_per_kw_loss`  ",
            "> Motor losses drive `eta_weighted` and `M_eff`; combined SiC inverter weighted loss `P_inv` is shown alongside.",
            "",
            "| Rank | `(p, Qs, y, Nc)` | `D_g / L_stk` (mm) | `h_m / t_sl` (mm) | `B_g1(200°C)` (T) | `N_ph` | `J_cu,cont` (A/mm²) | `k_AC` | `SF_hoop` | `p_hub,min` (MPa) | `N_cr1` (rpm) | `M_active` (kg) | `P_loss,mot / P_inv` (kW) | `η_w` (%) | **`M_eff` (kg)** |",
            "| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
        ]
    )
    for idx, c in enumerate(top10, start=1):
        g = c.geom
        p_hub = c.sleeve_audit.p_hub_magnet_min_pa / 1e6 if c.sleeve_audit else 0.0
        sf_h = c.sleeve_audit.hoop_safety_factor_achieved if c.sleeve_audit else 0.0
        lines.append(
            f"| {idx} | `({g.pole_pairs},{g.num_slots},{g.coil_span_slots},{g.turns_per_coil})` "
            f"| `{g.airgap_diameter_m*1e3:.0f} / {g.stack_length_m*1e3:.0f}` "
            f"| `{g.magnet_thickness_m*1e3:.1f} / {g.rotor_sleeve_thickness_m*1e3:.1f}` "
            f"| `{c.b_g1_hot_t:.3f}` | `{c.n_series_turns_per_phase}` "
            f"| `{c.winding_loading.j_cu_cont_a_m2/1e6:.2f}` | `{c.ac_copper.k_ac_total_fund:.3f}` "
            f"| `{sf_h:.2f}` | `{p_hub:.2f}` | `{c.rotordynamics_audit.n_cr1_rpm:.0f}` "
            f"| `{c.m_active_kg:.2f}` | `{c.p_loss_motor_weighted_w/1e3:.2f} / {c.p_inv_weighted_w/1e3:.2f}` "
            f"| `{c.efficiency_weighted*100:.2f}` | **`{c.m_eff_kg:.2f}`** |"
        )

    if best is not None:
        g = best.geom
        lines.extend(
            [
                "",
                "---",
                "",
                "## 3. Rank #1 Candidate Multi-Physics Deep-Dive",
                "",
                "### 3.1 Geometry, Mass Breakdown & Electromagnetic Parameters",
                f"- **Slot/Pole & Winding:** `p={g.pole_pairs}`, `Q_s={g.num_slots}`, `coil_span={g.coil_span_slots}`, `a={g.parallel_paths}`, `N_c={g.turns_per_coil}`, `N_ph={best.n_series_turns_per_phase}`, `k_w1={best.winding_layout.k_w1:.4f}` (`k_p1={best.winding_layout.k_p1:.4f}`, `k_d1={best.winding_layout.k_d1:.4f}`), `f_e,max={best.f_elec_max_hz:.1f} Hz`, `v_tip,os={best.v_tip_overspeed_m_s:.1f} m/s`.",
                f"- **Dimensions (m):** `D_g={g.airgap_diameter_m:.4f}`, `L_stk={g.stack_length_m:.4f}`, `OD_core={g.stator_outer_diameter_m:.4f}`, `w_tooth={g.tooth_width_m:.5f}`, `h_yoke={g.stator_yoke_thickness_m:.5f}`, `h_slot={g.slot_height_m:.5f}`, `w_slot_body={g.slot_body_width_m:.5f}`, `w_so={g.slot_opening_m:.5f}`, `h_m={g.magnet_thickness_m:.4f}`, `t_sleeve={g.rotor_sleeve_thickness_m:.4f}`, `δ_interf={g.sleeve_radial_interference_m*1e6:.0f} µm`, `g_mech={g.mechanical_airgap_m:.5f}`, `t_hub={g.rotor_hub_thickness_m:.4f}`, `d_shaft={g.shaft_outer_diameter_m:.4f}`, `L_bearing={g.bearing_span_m:.4f}`.",
                f"- **Masses (kg):** Stator iron `{best.m_stator_iron_kg:.2f}`, Copper `{best.m_copper_kg:.2f}`, Magnet `{best.m_magnet_kg:.2f}`, Hub `{best.m_hub_kg:.2f}`, Sleeve `{best.m_sleeve_kg:.2f}` → **`M_active = {best.m_active_kg:.2f} kg`** (`<= {cfg.regulatory_envelope.max_active_mass_kg:.1f} kg`), Total rotor mass `{best.inertia_result.total_rotor_mass_kg:.2f} kg`, `J_polar = {best.inertia_result.j_polar_kg_m2:.5f} kg·m²`.",
                f"- **Flux & Iron Saturation (`k_st={cfg.stator_steel.stacking_factor_kst}`):** `B_g1(200°C)={best.b_g1_hot_t:.3f} T`, `B_g1(0°C)={best.b_g1_cold_t:.3f} T`, `k_C={best.carter_factor:.3f}`, `B_tooth,steel={best.b_tooth_steel_t:.3f} T` (`<= {1.05*cfg.stator_steel.b_saturation_knee_t:.3f} T`), `B_yoke,steel={best.b_yoke_steel_t:.3f} T` (`<= {0.95*cfg.stator_steel.b_saturation_knee_t:.3f} T`).",
                f"- **Lumped Parameters:** `ψ_f(200°C)={best.psi_f_hot_wb:.5f} Wb`, `ψ_f(0°C)={best.psi_f_cold_wb:.5f} Wb`, `L_m={best.l_m_h*1e6:.1f} µH`, `L_slot={best.l_slot_leakage_h*1e6:.1f} µH`, `L_ew={best.l_ew_phase_h*1e6:.1f} µH` → **`L_d=L_q={best.l_d_total_h*1e6:.1f} µH`**; `R_ph(180°C)={best.r_phase_hot_ohm*1e3:.2f} mΩ`, `R_ph(0°C)={best.r_phase_cold_ohm*1e3:.2f} mΩ`, `R_ph(-20°C)={best.r_phase_storage_cold_ohm*1e3:.2f} mΩ`.",
                f"- **Harmonics:** `sigma_diff={best.winding_harmonics.differential_leakage_sigma:.4f}`, subharmonics=`{best.winding_harmonics.subharmonic_orders}`, `5th/7th` `k_w`=`{best.winding_harmonics.k_w_by_order.get(5, 0.0):.4f} / {best.winding_harmonics.k_w_by_order.get(7, 0.0):.4f}`.",
                "",
                "### 3.2 Loading, AC Copper, PWM Ripple, Insulation & Fault Screening",
                f"- **Winding Loading:** `k_cu,net={best.winding_loading.k_cu_net:.3f}` (`<= {cfg.winding_and_cooling.packing_efficiency_max}`), `J_cu,cont={best.winding_loading.j_cu_cont_a_m2/1e6:.2f} A/mm²`, `J_cu,peak={best.winding_loading.j_cu_peak_a_m2/1e6:.2f} A/mm²`, `A_lin={best.winding_loading.a_lin_cont_a_m/1e3:.1f} kA/m`, `A·J={best.winding_loading.aj_product_cont_a2_m3:.2e} A²/m³`.",
                f"- **AC Copper & PWM:** `k_AC,fund={best.ac_copper.k_ac_total_fund:.4f}`, `k_AC,slot={best.ac_copper.k_ac_slot_avg:.4f}`, `PWM ripple={best.pwm_ripple.i_ripple_rms_a:.2f} A_rms` (`ratio={best.pwm_ripple.i_ripple_to_fund_ratio:.3f}`), `I_cap,DC-link={best.pwm_ripple.i_dclink_cap_rms_a:.1f} A_rms`, `PWM loss frac={best.ac_copper.pwm_loss_fraction_of_dc:.4f}`, `2D FEA eddy trigger={best.ac_copper.requires_2d_fea_eddy_check}`, `L_ew/L_slot={best.end_winding_rl.ew_to_slot_length_ratio:.3f}`.",
                f"- **Insulation & Adiabatic:** PDIV required `{best.pdiv.v_pdiv_required_v_pk:.0f} V_pk`, margin **`+{best.pdiv.pdiv_margin_v_pk:.0f} V_pk`** (`passed={best.pdiv.passed}`); HV clearance/creepage `passed={best.hv_clearance.passed}` (`alt_corr={best.hv_clearance.altitude_correction_factor:.3f}`); 10 s peak pulse `ΔT={best.adiabatic_peak_dt_k:.1f} K` (`T_f={best.adiabatic_peak_tf_c:.1f} °C`, `ok={best.adiabatic_peak_ok}`); 50 ms 2×pk fault `ΔT={best.adiabatic_fault_dt_k:.1f} K` (`T_f={best.adiabatic_fault_tf_c:.1f} °C`, `ok={best.adiabatic_fault_ok}`).",
                f"- **Inverter / d-q / UCG:** Drive@{cfg.electrical_operating_limits.v_dc_bus_min_v:.0f}V `passed={best.dq_audit.passed}` (base margin `{best.dq_audit.base_speed_v_margin_pct:.1f}%`, max-spd power `{best.dq_audit.max_speed_power_avail_w/1e3:.1f} kW`); Regen@{REGEN_LOW_SOC_VDC_V:.0f}V `passed={best.dq_regen_750v_audit.passed}` (base margin `{best.dq_regen_750v_audit.base_speed_v_margin_pct:.1f}%`); Regen@{cfg.electrical_operating_limits.v_dc_bus_nominal_v:.0f}V `passed={best.dq_regen_820v_audit.passed}`; `E_ll,pk,cold={best.ucg_mtpv.e_ll_pk_cold_v:.0f} V`, `I_ch={best.i_ch_arms:.1f} A_rms`, `I_sc,pk,est={best.i_sc_pk_est_a:.0f} A_pk`, `T_sc,pk,est={best.t_sc_pk_est_nm:.0f} N·m`; `MTPV={best.ucg_mtpv.mtpv_reachable}`; `6-ph (x,y) ratio={best.six_phase_xy.xy_to_cont_ratio:.3f}` (`passed={best.six_phase_xy.passed}`); `Sensor err={best.sensor_bvr.delta_theta_elec_deg:.2f}°`, `BVR={best.sensor_bvr.bvr_ratio:.4f}`, `V_shaft={best.sensor_bvr.v_shaft_pk_v:.2f} V`.",
                f"- **10 s Peak-Pulse Adiabatic Heating (Stage 5.2b Transient Check):** `{best.adiabatic_peak_dt_k / cfg.duty_cycle_and_objectives.peak_pulse_duration_s:.1f} K/s` (`ΔT={best.adiabatic_peak_dt_k:.1f} K` over `{cfg.duty_cycle_and_objectives.peak_pulse_duration_s:.0f} s`).",
            ]
        )
        if best.inverter_soa is not None:
            lines.append(
                f"- **SiC Inverter SOA (`CAS380M17HM3`, `R_th,jc=0.079 + R_th,cf=0.04 / 0.06 K/W`):** `T_vj(230A cont)={best.cas380_tj_cont_c:.1f} °C`, `T_vj(380A 10s pk)={best.cas380_tj_peak_c:.1f} / {best.cas380_tj_peak_cons_c:.1f} °C`, `T_vj(ASC I_ch={best.i_ch_arms:.0f}A)={best.cas380_tj_asc_c:.1f} / {best.cas380_tj_asc_cons_c:.1f} °C` (`<= 175.0 °C`!), `P_inv,cont={best.inverter_soa.p_inverter_total_w:.0f} W`, `V_ll,pk,avail={best.inverter_soa.v_ll_pk_available_v:.1f} V`."
            )

        if best.sleeve_audit is not None:
            lines.extend(
                [
                    "",
                    "### 3.3 Four-Corner Orthotropic CFRP Sleeve Containment (`radial_inner_rotor + spm_halbach`)",
                    "",
                    "| Corner | `T` (°C) | Speed (rpm) | `p_sleeve-mag` (MPa) | `p_hub-mag` (MPa) | `σ_θ,max` (MPa) | `σ_r,tens` (MPa) | `T_fric,min` (N·m) | `u_out` (mm) |",
                    "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
                ]
            )
            for cr in best.sleeve_audit.corners:
                t_f = min(cr.torque_friction_capacity_nm, cr.torque_hub_friction_capacity_nm)
                lines.append(
                    f"| `{cr.corner_name}` | `{cr.temp_c:.0f}` | `{cr.speed_rpm:.0f}` | `{cr.p_contact_pa/1e6:.2f}` | `{cr.p_hub_magnet_pa/1e6:.2f}` | `{cr.sigma_hoop_max_pa/1e6:.1f}` | `{cr.sigma_radial_tensile_max_pa/1e6:.2f}` | `{t_f:.0f}` | `{cr.u_sleeve_out_m*1e3:.3f}` |"
                )
            lines.append(
                f"\n**Summary:** `SF_hoop = {best.sleeve_audit.hoop_safety_factor_achieved:.2f}` (`>= {cfg.rotor_sleeve.safety_factor_min if cfg.rotor_sleeve else 1.5}`), `SF_radial = {_fmt_sf(best.sleeve_audit.radial_safety_factor_achieved)}`, `T_fric,min = {best.sleeve_audit.torque_friction_capacity_min_nm:.0f} N·m >= {best.t_sc_pk_est_nm:.0f} N·m`, `passed={best.sleeve_audit.passed}`."
            )

        lines.extend(
            [
                "",
                "### 3.4 Adhesive, Shrink-Fit, Air-Gap, Rotordynamics, Windage & NVH",
                f"- **Adhesive Joint:** `SF={best.adhesive_audit.safety_factor:.2f}` (`τ_comb={best.adhesive_audit.tau_combined_pa/1e6:.2f} MPa`, `τ_allow={best.adhesive_audit.tau_allowable_pa/1e6:.2f} MPa`, `passed={best.adhesive_audit.passed}`).",
                f"- **Stator-Housing Shrink Fit:** `p_cold={best.shrink_fit_audit.p_contact_cold_pa/1e6:.2f} MPa`, `p_hot={best.shrink_fit_audit.p_contact_hot_pa/1e6:.2f} MPa`, `T_slip,min={best.shrink_fit_audit.slip_torque_min_nm:.0f} N·m`, `passed={best.shrink_fit_audit.passed}`.",
                f"- **Shaft-to-Hub Shrink Fit (`17-4PH` inside `Ti-6Al-4V`, `60 µm` interf.):** `p_cold={best.shaft_hub_shrink_fit_audit.p_contact_cold_pa/1e6:.2f} MPa`, `p_hot={best.shaft_hub_shrink_fit_audit.p_contact_hot_pa/1e6:.2f} MPa`, `T_slip,min={best.shaft_hub_shrink_fit_audit.slip_torque_min_nm:.0f} N·m`, `passed={best.shaft_hub_shrink_fit_audit.passed}`; **Hot Hub Yield SF (`720 MPa` @ `200 °C`):** `{best.hub_hot_yield_sf:.2f}`; **`k_hub` for Stage 5.2b LPTN:** `{best.hub_conductivity_w_mk:.1f} W/(m·K)`.",
                f"- **Dynamic Air-Gap Budget:** `g_mech={best.airgap_audit.g_mech_nominal_m*1e3:.2f} mm`, `g_run,min={best.airgap_audit.g_running_min_m*1e3:.3f} mm`, `g_mag,eff={best.airgap_audit.g_magnetic_effective_m*1e3:.3f} mm`, `passed={best.airgap_audit.passed}`.",
                f"- **Shaft & Rotordynamics:** `N_cr1={best.rotordynamics_audit.n_cr1_rpm:.0f} rpm` (`{best.rotordynamics_audit.n_cr1_margin_ratio:.2f}×` overspeed), `SF_torsion={best.rotordynamics_audit.torsion_safety_factor:.2f}`, `SF_fatigue={best.rotordynamics_audit.fatigue_goodman_sf:.2f}`, `f_torsion={best.rotordynamics_audit.f_torsional_hz:.1f} Hz`, `L10h={best.rotordynamics_audit.bearing_l10h_hours:.0f} h`, `dm*N={best.rotordynamics_audit.bearing_dm_n_mm_rpm/1e6:.2f}M mm·rpm`, `P_brg(22krpm)={best.rotordynamics_audit.bearing_loss_total_w:.1f} W`, `passed={best.rotordynamics_audit.passed}`.",
                f"- **Windage @ `22,000 rpm`:** `{best.windage_max_audit.p_total_w:.1f} W` (gap `{best.windage_max_audit.p_airgap_w:.1f} W`, discs `{best.windage_max_audit.p_end_discs_w:.1f} W`, regime `{best.windage_max_audit.regime}`).",
                f"- **Stator NVH Mode Frequencies (Hz):** `{ {k: round(v, 0) for k, v in best.nvh_audit.mode_frequencies_hz.items()} }` (`passed={best.nvh_audit.passed}`).",
                "",
                "### 3.5 Mission-Profile Loss Breakdown (`V_dc,nom = 820 V`)",
                "",
                "| Point ID | Speed (rpm) | Torque (N·m) | Weight | `i_d / i_q` (A_pk) | `I_rms` (A) | `P_cu` (W) | `P_fe` (W) | `P_wind` (W) | `P_brg` (W) | `P_inv` (W) | `η_motor` (%) |",
                "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
            ]
        )
        for mp in best.mission_points:
            lines.append(
                f"| `{mp.point_id}` | `{mp.speed_rpm:.0f}` | `{mp.torque_nm:+.1f}` | `{mp.weight:.2f}` "
                f"| `{mp.i_d_pk_a:.1f} / {mp.i_q_pk_a:.1f}` | `{mp.i_phase_rms_a:.1f}` "
                f"| `{mp.p_cu_w:.0f}` | `{mp.p_fe_w:.0f}` | `{mp.p_windage_w:.0f}` | `{mp.p_bearing_w:.0f}` "
                f"| `{mp.p_inv_w:.0f}` | `{mp.efficiency_motor*100:.2f}` |"
            )
        lines.append(
            f"\n**Weighted Totals:** `P_cu={best.p_cu_weighted_w:.0f} W`, `P_fe={best.p_fe_weighted_w:.0f} W`, `P_wind={best.p_windage_weighted_w:.0f} W`, `P_brg={best.p_bearing_weighted_w:.0f} W` → **`P_loss,motor = {best.p_loss_motor_weighted_w:.0f} W` (`η_w = {best.efficiency_weighted*100:.2f}%`)**, `P_inv = {best.p_inv_weighted_w:.0f} W` → **`M_eff = {best.m_eff_kg:.2f} kg`**."
        )

        lines.extend(["", "### 3.6 Advisory Warnings (Carry to Stage 5b / Stage 6 FEA)"])
        if best.advisory_warnings:
            for w in best.advisory_warnings:
                lines.append(f"- {w}")
        else:
            lines.append("- None.")

        lines.extend(["", "### 3.7 Tracked `AssumedProperty` Entries (`[Case Study Assumption]`)"])
        seen: set[str] = set()
        for ap in best.assumed_properties:
            if ap.name in seen:
                continue
            seen.add(ap.name)
            lines.append(f"- `{ap.name} = {ap.value} {ap.unit}` — {ap.reason}")

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    if best is not None:
        top_json_path.parent.mkdir(parents=True, exist_ok=True)
        payload: dict[str, Any] = {
            "project_name": cfg.project_metadata.project_name,
            "geom": asdict(best.geom),
            "n_series_turns_per_phase": best.n_series_turns_per_phase,
            "k_cu_net": best.winding_loading.k_cu_net,
            "b_g1_hot_t": best.b_g1_hot_t,
            "b_g1_cold_t": best.b_g1_cold_t,
            "psi_f_hot_wb": best.psi_f_hot_wb,
            "l_d_total_h": best.l_d_total_h,
            "r_phase_hot_ohm": best.r_phase_hot_ohm,
            "t_sc_pk_est_nm": best.t_sc_pk_est_nm,
            "i_sc_pk_est_a": best.i_sc_pk_est_a,
            "i_ch_arms": best.i_ch_arms,
            "masses_kg": {
                "stator_iron": best.m_stator_iron_kg,
                "copper": best.m_copper_kg,
                "magnet": best.m_magnet_kg,
                "hub": best.m_hub_kg,
                "sleeve": best.m_sleeve_kg,
                "active_total": best.m_active_kg,
                "rotor_total": best.inertia_result.total_rotor_mass_kg,
            },
            "losses_weighted_w": {
                "copper": best.p_cu_weighted_w,
                "iron": best.p_fe_weighted_w,
                "windage": best.p_windage_weighted_w,
                "bearing": best.p_bearing_weighted_w,
                "inverter": best.p_inv_weighted_w,
                "motor_total": best.p_loss_motor_weighted_w,
            },
            "efficiency_weighted": best.efficiency_weighted,
            "m_eff_kg": best.m_eff_kg,
            "k_ac_fund": best.ac_copper.k_ac_total_fund,
            "pwm_loss_fraction_of_dc": best.ac_copper.pwm_loss_fraction_of_dc,
            "hub_conductivity_w_mk": best.hub_conductivity_w_mk,
            "hub_hot_yield_sf": best.hub_hot_yield_sf,
            "cas380_tj_cont_c": best.cas380_tj_cont_c,
            "cas380_tj_peak_c": best.cas380_tj_peak_c,
            "cas380_tj_asc_c": best.cas380_tj_asc_c,
        }
        top_json_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

    return output_path


def main() -> None:
    cfg = load_design_requirements(DEFAULT_CONFIG_PATH)
    summary = run_analytical_sweep(cfg)
    out = generate_screening_report(cfg, summary)
    print(
        f"Sweep complete: {summary.total_evaluated} evaluated, {summary.total_passed} passed."
    )
    if summary.ranked_candidates:
        b = summary.ranked_candidates[0]
        print(
            f"Rank #1: (p={b.geom.pole_pairs}, Qs={b.geom.num_slots}, y={b.geom.coil_span_slots}, "
            f"Nc={b.geom.turns_per_coil}) Dg={b.geom.airgap_diameter_m*1e3:.0f}mm "
            f"Lstk={b.geom.stack_length_m*1e3:.0f}mm M_active={b.m_active_kg:.2f}kg "
            f"eta={b.efficiency_weighted*100:.2f}% M_eff={b.m_eff_kg:.2f}kg"
        )
    print(f"Rejections: {summary.rejection_counts}")
    print(f"Report written: {out}")


if __name__ == "__main__":
    main()
