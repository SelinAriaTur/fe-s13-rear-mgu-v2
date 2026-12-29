"""Deterministic SI EM-analysis helpers covering Stage 6/7 verification gaps (DEC-014)."""

from __future__ import annotations

import cmath
import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Literal, Sequence

import numpy as np
from scipy.interpolate import RegularGridInterpolator
from scipy.optimize import minimize_scalar, nnls

from src.fea.mesh_sizing import skin_depth_m

MU_0 = 4.0 * math.pi * 1e-7
BERTOTTI_MAX_REL_ERR_THRESHOLD_PCT: float = 15.0
BERTOTTI_WARN_REL_ERR_PCT: float = 10.0
BERTOTTI_MIN_RESIDUAL_DOF: int = 2


@dataclass(frozen=True)
class MaterialLawAudit:
    """Constitutive B_gross(H) material-law verification against solver-exported (B, H)."""

    n_checked: int
    max_b_gross_t: float
    max_rel_err_pct: float
    p99_rel_err_pct: float
    passed: bool
    errors: tuple[str, ...]


@dataclass(frozen=True)
class MagneticSaturationAudit:
    """Bulk iron magnetic saturation check against the lamination B-H saturation knee and table ceiling."""

    b_tooth_t: float
    b_yoke_t: float
    b_rotor_yoke_t: float | None
    b_saturation_knee_t: float
    b_table_max_t: float | None
    tooth_ratio_to_knee: float
    yoke_ratio_to_knee: float
    exceeds_knee: bool
    exceeds_table_max: bool
    requires_human_confirmation: bool
    flags: tuple[str, ...]


@dataclass(frozen=True)
class SectionBulkFluxDensityResult:
    """Area-weighted bulk tooth/yoke B_steel extracted from 2D FEA element fields."""

    b_tooth_bulk_t: float
    b_yoke_bulk_t: float
    b_tooth_single_elem_max_t: float
    b_yoke_single_elem_max_t: float
    worst_tooth_step_index: int
    worst_yoke_step_index: int
    n_tooth_elements_used: int
    n_yoke_elements_used: int
    n_yoke_bins_used: int


@dataclass(frozen=True)
class DutyCycleOperatingCurrent:
    """Per-operating-point MTPA/FW current solved on a cross-saturated flux-linkage LUT."""

    point_id: str
    speed_rpm: float
    torque_nm: float
    mode: Literal["drive", "regen"]
    weight: float
    i_d_pk_a: float
    i_q_pk_a: float
    i_phase_pk_a: float
    i_phase_rms_a: float
    v_ph_req_pk_v: float
    regime: Literal["MTPA", "FW", "MTPV", "CURRENT_LIMITED"]
    feasible: bool


@dataclass(frozen=True)
class IrreversibleRecoilAudit:
    """Element-level 2nd-quadrant irreversible demagnetization recoil flux-drop audit."""

    open_circuit_flux_drop_pct: float
    demagnetized_area_fraction: float
    worst_element_br_loss_pct: float
    passed: bool


@dataclass(frozen=True)
class SteppingPlan:
    """Aligned MovingBand2D angular stepping and multi-slice axial skew plan."""

    delta_theta_mech_deg: float
    delta_theta_elec_deg: float
    steps_per_slot_pitch: float
    torque_lut_span_elec_deg: float
    torque_lut_steps: int
    full_fft_span_elec_deg: float
    full_fft_steps: int
    skew_slice_offsets_mech_deg: tuple[float, ...]


@dataclass(frozen=True)
class BertottiFitResult:
    """Physically anchored Bertotti core-loss fit (kc fixed from thickness/rho/density)."""

    k_h: float
    k_c: float
    k_e: float
    alpha: float
    rmse_w_kg: float
    max_rel_err_pct: float
    f_range_hz: tuple[float, float] = (0.0, 0.0)
    b_range_t: tuple[float, float] = (0.0, 0.0)
    n_points: int = 0
    n_params: int = 2


@dataclass(frozen=True)
class BertottiFitQualityCheck:
    """Gate 6 fit-quality audit for Bertotti core-loss coefficients."""

    status: Literal["PASS", "WARN", "FAIL", "INSUFFICIENT_DATA"]
    passed: bool
    warning: bool
    max_rel_err_pct: float
    threshold_pct: float
    warn_threshold_pct: float
    f_range_hz: tuple[float, float]
    b_range_t: tuple[float, float]
    n_points: int
    n_params: int
    residual_dof: int
    min_residual_dof: int
    note: str


@dataclass(frozen=True)
class MultiTempLutPlan:
    """Multi-temperature flux-map LUT evaluation plan across cold/nominal/hot magnets."""

    temps_c: tuple[float, ...]
    br_by_temp_t: tuple[float, ...]
    max_rel_br_span_pct: float
    requires_multi_temp_fea_resolve: bool


@dataclass(frozen=True)
class FluxMapReciprocityAudit:
    """Differential inductance grid & Maxwell reciprocity (dpsi_d/di_q == dpsi_q/di_d) check."""

    l_dd_min_h: float
    l_qq_min_h: float
    max_reciprocity_rel_err_pct: float
    passed: bool


@dataclass(frozen=True)
class LutTrajectoryPoint:
    """Optimal current vector solved on a cross-saturated FEA flux-linkage LUT."""

    i_d_pk_a: float
    i_q_pk_a: float
    psi_d_wb: float
    psi_q_wb: float
    torque_achieved_nm: float
    v_ph_req_pk_v: float
    regime: Literal["MTPA", "FW", "MTPV", "CURRENT_LIMITED"]
    feasible: bool


def sector_boundary_condition(
    pole_pairs: int,
    num_slots: int,
    double_layer: bool = True,
    has_eccentricity: bool = False,
    for_moving_band: bool = False,
) -> tuple[int, Literal["periodic", "anti_periodic"]]:
    """Return maximal sector divisor and GetDP periodicity sign.

    When ``for_moving_band=True``, enforces GetDP 4.0's MovingBand2D periodic
    2-pole sector rule ``gcd(Q_s, p)`` (anti-periodic sectors apply to static /
    frozen-rotor solves only).
    """
    if pole_pairs < 1 or num_slots < 3:
        raise ValueError("pole_pairs >= 1 and num_slots >= 3 are required.")
    if has_eccentricity:
        return 1, "periodic"
    sector_symmetry = (
        math.gcd(num_slots, pole_pairs) if for_moving_band else math.gcd(num_slots, 2 * pole_pairs)
    )
    if not double_layer:
        # Single-layer coils cannot split across sector boundaries without even slots/sector
        while sector_symmetry > 1 and (num_slots // sector_symmetry) % 2 != 0:
            found = False
            for d in range(sector_symmetry - 1, 0, -1):
                if sector_symmetry % d == 0 and (num_slots // d) % 2 == 0:
                    sector_symmetry = d
                    found = True
                    break
            if not found:
                sector_symmetry = 1
    if for_moving_band:
        return sector_symmetry, "periodic"
    poles_in_sector = (2 * pole_pairs) // sector_symmetry
    bc_type: Literal["periodic", "anti_periodic"] = (
        "anti_periodic" if poles_in_sector % 2 == 1 else "periodic"
    )
    return sector_symmetry, bc_type


def check_d_axis_alignment(
    psi_d_noload_wb: float,
    psi_q_noload_wb: float,
    max_err_elec_deg: float = 0.25,
) -> list[str]:
    """Verify I=0 open-circuit d-axis alignment (psi_d > 0, |psi_q| -> 0)."""
    errors: list[str] = []
    if psi_d_noload_wb <= 0.0:
        errors.append(
            f"No-load d-axis flux psi_d={psi_d_noload_wb:.6e} Wb must be > 0 (check rotor pole / phase A alignment)."
        )
    if psi_d_noload_wb == 0.0 and psi_q_noload_wb == 0.0:
        errors.append("No-load flux linkage magnitude is zero.")
        return errors
    angle_err_deg = abs(math.degrees(math.atan2(psi_q_noload_wb, psi_d_noload_wb)))
    if angle_err_deg >= max_err_elec_deg:
        errors.append(
            f"No-load d-axis phase offset {angle_err_deg:.4f} deg_e >= {max_err_elec_deg:.4f} deg_e."
        )
    return errors


def compute_stepping_plan(
    pole_pairs: int,
    num_slots: int,
    num_phases: int,
    sliding_band_nodes_full_circle: int,
    axial_skew_steps: int = 1,
    total_skew_angle_mech_deg: float = 0.0,
) -> SteppingPlan:
    """Compute MovingBand2D-aligned angular stepping and symmetric skew slice offsets."""
    if pole_pairs < 1 or num_slots < 3 or num_phases not in (3, 6):
        raise ValueError("Invalid pole_pairs, num_slots, or num_phases.")
    if sliding_band_nodes_full_circle < 12:
        raise ValueError("sliding_band_nodes_full_circle must be >= 12.")
    if axial_skew_steps < 1:
        raise ValueError("axial_skew_steps must be >= 1.")
    if axial_skew_steps == 1 and total_skew_angle_mech_deg != 0.0:
        raise ValueError("total_skew_angle_mech_deg must be 0.0 when axial_skew_steps == 1.")
    if axial_skew_steps > 1 and total_skew_angle_mech_deg <= 0.0:
        raise ValueError("total_skew_angle_mech_deg must be > 0 when axial_skew_steps > 1.")

    node_pitch_deg = 360.0 / sliding_band_nodes_full_circle
    max_step_mech_deg = min((360.0 / num_slots) / 12.0, 2.0 / pole_pairs)
    k_max = max(1, math.floor(max_step_mech_deg / node_pitch_deg))

    lut_span_elec = 30.0 if num_phases == 6 else 60.0
    fft_span_elec = 360.0
    nodes_per_elec = sliding_band_nodes_full_circle / pole_pairs
    nodes_per_lut = nodes_per_elec * (lut_span_elec / 360.0)
    if abs(nodes_per_lut - round(nodes_per_lut)) < 1e-9:
        n_lut_int = max(1, int(round(nodes_per_lut)))
        k_node = next((k for k in range(min(k_max, n_lut_int), 0, -1) if n_lut_int % k == 0), 1)
    elif abs(nodes_per_elec - round(nodes_per_elec)) < 1e-9:
        n_elec_int = max(1, int(round(nodes_per_elec)))
        k_node = next((k for k in range(min(k_max, n_elec_int), 0, -1) if n_elec_int % k == 0), 1)
    else:
        k_node = k_max

    delta_mech = k_node * node_pitch_deg
    delta_elec = delta_mech * pole_pairs

    lut_steps = max(1, round((lut_span_elec / pole_pairs) / delta_mech))
    fft_steps = max(1, round((fft_span_elec / pole_pairs) / delta_mech))

    if axial_skew_steps == 1:
        offsets = (0.0,)
    else:
        offsets = tuple(
            ((i + 0.5) / axial_skew_steps - 0.5) * total_skew_angle_mech_deg
            for i in range(axial_skew_steps)
        )

    return SteppingPlan(
        delta_theta_mech_deg=delta_mech,
        delta_theta_elec_deg=delta_elec,
        steps_per_slot_pitch=(360.0 / num_slots) / delta_mech,
        torque_lut_span_elec_deg=lut_span_elec,
        torque_lut_steps=lut_steps,
        full_fft_span_elec_deg=fft_span_elec,
        full_fft_steps=fft_steps,
        skew_slice_offsets_mech_deg=offsets,
    )


def arkkio_torque_nm(
    stack_length_m: float,
    r_in_m: float,
    r_out_m: float,
    elem_r_m: Sequence[float],
    elem_br_t: Sequence[float],
    elem_bt_t: Sequence[float],
    elem_area_m2: Sequence[float],
    sector_symmetry: int = 1,
) -> float:
    """Compute Arkkio volume-averaged air-gap electromagnetic torque in N*m."""
    if stack_length_m <= 0.0 or r_out_m <= r_in_m or sector_symmetry < 1:
        raise ValueError("Invalid stack_length_m, radial annulus bounds, or sector_symmetry.")
    n = len(elem_r_m)
    if not (n == len(elem_br_t) == len(elem_bt_t) == len(elem_area_m2)) or n == 0:
        raise ValueError("Element arrays must be non-empty and of equal length.")

    integral_sum = sum(
        r * br * bt * area
        for r, br, bt, area in zip(elem_r_m, elem_br_t, elem_bt_t, elem_area_m2)
    )
    return (stack_length_m * sector_symmetry / (MU_0 * (r_out_m - r_in_m))) * integral_sum


def check_torque_consistency(
    t_arkkio_nm: float,
    t_park_nm: float,
    rated_torque_nm: float,
    max_rel_pct: float = 1.0,
) -> list[str]:
    """Assert Arkkio air-gap torque agrees with Park flux-linkage torque within max_rel_pct."""
    if rated_torque_nm <= 0.0:
        raise ValueError("rated_torque_nm must be > 0.")
    denom = max(abs(t_park_nm), abs(t_arkkio_nm), 1e-4 * rated_torque_nm)
    rel_pct = abs(t_arkkio_nm - t_park_nm) / denom * 100.0
    if rel_pct >= max_rel_pct:
        return [
            f"Torque mismatch |T_Arkkio ({t_arkkio_nm:.3f}) - T_Park ({t_park_nm:.3f})| = {rel_pct:.3f}% >= {max_rel_pct:.2f}%."
        ]
    return []


def evaluate_demag_margin(
    h_opposing_patch_a_m: float,
    h_knee_tmax_a_m: float,
    min_margin_pct: float = 5.0,
) -> tuple[float, bool]:
    """Return (% margin vs H_k/H_D5 at T_max, requires_nonlinear_recoil_check)."""
    if h_knee_tmax_a_m <= 0.0 or h_opposing_patch_a_m < 0.0:
        raise ValueError("h_knee_tmax_a_m must be > 0 and h_opposing_patch_a_m >= 0.")
    margin_pct = (h_knee_tmax_a_m - h_opposing_patch_a_m) / h_knee_tmax_a_m * 100.0
    return margin_pct, margin_pct < min_margin_pct


def classical_eddy_coeff_kc(
    lamination_thickness_m: float,
    resistivity_ohm_m: float,
    density_kg_m3: float,
) -> float:
    """Compute physical Bertotti classical eddy coefficient kc = pi^2 * d^2 / (6 * rho * gamma)."""
    if lamination_thickness_m <= 0.0 or resistivity_ohm_m <= 0.0 or density_kg_m3 <= 0.0:
        raise ValueError("lamination_thickness_m, resistivity_ohm_m, and density_kg_m3 must be > 0.")
    return (math.pi**2 * lamination_thickness_m**2) / (6.0 * resistivity_ohm_m * density_kg_m3)


def check_core_loss_freq_extrapolation(
    max_analysis_freq_hz: float,
    max_datasheet_freq_hz: float,
) -> list[str]:
    """Flag when fundamental or harmonic frequencies exceed validated datasheet test bounds."""
    if max_analysis_freq_hz > max_datasheet_freq_hz:
        return [
            f"Analysis frequency {max_analysis_freq_hz:.1f} Hz exceeds datasheet max {max_datasheet_freq_hz:.1f} Hz; anchor kc physically and flag extrapolation."
        ]
    return []


def _lamination_skin_attenuation(
    frequency_hz: float,
    lamination_thickness_m: float,
    resistivity_ohm_m: float,
    mu_r_effective: float,
) -> float:
    """Return classical eddy skin-effect attenuation factor F_skin(gamma) <= 1.0."""
    if frequency_hz <= 0.0:
        return 1.0
    delta = skin_depth_m(resistivity_ohm_m, frequency_hz, mu_r=mu_r_effective)
    gamma = lamination_thickness_m / delta
    if gamma < 1e-3:
        return 1.0
    if gamma > 40.0:
        return 3.0 / gamma
    return (3.0 / gamma) * ((math.sinh(gamma) - math.sin(gamma)) / (math.cosh(gamma) - math.cos(gamma)))


def _harmonic_ellipse_axes(
    bx: float | complex,
    by: float | complex,
    phase_diff: float | None,
) -> tuple[float, float]:
    """Return rotationally invariant polarization ellipse semi-axes (B_maj, B_min)."""
    if isinstance(bx, complex) or isinstance(by, complex):
        bx_c = complex(bx)
        by_c = complex(by)
        bxa, bya = abs(bx_c), abs(by_c)
        delta = cmath.phase(bx_c) - cmath.phase(by_c)
    else:
        bxa, bya = abs(float(bx)), abs(float(by))
        delta = math.pi / 2.0 if phase_diff is None else float(phase_diff)
    s = bxa**2 + bya**2
    d_sq = (bxa**2 - bya**2) ** 2 + 4.0 * (bxa**2) * (bya**2) * (math.cos(delta) ** 2)
    d = math.sqrt(max(0.0, d_sq))
    b_maj = math.sqrt(max(0.0, 0.5 * (s + d)))
    b_min = math.sqrt(max(0.0, 0.5 * (s - d)))
    return b_maj, b_min


def orthogonal_bertotti_loss_w_kg(
    frequencies_hz: Sequence[float],
    bx_peak_t: Sequence[float | complex],
    by_peak_t: Sequence[float | complex],
    k_h: float,
    k_c: float,
    k_e: float,
    alpha: float = 2.0,
    build_factor: float = 1.0,
    rotational_factor: float = 1.0,
    lamination_thickness_m: float | None = None,
    resistivity_ohm_m: float | None = None,
    mu_r_effective: float = 1000.0,
    use_ellipticity_weighting: bool = False,
    b_sat_t: float = 2.15,
    rotational_max_factor: float = 1.8,
    dc_bias_b_t: float = 0.0,
    phase_diff_rad: Sequence[float] | None = None,
    stator_compressive_stress_pa: float = 0.0,
    stress_sensitivity_per_mpa: float = 0.0,
) -> float:
    """Evaluate rotationally invariant 2-component harmonic Bertotti core loss in W/kg."""
    n = len(frequencies_hz)
    if not (n == len(bx_peak_t) == len(by_peak_t)) or n == 0:
        raise ValueError("Frequency and orthogonal B-component sequences must match and be non-empty.")
    if phase_diff_rad is not None and len(phase_diff_rad) != n:
        raise ValueError("phase_diff_rad length must match frequencies_hz.")
    if (
        build_factor < 1.0
        or rotational_factor < 1.0
        or rotational_max_factor < 1.0
        or b_sat_t <= 0.0
        or stress_sensitivity_per_mpa < 0.0
    ):
        raise ValueError("build_factor/rotational factors must be >= 1.0, b_sat_t > 0, stress sensitivity >= 0.")

    dc_bias_mult = 1.0 + 0.65 * (abs(dc_bias_b_t) ** 1.5)
    stress_mult = 1.0 + stress_sensitivity_per_mpa * (max(0.0, stator_compressive_stress_pa) / 1.0e6)
    apply_skin = lamination_thickness_m is not None and resistivity_ohm_m is not None

    total = 0.0
    for idx, (f, bx, by) in enumerate(zip(frequencies_hz, bx_peak_t, by_peak_t)):
        if f < 0.0:
            raise ValueError("Frequencies must be >= 0.")
        delta_phi = None if phase_diff_rad is None else phase_diff_rad[idx]
        b_maj, b_min = _harmonic_ellipse_axes(bx, by, delta_phi)

        f_skin = (
            _lamination_skin_attenuation(f, lamination_thickness_m, resistivity_ohm_m, mu_r_effective)  # type: ignore[arg-type]
            if apply_skin
            else 1.0
        )

        if use_ellipticity_weighting:
            # Zhu-Ramsden / Fiorillo rotational hysteresis: peaks near ~1.6-1.8x mid-flux, smooth roll-off near B_sat
            r_ell = b_min / max(b_maj, 1e-12)
            sat_atten = max(0.0, 1.0 - (b_maj / b_sat_t) ** 4)
            p_h = (
                k_h
                * f
                * (b_maj**alpha)
                * ((1.0 - r_ell) + r_ell * rotational_max_factor * sat_atten)
                * dc_bias_mult
                * stress_mult
            )
        else:
            p_h = k_h * f * (b_maj**alpha + b_min**alpha) * rotational_factor * dc_bias_mult * stress_mult

        p_c = k_c * (f**2) * (b_maj**2 + b_min**2) * f_skin
        p_e = k_e * (f**1.5) * (b_maj**1.5 + b_min**1.5) * (math.sqrt(f_skin) if apply_skin else 1.0)
        total += p_h + p_c + p_e
    return total * build_factor


def pwm_eddy_audit_plan(
    f_sw_hz: float,
    conducting_thickness_m: float,
    resistivity_ohm_m: float,
    mu_r: float = 1.0,
) -> dict[str, object]:
    """Determine if frozen-rotor time-harmonic a-v eddy solve is required at f_sw & 2*f_sw."""
    if f_sw_hz <= 0.0 or conducting_thickness_m <= 0.0:
        raise ValueError("f_sw_hz and conducting_thickness_m must be > 0.")
    delta = skin_depth_m(resistivity_ohm_m, f_sw_hz, mu_r=mu_r)
    return {
        "audit_frequencies_hz": [f_sw_hz, 2.0 * f_sw_hz],
        "skin_depth_at_fsw_m": delta,
        "requires_reaction_field_eddy_solve": conducting_thickness_m >= 0.5 * delta,
    }


def delta_circulating_current_arms(
    e3_rms_v: float,
    r_phase_ohm: float,
    l0_h: float,
    f_e_hz: float,
) -> tuple[float, float]:
    """Return (I0_rms [A], total 3rd-harmonic circulating copper loss [W]) for delta windings."""
    if e3_rms_v < 0.0 or r_phase_ohm <= 0.0 or l0_h < 0.0 or f_e_hz < 0.0:
        raise ValueError("Invalid negative impedance/EMF input or non-positive resistance.")
    z0 = math.hypot(r_phase_ohm, 3.0 * 2.0 * math.pi * f_e_hz * l0_h)
    i0_rms = e3_rms_v / z0
    p_circ_w = 3.0 * (i0_rms**2) * r_phase_ohm
    return i0_rms, p_circ_w


def axial_magnet_eddy_3d_factor(
    axial_segment_length_m: float,
    circumf_segment_width_m: float,
) -> float:
    """Return 2D-to-3D finite-length magnet eddy resistance reduction factor in (0, 1)."""
    if axial_segment_length_m <= 0.0 or circumf_segment_width_m <= 0.0:
        raise ValueError("axial_segment_length_m and circumf_segment_width_m must be > 0.")
    l2 = axial_segment_length_m**2
    w2 = circumf_segment_width_m**2
    return l2 / (l2 + w2)


@dataclass(frozen=True)
class MagnetEddy3dAudit:
    """Detailed 2D-to-3D finite-length magnet eddy-current scaling audit."""

    resistance_limited_factor: float
    helmholtz_3d_factor: float
    recommended_factor: float
    skin_depth_m: float
    w_over_delta: float
    l_over_delta: float
    is_reaction_limited: bool
    warning: str | None


def axial_magnet_eddy_3d_helmholtz_factor(
    axial_segment_length_m: float,
    circumf_segment_width_m: float,
    resistivity_ohm_m: float,
    frequency_hz: float,
    mu_r: float = 1.05,
    n_terms: int = 60,
) -> float:
    """Return 2D-to-3D Helmholtz diffusion eddy-loss ratio for a rectangular magnet block.

    Evaluates the Poynting-theorem double-Fourier ratio P_3D(w, L, delta) / P_2D(w, delta),
    capturing both resistance-limited end-turn constriction and high-frequency reaction
    shielding suppression in thin axial slices.
    """
    if axial_segment_length_m <= 0.0 or circumf_segment_width_m <= 0.0:
        raise ValueError("axial_segment_length_m and circumf_segment_width_m must be > 0.")
    if n_terms < 5:
        raise ValueError("n_terms must be >= 5.")
    delta = skin_depth_m(resistivity_ohm_m, frequency_hz, mu_r=mu_r)
    w = circumf_segment_width_m
    length = axial_segment_length_m
    u = w / delta
    if u > 50.0:
        p2d = 1.0 / u
    elif u < 1e-4:
        p2d = (u**2) / 6.0
    else:
        p2d = (1.0 / u) * (math.sinh(u) - math.sin(u)) / (math.cosh(u) + math.cos(u))

    alpha = 2.0 / (delta * delta)
    series_sum = 0.0
    for m in range(1, 2 * n_terms, 2):
        km2 = (m * math.pi / w) ** 2
        m2 = float(m * m)
        for n in range(1, 2 * n_terms, 2):
            kn2 = (n * math.pi / length) ** 2
            lam = km2 + kn2
            series_sum += (alpha * lam) / (m2 * float(n * n) * (lam * lam + alpha * alpha))
    p3d = (64.0 / (math.pi**4)) * series_sum
    return float(p3d / max(p2d, 1e-30))


def axial_magnet_eddy_3d_audit(
    axial_segment_length_m: float,
    circumf_segment_width_m: float,
    magnet_thickness_m: float,
    resistivity_ohm_m: float,
    frequency_hz: float,
    mu_r: float = 1.05,
) -> tuple[float, bool, str | None]:
    """Return (3D factor, is_reaction_limited, warning) guarding anomalous segmentation.

    Note: The returned factor is the resistance-limited ``l^2/(l^2+w^2)`` ratio for
    backward compatibility. When ``is_reaction_limited`` is True, DO NOT multiply
    a reaction-shielded 2D ``a-v`` loss by this factor — use
    ``axial_magnet_eddy_3d_helmholtz_factor()`` / ``axial_magnet_eddy_3d_audit_detailed()``
    or a 3D ``a-v`` FEA solve instead.
    """
    factor = axial_magnet_eddy_3d_factor(axial_segment_length_m, circumf_segment_width_m)
    if magnet_thickness_m <= 0.0:
        raise ValueError("magnet_thickness_m must be > 0.")
    delta = skin_depth_m(resistivity_ohm_m, frequency_hz, mu_r=mu_r)
    reaction_limited = magnet_thickness_m >= 0.5 * delta
    warn: str | None = None
    if reaction_limited:
        warn = (
            f"Magnet thickness {magnet_thickness_m*1e3:.2f} mm >= 0.5*delta ({0.5*delta*1e3:.2f} mm) at "
            f"{frequency_hz:.0f} Hz: resistance-limited l^2/(l^2+w^2) factor may severely underestimate "
            "eddy losses due to suppressed reaction shielding; use axial_magnet_eddy_3d_helmholtz_factor() "
            "/ axial_magnet_eddy_3d_audit_detailed() or verify with 3D a-v FEA."
        )
    return factor, reaction_limited, warn


def axial_magnet_eddy_3d_audit_detailed(
    axial_segment_length_m: float,
    circumf_segment_width_m: float,
    magnet_thickness_m: float,
    resistivity_ohm_m: float,
    frequency_hz: float,
    mu_r: float = 1.05,
    n_terms: int = 60,
) -> MagnetEddy3dAudit:
    """Return full 2D-to-3D eddy audit recommending the skin-depth-aware Helmholtz ratio."""
    res_lim, reaction_limited, warn = axial_magnet_eddy_3d_audit(
        axial_segment_length_m=axial_segment_length_m,
        circumf_segment_width_m=circumf_segment_width_m,
        magnet_thickness_m=magnet_thickness_m,
        resistivity_ohm_m=resistivity_ohm_m,
        frequency_hz=frequency_hz,
        mu_r=mu_r,
    )
    delta = skin_depth_m(resistivity_ohm_m, frequency_hz, mu_r=mu_r)
    helm_fac = axial_magnet_eddy_3d_helmholtz_factor(
        axial_segment_length_m=axial_segment_length_m,
        circumf_segment_width_m=circumf_segment_width_m,
        resistivity_ohm_m=resistivity_ohm_m,
        frequency_hz=frequency_hz,
        mu_r=mu_r,
        n_terms=n_terms,
    )
    return MagnetEddy3dAudit(
        resistance_limited_factor=res_lim,
        helmholtz_3d_factor=helm_fac,
        recommended_factor=helm_fac,
        skin_depth_m=delta,
        w_over_delta=circumf_segment_width_m / delta,
        l_over_delta=axial_segment_length_m / delta,
        is_reaction_limited=reaction_limited,
        warning=warn,
    )


def check_bh_saturation_extrapolation(
    h_vals_a_m: Sequence[float],
    b_vals_t: Sequence[float],
    h_max_fea_a_m: float,
) -> tuple[list[str], tuple[float, float]]:
    """Validate B-H monotonicity, guard against >H_max extrapolation, and return vacuum-slope extension."""
    if len(h_vals_a_m) < 2 or len(h_vals_a_m) != len(b_vals_t):
        raise ValueError("h_vals_a_m and b_vals_t must match and have >= 2 points.")
    for (h1, b1), (h2, b2) in zip(zip(h_vals_a_m, b_vals_t), zip(h_vals_a_m[1:], b_vals_t[1:])):
        if h2 <= h1 or b2 <= b1:
            raise ValueError("B-H curve must be strictly increasing in both H and B.")
    mu_end = (b_vals_t[-1] - b_vals_t[-2]) / (h_vals_a_m[-1] - h_vals_a_m[-2])
    if mu_end < 0.99 * MU_0:
        raise ValueError(f"Terminal differential permeability {mu_end:.3e} < mu_0.")

    warnings: list[str] = []
    # Check concavity (non-increasing differential permeability) in the upper saturation tail (> 85% B_max)
    b_tail_thresh = 0.85 * float(b_vals_t[-1])
    mu_prev: float | None = None
    for (h1, b1), (h2, b2) in zip(zip(h_vals_a_m, b_vals_t), zip(h_vals_a_m[1:], b_vals_t[1:])):
        mu_seg = (b2 - b1) / (h2 - h1)
        if b1 >= b_tail_thresh:
            if mu_prev is not None and mu_seg > 1.15 * mu_prev:
                warnings.append(
                    f"Non-concave B-H differential permeability increase in saturation tail near B={b1:.3f} T "
                    f"({mu_seg:.2e} > 1.15*{mu_prev:.2e}); may degrade Newton tangent convergence."
                )
            mu_prev = mu_seg
    h_last = float(h_vals_a_m[-1])
    b_last = float(b_vals_t[-1])
    if h_max_fea_a_m > h_last:
        warnings.append(
            f"FEA field H={h_max_fea_a_m:.0f} A/m exceeds B-H table ceiling {h_last:.0f} A/m; "
            "extending smoothly with asymptotic dB/dH = mu_0."
        )
        b_ext = b_last + MU_0 * (h_max_fea_a_m - h_last)
        return warnings, (float(h_max_fea_a_m), b_ext)
    return warnings, (h_last, b_last)


def check_bh_material_law(
    b_gross_t: Sequence[float],
    h_solver_a_m: Sequence[float],
    table_b2_t2: Sequence[float],
    table_nu_m_h: Sequence[float],
    max_rel_err_pct: float = 1.0,
    b_min_t: float = 1e-3,
    min_saturated_b_t: float | None = None,
) -> MaterialLawAudit:
    """Verify solver-exported iron (|B_gross|, |H|) pairs against the nu(B^2) lookup table."""
    if len(b_gross_t) != len(h_solver_a_m):
        raise ValueError("b_gross_t and h_solver_a_m must have matching lengths.")
    if len(table_b2_t2) < 2 or len(table_b2_t2) != len(table_nu_m_h):
        raise ValueError("table_b2_t2 and table_nu_m_h must match and have >= 2 points.")

    table_b2_arr = np.asarray(table_b2_t2, dtype=float)
    table_nu_arr = np.asarray(table_nu_m_h, dtype=float)
    if np.any(np.diff(table_b2_arr) <= 0.0):
        raise ValueError("table_b2_t2 must be strictly increasing.")

    b_arr = np.asarray(b_gross_t, dtype=float)
    h_arr = np.asarray(h_solver_a_m, dtype=float)
    mask = b_arr >= b_min_t
    if not np.any(mask):
        return MaterialLawAudit(
            n_checked=0,
            max_b_gross_t=float(np.max(b_arr)) if b_arr.size else 0.0,
            max_rel_err_pct=float("inf"),
            p99_rel_err_pct=float("inf"),
            passed=False,
            errors=(f"No iron elements with |B_gross| >= {b_min_t:.3e} T to verify.",),
        )

    b_filt = b_arr[mask]
    h_filt = h_arr[mask]
    b2_filt = b_filt**2
    # Match GetDP InterpolationLinear: piecewise linear in B^2, with linear extrapolation
    # beyond the table endpoints rather than flat clamping.
    nu_expected = np.interp(b2_filt, table_b2_arr, table_nu_arr)
    lo = b2_filt < table_b2_arr[0]
    if np.any(lo):
        slope_lo = (table_nu_arr[1] - table_nu_arr[0]) / (table_b2_arr[1] - table_b2_arr[0])
        nu_expected[lo] = table_nu_arr[0] + slope_lo * (b2_filt[lo] - table_b2_arr[0])
    hi = b2_filt > table_b2_arr[-1]
    if np.any(hi):
        slope_hi = (table_nu_arr[-1] - table_nu_arr[-2]) / (table_b2_arr[-1] - table_b2_arr[-2])
        nu_expected[hi] = table_nu_arr[-1] + slope_hi * (b2_filt[hi] - table_b2_arr[-1])
    h_expected = nu_expected * b_filt
    rel_err_pct = np.abs(h_filt - h_expected) / np.maximum(np.abs(h_expected), 1e-12) * 100.0

    max_err = float(np.max(rel_err_pct))
    p99_err = float(np.percentile(rel_err_pct, 99))
    max_b = float(np.max(b_filt))

    errors: list[str] = []
    if max_err > max_rel_err_pct:
        errors.append(
            f"Solver (B, H) deviates from nu(B^2) table by max {max_err:.3f}% "
            f"(p99 {p99_err:.3f}%) > {max_rel_err_pct:.3f}%."
        )
    if min_saturated_b_t is not None and max_b < min_saturated_b_t:
        errors.append(
            f"Peak iron |B_gross| = {max_b:.3f} T < required saturation probe threshold "
            f"{min_saturated_b_t:.3f} T."
        )

    return MaterialLawAudit(
        n_checked=int(b_filt.size),
        max_b_gross_t=max_b,
        max_rel_err_pct=max_err,
        p99_rel_err_pct=p99_err,
        passed=len(errors) == 0,
        errors=tuple(errors),
    )


def check_magnetic_saturation_limits(
    b_tooth_t: float,
    b_yoke_t: float,
    b_saturation_knee_t: float,
    *,
    b_rotor_yoke_t: float | None = None,
    b_table_max_t: float | None = None,
    tooth_allowance_factor: float = 1.0,
    yoke_allowance_factor: float = 1.0,
) -> MagneticSaturationAudit:
    """Flag bulk recovered lamination B_steel values exceeding the B-H saturation knee.

    ``b_saturation_knee_t`` denotes the lamination B-H saturation knee where incremental
    permeability rolls off steeply (NOT full saturation polarization J_s at 16-40 kA/m).
    Local corner elements can legitimately saturate higher under peak load, so this check
    targets bulk tooth/yoke flux densities and sets ``requires_human_confirmation=True``
    whenever the knee (or B-H table ceiling) is exceeded so the engineer can confirm
    whether to proceed.
    """
    if b_tooth_t <= 0.0:
        raise ValueError(f"b_tooth_t must be > 0, got {b_tooth_t}")
    if b_yoke_t <= 0.0:
        raise ValueError(f"b_yoke_t must be > 0, got {b_yoke_t}")
    if b_saturation_knee_t <= 0.0:
        raise ValueError(f"b_saturation_knee_t must be > 0, got {b_saturation_knee_t}")
    if tooth_allowance_factor <= 0.0:
        raise ValueError(f"tooth_allowance_factor must be > 0, got {tooth_allowance_factor}")
    if yoke_allowance_factor <= 0.0:
        raise ValueError(f"yoke_allowance_factor must be > 0, got {yoke_allowance_factor}")
    if b_rotor_yoke_t is not None and b_rotor_yoke_t <= 0.0:
        raise ValueError(f"b_rotor_yoke_t must be > 0 when provided, got {b_rotor_yoke_t}")
    if b_table_max_t is not None and b_table_max_t <= 0.0:
        raise ValueError(f"b_table_max_t must be > 0 when provided, got {b_table_max_t}")

    tooth_limit = tooth_allowance_factor * b_saturation_knee_t
    yoke_limit = yoke_allowance_factor * b_saturation_knee_t
    tooth_ratio = b_tooth_t / b_saturation_knee_t
    yoke_ratio = b_yoke_t / b_saturation_knee_t

    flags: list[str] = []
    exceeds_knee = False
    exceeds_table_max = False

    if b_tooth_t > tooth_limit:
        exceeds_knee = True
        flags.append(
            f"Stator tooth B_steel={b_tooth_t:.3f} T exceeds saturation knee (b_saturation_knee_t) "
            f"{tooth_limit:.3f} T ({tooth_ratio:.3f}x knee {b_saturation_knee_t:.3f} T) — "
            "confirm you are happy to proceed or widen teeth / change core alloy."
        )
    if b_yoke_t > yoke_limit:
        exceeds_knee = True
        flags.append(
            f"Stator yoke B_steel={b_yoke_t:.3f} T exceeds saturation knee (b_saturation_knee_t) "
            f"{yoke_limit:.3f} T ({yoke_ratio:.3f}x knee {b_saturation_knee_t:.3f} T) — "
            "confirm you are happy to proceed or deepen yoke / change core alloy."
        )
    if b_rotor_yoke_t is not None and b_rotor_yoke_t > yoke_limit:
        exceeds_knee = True
        r_ratio = b_rotor_yoke_t / b_saturation_knee_t
        flags.append(
            f"Rotor yoke B_steel={b_rotor_yoke_t:.3f} T exceeds saturation knee (b_saturation_knee_t) "
            f"{yoke_limit:.3f} T ({r_ratio:.3f}x knee {b_saturation_knee_t:.3f} T) — "
            "confirm you are happy to proceed or increase rotor back-iron / change core alloy."
        )

    if b_table_max_t is not None:
        checked_regions: list[tuple[str, float]] = [
            ("Stator tooth", b_tooth_t),
            ("Stator yoke", b_yoke_t),
        ]
        if b_rotor_yoke_t is not None:
            checked_regions.append(("Rotor yoke", b_rotor_yoke_t))
        for label, b_val in checked_regions:
            if b_val > b_table_max_t:
                exceeds_table_max = True
                flags.append(
                    f"{label} B_steel={b_val:.3f} T exceeds digitized B-H table ceiling "
                    f"{b_table_max_t:.3f} T — verify >H_max extrapolation or extend B-H data "
                    "and confirm you are happy to proceed."
                )

    return MagneticSaturationAudit(
        b_tooth_t=float(b_tooth_t),
        b_yoke_t=float(b_yoke_t),
        b_rotor_yoke_t=float(b_rotor_yoke_t) if b_rotor_yoke_t is not None else None,
        b_saturation_knee_t=float(b_saturation_knee_t),
        b_table_max_t=float(b_table_max_t) if b_table_max_t is not None else None,
        tooth_ratio_to_knee=float(tooth_ratio),
        yoke_ratio_to_knee=float(yoke_ratio),
        exceeds_knee=exceeds_knee,
        exceeds_table_max=exceeds_table_max,
        requires_human_confirmation=exceeds_knee or exceeds_table_max,
        flags=tuple(flags),
    )


def fit_bertotti_coefficients(
    frequencies_hz: Sequence[float],
    b_peak_t: Sequence[float],
    loss_w_kg: Sequence[float],
    lamination_thickness_m: float,
    resistivity_ohm_m: float,
    density_kg_m3: float,
    alpha: float = 2.0,
    use_relative_weighting: bool = True,
    apply_skin_attenuation: bool = False,
    mu_r_effective: float = 1000.0,
    fit_alpha: bool = False,
    b_range_t: tuple[float, float] | None = None,
    f_range_hz: tuple[float, float] | None = None,
) -> BertottiFitResult:
    """Fit non-negative (kh, ke) from measured core-loss CSV with physically anchored kc.

    Supports optional operating-band range filtering via `b_range_t` and `f_range_hz`
    so high-frequency / low-flux tails do not distort traction operating-band accuracy.
    """
    n = len(frequencies_hz)
    n_params = 3 if fit_alpha else 2
    if n < n_params or not (n == len(b_peak_t) == len(loss_w_kg)):
        raise ValueError(
            f"Need >= {n_params} matching (frequency, b_peak, loss) points for fit_alpha={fit_alpha}."
        )

    kc = classical_eddy_coeff_kc(lamination_thickness_m, resistivity_ohm_m, density_kg_m3)
    f_arr = np.asarray(frequencies_hz, dtype=float)
    b_arr = np.asarray(b_peak_t, dtype=float)
    p_arr = np.asarray(loss_w_kg, dtype=float)

    mask = np.ones(n, dtype=bool)
    if b_range_t is not None:
        mask &= (b_arr >= b_range_t[0] - 1e-12) & (b_arr <= b_range_t[1] + 1e-12)
    if f_range_hz is not None:
        mask &= (f_arr >= f_range_hz[0] - 1e-12) & (f_arr <= f_range_hz[1] + 1e-12)
    f_arr, b_arr, p_arr = f_arr[mask], b_arr[mask], p_arr[mask]
    if len(f_arr) < n_params:
        raise ValueError(
            f"Range filter b_range_t={b_range_t}, f_range_hz={f_range_hz} left {len(f_arr)} < {n_params} points."
        )

    if apply_skin_attenuation:
        f_skin_arr = np.array(
            [
                _lamination_skin_attenuation(float(f), lamination_thickness_m, resistivity_ohm_m, mu_r_effective)
                for f in f_arr
            ],
            dtype=float,
        )
    else:
        f_skin_arr = np.ones_like(f_arr)

    p_cl = kc * (f_arr**2) * (b_arr**2) * f_skin_arr
    y = np.maximum(0.0, p_arr - p_cl)
    weights = 1.0 / np.maximum(p_arr, 1e-6)

    def _solve_for_alpha(a_val: float) -> tuple[np.ndarray, np.ndarray, float]:
        a_mat = np.column_stack(
            [f_arr * (b_arr**a_val), (f_arr**1.5) * (b_arr**1.5) * np.sqrt(f_skin_arr)]
        )
        if use_relative_weighting:
            x_s, _ = nnls(a_mat * weights[:, None], y * weights)
            p_p = p_cl + a_mat @ x_s
            obj = float(np.mean(((p_p - p_arr) * weights) ** 2))
        else:
            x_s, _ = nnls(a_mat, y)
            p_p = p_cl + a_mat @ x_s
            obj = float(np.mean((p_p - p_arr) ** 2))
        return x_s, p_p, obj

    alpha_opt = alpha
    if fit_alpha:
        opt = minimize_scalar(lambda a: _solve_for_alpha(float(a))[2], bounds=(1.5, 2.2), method="bounded")
        alpha_opt = float(opt.x)

    x_sol, p_pred, _ = _solve_for_alpha(alpha_opt)
    k_h, k_e = float(x_sol[0]), float(x_sol[1])
    err = p_pred - p_arr
    rmse = float(np.sqrt(np.mean(err**2)))
    max_rel = float(np.max(np.abs(err) / np.maximum(p_arr, 1e-6)) * 100.0)
    return BertottiFitResult(
        k_h=k_h,
        k_c=kc,
        k_e=k_e,
        alpha=alpha_opt,
        rmse_w_kg=rmse,
        max_rel_err_pct=max_rel,
        f_range_hz=(float(np.min(f_arr)), float(np.max(f_arr))),
        b_range_t=(float(np.min(b_arr)), float(np.max(b_arr))),
        n_points=int(len(f_arr)),
        n_params=n_params,
    )


def evaluate_bertotti_fit_quality(
    fit: BertottiFitResult,
    *,
    max_rel_err_threshold_pct: float = BERTOTTI_MAX_REL_ERR_THRESHOLD_PCT,
    warn_rel_err_pct: float = BERTOTTI_WARN_REL_ERR_PCT,
    min_residual_dof: int = BERTOTTI_MIN_RESIDUAL_DOF,
) -> BertottiFitQualityCheck:
    """Gate 6 Bertotti fit-quality check (DEC-029/DEC-030: <=15% error, >=2 residual DOF)."""
    residual_dof = int(fit.n_points - fit.n_params)
    if residual_dof < min_residual_dof:
        note = (
            f"INSUFFICIENT_DATA: residual_dof={residual_dof} (n={fit.n_points}, p={fit.n_params}) < "
            f"min_residual_dof={min_residual_dof} over f={fit.f_range_hz[0]:.0f}..{fit.f_range_hz[1]:.0f} Hz, "
            f"B={fit.b_range_t[0]:.2f}..{fit.b_range_t[1]:.2f} T."
        )
        return BertottiFitQualityCheck(
            status="INSUFFICIENT_DATA",
            passed=False,
            warning=False,
            max_rel_err_pct=fit.max_rel_err_pct,
            threshold_pct=max_rel_err_threshold_pct,
            warn_threshold_pct=warn_rel_err_pct,
            f_range_hz=fit.f_range_hz,
            b_range_t=fit.b_range_t,
            n_points=fit.n_points,
            n_params=fit.n_params,
            residual_dof=residual_dof,
            min_residual_dof=min_residual_dof,
            note=note,
        )

    passed = fit.max_rel_err_pct <= max_rel_err_threshold_pct
    warning = (fit.max_rel_err_pct > warn_rel_err_pct) and passed
    if not passed:
        status: Literal["PASS", "WARN", "FAIL", "INSUFFICIENT_DATA"] = "FAIL"
        note = (
            f"FAIL: max_rel_err={fit.max_rel_err_pct:.1f}% > {max_rel_err_threshold_pct:.1f}% over "
            f"f={fit.f_range_hz[0]:.0f}..{fit.f_range_hz[1]:.0f} Hz, B={fit.b_range_t[0]:.2f}..{fit.b_range_t[1]:.2f} T "
            f"(n={fit.n_points}, dof={residual_dof}). Restrict B/f range, filter heat_treatment, or use piecewise bands."
        )
    elif warning:
        status = "WARN"
        note = (
            f"WARN: max_rel_err={fit.max_rel_err_pct:.1f}% (between {warn_rel_err_pct:.1f}% and "
            f"{max_rel_err_threshold_pct:.1f}%) over f={fit.f_range_hz[0]:.0f}..{fit.f_range_hz[1]:.0f} Hz, "
            f"B={fit.b_range_t[0]:.2f}..{fit.b_range_t[1]:.2f} T (n={fit.n_points}, dof={residual_dof})."
        )
    else:
        status = "PASS"
        note = (
            f"PASS: max_rel_err={fit.max_rel_err_pct:.1f}% <= {warn_rel_err_pct:.1f}% over "
            f"f={fit.f_range_hz[0]:.0f}..{fit.f_range_hz[1]:.0f} Hz, B={fit.b_range_t[0]:.2f}..{fit.b_range_t[1]:.2f} T "
            f"(n={fit.n_points}, dof={residual_dof})."
        )
    return BertottiFitQualityCheck(
        status=status,
        passed=passed,
        warning=warning,
        max_rel_err_pct=fit.max_rel_err_pct,
        threshold_pct=max_rel_err_threshold_pct,
        warn_threshold_pct=warn_rel_err_pct,
        f_range_hz=fit.f_range_hz,
        b_range_t=fit.b_range_t,
        n_points=fit.n_points,
        n_params=fit.n_params,
        residual_dof=residual_dof,
        min_residual_dof=min_residual_dof,
        note=note,
    )


def fit_bertotti_piecewise_by_frequency(
    frequencies_hz: Sequence[float],
    b_peak_t: Sequence[float],
    loss_w_kg: Sequence[float],
    lamination_thickness_m: float,
    resistivity_ohm_m: float,
    density_kg_m3: float,
    freq_bands_hz: Sequence[tuple[float, float]],
    *,
    b_range_t: tuple[float, float] | None = None,
    use_relative_weighting: bool = True,
    apply_skin_attenuation: bool = True,
    fit_alpha: bool = True,
) -> dict[tuple[float, float], BertottiFitResult]:
    """Fit separate Bertotti coefficient sets across piecewise frequency bands."""
    results: dict[tuple[float, float], BertottiFitResult] = {}
    for band in freq_bands_hz:
        results[band] = fit_bertotti_coefficients(
            frequencies_hz=frequencies_hz,
            b_peak_t=b_peak_t,
            loss_w_kg=loss_w_kg,
            lamination_thickness_m=lamination_thickness_m,
            resistivity_ohm_m=resistivity_ohm_m,
            density_kg_m3=density_kg_m3,
            use_relative_weighting=use_relative_weighting,
            apply_skin_attenuation=apply_skin_attenuation,
            fit_alpha=fit_alpha,
            b_range_t=b_range_t,
            f_range_hz=band,
        )
    return results


def evaluate_cross_field_demag_margin(
    h_parallel_opposing_a_m: float,
    h_perp_a_m: float,
    h_knee_tmax_a_m: float,
    min_margin_pct: float = 5.0,
    cross_field_sensitivity: float = 0.25,
    magnet_family: Literal["generic", "smco", "ndfeb"] = "generic",
) -> tuple[float, float, bool]:
    """Evaluate demagnetization margin with material-aware cross-field H_perp derating."""
    if h_knee_tmax_a_m <= 0.0 or h_parallel_opposing_a_m < 0.0 or cross_field_sensitivity < 0.0:
        raise ValueError("Invalid H_knee, H_parallel, or cross_field_sensitivity.")
    if magnet_family == "ndfeb":
        # Polycrystalline sintered NdFeB c-axis dispersion / Kronmuller angular knockdown
        h_eff = h_parallel_opposing_a_m + 0.35 * abs(h_perp_a_m)
    elif magnet_family == "smco":
        # Pinning-controlled Kondorsky: parallel field governs; mild conservative H_perp term
        h_eff = h_parallel_opposing_a_m + 0.10 * abs(h_perp_a_m)
    elif magnet_family == "generic":
        h_eff = h_parallel_opposing_a_m + cross_field_sensitivity * abs(h_perp_a_m)
    else:
        raise ValueError(f"Unsupported magnet_family: {magnet_family!r}")
    margin_pct = (h_knee_tmax_a_m - h_eff) / h_knee_tmax_a_m * 100.0
    return h_eff, margin_pct, margin_pct < min_margin_pct


def maxwell_stress_ump_force_n(
    stack_length_m: float,
    r_in_m: float,
    r_out_m: float,
    elem_theta_rad: Sequence[float],
    elem_br_t: Sequence[float],
    elem_bt_t: Sequence[float],
    elem_area_m2: Sequence[float],
) -> tuple[float, float, float]:
    """Compute volume-averaged Maxwell Stress Tensor UMP (F_x, F_y, |F|) in N.

    Valid ONLY for a concentric, uniform-thickness air-gap ring (constant ``r_out - r_in``).
    For a ring deformed by a rotor eccentricity shift, use ``maxwell_stress_eggshell_force_n()``.
    """
    if stack_length_m <= 0.0 or r_out_m <= r_in_m:
        raise ValueError("stack_length_m > 0 and r_out_m > r_in_m required.")
    n = len(elem_theta_rad)
    if not (n == len(elem_br_t) == len(elem_bt_t) == len(elem_area_m2)) or n == 0:
        raise ValueError("Element arrays must be non-empty and of equal length.")

    fx_sum = 0.0
    fy_sum = 0.0
    for th, br, bt, area in zip(elem_theta_rad, elem_br_t, elem_bt_t, elem_area_m2):
        pr = (br**2 - bt**2) / (2.0 * MU_0)
        pt = (br * bt) / MU_0
        c_th = math.cos(th)
        s_th = math.sin(th)
        fx_sum += (pr * c_th - pt * s_th) * area
        fy_sum += (pr * s_th + pt * c_th) * area

    scale = stack_length_m / (r_out_m - r_in_m)
    fx = scale * fx_sum
    fy = scale * fy_sum
    return fx, fy, math.hypot(fx, fy)


def eggshell_nodal_weights_from_radius(
    undeformed_r_m: Sequence[float] | Sequence[Sequence[float]] | np.ndarray,
    r_rotor_side_m: float,
    r_stator_side_m: float,
    boundary_tol_m: float | None = None,
) -> np.ndarray:
    """Compute linear eggshell weights g in [0, 1] from undeformed air-ring node radii.

    Assigns ``g = 1.0`` on the rotor-side boundary and ``g = 0.0`` on the stator-side
    boundary for both inner-rotor (``r_rotor_side_m < r_stator_side_m``) and outer-rotor
    (``r_rotor_side_m > r_stator_side_m``) air-gap rings.
    """
    if r_rotor_side_m <= 0.0 or r_stator_side_m <= 0.0:
        raise ValueError("r_rotor_side_m and r_stator_side_m must be > 0.")
    gap = r_stator_side_m - r_rotor_side_m
    if abs(gap) <= 0.0:
        raise ValueError("r_rotor_side_m and r_stator_side_m must differ.")
    tol = (1e-4 * abs(gap)) if boundary_tol_m is None else float(boundary_tol_m)
    if tol < 0.0:
        raise ValueError("boundary_tol_m must be >= 0.")

    r_arr = np.asarray(undeformed_r_m, dtype=float)
    if r_arr.size == 0 or not np.all(np.isfinite(r_arr)):
        raise ValueError("undeformed_r_m must be non-empty and finite.")

    g = np.clip((r_stator_side_m - r_arr) / gap, 0.0, 1.0)
    g = np.where(np.abs(r_arr - r_rotor_side_m) <= tol, 1.0, g)
    g = np.where(np.abs(r_arr - r_stator_side_m) <= tol, 0.0, g)
    return g


def maxwell_stress_eggshell_force_n(
    stack_length_m: float,
    elem_vertices_xy_m: Sequence[Sequence[Sequence[float]]] | np.ndarray,
    elem_vertex_weights: Sequence[Sequence[float]] | np.ndarray,
    elem_bx_t: Sequence[float] | np.ndarray,
    elem_by_t: Sequence[float] | np.ndarray,
) -> tuple[float, float, float]:
    """Compute nodal-weight (eggshell) Maxwell Stress force (F_x, F_y, |F|) in N on a 2D air ring.

    Valid on both concentric and eccentricity-deformed triangular air-gap meshes:
    ``elem_vertices_xy_m`` uses the DEFORMED triangle vertex coordinates ``(M, 3, 2)``,
    ``elem_vertex_weights`` uses weights ``(M, 3)`` taken from the UNDEFORMED node radii
    (``1`` on the rotor-side boundary, ``0`` on the stator-side boundary; see
    ``eggshell_nodal_weights_from_radius()``), and ``elem_bx_t``, ``elem_by_t`` are the
    global Cartesian flux density components ``(M,)`` per triangle.

    Uses the standard eggshell identity:
        Txx = (Bx^2 - By^2) / (2*mu0),  Tyy = -Txx,  Txy = Bx*By / mu0
        Fx  = -L * sum(area * (Txx * dg/dx + Txy * dg/dy))
        Fy  = -L * sum(area * (Txy * dg/dx + Tyy * dg/dy))
    """
    if stack_length_m <= 0.0 or not math.isfinite(stack_length_m):
        raise ValueError("stack_length_m must be finite and > 0.")

    verts = np.asarray(elem_vertices_xy_m, dtype=float)
    weights = np.asarray(elem_vertex_weights, dtype=float)
    bx = np.asarray(elem_bx_t, dtype=float)
    by = np.asarray(elem_by_t, dtype=float)

    if verts.ndim != 3 or verts.shape[1:] != (3, 2) or verts.shape[0] == 0:
        raise ValueError(f"elem_vertices_xy_m must have shape (M, 3, 2) with M >= 1, got {verts.shape}.")
    m = verts.shape[0]
    if weights.shape != (m, 3):
        raise ValueError(f"elem_vertex_weights must have shape ({m}, 3), got {weights.shape}.")
    if bx.shape != (m,) or by.shape != (m,):
        raise ValueError(f"elem_bx_t and elem_by_t must have shape ({m},).")
    if not (
        np.all(np.isfinite(verts))
        and np.all(np.isfinite(weights))
        and np.all(np.isfinite(bx))
        and np.all(np.isfinite(by))
    ):
        raise ValueError("Eggshell inputs must be finite.")

    x0, y0 = verts[:, 0, 0], verts[:, 0, 1]
    x1, y1 = verts[:, 1, 0], verts[:, 1, 1]
    x2, y2 = verts[:, 2, 0], verts[:, 2, 1]
    g0, g1, g2 = weights[:, 0], weights[:, 1], weights[:, 2]

    two_area_signed = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
    if np.any(np.abs(two_area_signed) <= 0.0):
        raise ValueError("Degenerate zero-area triangle encountered in eggshell air-gap mesh.")

    area = 0.5 * np.abs(two_area_signed)
    dg_dx = (g0 * (y1 - y2) + g1 * (y2 - y0) + g2 * (y0 - y1)) / two_area_signed
    dg_dy = (g0 * (x2 - x1) + g1 * (x0 - x2) + g2 * (x1 - x0)) / two_area_signed

    txx = (bx * bx - by * by) / (2.0 * MU_0)
    tyy = -txx
    txy = (bx * by) / MU_0

    fx = float(-stack_length_m * np.sum(area * (txx * dg_dx + txy * dg_dy)))
    fy = float(-stack_length_m * np.sum(area * (txy * dg_dx + tyy * dg_dy)))
    return fx, fy, math.hypot(fx, fy)


def analytical_eccentricity_ump_n(
    airgap_diameter_m: float,
    stack_length_m: float,
    b_gap_pk_t: float,
    g_mag_m: float,
    eccentricity_m: float,
    magnet_thickness_m: float = 0.0,
    magnet_recoil_mu_r: float = 1.05,
    g_mech_m: float | None = None,
) -> float:
    """Analytical radial unbalanced magnetic pull (N) under static air-gap eccentricity."""
    if airgap_diameter_m <= 0.0 or stack_length_m <= 0.0 or g_mag_m <= 0.0:
        raise ValueError("airgap_diameter_m, stack_length_m, and g_mag_m must be > 0.")
    if magnet_thickness_m < 0.0 or magnet_recoil_mu_r < 1.0:
        raise ValueError("magnet_thickness_m >= 0 and magnet_recoil_mu_r >= 1.0 required.")
    if g_mech_m is not None:
        if g_mech_m <= 0.0:
            raise ValueError("g_mech_m must be > 0 when provided.")
        if not (0.0 <= eccentricity_m < g_mech_m):
            raise ValueError("eccentricity_m must satisfy 0 <= e < g_mech_m (mechanical interference).")
    elif not (0.0 <= eccentricity_m < g_mag_m):
        raise ValueError("eccentricity_m must satisfy 0 <= e < g_mag_m.")
    if eccentricity_m == 0.0 or b_gap_pk_t == 0.0:
        return 0.0
    g_eff = g_mag_m + magnet_thickness_m / magnet_recoil_mu_r
    eps = eccentricity_m / g_eff
    return (math.pi * airgap_diameter_m * stack_length_m * (b_gap_pk_t**2) / (4.0 * MU_0)) * (
        eps / ((1.0 - eps**2) ** 1.5)
    )


def estimate_skew_axial_thrust_n(
    torque_nm: float,
    airgap_diameter_m: float,
    stack_length_m: float,
    total_skew_angle_mech_deg: float,
) -> float:
    """Estimate axial electromagnetic thrust force (N) from rotor/stator skew angle."""
    if airgap_diameter_m <= 0.0 or stack_length_m <= 0.0 or total_skew_angle_mech_deg < 0.0:
        raise ValueError("airgap_diameter_m > 0, stack_length_m > 0, and skew >= 0 required.")
    if total_skew_angle_mech_deg == 0.0:
        return 0.0
    tan_gamma = (0.5 * airgap_diameter_m * math.radians(total_skew_angle_mech_deg)) / stack_length_m
    return (2.0 * abs(torque_nm) / airgap_diameter_m) * tan_gamma


def load_demag_curve_csv(csv_path: str | Path, temp_c: float) -> tuple[np.ndarray, np.ndarray]:
    """Load & temperature-interpolate 2nd-quadrant J(H_opp) from validated *_demag.csv within table bounds."""
    path = Path(csv_path)
    with path.open("r", encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f"Empty demag CSV: {path}")
    by_temp: dict[float, list[tuple[float, float]]] = {}
    for r in rows:
        t_v = float(r["temp_c"])
        h_opp = max(0.0, -float(r["h_a_m"]))
        j_v = float(r["j_t"])
        by_temp.setdefault(t_v, []).append((h_opp, j_v))
    temps_sorted = sorted(by_temp.keys())
    if temp_c < temps_sorted[0] or temp_c > temps_sorted[-1]:
        raise ValueError(
            f"Requested demag temp {temp_c} C outside tabulated bounds [{temps_sorted[0]}, {temps_sorted[-1]}] C in {path.name}."
        )

    def _sorted_arrays(t_key: float) -> tuple[np.ndarray, np.ndarray]:
        pts = sorted(by_temp[t_key], key=lambda x: x[0])
        hs = np.array([p[0] for p in pts], dtype=float)
        js = np.array([p[1] for p in pts], dtype=float)
        return hs, js

    for t_key in temps_sorted:
        if math.isclose(temp_c, t_key, abs_tol=1e-9):
            return _sorted_arrays(t_key)

    idx_hi = next(i for i, tv in enumerate(temps_sorted) if tv > temp_c)
    t_lo, t_hi = temps_sorted[idx_hi - 1], temps_sorted[idx_hi]
    w = (temp_c - t_lo) / (t_hi - t_lo)
    h_lo, j_lo = _sorted_arrays(t_lo)
    h_hi, j_hi = _sorted_arrays(t_hi)
    # Interpolate along normalized field u = H / H_max(T) so H_knee(T) & H_cJ(T) shift smoothly
    h_max_lo = max(float(h_lo[-1]), 1.0)
    h_max_hi = max(float(h_hi[-1]), 1.0)
    u_lo = h_lo / h_max_lo
    u_hi = h_hi / h_max_hi
    u_common = np.unique(np.concatenate([u_lo, u_hi]))
    h_common = u_common * ((1.0 - w) * h_max_lo + w * h_max_hi)
    j_interp = (1.0 - w) * np.interp(u_common, u_lo, j_lo) + w * np.interp(u_common, u_hi, j_hi)
    return h_common, j_interp


def project_magnet_local_field(
    bx_t: float,
    by_t: float,
    mag_angle_rad: float,
    br_t: float,
    recoil_mu_r: float = 1.05,
) -> tuple[float, float, float, float]:
    """Project global FEA (Bx, By) onto local magnetization frame -> (B_par, B_perp, H_opp, H_perp)."""
    if br_t <= 0.0 or recoil_mu_r < 1.0:
        raise ValueError("br_t must be > 0 and recoil_mu_r >= 1.0.")
    c = math.cos(mag_angle_rad)
    s = math.sin(mag_angle_rad)
    b_par = bx_t * c + by_t * s
    b_perp = -bx_t * s + by_t * c
    denom = MU_0 * recoil_mu_r
    h_opp = (br_t - b_par) / denom
    h_perp = b_perp / denom
    return b_par, b_perp, h_opp, h_perp


def evaluate_irreversible_recoil_drop(
    elem_h_opposing_a_m: Sequence[float],
    elem_area_m2: Sequence[float],
    br_tmax_t: float,
    h_knee_tmax_a_m: float,
    h_cj_tmax_a_m: float,
    recoil_mu_r: float = 1.05,
    max_flux_drop_pct: float = 1.0,
    knee_drop_fraction: float = 0.05,
    allow_polarity_reversal: bool = True,
    demag_csv_path: str | Path | None = None,
    temp_c: float | None = None,
) -> IrreversibleRecoilAudit:
    """Evaluate area-weighted permanent open-circuit flux drop (%) across magnet elements."""
    if len(elem_h_opposing_a_m) == 0 or len(elem_h_opposing_a_m) != len(elem_area_m2):
        raise ValueError("Element arrays must be non-empty and equal length.")
    if br_tmax_t <= 0.0 or h_knee_tmax_a_m <= 0.0 or h_cj_tmax_a_m < h_knee_tmax_a_m:
        raise ValueError("Invalid Br, H_knee, or H_cJ parameters.")
    if recoil_mu_r < 1.0 or not (0.0 <= knee_drop_fraction < 1.0):
        raise ValueError("recoil_mu_r >= 1.0 and 0 <= knee_drop_fraction < 1 required.")

    demag_table: tuple[np.ndarray, np.ndarray] | None = None
    if demag_csv_path is not None:
        if temp_c is None:
            raise ValueError("temp_c must be provided when demag_csv_path is set.")
        demag_table = load_demag_curve_csv(demag_csv_path, temp_c)

    area_tot = 0.0
    area_demag = 0.0
    loss_weighted = 0.0
    worst_loss = 0.0
    span = max(h_cj_tmax_a_m - h_knee_tmax_a_m, 1.0)
    max_frac = 2.0 if allow_polarity_reversal else 1.0
    loss_grid: np.ndarray | None = None
    if demag_table is not None:
        h_grid, j_grid = demag_table
        raw_loss = np.clip(
            (br_tmax_t - (j_grid + MU_0 * (recoil_mu_r - 1.0) * h_grid)) / br_tmax_t,
            0.0,
            max_frac,
        )
        loss_grid = np.maximum.accumulate(raw_loss)

    # When demag_csv_path is given, evaluate monotonic recoil loss from J(H);
    # otherwise use piecewise-linear J(H) drop starting at IEC H_D5 knee_drop_fraction.
    for h_opp, area in zip(elem_h_opposing_a_m, elem_area_m2):
        if area <= 0.0:
            raise ValueError("Element areas must be > 0.")
        area_tot += area
        if h_opp > h_knee_tmax_a_m:
            area_demag += area
            if demag_table is not None and loss_grid is not None:
                h_grid, j_grid = demag_table
                if h_opp <= float(h_grid[-1]):
                    loss_frac = float(np.interp(h_opp, h_grid, loss_grid))
                else:
                    if float(j_grid[-1]) > 0.25 * br_tmax_t:
                        raise ValueError(
                            f"Opposing field {h_opp:.0f} A/m exceeds truncated demag CSV upper bound "
                            f"{float(h_grid[-1]):.0f} A/m (J_end={float(j_grid[-1]):.3f} T)."
                        )
                    loss_end = float(loss_grid[-1])
                    if allow_polarity_reversal:
                        loss_frac = min(max_frac, max(loss_end, 1.0 + (h_opp - float(h_grid[-1])) / span))
                    else:
                        loss_frac = min(1.0, max(loss_end, 1.0))
            else:
                frac_above = (h_opp - h_knee_tmax_a_m) / span
                loss_frac = min(max_frac, knee_drop_fraction + (1.0 - knee_drop_fraction) * frac_above)
            loss_weighted += loss_frac * area
            worst_loss = max(worst_loss, loss_frac * 100.0)

    drop_pct = (loss_weighted / area_tot) * 100.0
    return IrreversibleRecoilAudit(
        open_circuit_flux_drop_pct=drop_pct,
        demagnetized_area_fraction=area_demag / area_tot,
        worst_element_br_loss_pct=worst_loss,
        passed=drop_pct < max_flux_drop_pct,
    )


def evaluate_skewed_slice_demag(
    slice_h_opposing_a_m: Sequence[float],
    h_knee_tmax_a_m: float,
    min_margin_pct: float = 5.0,
) -> tuple[int, float, bool]:
    """Return (worst_slice_idx, min_margin_pct_achieved, requires_recoil) across axial slices."""
    if not slice_h_opposing_a_m:
        raise ValueError("slice_h_opposing_a_m must be non-empty.")
    worst_idx = 0
    worst_margin = float("inf")
    any_recoil = False
    for idx, h_opp in enumerate(slice_h_opposing_a_m):
        margin, need_recoil = evaluate_demag_margin(h_opp, h_knee_tmax_a_m, min_margin_pct=min_margin_pct)
        if margin < worst_margin:
            worst_margin = margin
            worst_idx = idx
        if need_recoil:
            any_recoil = True
    return worst_idx, worst_margin, any_recoil


def estimate_pwm_carrier_core_loss_w_kg(
    v_dc_v: float,
    f_sw_hz: float,
    m_i_svpwm: float,
    l_diff_h: float,
    turns_series: int,
    core_area_m2: float,
    k_c: float,
    lamination_thickness_m: float,
    resistivity_ohm_m: float,
    mu_r_effective: float = 200.0,
    build_factor: float = 1.0,
    magnetizing_inductance_fraction: float = 0.70,
    k_e: float = 0.0,
    flux_path_multiplier: float = 1.0,
    l_leakage_h: float = 0.0,
) -> float:
    """Estimate high-frequency SVPWM carrier minor-loop core loss in W/kg."""
    if (
        v_dc_v <= 0.0
        or f_sw_hz <= 0.0
        or l_diff_h <= 0.0
        or turns_series < 1
        or core_area_m2 <= 0.0
        or k_c <= 0.0
        or not (0.0 < magnetizing_inductance_fraction <= 1.0)
        or k_e < 0.0
        or flux_path_multiplier <= 0.0
        or l_leakage_h < 0.0
        or l_leakage_h >= l_diff_h
    ):
        raise ValueError("Invalid PWM carrier core-loss input parameters.")
    # With m_i = V_ll_pk / V_dc (<= 1.155 in SVPWM linear range), SVPWM zero-vector dwell scales ripple volt-seconds
    sv_shape = max(0.15, m_i_svpwm * (1.0 - 0.5 * math.sqrt(3.0) * min(m_i_svpwm, 2.0 / math.sqrt(3.0))))
    mag_frac = ((l_diff_h - l_leakage_h) / l_diff_h) if l_leakage_h > 0.0 else magnetizing_inductance_fraction
    di_pp = (v_dc_v * sv_shape) / (4.0 * f_sw_hz * l_diff_h)
    delta_psi = mag_frac * l_diff_h * di_pp
    b_rip_pk = (0.5 * delta_psi) / (turns_series * core_area_m2 * flux_path_multiplier)
    # Evaluate classical eddy + excess loss at f_sw and 2*f_sw (70/30 carrier energy split) with skin attenuation
    f1 = f_sw_hz
    f2 = 2.0 * f_sw_hz
    s1 = _lamination_skin_attenuation(f1, lamination_thickness_m, resistivity_ohm_m, mu_r_effective)
    s2 = _lamination_skin_attenuation(f2, lamination_thickness_m, resistivity_ohm_m, mu_r_effective)
    b1 = 0.84 * b_rip_pk
    b2 = 0.55 * b_rip_pk
    p1 = k_c * (f1**2) * (b1**2) * s1 + k_e * (f1**1.5) * (b1**1.5) * math.sqrt(s1)
    p2 = k_c * (f2**2) * (b2**2) * s2 + k_e * (f2**1.5) * (b2**1.5) * math.sqrt(s2)
    return (p1 + p2) * build_factor


def check_flux_map_reciprocity(
    id_grid_a: Sequence[float],
    iq_grid_a: Sequence[float],
    psi_d_grid_wb: Sequence[Sequence[float]],
    psi_q_grid_wb: Sequence[Sequence[float]],
    max_rel_err_pct: float = 5.0,
) -> FluxMapReciprocityAudit:
    """Verify differential inductances & Maxwell reciprocity (dpsi_d/di_q == dpsi_q/di_d) on LUT."""
    id_arr = np.asarray(id_grid_a, dtype=float)
    iq_arr = np.asarray(iq_grid_a, dtype=float)
    pd = np.asarray(psi_d_grid_wb, dtype=float)
    pq = np.asarray(psi_q_grid_wb, dtype=float)
    if id_arr.ndim != 1 or iq_arr.ndim != 1 or len(id_arr) < 2 or len(iq_arr) < 2:
        raise ValueError("id_grid_a and iq_grid_a must be 1D arrays with >= 2 points.")
    if pd.shape != (len(id_arr), len(iq_arr)) or pq.shape != (len(id_arr), len(iq_arr)):
        raise ValueError("psi_d_grid_wb and psi_q_grid_wb shapes must match (len(id), len(iq)).")
    if np.any(np.diff(id_arr) <= 0.0) or np.any(np.diff(iq_arr) <= 0.0):
        raise ValueError("id_grid_a and iq_grid_a must be strictly increasing.")

    edge_ord = 2 if (len(id_arr) >= 3 and len(iq_arr) >= 3) else 1
    l_dd, l_dq = np.gradient(pd, id_arr, iq_arr, edge_order=edge_ord)
    l_qd, l_qq = np.gradient(pq, id_arr, iq_arr, edge_order=edge_ord)
    scale = float(max(np.max(np.abs(l_dd)), np.max(np.abs(l_qq)), 1e-9))
    max_rel_pct = float(np.max(np.abs(l_dq - l_qd)) / scale * 100.0)
    l_dd_min = float(np.min(l_dd))
    l_qq_min = float(np.min(l_qq))
    passed = (l_dd_min > 0.0) and (l_qq_min > 0.0) and (max_rel_pct <= max_rel_err_pct)
    return FluxMapReciprocityAudit(
        l_dd_min_h=l_dd_min,
        l_qq_min_h=l_qq_min,
        max_reciprocity_rel_err_pct=max_rel_pct,
        passed=passed,
    )


def solve_lut_mtpa_fw_trajectory(
    id_grid_a: Sequence[float],
    iq_grid_a: Sequence[float],
    psi_d_grid_wb: Sequence[Sequence[float]],
    psi_q_grid_wb: Sequence[Sequence[float]],
    speed_rpm: float,
    target_torque_nm: float,
    v_ph_avail_pk_v: float,
    i_max_pk_a: float,
    r_phase_ohm: float,
    pole_pairs: int,
    num_phases: Literal[3, 6] = 3,
    n_grid_search: int = 81,
) -> LutTrajectoryPoint:
    """Solve minimum-current MTPA / field-weakening / MTPV point on a cross-saturated flux-map LUT."""
    if speed_rpm <= 0.0 or v_ph_avail_pk_v <= 0.0 or i_max_pk_a <= 0.0 or r_phase_ohm <= 0.0 or pole_pairs < 1:
        raise ValueError("Invalid operating speed, voltage, current, resistance, or pole_pairs.")
    if num_phases not in (3, 6):
        raise ValueError("num_phases must be 3 or 6.")

    id_arr = np.asarray(id_grid_a, dtype=float)
    iq_arr = np.asarray(iq_grid_a, dtype=float)
    pd_grid = np.asarray(psi_d_grid_wb, dtype=float)
    pq_grid = np.asarray(psi_q_grid_wb, dtype=float)
    interp_pd = RegularGridInterpolator((id_arr, iq_arr), pd_grid, method="linear", bounds_error=True)
    interp_pq = RegularGridInterpolator((id_arr, iq_arr), pq_grid, method="linear", bounds_error=True)

    omega_e = pole_pairs * speed_rpm * 2.0 * math.pi / 60.0
    torque_k = 0.5 * num_phases * pole_pairs

    is_one_quadrant_zero = float(iq_arr[0]) >= -1e-9 and math.isclose(float(iq_arr[0]), 0.0, abs_tol=1e-9)
    if target_torque_nm < 0.0 and float(iq_arr[0]) > 1e-9:
        raise ValueError("Negative target_torque_nm requires iq_grid_a starting at 0.0 or negative i_q values.")

    id_lo = max(float(id_arr[0]), -i_max_pk_a)
    id_hi = min(float(id_arr[-1]), 0.0 if float(id_arr[-1]) >= 0.0 else float(id_arr[-1]))
    if target_torque_nm >= 0.0:
        iq_lo = max(float(iq_arr[0]), 0.0)
        iq_hi = min(float(iq_arr[-1]), i_max_pk_a)
    elif is_one_quadrant_zero:
        iq_lo = max(-float(iq_arr[-1]), -i_max_pk_a)
        iq_hi = 0.0
    else:
        iq_lo = max(float(iq_arr[0]), -i_max_pk_a)
        iq_hi = min(float(iq_arr[-1]), 0.0)

    def _eval_and_select(
        id_vec: np.ndarray,
        iq_vec: np.ndarray,
    ) -> tuple[int, float, float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, Literal["MTPA", "FW", "MTPV", "CURRENT_LIMITED"], bool]:
        dd, qq = np.meshgrid(id_vec, iq_vec, indexing="ij")
        if is_one_quadrant_zero and target_torque_nm < 0.0:
            pts = np.column_stack([dd.ravel(), -qq.ravel()])
            pd_v = interp_pd(pts).reshape(dd.shape)
            pq_v = -interp_pq(pts).reshape(dd.shape)
        else:
            pts = np.column_stack([dd.ravel(), qq.ravel()])
            pd_v = interp_pd(pts).reshape(dd.shape)
            pq_v = interp_pq(pts).reshape(dd.shape)
        i_m = np.hypot(dd, qq)
        t_v = torque_k * (pd_v * qq - pq_v * dd)
        vd_v = r_phase_ohm * dd - omega_e * pq_v
        vq_v = r_phase_ohm * qq + omega_e * pd_v
        v_r = np.hypot(vd_v, vq_v)

        valid_mask = (i_m <= i_max_pk_a + 1e-9) & (v_r <= v_ph_avail_pk_v + 1e-9)
        if target_torque_nm >= 0.0:
            hit_mask = valid_mask & (t_v >= target_torque_nm - 1e-9)
        else:
            hit_mask = valid_mask & (t_v <= target_torque_nm + 1e-9)

        if np.any(hit_mask):
            idx_f = int(np.argmin(np.where(hit_mask, i_m, np.inf)))
            reg: Literal["MTPA", "FW", "MTPV", "CURRENT_LIMITED"] = (
                "FW" if float(v_r.ravel()[idx_f]) >= 0.90 * v_ph_avail_pk_v else "MTPA"
            )
            feas = True
        elif np.any(valid_mask):
            score = np.where(valid_mask, t_v if target_torque_nm >= 0.0 else -t_v, -np.inf)
            idx_f = int(np.argmax(score))
            reg = "MTPV" if float(i_m.ravel()[idx_f]) < 0.98 * i_max_pk_a else "CURRENT_LIMITED"
            feas = False
        else:
            idx_f = int(np.argmin(v_r))
            reg = "CURRENT_LIMITED"
            feas = False
        return (
            idx_f,
            float(dd.ravel()[idx_f]),
            float(qq.ravel()[idx_f]),
            pd_v,
            pq_v,
            t_v,
            v_r,
            dd,
            qq,
            reg,
            feas,
        )

    id_cand = np.linspace(id_lo, id_hi, n_grid_search)
    iq_cand = np.linspace(iq_lo, iq_hi, n_grid_search)
    _, c_id, c_iq, _, _, _, _, _, _, _, _ = _eval_and_select(id_cand, iq_cand)

    step_d = 3.0 * (id_hi - id_lo) / max(n_grid_search - 1, 1)
    step_q = 3.0 * (iq_hi - iq_lo) / max(n_grid_search - 1, 1)
    id_ref = np.linspace(max(id_lo, c_id - step_d), min(id_hi, c_id + step_d), 41)
    iq_ref = np.linspace(max(iq_lo, c_iq - step_q), min(iq_hi, c_iq + step_q), 41)
    idx_flat, best_i_d, best_i_q, pd_vals, pq_vals, t_vals, v_reqs, _, _, regime, feasible = _eval_and_select(
        id_ref, iq_ref
    )

    return LutTrajectoryPoint(
        i_d_pk_a=best_i_d,
        i_q_pk_a=best_i_q,
        psi_d_wb=float(pd_vals.ravel()[idx_flat]),
        psi_q_wb=float(pq_vals.ravel()[idx_flat]),
        torque_achieved_nm=float(t_vals.ravel()[idx_flat]),
        v_ph_req_pk_v=float(v_reqs.ravel()[idx_flat]),
        regime=regime,
        feasible=feasible,
    )


def plan_multi_temp_flux_maps(
    br_20c_t: float,
    temp_coef_br_pct_per_k: float,
    t_cold_c: float,
    t_nom_c: float,
    t_hot_c: float,
    re_solve_threshold_pct: float = 5.0,
) -> MultiTempLutPlan:
    """Plan cold/nominal/hot flux-map LUT extraction across Br(T) thermal swing."""
    if not (t_cold_c < t_nom_c < t_hot_c):
        raise ValueError("Temperatures must satisfy t_cold_c < t_nom_c < t_hot_c.")
    temps = (t_cold_c, t_nom_c, t_hot_c)
    brs = tuple(br_20c_t * (1.0 + (temp_coef_br_pct_per_k / 100.0) * (t - 20.0)) for t in temps)
    if min(brs) <= 0.0:
        raise ValueError("Computed Br(T) must remain positive.")
    span_pct = (max(brs) - min(brs)) / brs[1] * 100.0
    return MultiTempLutPlan(
        temps_c=temps,
        br_by_temp_t=brs,
        max_rel_br_span_pct=span_pct,
        requires_multi_temp_fea_resolve=span_pct > re_solve_threshold_pct,
    )


def compute_bulk_tooth_yoke_b_steel(
    centroids_xy_m: Sequence[Sequence[float]],
    elem_areas_m2: Sequence[float],
    b_gross_xy_t: Sequence[Sequence[float]] | Sequence[Sequence[Sequence[float]]],
    *,
    num_slots: int,
    r_tooth_body_inner_m: float,
    r_tooth_body_outer_m: float,
    r_yoke_inner_m: float,
    r_yoke_outer_m: float,
    k_st: float,
    h_xy_a_m: Sequence[Sequence[float]] | Sequence[Sequence[Sequence[float]]] | None = None,
    bh_h_a_m: Sequence[float] | None = None,
    bh_b_steel_t: Sequence[float] | None = None,
    tooth_center_offset_rad: float = 0.0,
    yoke_angular_bin_deg: float = 2.0,
    region_labels: Sequence[str] | None = None,
) -> SectionBulkFluxDensityResult:
    """Compute area-weighted bulk tooth (radial) and yoke (tangential) B_steel peaks.

    Converts ``B_gross`` to ``B_steel`` per element using solver-exported ``h_xy_a_m``,
    or by inverting a supplied ``(bh_h_a_m, bh_b_steel_t)`` curve (with vacuum slope
    ``MU_0`` above ``bh_b_steel_t[-1]``), or falling back to ``B_gross / k_st``.
    For teeth, averages the radial component ``B_r`` over each tooth body away from
    tips/roots. For the yoke, averages the tangential component ``B_theta`` across
    the yoke depth inside narrow angular bins. Returns the maximum section average
    across all populated sections/bins and rotor steps (single-element maxima are
    reported separately for diagnostics only).
    """
    if num_slots < 3:
        raise ValueError(f"num_slots must be >= 3, got {num_slots}")
    if not (0.0 < k_st <= 1.0):
        raise ValueError(f"k_st must be in (0, 1], got {k_st}")
    if not (0.0 < r_tooth_body_inner_m < r_tooth_body_outer_m):
        raise ValueError(
            "Require 0 < r_tooth_body_inner_m < r_tooth_body_outer_m, got "
            f"({r_tooth_body_inner_m}, {r_tooth_body_outer_m})."
        )
    if not (0.0 < r_yoke_inner_m < r_yoke_outer_m):
        raise ValueError(
            "Require 0 < r_yoke_inner_m < r_yoke_outer_m, got "
            f"({r_yoke_inner_m}, {r_yoke_outer_m})."
        )
    if not (0.0 < yoke_angular_bin_deg <= 30.0):
        raise ValueError(f"yoke_angular_bin_deg must be in (0, 30], got {yoke_angular_bin_deg}")

    xy = np.asarray(centroids_xy_m, dtype=float)
    areas = np.asarray(elem_areas_m2, dtype=float)
    if xy.ndim != 2 or xy.shape[1] != 2 or xy.shape[0] == 0:
        raise ValueError(f"centroids_xy_m must have shape (N, 2) with N >= 1, got {xy.shape}.")
    n_elem = xy.shape[0]
    if areas.ndim != 1 or areas.shape[0] != n_elem:
        raise ValueError(f"elem_areas_m2 must have shape ({n_elem},), got {areas.shape}.")
    if np.any(areas <= 0.0):
        raise ValueError("All element areas in elem_areas_m2 must be strictly > 0.")

    b_arr = np.asarray(b_gross_xy_t, dtype=float)
    if b_arr.ndim == 2:
        if b_arr.shape != (n_elem, 2):
            raise ValueError(f"b_gross_xy_t must have shape ({n_elem}, 2), got {b_arr.shape}.")
        b_steps = b_arr[np.newaxis, :, :]
    elif b_arr.ndim == 3:
        if b_arr.shape[1:] != (n_elem, 2) or b_arr.shape[0] == 0:
            raise ValueError(f"b_gross_xy_t must have shape (S, {n_elem}, 2) with S >= 1, got {b_arr.shape}.")
        b_steps = b_arr
    else:
        raise ValueError(f"b_gross_xy_t must be 2D (N, 2) or 3D (S, N, 2), got {b_arr.ndim}D.")
    n_steps = b_steps.shape[0]

    h_steps: np.ndarray | None = None
    if h_xy_a_m is not None:
        h_arr = np.asarray(h_xy_a_m, dtype=float)
        if h_arr.ndim == 2:
            if h_arr.shape != (n_elem, 2) or n_steps != 1:
                raise ValueError(
                    f"h_xy_a_m shape {h_arr.shape} does not match b_gross_xy_t shape {b_steps.shape}."
                )
            h_steps = h_arr[np.newaxis, :, :]
        elif h_arr.ndim == 3:
            if h_arr.shape != b_steps.shape:
                raise ValueError(
                    f"h_xy_a_m shape {h_arr.shape} must match b_gross_xy_t shape {b_steps.shape}."
                )
            h_steps = h_arr
        else:
            raise ValueError(f"h_xy_a_m must be 2D or 3D matching b_gross_xy_t, got {h_arr.ndim}D.")

    if (bh_h_a_m is None) != (bh_b_steel_t is None):
        raise ValueError("Provide both bh_h_a_m and bh_b_steel_t together, or neither.")

    bh_h_tab: np.ndarray | None = None
    bh_bg_tab: np.ndarray | None = None
    if h_steps is None and bh_h_a_m is not None and bh_b_steel_t is not None:
        bh_h_tab = np.asarray(bh_h_a_m, dtype=float)
        bh_bs_tab = np.asarray(bh_b_steel_t, dtype=float)
        if bh_h_tab.ndim != 1 or bh_bs_tab.ndim != 1 or bh_h_tab.size < 2 or bh_h_tab.size != bh_bs_tab.size:
            raise ValueError("bh_h_a_m and bh_b_steel_t must be matching 1D arrays with >= 2 points.")
        if np.any(np.diff(bh_h_tab) <= 0.0) or np.any(np.diff(bh_bs_tab) <= 0.0):
            raise ValueError("bh_h_a_m and bh_b_steel_t must be strictly increasing.")
        bh_bg_tab = k_st * bh_bs_tab + (1.0 - k_st) * MU_0 * bh_h_tab

    # Convert B_gross -> B_steel per element across all steps
    if h_steps is not None:
        b_steel_steps = (b_steps - (1.0 - k_st) * MU_0 * h_steps) / k_st
    elif bh_h_tab is not None and bh_bg_tab is not None:
        b_mag = np.hypot(b_steps[:, :, 0], b_steps[:, :, 1])
        h_mag = np.interp(b_mag, bh_bg_tab, bh_h_tab)
        above = b_mag > bh_bg_tab[-1]
        if np.any(above):
            h_mag = np.where(above, bh_h_tab[-1] + (b_mag - bh_bg_tab[-1]) / MU_0, h_mag)
        denom = np.maximum(b_mag, 1e-30)
        h_vec = (h_mag / denom)[:, :, np.newaxis] * b_steps
        b_steel_steps = (b_steps - (1.0 - k_st) * MU_0 * h_vec) / k_st
    else:
        b_steel_steps = b_steps / k_st

    radii = np.hypot(xy[:, 0], xy[:, 1])
    theta = np.arctan2(xy[:, 1], xy[:, 0])
    cos_t = np.cos(theta)
    sin_t = np.sin(theta)

    if region_labels is not None:
        if len(region_labels) != n_elem:
            raise ValueError(f"region_labels length {len(region_labels)} != {n_elem}.")
        labels_arr = np.asarray([str(lbl).strip().lower() for lbl in region_labels], dtype=object)
        tooth_mask = (
            (radii >= r_tooth_body_inner_m)
            & (radii <= r_tooth_body_outer_m)
            & (labels_arr == "tooth")
        )
        yoke_mask = (
            (radii >= r_yoke_inner_m)
            & (radii <= r_yoke_outer_m)
            & (labels_arr == "yoke")
        )
    else:
        tooth_mask = (radii >= r_tooth_body_inner_m) & (radii <= r_tooth_body_outer_m)
        yoke_mask = (radii >= r_yoke_inner_m) & (radii <= r_yoke_outer_m)

    tooth_idx = np.flatnonzero(tooth_mask)
    yoke_idx = np.flatnonzero(yoke_mask)
    if tooth_idx.size == 0:
        raise ValueError("No tooth-body elements found inside [r_tooth_body_inner_m, r_tooth_body_outer_m].")
    if yoke_idx.size == 0:
        raise ValueError("No yoke elements found inside [r_yoke_inner_m, r_yoke_outer_m].")

    slot_pitch = 2.0 * math.pi / num_slots
    tooth_bins_all = np.floor(
        ((theta[tooth_idx] - tooth_center_offset_rad + 0.5 * slot_pitch) % (2.0 * math.pi)) / slot_pitch
    ).astype(int)
    tooth_bins_all = np.clip(tooth_bins_all, 0, num_slots - 1)
    unique_tooth_bins = np.unique(tooth_bins_all)
    tooth_areas = areas[tooth_idx]
    tooth_cos = cos_t[tooth_idx]
    tooth_sin = sin_t[tooth_idx]

    n_yoke_bins = max(num_slots, int(round(360.0 / yoke_angular_bin_deg)))
    yoke_bin_width = 2.0 * math.pi / n_yoke_bins
    yoke_bins_all = np.floor((theta[yoke_idx] % (2.0 * math.pi)) / yoke_bin_width).astype(int)
    yoke_bins_all = np.clip(yoke_bins_all, 0, n_yoke_bins - 1)
    unique_yoke_bins = np.unique(yoke_bins_all)
    yoke_areas = areas[yoke_idx]
    yoke_cos = cos_t[yoke_idx]
    yoke_sin = sin_t[yoke_idx]

    tooth_bin_masks = [tooth_bins_all == b for b in unique_tooth_bins]
    tooth_bin_area_sums = [float(np.sum(tooth_areas[m])) for m in tooth_bin_masks]
    yoke_bin_masks = [yoke_bins_all == b for b in unique_yoke_bins]
    yoke_bin_area_sums = [float(np.sum(yoke_areas[m])) for m in yoke_bin_masks]

    best_tooth_bulk = 0.0
    worst_tooth_step = 0
    tooth_elem_max = 0.0
    best_yoke_bulk = 0.0
    worst_yoke_step = 0
    yoke_elem_max = 0.0

    for s_idx in range(n_steps):
        bt_xy = b_steel_steps[s_idx, tooth_idx, :]
        b_r = bt_xy[:, 0] * tooth_cos + bt_xy[:, 1] * tooth_sin
        b_t_mag = np.hypot(bt_xy[:, 0], bt_xy[:, 1])
        tooth_elem_max = max(tooth_elem_max, float(np.max(b_t_mag)))
        for m, a_sum in zip(tooth_bin_masks, tooth_bin_area_sums):
            avg_br = abs(float(np.sum(b_r[m] * tooth_areas[m])) / a_sum)
            if avg_br > best_tooth_bulk:
                best_tooth_bulk = avg_br
                worst_tooth_step = s_idx

        by_xy = b_steel_steps[s_idx, yoke_idx, :]
        b_theta = -by_xy[:, 0] * yoke_sin + by_xy[:, 1] * yoke_cos
        b_y_mag = np.hypot(by_xy[:, 0], by_xy[:, 1])
        yoke_elem_max = max(yoke_elem_max, float(np.max(b_y_mag)))
        for m, a_sum in zip(yoke_bin_masks, yoke_bin_area_sums):
            avg_bt = abs(float(np.sum(b_theta[m] * yoke_areas[m])) / a_sum)
            if avg_bt > best_yoke_bulk:
                best_yoke_bulk = avg_bt
                worst_yoke_step = s_idx

    return SectionBulkFluxDensityResult(
        b_tooth_bulk_t=float(best_tooth_bulk),
        b_yoke_bulk_t=float(best_yoke_bulk),
        b_tooth_single_elem_max_t=float(tooth_elem_max),
        b_yoke_single_elem_max_t=float(yoke_elem_max),
        worst_tooth_step_index=int(worst_tooth_step),
        worst_yoke_step_index=int(worst_yoke_step),
        n_tooth_elements_used=int(tooth_idx.size),
        n_yoke_elements_used=int(yoke_idx.size),
        n_yoke_bins_used=int(unique_yoke_bins.size),
    )


def compute_duty_cycle_lut_currents(
    operating_points: Sequence[object],
    id_grid_a: Sequence[float],
    iq_grid_a: Sequence[float],
    psi_d_grid_wb: Sequence[Sequence[float]],
    psi_q_grid_wb: Sequence[Sequence[float]],
    *,
    v_dc_bus_v: float,
    inverter_modulation_index_max: float,
    i_phase_max_arms: float,
    r_phase_ohm: float,
    pole_pairs: int,
    num_phases: Literal[3, 6] = 3,
    winding_connection: Literal["star_isolated", "star_grounded", "delta"] = "star_isolated",
    n_grid_search: int = 81,
    raise_on_infeasible: bool = True,
) -> tuple[DutyCycleOperatingCurrent, ...]:
    """Solve per-point MTPA/FW/MTPV currents across duty-cycle points on a FEA flux map.

    Calls ``solve_lut_mtpa_fw_trajectory()`` at each point's own speed, signed torque,
    and DC-bus voltage limit (matching star/delta scaling in ``envelope_plots.py``).
    Never drops field-weakening current ``i_d``; raises ``ValueError`` on any infeasible
    point when ``raise_on_infeasible=True``.
    """
    if not operating_points:
        raise ValueError("operating_points must be non-empty.")
    if v_dc_bus_v <= 0.0 or inverter_modulation_index_max <= 0.0 or i_phase_max_arms <= 0.0:
        raise ValueError("v_dc_bus_v, inverter_modulation_index_max, and i_phase_max_arms must be > 0.")

    is_delta = winding_connection == "delta"
    v_ll_avail = inverter_modulation_index_max * v_dc_bus_v
    v_ph_avail_pk = v_ll_avail if is_delta else (v_ll_avail / math.sqrt(3.0))
    i_max_pk = (math.sqrt(2.0) * i_phase_max_arms) / (math.sqrt(3.0) if is_delta else 1.0)

    def _get_field(obj: object, key: str):
        if isinstance(obj, dict):
            return obj[key]
        return getattr(obj, key)

    results: list[DutyCycleOperatingCurrent] = []
    for op in operating_points:
        point_id = str(_get_field(op, "point_id"))
        speed_rpm = float(_get_field(op, "speed_rpm"))
        raw_torque = float(_get_field(op, "torque_nm"))
        weight = float(_get_field(op, "weight"))
        mode = str(_get_field(op, "mode"))
        if mode not in ("drive", "regen"):
            raise ValueError(f"Operating point {point_id!r} has invalid mode={mode!r}; expected 'drive' or 'regen'.")
        if mode == "drive" and raw_torque < 0.0:
            raise ValueError(
                f"Operating point {point_id!r} has mode='drive' with negative torque_nm={raw_torque}."
            )
        signed_torque = -abs(raw_torque) if mode == "regen" else raw_torque

        pt = solve_lut_mtpa_fw_trajectory(
            id_grid_a=id_grid_a,
            iq_grid_a=iq_grid_a,
            psi_d_grid_wb=psi_d_grid_wb,
            psi_q_grid_wb=psi_q_grid_wb,
            speed_rpm=speed_rpm,
            target_torque_nm=signed_torque,
            v_ph_avail_pk_v=v_ph_avail_pk,
            i_max_pk_a=i_max_pk,
            r_phase_ohm=r_phase_ohm,
            pole_pairs=pole_pairs,
            num_phases=num_phases,
            n_grid_search=n_grid_search,
        )
        if (not pt.feasible) and raise_on_infeasible:
            raise ValueError(
                f"Infeasible duty-cycle operating point {point_id!r} at "
                f"{speed_rpm:.0f} rpm, target {signed_torque:.2f} Nm, V_dc={v_dc_bus_v:.1f} V: "
                f"regime={pt.regime}, achieved={pt.torque_achieved_nm:.2f} Nm."
            )
        i_pk = math.hypot(pt.i_d_pk_a, pt.i_q_pk_a)
        results.append(
            DutyCycleOperatingCurrent(
                point_id=point_id,
                speed_rpm=speed_rpm,
                torque_nm=signed_torque,
                mode=mode,  # type: ignore[arg-type]
                weight=weight,
                i_d_pk_a=pt.i_d_pk_a,
                i_q_pk_a=pt.i_q_pk_a,
                i_phase_pk_a=i_pk,
                i_phase_rms_a=i_pk / math.sqrt(2.0),
                v_ph_req_pk_v=pt.v_ph_req_pk_v,
                regime=pt.regime,
                feasible=pt.feasible,
            )
        )
    return tuple(results)
