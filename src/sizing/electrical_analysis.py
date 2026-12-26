"""Deterministic SI electrical and winding analysis helpers (DEC-015)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

MU_0 = 4.0 * math.pi * 1e-7


@dataclass(frozen=True)
class WindingLoadingAudit:
    """Net slot fill, bare-copper J_cu (cont & peak), A_lin, and A*J metrics."""

    k_cu_net: float
    a_cu_slot_m2: float
    a_cu_turn_m2: float
    i_winding_cont_arms: float
    i_winding_peak_arms: float
    j_cu_cont_a_m2: float
    j_cu_peak_a_m2: float
    j_slot_cont_a_m2: float
    a_lin_cont_a_m: float
    aj_product_cont_a2_m3: float
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class WindingLayoutMetrics:
    """Winding symmetry, pitch/distribution/winding factors, and parallel-path check."""

    slots_per_pole_per_phase: float
    k_p1: float
    k_d1: float
    k_w1: float
    max_symmetric_paths: int
    is_fractional_slot: bool
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class SixPhaseXyAudit:
    """Asymmetric 6-phase (x, y) harmonic subspace dead-time & circulating current audit."""

    i_xy_5th_rms_a: float
    i_xy_7th_rms_a: float
    i_xy_total_rms_a: float
    xy_to_cont_ratio: float
    violations: tuple[str, ...]
    passed: bool
    f_eval_hz: float = 0.0


@dataclass(frozen=True)
class InterTurnFaultAudit:
    """Single-turn / partial-coil short-circuit current, thermal, and MMF demag screen."""

    i_turn_pk_a: float
    j_turn_rms_a_m2: float
    delta_t_turn_k: float
    t_turn_final_c: float
    turn_to_rated_mmf_ratio: float
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class UcgMtpvAudit:
    """Cold UCG back-EMF diode-rectification onset and MTPV reachability audit."""

    e_ll_pk_cold_v: float
    e_ll_pk_nom_v: float
    diode_rect_onset_vdc_min_rpm: float
    diode_rect_onset_vdc_max_rpm: float
    i_characteristic_pk_a: float
    mtpv_reachable: bool
    violations: tuple[str, ...]
    passed: bool
    i_characteristic_cold_pk_a: float = 0.0


@dataclass(frozen=True)
class AcCopperLossResult:
    """Layer-resolved Dowell (hairpin) or Sullivan (Litz/stranded) AC copper loss."""

    conductor_type: str
    rho_cu_ohm_m: float
    skin_depth_fund_m: float
    k_ac_per_layer: tuple[float, ...]
    k_ac_slot_avg: float
    k_ac_top_layer: float
    k_ac_total_fund: float
    k_ac_pwm_slot_avg: float | None
    pwm_loss_fraction_of_dc: float
    requires_2d_fea_eddy_check: bool
    p_fringing_ratio_of_dc: float = 0.0
    p_fringing_w_m3: float = 0.0
    untransposed_circulating_risk: bool = False


@dataclass(frozen=True)
class InsulationPdivAudit:
    """IEC 60034-18-41 / SiC dV/dt surge and PDIV coordination audit."""

    v_terminal_surge_v_pk: float
    v_pdiv_required_v_pk: float
    v_turn_to_turn_v_pk: float
    pdiv_margin_v_pk: float
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class InverterElectricalAudit:
    """Power-factor, inverter kVA/current ceiling, PWM ratio, and EDM check."""

    v_ll_rms_max_v: float
    p_elec_w: float
    s_apparent_va: float
    i_line_req_arms: float
    pwm_to_fund_ratio: float
    bearing_edm_mitigation_required: bool
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class EndWindingRLResult:
    """Analytical 3D end-turn length, resistance R_ew, and leakage inductance L_ew."""

    l_ew_per_turn_m: float
    r_ew_phase_ohm: float
    l_ew_phase_h: float
    ew_to_slot_length_ratio: float


@dataclass(frozen=True)
class PwmRippleResult:
    """Analytical SVPWM current ripple and Kolar-Round DC-link capacitor RMS current."""

    delta_i_pp_max_a: float
    i_ripple_rms_a: float
    i_ripple_to_fund_ratio: float
    i_dclink_cap_rms_a: float


@dataclass(frozen=True)
class WindingHarmonicAudit:
    """Star-of-slots spatial harmonic k_w(nu), sub-harmonics, and hairpin transposition."""

    k_w_fundamental: float
    k_w_by_order: dict[int, float]
    subharmonic_orders: tuple[int, ...]
    differential_leakage_sigma: float
    hairpin_transposition_valid: bool
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class HvCreepageClearanceAudit:
    """IEC 60664-1 / ISO 6469 HV creepage and altitude-derated clearance audit."""

    min_clearance_m: float
    min_creepage_m: float
    altitude_correction_factor: float
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class InverterLossSoaAudit:
    """Temperature-scaled SiC inverter losses, dead-time loss, and SC SOA/I2t check."""

    r_ds_on_tj_ohm: float
    p_conduction_w: float
    p_switching_w: float
    p_inverter_total_w: float
    delta_v_deadtime_ll_pk_v: float
    v_ll_pk_available_v: float | None
    sustained_asc_overcurrent: bool
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class SensorAndBvrAudit:
    """Position-sensor electrical angle budget, BVR shaft voltage, and CM current check."""

    f_elec_max_hz: float
    delta_theta_elec_deg: float
    bvr_ratio: float
    v_shaft_pk_v: float
    i_cm_pk_a: float
    edm_risk_flagged: bool
    violations: tuple[str, ...]
    passed: bool
    circulating_bearing_current_risk: bool = False


@dataclass(frozen=True)
class ParallelPathEccentricityAudit:
    """Parallel-path circulating current & copper-loss penalty under air-gap eccentricity."""

    i_circ_rms_a: float
    circ_to_cont_ratio: float
    p_circ_loss_w: float
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class DqVoltageSpeedAudit:
    """Analytical d-q SVPWM voltage-speed reachability at base speed and max operating speed."""

    v_ph_avail_pk_v: float
    i_branch_max_pk_a: float
    base_speed_v_req_pk_v: float
    base_speed_v_margin_pct: float
    base_speed_torque_reachable: bool
    max_speed_torque_avail_nm: float
    max_speed_power_avail_w: float
    cpsr_achievable: bool
    violations: tuple[str, ...]
    passed: bool


def copper_resistivity_ohm_m(
    temp_c: float,
    rho_20_ohm_m: float = 1.7241e-8,
    alpha_per_k: float = 0.00393,
) -> float:
    """Return annealed-copper electrical resistivity in Ohm*m at temp_c."""
    if temp_c <= -200.0:
        raise ValueError("temp_c must be > -200.0 degC.")
    if rho_20_ohm_m <= 0.0 or alpha_per_k < 0.0:
        raise ValueError("rho_20_ohm_m must be > 0 and alpha_per_k >= 0.")
    rho = rho_20_ohm_m * (1.0 + alpha_per_k * (temp_c - 20.0))
    if rho <= 0.0:
        raise ValueError("Computed copper resistivity must be positive.")
    return rho


def _skin_depth_m(frequency_hz: float, resistivity_ohm_m: float) -> float:
    if frequency_hz <= 0.0:
        raise ValueError("frequency_hz must be positive.")
    return math.sqrt(resistivity_ohm_m / (math.pi * frequency_hz * MU_0))


def _dowell_coefficients(xi: float) -> tuple[float, float]:
    """Return Dowell M'(xi) self-inductance and D'(xi) proximity factors."""
    if xi < 0.0:
        raise ValueError("xi must be non-negative.")
    if xi < 1e-3:
        xi4 = xi**4
        return 1.0 + (4.0 / 45.0) * xi4, (1.0 / 3.0) * xi4
    # Clamp sinh/cosh growth at ultra-high frequency where tanh(xi) -> 1
    if xi > 20.0:
        return xi, 2.0 * xi
    denom_m = math.cosh(2.0 * xi) - math.cos(2.0 * xi)
    denom_d = math.cosh(xi) + math.cos(xi)
    m_prime = xi * (math.sinh(2.0 * xi) + math.sin(2.0 * xi)) / denom_m
    d_prime = 2.0 * xi * (math.sinh(xi) - math.sin(xi)) / denom_d
    return m_prime, d_prime


def evaluate_winding_loading(
    i_line_cont_arms: float,
    i_line_peak_arms: float,
    winding_connection: Literal["star_isolated", "star_grounded", "delta"],
    num_phases: Literal[3, 6],
    num_slots: int,
    turns_per_coil: int,
    coils_per_slot_layers: Literal[1, 2],
    parallel_paths: int,
    slot_area_gross_m2: float,
    slot_perimeter_m: float,
    slot_liner_thickness_m: float,
    phase_separator_thickness_m: float,
    wedge_height_m: float,
    slot_width_opening_m: float,
    in_slot_cooling_area_fraction: float,
    insulation_fill_ratio: float,
    airgap_diameter_m: float,
    packing_efficiency_max: float,
    max_cont_current_density_a_m2: float,
    max_peak_current_density_a_m2: float | None = None,
    max_aj_product_a2_m3: float | None = None,
    slot_body_width_m: float | None = None,
    wedge_included_in_gross_area: bool = True,
) -> WindingLoadingAudit:
    """Compute net copper fill, J_cu (cont & peak), A_lin, and A*J thermal loading."""
    if num_phases not in (3, 6):
        raise ValueError("num_phases must be 3 or 6.")
    if num_slots < 3 or turns_per_coil < 1 or parallel_paths < 1:
        raise ValueError("num_slots >= 3, turns_per_coil >= 1, and parallel_paths >= 1 required.")
    if coils_per_slot_layers not in (1, 2):
        raise ValueError("coils_per_slot_layers must be 1 or 2.")
    if i_line_cont_arms <= 0.0 or i_line_peak_arms < i_line_cont_arms:
        raise ValueError("Need 0 < i_line_cont_arms <= i_line_peak_arms.")
    if slot_area_gross_m2 <= 0.0 or slot_perimeter_m <= 0.0 or slot_width_opening_m <= 0.0:
        raise ValueError("Slot geometry dimensions must be positive.")
    if slot_body_width_m is not None and slot_body_width_m <= 0.0:
        raise ValueError("slot_body_width_m must be positive when provided.")
    if not (0.0 <= in_slot_cooling_area_fraction < 1.0):
        raise ValueError("in_slot_cooling_area_fraction must be in [0, 1).")
    if not (0.0 < insulation_fill_ratio <= 1.0) or not (0.0 < packing_efficiency_max <= 1.0):
        raise ValueError("Fill/packing fractions must be in (0, 1].")
    if airgap_diameter_m <= 0.0 or max_cont_current_density_a_m2 <= 0.0:
        raise ValueError("airgap_diameter_m and max_cont_current_density_a_m2 must be positive.")

    conn_scale = 1.0 / math.sqrt(3.0) if winding_connection == "delta" else 1.0
    i_winding_cont = i_line_cont_arms * conn_scale
    i_winding_peak = i_line_peak_arms * conn_scale
    i_cond_cont = i_winding_cont / parallel_paths
    i_cond_peak = i_winding_peak / parallel_paths

    w_body = slot_body_width_m if slot_body_width_m is not None else slot_width_opening_m
    a_liner = slot_perimeter_m * slot_liner_thickness_m
    a_sep = phase_separator_thickness_m * w_body if coils_per_slot_layers == 2 else 0.0
    a_wedge = (wedge_height_m * w_body) if wedge_included_in_gross_area else 0.0
    a_avail = slot_area_gross_m2 - a_liner - a_sep - a_wedge
    if a_avail <= 0.0:
        raise ValueError(
            "Usable slot area is non-positive after subtracting liner, separator, and wedge."
        )

    a_cu_slot = a_avail * (1.0 - in_slot_cooling_area_fraction) * insulation_fill_ratio
    k_cu_net = a_cu_slot / slot_area_gross_m2
    z_slot = turns_per_coil * coils_per_slot_layers
    a_cu_turn = a_cu_slot / z_slot

    j_cu_cont = i_cond_cont / a_cu_turn
    j_cu_peak = i_cond_peak / a_cu_turn
    j_slot_cont = k_cu_net * j_cu_cont

    a_lin_cont = (num_slots * z_slot * i_cond_cont) / (math.pi * airgap_diameter_m)
    aj_product = a_lin_cont * j_cu_cont

    violations: list[str] = []
    if k_cu_net > packing_efficiency_max:
        violations.append(
            f"k_cu_net {k_cu_net:.3f} exceeds packing_efficiency_max {packing_efficiency_max:.3f}."
        )
    if j_cu_cont > max_cont_current_density_a_m2:
        violations.append(
            f"J_cu_cont {j_cu_cont/1e6:.2f} A/mm^2 exceeds limit {max_cont_current_density_a_m2/1e6:.2f} A/mm^2."
        )
    if max_peak_current_density_a_m2 is not None and j_cu_peak > max_peak_current_density_a_m2:
        violations.append(
            f"J_cu_peak {j_cu_peak/1e6:.2f} A/mm^2 exceeds peak limit {max_peak_current_density_a_m2/1e6:.2f} A/mm^2."
        )
    if max_aj_product_a2_m3 is not None and aj_product > max_aj_product_a2_m3:
        violations.append(
            f"A_lin * J_cu {aj_product:.3e} A^2/m^3 exceeds limit {max_aj_product_a2_m3:.3e} A^2/m^3."
        )

    return WindingLoadingAudit(
        k_cu_net=k_cu_net,
        a_cu_slot_m2=a_cu_slot,
        a_cu_turn_m2=a_cu_turn,
        i_winding_cont_arms=i_winding_cont,
        i_winding_peak_arms=i_winding_peak,
        j_cu_cont_a_m2=j_cu_cont,
        j_cu_peak_a_m2=j_cu_peak,
        j_slot_cont_a_m2=j_slot_cont,
        a_lin_cont_a_m=a_lin_cont,
        aj_product_cont_a2_m3=aj_product,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def evaluate_winding_layout(
    num_slots: int,
    pole_pairs: int,
    num_phases: Literal[3, 6],
    coil_span_slots: int,
    parallel_paths: int,
    winding_connection: Literal["star_isolated", "star_grounded", "delta"],
    parallel_paths_max: int | None = None,
    double_layer: bool = True,
) -> WindingLayoutMetrics:
    """Verify slot/pole/phase symmetry, parallel paths, and fundamental k_w1."""
    if num_slots < 3 or pole_pairs < 1 or coil_span_slots < 1 or parallel_paths < 1:
        raise ValueError("Invalid slot, pole_pairs, coil_span_slots, or parallel_paths.")
    if num_phases not in (3, 6):
        raise ValueError("num_phases must be 3 or 6.")

    violations: list[str] = []
    t_sym = math.gcd(num_slots, pole_pairs)
    balanced_phase_slots = False
    if num_phases == 3:
        if (num_slots // t_sym) % 3 != 0:
            violations.append(
                f"Unbalanced 3-phase slot/pole combination Qs={num_slots}, p={pole_pairs}."
            )
        else:
            balanced_phase_slots = True
    else:
        if (num_slots // t_sym) % 12 != 0:
            violations.append(
                f"30-deg asymmetric 6-phase requires (Qs//gcd(Qs,p)) % 12 == 0 (Qs={num_slots}, p={pole_pairs})."
            )
        else:
            balanced_phase_slots = True
        if winding_connection != "star_isolated":
            violations.append("Asymmetric 6-phase windings require winding_connection == 'star_isolated'.")

    if double_layer:
        max_sym_paths = math.gcd(num_slots, 2 * pole_pairs)
    elif num_slots % (2 * num_phases) != 0:
        violations.append(
            f"Single-layer {num_phases}-phase winding requires Qs={num_slots} divisible by 2*m={2*num_phases}."
        )
        max_sym_paths = 1
    else:
        coils_per_phase = num_slots // (2 * num_phases)
        max_sym_paths = math.gcd(t_sym, coils_per_phase)
    if max_sym_paths % parallel_paths != 0:
        violations.append(
            f"parallel_paths={parallel_paths} does not divide symmetric coil-group count {max_sym_paths}."
        )
    if parallel_paths_max is not None and parallel_paths > parallel_paths_max:
        violations.append(
            f"parallel_paths={parallel_paths} exceeds parallel_paths_max={parallel_paths_max}."
        )

    q_spp = num_slots / (2.0 * pole_pairs * num_phases)
    is_fractional = not math.isclose(q_spp, round(q_spp), abs_tol=1e-9)
    tau_p_slots = num_slots / (2.0 * pole_pairs)
    k_p1 = abs(math.sin((math.pi / 2.0) * (coil_span_slots / tau_p_slots)))

    if balanced_phase_slots:
        slots_per_phase_sym = num_slots // (num_phases * t_sym)
        if double_layer:
            q_eff = slots_per_phase_sym // 2 if slots_per_phase_sym % 2 == 0 else slots_per_phase_sym
        elif not is_fractional:
            q_eff = round(q_spp)
        else:
            coils_per_phase_sym = max(1, slots_per_phase_sym // 2)
            q_eff = coils_per_phase_sym // 2 if coils_per_phase_sym % 2 == 0 else coils_per_phase_sym
        q_eff = max(1, q_eff)
        half_belt_rad = math.pi / (2.0 * num_phases)
        k_d1 = math.sin(half_belt_rad) / (q_eff * math.sin(half_belt_rad / q_eff))
        k_w1 = k_p1 * k_d1
    else:
        k_d1 = 0.0
        k_w1 = 0.0

    return WindingLayoutMetrics(
        slots_per_pole_per_phase=q_spp,
        k_p1=k_p1,
        k_d1=k_d1,
        k_w1=k_w1,
        max_symmetric_paths=max_sym_paths,
        is_fractional_slot=is_fractional,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def evaluate_ac_copper_loss(
    conductor_type: Literal["compacted_litz", "hairpin", "stranded"],
    strand_or_bar_height_m: float,
    slot_width_m: float,
    frequency_hz: float,
    temp_c: float,
    n_layers_radial: int = 1,
    n_strands_total_in_slot: int = 1,
    conductor_width_fill_eta: float = 0.85,
    end_winding_to_slot_length_ratio: float = 0.4,
    f_sw_hz: float | None = None,
    i_ripple_to_fund_ratio: float = 0.0,
    double_layer_phase_shift_deg: float = 0.0,
    b_fringing_slot_opening_pk_t: float = 0.0,
    conductor_width_m: float | None = None,
    j_cu_rms_a_m2: float = 1.0e7,
) -> AcCopperLossResult:
    """Evaluate Dowell per-layer hairpin or Sullivan Litz/stranded AC copper factor."""
    if strand_or_bar_height_m <= 0.0 or slot_width_m <= 0.0 or j_cu_rms_a_m2 <= 0.0:
        raise ValueError("strand_or_bar_height_m, slot_width_m, and j_cu_rms_a_m2 must be positive.")
    if conductor_width_m is not None and conductor_width_m <= 0.0:
        raise ValueError("conductor_width_m must be positive when provided.")
    if n_layers_radial < 1 or n_strands_total_in_slot < 1:
        raise ValueError("n_layers_radial and n_strands_total_in_slot must be >= 1.")
    if not (0.0 < conductor_width_fill_eta <= 1.0):
        raise ValueError("conductor_width_fill_eta must be in (0, 1].")
    if (
        end_winding_to_slot_length_ratio < 0.0
        or i_ripple_to_fund_ratio < 0.0
        or b_fringing_slot_opening_pk_t < 0.0
    ):
        raise ValueError("Lengths, ripple ratio, and fringing flux must be >= 0.")

    rho_cu = copper_resistivity_ohm_m(temp_c)
    delta_fund = _skin_depth_m(frequency_hz, rho_cu)
    theta = math.radians(double_layer_phase_shift_deg)
    cos_t = math.cos(theta)
    i_top_layer = complex(cos_t, math.sin(theta))
    litz_prox_scale = (5.0 + 3.0 * cos_t) / 8.0

    def _slot_factors(freq_hz: float) -> tuple[tuple[float, ...], float]:
        if conductor_type == "hairpin":
            xi = strand_or_bar_height_m * math.sqrt(
                math.pi * freq_hz * MU_0 * conductor_width_fill_eta / rho_cu
            )
            m_p, d_p = _dowell_coefficients(xi)
            n_bot = n_layers_radial // 2
            layers_list: list[float] = []
            h_below = 0.0j
            for m in range(1, n_layers_radial + 1):
                i_m = (1.0 + 0.0j) if (n_layers_radial == 1 or m <= n_bot) else i_top_layer
                p_m = (abs(h_below) ** 2) + (h_below * i_m.conjugate()).real
                layers_list.append(m_p + p_m * d_p)
                h_below += i_m
            layers = tuple(layers_list)
            avg = sum(layers) / len(layers)
            return layers, avg
        # Sullivan/Ferreira cylindrical strand skin + proximity model with high-u rational asymptote
        delta = _skin_depth_m(freq_hz, rho_cu)
        u = strand_or_bar_height_m / delta
        u3 = u**3
        u4 = u**4
        # Exact low-u limit (u^4/768) and high-u slope (u/4)
        skin_term = (u4 / 768.0) / (1.0 + u3 / 192.0)
        geom_fill = (n_strands_total_in_slot * strand_or_bar_height_m) / slot_width_m
        # Exact low-u Sullivan slot average (pi^2/192 * u^4 * G^2) and high-u limit (pi^2/6 * u * G^2)
        prox_term = (math.pi**2) * ((u4 / 192.0) / (1.0 + u3 / 32.0)) * (geom_fill**2) * litz_prox_scale
        k_slot = 1.0 + skin_term + prox_term
        return (k_slot,), k_slot

    k_layers_fund, k_slot_avg = _slot_factors(frequency_hz)
    k_top = k_layers_fund[-1]
    if conductor_type == "hairpin":
        m_p_ew_fund, _ = _dowell_coefficients(strand_or_bar_height_m / delta_fund)
    else:
        m_p_ew_fund = 1.0
    k_total_fund = (k_slot_avg + end_winding_to_slot_length_ratio * m_p_ew_fund) / (
        1.0 + end_winding_to_slot_length_ratio
    )

    k_pwm_slot: float | None = None
    pwm_loss_frac = 0.0
    if f_sw_hz is not None:
        if f_sw_hz <= 0.0:
            raise ValueError("f_sw_hz must be positive when provided.")
        _, k_pwm_1 = _slot_factors(f_sw_hz)
        _, k_pwm_2 = _slot_factors(2.0 * f_sw_hz)
        k_pwm_slot = 0.7 * k_pwm_1 + 0.3 * k_pwm_2
        if conductor_type == "hairpin":
            m_ew_1, _ = _dowell_coefficients(strand_or_bar_height_m / _skin_depth_m(f_sw_hz, rho_cu))
            m_ew_2, _ = _dowell_coefficients(strand_or_bar_height_m / _skin_depth_m(2.0 * f_sw_hz, rho_cu))
            m_p_ew_pwm = 0.7 * m_ew_1 + 0.3 * m_ew_2
        else:
            m_p_ew_pwm = 1.0
        k_pwm_total = (k_pwm_slot + end_winding_to_slot_length_ratio * m_p_ew_pwm) / (
            1.0 + end_winding_to_slot_length_ratio
        )
        pwm_loss_frac = k_pwm_total * (i_ripple_to_fund_ratio**2)

    p_fringe_ratio = 0.0
    p_fringe_v = 0.0
    if b_fringing_slot_opening_pk_t > 0.0:
        # Radial magnet-fringing flux across slot opening induces eddy currents over tangential width w_b
        omega_f = 2.0 * math.pi * frequency_hz
        if conductor_type == "hairpin":
            w_eff = conductor_width_m if conductor_width_m is not None else (slot_width_m * conductor_width_fill_eta)
            p_fringe_v = ((omega_f * b_fringing_slot_opening_pk_t * w_eff) ** 2) / (24.0 * rho_cu)
        else:
            p_fringe_v = ((omega_f * b_fringing_slot_opening_pk_t * strand_or_bar_height_m) ** 2) / (
                32.0 * rho_cu
            )
        p_dc_ref_v = rho_cu * (j_cu_rms_a_m2**2)
        p_fringe_ratio = p_fringe_v / p_dc_ref_v

    untransposed_circ = (
        conductor_type == "stranded"
        and n_strands_total_in_slot > 1
        and (
            strand_or_bar_height_m > 0.25 * delta_fund
            or strand_or_bar_height_m * math.sqrt(n_strands_total_in_slot) > 0.5 * delta_fund
        )
    )
    requires_fea = (
        (strand_or_bar_height_m > delta_fund)
        or (conductor_type == "stranded" and n_strands_total_in_slot > 1 and frequency_hz > 400.0)
        or untransposed_circ
        or (b_fringing_slot_opening_pk_t > 0.15)
    )

    return AcCopperLossResult(
        conductor_type=conductor_type,
        rho_cu_ohm_m=rho_cu,
        skin_depth_fund_m=delta_fund,
        k_ac_per_layer=k_layers_fund,
        k_ac_slot_avg=k_slot_avg,
        k_ac_top_layer=k_top,
        k_ac_total_fund=k_total_fund,
        k_ac_pwm_slot_avg=k_pwm_slot,
        pwm_loss_fraction_of_dc=pwm_loss_frac,
        requires_2d_fea_eddy_check=requires_fea,
        p_fringing_ratio_of_dc=p_fringe_ratio,
        p_fringing_w_m3=p_fringe_v,
        untransposed_circulating_risk=untransposed_circ,
    )


def _air_density_ratio_paschen(altitude_m: float, temp_c: float) -> tuple[float, float]:
    """Return (p_rel_pressure, delta_air_density_ratio) using ISA troposphere + ideal gas."""
    if altitude_m < 0.0:
        raise ValueError("operating_altitude_m must be >= 0.")
    if temp_c <= -200.0:
        raise ValueError("operating_temp_c must be > -200.0 degC.")
    p_rel = max(0.05, (1.0 - 2.25577e-5 * altitude_m) ** 5.25588)
    delta_air = p_rel * (293.15 / (temp_c + 273.15))
    return p_rel, delta_air


def evaluate_insulation_pdiv(
    v_dc_bus_max_v: float,
    pdiv_min_v_pk: float,
    max_voltage_overshoot_factor: float = 1.6,
    first_turn_surge_fraction: float = 0.70,
    pdiv_enhancement_factor: float = 1.25,
    insulation_pdiv_rated_v_pk: float | None = None,
    operating_altitude_m: float = 0.0,
    operating_temp_c: float = 20.0,
    turn_to_turn_pdiv_rated_v_pk: float | None = None,
    is_oil_immersed: bool = False,
    cable_length_m: float | None = None,
    dv_dt_rise_time_s: float | None = None,
    cable_prop_velocity_m_s: float = 1.6e8,
    insulation_temp_derating_factor: float = 1.0,
    oil_has_entrained_gas: bool = False,
    apply_temp_dielectric_derating: bool = False,
) -> InsulationPdivAudit:
    """Screen IEC 60034-18-41 SiC surge + Paschen/oil + cable reflection PDIV requirement."""
    if v_dc_bus_max_v <= 0.0 or pdiv_min_v_pk <= 0.0:
        raise ValueError("v_dc_bus_max_v and pdiv_min_v_pk must be positive.")
    if (
        max_voltage_overshoot_factor < 1.0
        or pdiv_enhancement_factor < 1.0
        or insulation_temp_derating_factor < 1.0
    ):
        raise ValueError("Overshoot, enhancement, and temp derating factors must be >= 1.0.")
    if not (0.0 < first_turn_surge_fraction <= 1.0):
        raise ValueError("first_turn_surge_fraction must be in (0, 1].")

    if is_oil_immersed and not oil_has_entrained_gas:
        k_paschen = 1.0
    else:
        _, delta_air = _air_density_ratio_paschen(operating_altitude_m, operating_temp_c)
        k_paschen = max(1.0, delta_air ** (-0.65))

    temp_derate = insulation_temp_derating_factor
    if apply_temp_dielectric_derating:
        # Oil-immersed uses full thermal PDIV slope (~0.12%/K); air/gas systems already include ideal-gas
        # Paschen thermal density inside k_paschen, so add only polymer-enamel solid dielectric derating (~0.05%/K).
        slope = 0.0012 if (is_oil_immersed and not oil_has_entrained_gas) else 0.0005
        temp_derate = max(temp_derate, 1.0 + slope * max(0.0, operating_temp_c - 20.0))

    eff_overshoot = max_voltage_overshoot_factor
    if cable_length_m is not None and dv_dt_rise_time_s is not None:
        if cable_length_m < 0.0 or dv_dt_rise_time_s <= 0.0 or cable_prop_velocity_m_s <= 0.0:
            raise ValueError("Invalid cable reflection parameters.")
        k_refl = min(2.0, 1.0 + min(1.0, (2.0 * cable_length_m) / (cable_prop_velocity_m_s * dv_dt_rise_time_s)))
        eff_overshoot = max(eff_overshoot, k_refl)

    v_surge = eff_overshoot * v_dc_bus_max_v
    v_req = pdiv_enhancement_factor * k_paschen * temp_derate * v_surge
    v_turn = first_turn_surge_fraction * v_surge
    v_turn_req = pdiv_enhancement_factor * k_paschen * temp_derate * v_turn
    margin = pdiv_min_v_pk - v_req

    violations: list[str] = []
    if pdiv_min_v_pk < v_req:
        violations.append(
            f"pdiv_min_v_pk {pdiv_min_v_pk:.1f} V_pk < required IEC surge PDIV {v_req:.1f} V_pk."
        )
    if insulation_pdiv_rated_v_pk is not None:
        target = max(pdiv_min_v_pk, v_req)
        if insulation_pdiv_rated_v_pk < target:
            violations.append(
                f"insulation_pdiv_rated_v_pk {insulation_pdiv_rated_v_pk:.1f} V_pk < target {target:.1f} V_pk."
            )
    if turn_to_turn_pdiv_rated_v_pk is not None and turn_to_turn_pdiv_rated_v_pk < v_turn_req:
        violations.append(
            f"turn_to_turn_pdiv_rated_v_pk {turn_to_turn_pdiv_rated_v_pk:.1f} V_pk < required {v_turn_req:.1f} V_pk."
        )

    return InsulationPdivAudit(
        v_terminal_surge_v_pk=v_surge,
        v_pdiv_required_v_pk=v_req,
        v_turn_to_turn_v_pk=v_turn,
        pdiv_margin_v_pk=margin,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def adiabatic_copper_temp_rise_k(
    j_cu_rms_a_m2: float,
    duration_s: float,
    initial_temp_c: float,
    max_allowable_temp_c: float | None = None,
    rho_20_ohm_m: float = 1.7241e-8,
    alpha_per_k: float = 0.00393,
    density_kg_m3: float = 8960.0,
    specific_heat_j_kg_k: float = 385.0,
) -> tuple[float, float, bool]:
    """Compute exact adiabatic conductor temperature rise accounting for rho_Cu(T)."""
    if j_cu_rms_a_m2 < 0.0 or duration_s < 0.0:
        raise ValueError("j_cu_rms_a_m2 and duration_s must be non-negative.")
    if initial_temp_c <= -200.0:
        raise ValueError("initial_temp_c must be > -200.0 degC.")

    k_exp = (rho_20_ohm_m * alpha_per_k * (j_cu_rms_a_m2**2)) / (
        density_kg_m3 * specific_heat_j_kg_k
    )
    if alpha_per_k == 0.0:
        delta_t = (rho_20_ohm_m * (j_cu_rms_a_m2**2) * duration_s) / (
            density_kg_m3 * specific_heat_j_kg_k
        )
    else:
        delta_t = ((1.0 / alpha_per_k) + initial_temp_c - 20.0) * math.expm1(k_exp * duration_s)
    t_final = initial_temp_c + delta_t
    passes = True if max_allowable_temp_c is None else (t_final <= max_allowable_temp_c)
    return delta_t, t_final, passes


def evaluate_inverter_electrical_fit(
    p_mech_w: float,
    efficiency_est: float,
    v_dc_bus_min_v: float,
    inverter_modulation_index_max: float,
    i_phase_limit_arms: float,
    num_phases: Literal[3, 6],
    power_factor: float,
    f_switching_pwm_hz: float,
    f_elec_max_hz: float,
    min_pwm_to_fund_ratio: float,
    min_power_factor_rated: float | None = None,
    mode: Literal["drive", "regen"] = "drive",
    v_dc_bus_max_v: float | None = None,
) -> InverterElectricalAudit:
    """Check SVPWM phase current demand at cos(phi), PWM ratio, and EDM risk."""
    if p_mech_w <= 0.0 or not (0.0 < efficiency_est <= 1.0):
        raise ValueError("p_mech_w must be > 0 and efficiency_est in (0, 1].")
    if v_dc_bus_min_v <= 0.0 or not (0.0 < inverter_modulation_index_max <= 1.103):
        raise ValueError("Invalid v_dc_bus_min_v or inverter_modulation_index_max.")
    if v_dc_bus_max_v is not None and v_dc_bus_max_v <= 0.0:
        raise ValueError("v_dc_bus_max_v must be positive when provided.")
    if mode not in ("drive", "regen"):
        raise ValueError(f"mode must be 'drive' or 'regen', got {mode!r}.")
    if i_phase_limit_arms <= 0.0 or not (0.0 < power_factor <= 1.0):
        raise ValueError("i_phase_limit_arms must be > 0 and power_factor in (0, 1].")
    if num_phases not in (3, 6):
        raise ValueError("num_phases must be 3 or 6.")
    if f_switching_pwm_hz <= 0.0 or f_elec_max_hz <= 0.0 or min_pwm_to_fund_ratio <= 0.0:
        raise ValueError("Switching and fundamental frequencies must be positive.")

    v_ll_rms_max = inverter_modulation_index_max * v_dc_bus_min_v / math.sqrt(2.0)
    p_elec_w = p_mech_w / efficiency_est if mode == "drive" else p_mech_w * efficiency_est
    s_apparent_va = p_elec_w / power_factor
    n_sets = num_phases // 3
    i_line_req = (p_elec_w / n_sets) / (math.sqrt(3.0) * v_ll_rms_max * power_factor)
    pwm_ratio = f_switching_pwm_hz / f_elec_max_hz
    v_edm = v_dc_bus_max_v if v_dc_bus_max_v is not None else v_dc_bus_min_v
    edm_required = v_edm >= 400.0 and f_switching_pwm_hz >= 10000.0

    violations: list[str] = []
    if i_line_req > i_phase_limit_arms:
        violations.append(
            f"Required current {i_line_req:.1f} A_rms > i_phase_limit_arms {i_phase_limit_arms:.1f} A_rms."
        )
    if pwm_ratio < min_pwm_to_fund_ratio:
        violations.append(
            f"f_sw/f_e_max={pwm_ratio:.2f} < min_pwm_to_fund_ratio {min_pwm_to_fund_ratio:.2f}."
        )
    if min_power_factor_rated is not None and power_factor < min_power_factor_rated:
        violations.append(
            f"power_factor {power_factor:.3f} < min_power_factor_rated {min_power_factor_rated:.3f}."
        )

    return InverterElectricalAudit(
        v_ll_rms_max_v=v_ll_rms_max,
        p_elec_w=p_elec_w,
        s_apparent_va=s_apparent_va,
        i_line_req_arms=i_line_req,
        pwm_to_fund_ratio=pwm_ratio,
        bearing_edm_mitigation_required=edm_required,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def estimate_end_winding_rl(
    num_slots: int,
    pole_pairs: int,
    num_phases: Literal[3, 6],
    coil_span_slots: int,
    turns_per_coil: int,
    coils_per_slot_layers: Literal[1, 2],
    parallel_paths: int,
    airgap_diameter_m: float,
    slot_height_m: float,
    stack_length_m: float,
    end_winding_overhang_m: float,
    a_cu_turn_m2: float,
    temp_c: float,
    winding_type: Literal["distributed", "fractional_slot_concentrated"] = "distributed",
    end_winding_permeance_lambda: float | None = None,
    flux_direction: Literal["radial_inner_rotor", "radial_outer_rotor"] = "radial_inner_rotor",
) -> EndWindingRLResult:
    """Estimate 3D end-winding mean turn length, R_ew (Ohm), and leakage L_ew (H) per phase."""
    if num_slots < 3 or pole_pairs < 1 or num_phases not in (3, 6):
        raise ValueError("Invalid num_slots, pole_pairs, or num_phases.")
    if coil_span_slots < 1 or turns_per_coil < 1 or parallel_paths < 1:
        raise ValueError("coil_span_slots, turns_per_coil, and parallel_paths must be >= 1.")
    if coils_per_slot_layers not in (1, 2):
        raise ValueError("coils_per_slot_layers must be 1 or 2.")
    if airgap_diameter_m <= 0.0 or slot_height_m <= 0.0 or stack_length_m <= 0.0 or a_cu_turn_m2 <= 0.0:
        raise ValueError("Geometric dimensions and a_cu_turn_m2 must be positive.")
    if end_winding_overhang_m < 0.0:
        raise ValueError("end_winding_overhang_m must be >= 0.")

    if flux_direction == "radial_inner_rotor":
        d_wdg = airgap_diameter_m + slot_height_m
    elif flux_direction == "radial_outer_rotor":
        d_wdg = max(1e-4, airgap_diameter_m - slot_height_m)
    else:
        raise ValueError(f"Unsupported flux_direction: {flux_direction!r}")

    tau_c = math.pi * d_wdg * (coil_span_slots / num_slots)
    if winding_type == "distributed":
        l_ew_side = math.hypot(tau_c, 2.0 * end_winding_overhang_m)
        lam_ew = 0.35 if end_winding_permeance_lambda is None else end_winding_permeance_lambda
        q_bundle = max(1.0, num_slots / (2.0 * pole_pairs * num_phases))
    else:
        l_ew_side = max(0.5 * math.pi * tau_c, 2.0 * end_winding_overhang_m)
        lam_ew = 0.25 if end_winding_permeance_lambda is None else end_winding_permeance_lambda
        q_bundle = 1.0

    l_ew_turn = 2.0 * l_ew_side
    n_coils_ph = (num_slots * coils_per_slot_layers) / (2.0 * num_phases)
    n_series_turns = (n_coils_ph / parallel_paths) * turns_per_coil

    rho_cu = copper_resistivity_ohm_m(temp_c)
    r_ew = rho_cu * (n_series_turns * l_ew_turn) / (parallel_paths * a_cu_turn_m2)
    l_ew = (n_coils_ph * q_bundle / (parallel_paths**2)) * MU_0 * (turns_per_coil**2) * lam_ew * l_ew_turn
    ratio = l_ew_turn / (2.0 * stack_length_m)

    return EndWindingRLResult(
        l_ew_per_turn_m=l_ew_turn,
        r_ew_phase_ohm=r_ew,
        l_ew_phase_h=l_ew,
        ew_to_slot_length_ratio=ratio,
    )


def estimate_pwm_and_dclink_ripple(
    v_dc_v: float,
    m_i_svpwm: float,
    f_switching_pwm_hz: float,
    l_diff_h: float,
    i_fund_rms_a: float,
    power_factor: float,
    num_phases: Literal[3, 6] = 3,
    interleaved_pwm: bool = True,
) -> PwmRippleResult:
    """Estimate peak-to-peak SVPWM phase current ripple and Kolar-Round DC-link capacitor RMS."""
    if v_dc_v <= 0.0 or not (0.0 < m_i_svpwm <= 1.103):
        raise ValueError("Invalid v_dc_v or m_i_svpwm.")
    if f_switching_pwm_hz <= 0.0 or l_diff_h <= 0.0 or i_fund_rms_a <= 0.0:
        raise ValueError("f_switching_pwm_hz, l_diff_h, and i_fund_rms_a must be positive.")
    if not (0.0 < power_factor <= 1.0) or num_phases not in (3, 6):
        raise ValueError("Invalid power_factor or num_phases.")

    sv_shape = max(0.25, (2.0 / math.sqrt(3.0)) * m_i_svpwm * (1.0 - m_i_svpwm / math.sqrt(3.0)))
    delta_i_pp = (v_dc_v / (4.0 * f_switching_pwm_hz * l_diff_h)) * sv_shape
    i_rip_rms = delta_i_pp / (2.0 * math.sqrt(3.0))
    ratio = i_rip_rms / i_fund_rms_a

    # Kolar-Round analytical DC-link capacitor RMS current for 3-phase SVPWM:
    # I_cap_rms = I_fund_rms * sqrt(2*M * [sqrt(3)/(4*pi) + cos^2(phi)*(sqrt(3)/pi - 9/16*M)])
    m_kolar = min(1.1547, (2.0 / math.sqrt(3.0)) * m_i_svpwm)
    radicand = max(
        0.0,
        2.0
        * m_kolar
        * (
            math.sqrt(3.0) / (4.0 * math.pi)
            + (power_factor**2) * (math.sqrt(3.0) / math.pi - (9.0 / 16.0) * m_kolar)
        ),
    )
    i_cap_3ph = i_fund_rms_a * math.sqrt(radicand)
    if num_phases == 6:
        i_cap_total = i_cap_3ph * (1.10 if interleaved_pwm else 2.0)
    else:
        i_cap_total = i_cap_3ph

    return PwmRippleResult(
        delta_i_pp_max_a=delta_i_pp,
        i_ripple_rms_a=i_rip_rms,
        i_ripple_to_fund_ratio=ratio,
        i_dclink_cap_rms_a=i_cap_total,
    )


def evaluate_winding_harmonics_and_transposition(
    num_slots: int,
    pole_pairs: int,
    num_phases: Literal[3, 6],
    coil_span_slots: int,
    parallel_paths: int,
    conductor_type: Literal["compacted_litz", "hairpin", "stranded"],
    n_layers_radial: int = 2,
    max_harmonic_order: int | None = None,
    max_diff_leakage_sigma: float = 0.08,
    winding_connection: Literal["star_isolated", "star_grounded", "delta"] = "star_isolated",
) -> WindingHarmonicAudit:
    """Compute multi-phase star-of-slots MMF k_w(nu), sub-harmonics, and hairpin transposition."""
    if num_slots < 3 or pole_pairs < 1 or coil_span_slots < 1 or parallel_paths < 1:
        raise ValueError("Invalid slot/pole/span/parallel_paths.")
    max_ord = max(25, 2 * num_slots + pole_pairs) if max_harmonic_order is None else max_harmonic_order
    if num_phases not in (3, 6) or n_layers_radial < 1 or max_ord < pole_pairs:
        raise ValueError("Invalid num_phases, n_layers_radial, or max_harmonic_order.")

    belt_half = math.pi / (2.0 * num_phases)
    eps = 1e-9
    if num_phases == 3:
        phase_shifts = (0.0, 2.0 * math.pi / 3.0, 4.0 * math.pi / 3.0)
    else:
        phase_shifts = (
            0.0,
            2.0 * math.pi / 3.0,
            4.0 * math.pi / 3.0,
            math.pi / 6.0,
            5.0 * math.pi / 6.0,
            3.0 * math.pi / 2.0,
        )

    phase_slots: list[tuple[list[int], list[int]]] = []
    for phi_k in phase_shifts:
        pos_k: list[int] = []
        neg_k: list[int] = []
        for s in range(num_slots):
            alpha = ((2.0 * math.pi * pole_pairs * s / num_slots - phi_k) + math.pi) % (2.0 * math.pi) - math.pi
            if (-belt_half + eps) <= alpha < (belt_half + eps):
                pos_k.append(s)
            alpha_neg = ((2.0 * math.pi * pole_pairs * s / num_slots - phi_k)) % (2.0 * math.pi) - math.pi
            if (-belt_half + eps) <= alpha_neg < (belt_half + eps):
                neg_k.append(s)
        phase_slots.append((pos_k, neg_k))

    slot_counts = [len(pos_k) + len(neg_k) for pos_k, neg_k in phase_slots]
    sym_divisor = 3 if num_phases == 3 else 12
    is_balanced = (
        len(set(slot_counts)) == 1
        and slot_counts[0] > 0
        and ((num_slots // math.gcd(num_slots, pole_pairs)) % sym_divisor == 0)
    )
    n_nom = max(1.0, sum(slot_counts) / num_phases)
    k_w_map: dict[int, float] = {}
    if min(slot_counts) == 0:
        for nu in range(1, max_ord + 1):
            k_w_map[nu] = 0.0
    else:
        for nu in range(1, max_ord + 1):
            k_p = abs(math.sin(nu * math.pi * coil_span_slots / num_slots))
            f_plus = 0.0j
            f_minus = 0.0j
            for phi_k, (pos_k, neg_k) in zip(phase_shifts, phase_slots):
                phasor_k = sum(
                    complex(math.cos(nu * 2.0 * math.pi * s / num_slots), math.sin(nu * 2.0 * math.pi * s / num_slots))
                    for s in pos_k
                ) - sum(
                    complex(math.cos(nu * 2.0 * math.pi * s / num_slots), math.sin(nu * 2.0 * math.pi * s / num_slots))
                    for s in neg_k
                )
                w_k = k_p * (phasor_k / n_nom)
                f_plus += w_k * complex(math.cos(phi_k), -math.sin(phi_k))
                f_minus += w_k * complex(math.cos(phi_k), math.sin(phi_k))
            k_w_mmf = math.hypot(abs(f_plus) / num_phases, abs(f_minus) / num_phases)
            if winding_connection == "star_grounded" and (nu % (3 * pole_pairs) == 0):
                # Allow single-phase triplen leakage visibility only if neutral is grounded
                pos_a, neg_a = phase_slots[0]
                phasor_a = sum(
                    complex(math.cos(nu * 2.0 * math.pi * s / num_slots), math.sin(nu * 2.0 * math.pi * s / num_slots))
                    for s in pos_a
                ) - sum(
                    complex(math.cos(nu * 2.0 * math.pi * s / num_slots), math.sin(nu * 2.0 * math.pi * s / num_slots))
                    for s in neg_a
                )
                k_w_mmf = max(k_w_mmf, abs(phasor_a / max(1, slot_counts[0])) * k_p)
            k_w_map[nu] = k_w_mmf

    k_w1 = k_w_map.get(pole_pairs, 0.0)
    subharmonics = tuple(
        nu for nu in range(1, pole_pairs) if k_w_map[nu] > 0.05
    )

    if k_w1 > 1e-6:
        sigma_diff = sum(
            ((pole_pairs * k_w_map[nu]) / (nu * k_w1)) ** 2
            for nu in range(1, max_ord + 1)
            if nu != pole_pairs
        )
    else:
        sigma_diff = float("inf")

    violations: list[str] = []
    if not is_balanced:
        violations.append(
            f"Unbalanced {num_phases}-phase winding slot distribution for Qs={num_slots}, p={pole_pairs} (slot counts per phase={slot_counts})."
        )
    if subharmonics:
        violations.append(f"Significant MMF sub-harmonic orders detected (< p={pole_pairs}): {subharmonics}.")
    if sigma_diff > max_diff_leakage_sigma:
        violations.append(
            f"Differential harmonic leakage sigma={sigma_diff:.4f} > limit {max_diff_leakage_sigma:.4f}."
        )

    transposition_ok = True
    if conductor_type == "hairpin":
        slots_per_phase = num_slots // num_phases
        if n_layers_radial < 2 or n_layers_radial % 2 != 0:
            transposition_ok = False
            violations.append("Hairpin windings require even n_layers_radial >= 2 for transposition.")
        if (num_slots % num_phases != 0) or (slots_per_phase % parallel_paths != 0) or ((2 * pole_pairs) % parallel_paths != 0):
            transposition_ok = False
            violations.append(
                f"Hairpin parallel_paths={parallel_paths} cannot transpose symmetrically across Qs={num_slots}, 2p={2*pole_pairs}."
            )

    return WindingHarmonicAudit(
        k_w_fundamental=k_w1,
        k_w_by_order=k_w_map,
        subharmonic_orders=subharmonics,
        differential_leakage_sigma=sigma_diff,
        hairpin_transposition_valid=transposition_ok,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def evaluate_hv_creepage_clearance(
    v_dc_bus_max_v: float,
    v_working_rms_v: float,
    actual_clearance_m: float,
    actual_creepage_m: float,
    operating_altitude_m: float = 0.0,
    pollution_degree: Literal[1, 2, 3] = 2,
    material_group: Literal["I", "II", "IIIa"] = "I",
) -> HvCreepageClearanceAudit:
    """Audit IEC 60664-1 / ISO 6469 HV clearance (altitude-derated) and creepage."""
    if v_dc_bus_max_v <= 0.0 or v_working_rms_v <= 0.0:
        raise ValueError("v_dc_bus_max_v and v_working_rms_v must be positive.")
    if actual_clearance_m < 0.0 or actual_creepage_m < 0.0:
        raise ValueError("Clearance and creepage must be non-negative.")
    if pollution_degree not in (1, 2, 3) or material_group not in ("I", "II", "IIIa"):
        raise ValueError("Invalid pollution_degree or material_group.")

    p_rel, _ = _air_density_ratio_paschen(operating_altitude_m, 20.0)
    # IEC 60664-1 altitude multiplier applies above 2000 m
    k_alt = (0.788 / p_rel) if operating_altitude_m > 2000.0 else 1.0

    # Impulse withstand ~ 2.5 * V_dc_max (or min 1500 V) -> continuous baseline sea-level clearance (mm)
    v_imp = max(1500.0, 2.5 * v_dc_bus_max_v)
    base_clearance_mm = 0.5 + 0.0011 * v_imp if v_imp <= 4000.0 else 4.9 + 0.0008 * (v_imp - 4000.0)
    min_clearance = (base_clearance_mm / 1000.0) * k_alt

    # IEC 60664-1 basic creepage scaling by CTI material group & pollution degree
    group_factor = {"I": 1.0, "II": 1.4, "IIIa": 2.0}[material_group]
    pd_factor = {1: 0.4, 2: 1.0, 3: 2.0}[pollution_degree]
    min_creepage = max(min_clearance, (v_working_rms_v / 1000.0) * 0.005 * group_factor * pd_factor)

    violations: list[str] = []
    if actual_clearance_m < min_clearance:
        violations.append(
            f"Clearance {actual_clearance_m*1e3:.2f} mm < IEC min {min_clearance*1e3:.2f} mm."
        )
    if actual_creepage_m < min_creepage:
        violations.append(
            f"Creepage {actual_creepage_m*1e3:.2f} mm < IEC min {min_creepage*1e3:.2f} mm."
        )

    return HvCreepageClearanceAudit(
        min_clearance_m=min_clearance,
        min_creepage_m=min_creepage,
        altitude_correction_factor=k_alt,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def evaluate_inverter_loss_and_soa(
    i_phase_rms_a: float,
    v_dc_v: float,
    f_switching_pwm_hz: float,
    num_phases: Literal[3, 6],
    r_ds_on_ref_ohm: float,
    e_sw_total_j_at_ref: float,
    v_ref_v: float,
    i_ref_a: float,
    t_junction_c: float = 125.0,
    t_ref_c: float = 25.0,
    alpha_rds_per_k: float = 0.0045,
    dead_time_s: float = 4.0e-7,
    v_dc_bus_min_v: float | None = None,
    m_i_max: float = 0.95,
    i_sc_pk_a: float | None = None,
    i_switch_soa_pk_a: float | None = None,
    i_ch_arms: float | None = None,
    i_phase_cont_arms: float | None = None,
    fault_i2t_a2_s: float | None = None,
    switch_i2t_limit_a2_s: float | None = None,
    v_ce0_or_vf_v: float = 0.0,
    v_sd_body_diode_v: float = 0.0,
    mode: Literal["drive", "regen"] = "drive",
    r_th_jc_per_switch_k_w: float | None = None,
    t_coolant_inv_c: float = 65.0,
    t_j_max_c: float = 175.0,
    r_th_cf_per_switch_k_w: float = 0.0,
) -> InverterLossSoaAudit:
    """Compute Tj-scaled SiC/IGBT losses, dead-time drop/boost, sustained-ASC Tj, and SOA.

    Note: when ``r_th_cf_per_switch_k_w == 0.0``, ``r_th_jc_per_switch_k_w`` is treated as
    the total junction-to-coolant thermal resistance ``R_th,jf`` per switch.
    """
    if i_phase_rms_a < 0.0 or v_dc_v <= 0.0 or f_switching_pwm_hz <= 0.0 or num_phases not in (3, 6):
        raise ValueError("Invalid inverter operating parameters.")
    if r_ds_on_ref_ohm <= 0.0 or e_sw_total_j_at_ref < 0.0 or v_ref_v <= 0.0 or i_ref_a <= 0.0:
        raise ValueError("Invalid switch loss reference parameters.")
    if mode not in ("drive", "regen"):
        raise ValueError(f"Unsupported mode: {mode!r}")
    if r_th_cf_per_switch_k_w < 0.0:
        raise ValueError("r_th_cf_per_switch_k_w must be >= 0.")

    r_ds_tj = r_ds_on_ref_ohm * max(0.5, 1.0 + alpha_rds_per_k * (t_junction_c - t_ref_c))
    i_avg_half = (math.sqrt(2.0) / math.pi) * i_phase_rms_a
    p_cond = num_phases * ((i_phase_rms_a**2) * r_ds_tj + 2.0 * v_ce0_or_vf_v * i_avg_half)
    p_sw = num_phases * f_switching_pwm_hz * e_sw_total_j_at_ref * (v_dc_v / v_ref_v) * (2.0 * i_avg_half / i_ref_a)
    # Two dead-time intervals per PWM cycle carry full-wave |i| mean (2 * i_avg_half)
    p_dead_diode = 2.0 * num_phases * f_switching_pwm_hz * dead_time_s * v_sd_body_diode_v * (2.0 * i_avg_half)
    p_tot = p_cond + p_sw + p_dead_diode

    # Dead-time fundamental line-to-line peak distortion evaluated at min bus when provided
    v_dc_dt = v_dc_bus_min_v if v_dc_bus_min_v is not None else v_dc_v
    dv_dt_ll_pk = (4.0 / math.pi) * math.sqrt(3.0) * f_switching_pwm_hz * dead_time_s * v_dc_dt
    v_avail: float | None = None
    if v_dc_bus_min_v is not None:
        v_ir_drop = math.sqrt(3.0) * (math.sqrt(2.0) * i_phase_rms_a * r_ds_tj + v_ce0_or_vf_v)
        if mode == "drive":
            v_avail = max(0.0, m_i_max * v_dc_bus_min_v - dv_dt_ll_pk - v_ir_drop)
        else:
            v_avail = m_i_max * v_dc_bus_min_v + dv_dt_ll_pk + v_ir_drop

    violations: list[str] = []
    if i_sc_pk_a is not None and i_switch_soa_pk_a is not None and i_sc_pk_a > i_switch_soa_pk_a:
        violations.append(
            f"Peak SC current {i_sc_pk_a:.1f} A_pk > SiC switch SOA {i_switch_soa_pk_a:.1f} A_pk."
        )
    if fault_i2t_a2_s is not None and switch_i2t_limit_a2_s is not None and fault_i2t_a2_s > switch_i2t_limit_a2_s:
        violations.append(
            f"Fault I^2*t {fault_i2t_a2_s:.1f} A^2*s > switch limit {switch_i2t_limit_a2_s:.1f} A^2*s."
        )
    sustained_asc = False
    if i_ch_arms is not None and i_phase_cont_arms is not None and i_ch_arms > i_phase_cont_arms:
        sustained_asc = True
        violations.append(
            f"Steady ASC I_ch={i_ch_arms:.1f} A_rms > i_phase_cont_arms={i_phase_cont_arms:.1f} A_rms."
        )
    if r_th_jc_per_switch_k_w is not None and i_ch_arms is not None:
        # In sustained ASC all low-side switches carry full phase current; iterate R_ds_on(Tj) coupling
        r_th_total = r_th_jc_per_switch_k_w + r_th_cf_per_switch_k_w
        i_ch_mean_abs = 2.0 * (math.sqrt(2.0) / math.pi) * i_ch_arms
        t_j_asc = t_coolant_inv_c
        for _ in range(20):
            r_ds_asc = r_ds_on_ref_ohm * max(0.5, 1.0 + alpha_rds_per_k * (t_j_asc - t_ref_c))
            p_sw_asc = (i_ch_arms**2) * r_ds_asc + v_ce0_or_vf_v * i_ch_mean_abs
            t_j_next = t_coolant_inv_c + p_sw_asc * r_th_total
            if t_j_next > 400.0:
                t_j_asc = t_j_next
                break
            if abs(t_j_next - t_j_asc) < 1e-3:
                t_j_asc = t_j_next
                break
            t_j_asc = 0.7 * t_j_next + 0.3 * t_j_asc
        if t_j_asc > t_j_max_c:
            sustained_asc = True
            violations.append(
                f"Sustained ASC switch Tj={t_j_asc:.1f} C > t_j_max_c {t_j_max_c:.1f} C."
            )

    return InverterLossSoaAudit(
        r_ds_on_tj_ohm=r_ds_tj,
        p_conduction_w=p_cond,
        p_switching_w=p_sw + p_dead_diode,
        p_inverter_total_w=p_tot,
        delta_v_deadtime_ll_pk_v=dv_dt_ll_pk,
        v_ll_pk_available_v=v_avail,
        sustained_asc_overcurrent=sustained_asc,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def derive_inverter_continuous_current_arms(
    v_dc_v: float,
    f_switching_pwm_hz: float,
    num_phases: Literal[3, 6],
    r_ds_on_ref_ohm: float,
    e_sw_total_j_at_ref: float,
    v_ref_v: float,
    i_ref_a: float,
    r_th_jf_per_switch_k_w: float,
    t_coolant_inv_c: float = 65.0,
    t_j_max_c: float = 150.0,
    t_ref_c: float = 25.0,
    alpha_rds_per_k: float = 0.0045,
    dead_time_s: float = 4.0e-7,
    v_ce0_or_vf_v: float = 0.0,
    v_sd_body_diode_v: float = 0.0,
) -> float:
    """Derive per-phase continuous RMS current capability from module thermal SOA.

    Bisects phase RMS current using ``evaluate_inverter_loss_and_soa`` at ``t_j_max_c``
    until per-switch loss ``p_inverter_total_w / (2 * num_phases)`` equals the steady-state
    thermal budget ``(t_j_max_c - t_coolant_inv_c) / r_th_jf_per_switch_k_w``.
    """
    if r_th_jf_per_switch_k_w <= 0.0:
        raise ValueError("r_th_jf_per_switch_k_w must be positive.")
    delta_t_budget = t_j_max_c - t_coolant_inv_c
    if delta_t_budget <= 0.0:
        return 0.0
    p_per_switch_lim = delta_t_budget / r_th_jf_per_switch_k_w
    n_switches = 2.0 * float(num_phases)

    def _p_sw(i_rms: float) -> float:
        res = evaluate_inverter_loss_and_soa(
            i_phase_rms_a=i_rms,
            v_dc_v=v_dc_v,
            f_switching_pwm_hz=f_switching_pwm_hz,
            num_phases=num_phases,
            r_ds_on_ref_ohm=r_ds_on_ref_ohm,
            e_sw_total_j_at_ref=e_sw_total_j_at_ref,
            v_ref_v=v_ref_v,
            i_ref_a=i_ref_a,
            t_junction_c=t_j_max_c,
            t_ref_c=t_ref_c,
            alpha_rds_per_k=alpha_rds_per_k,
            dead_time_s=dead_time_s,
            v_ce0_or_vf_v=v_ce0_or_vf_v,
            v_sd_body_diode_v=v_sd_body_diode_v,
        )
        return res.p_inverter_total_w / n_switches

    lo = 0.0
    hi = max(100.0, i_ref_a * 2.0)
    while _p_sw(hi) < p_per_switch_lim and hi < 1.0e5:
        hi *= 2.0
    for _ in range(35):
        mid = 0.5 * (lo + hi)
        if _p_sw(mid) <= p_per_switch_lim:
            lo = mid
        else:
            hi = mid
    return lo


def estimate_motor_parasitic_capacitances(
    num_slots: int,
    slot_perimeter_m: float,
    stack_length_m: float,
    slot_liner_thickness_m: float,
    airgap_diameter_m: float,
    g_mech_m: float,
    eps_r_liner: float = 3.0,
    eps_r_gap: float = 1.0,
    slot_opening_m: float = 0.0025,
    wedge_height_m: float = 0.001,
) -> tuple[float, float, float]:
    """Estimate geometric (C_ws, C_wr, C_rs) parasitic capacitances in Farads."""
    if (
        num_slots < 3
        or slot_perimeter_m <= 0.0
        or stack_length_m <= 0.0
        or slot_liner_thickness_m <= 0.0
        or airgap_diameter_m <= 0.0
        or g_mech_m <= 0.0
    ):
        raise ValueError("Invalid geometric parameters for parasitic capacitance estimate.")
    eps_0 = 8.854187817e-12
    a_slot_wall = num_slots * slot_perimeter_m * stack_length_m
    c_ws = eps_0 * eps_r_liner * a_slot_wall / slot_liner_thickness_m
    a_opening = num_slots * slot_opening_m * stack_length_m
    c_wr = eps_0 * eps_r_gap * a_opening / (g_mech_m + wedge_height_m / max(eps_r_liner, 1.0))
    a_gap = math.pi * airgap_diameter_m * stack_length_m
    c_rs = eps_0 * eps_r_gap * max(0.0, a_gap - a_opening) / g_mech_m
    return c_ws, c_wr, c_rs


def evaluate_sensor_angle_and_bvr(
    pole_pairs: int,
    n_max_rpm: float,
    sensor_mech_error_deg: float,
    control_latency_s: float,
    max_elec_angle_err_deg: float = 3.0,
    v_dc_bus_max_v: float = 800.0,
    dv_dt_v_s: float = 2.0e10,
    c_ws_f: float = 2.0e-9,
    c_wr_f: float = 1.0e-10,
    c_rs_f: float = 8.0e-10,
    c_bearing_f: float = 2.0e-10,
    bearing_edm_threshold_v: float = 10.0,
    shaft_twist_elec_deg: float = 0.0,
    latency_compensated: bool = False,
    max_accel_rad_s2: float = 0.0,
    z_cm_damping_ohm: float = 0.0,
) -> SensorAndBvrAudit:
    """Evaluate high-speed FOC electrical angle error budget, BVR, and HF bearing currents."""
    if pole_pairs < 1 or n_max_rpm <= 0.0 or control_latency_s < 0.0:
        raise ValueError("Invalid pole_pairs, n_max_rpm, or control_latency_s.")
    if c_ws_f < 0.0 or c_wr_f < 0.0 or c_rs_f < 0.0 or c_bearing_f <= 0.0 or z_cm_damping_ohm < 0.0:
        raise ValueError("Parasitic capacitances and z_cm_damping_ohm must be >= 0 (c_bearing_f > 0).")

    f_e_max = pole_pairs * n_max_rpm / 60.0
    if latency_compensated:
        latency_err = 0.5 * math.degrees(pole_pairs * abs(max_accel_rad_s2) * (control_latency_s**2))
    else:
        latency_err = 360.0 * f_e_max * control_latency_s
    delta_theta_e = pole_pairs * abs(sensor_mech_error_deg) + latency_err + abs(shaft_twist_elec_deg)
    bvr = c_wr_f / (c_wr_f + c_rs_f + c_bearing_f)
    v_shaft_pk = bvr * 0.5 * v_dc_bus_max_v
    i_cm_cap = c_ws_f * dv_dt_v_s
    i_cm_pk = min(i_cm_cap, v_dc_bus_max_v / z_cm_damping_ohm) if z_cm_damping_ohm > 0.0 else i_cm_cap
    edm_risk = v_shaft_pk > bearing_edm_threshold_v
    circ_bearing_risk = (i_cm_pk > 10.0) or (v_dc_bus_max_v >= 600.0 and c_ws_f >= 1.0e-9)

    violations: list[str] = []
    if delta_theta_e > max_elec_angle_err_deg:
        violations.append(
            f"Electrical angle error {delta_theta_e:.2f} deg_e > max {max_elec_angle_err_deg:.2f} deg_e."
        )

    return SensorAndBvrAudit(
        f_elec_max_hz=f_e_max,
        delta_theta_elec_deg=delta_theta_e,
        bvr_ratio=bvr,
        v_shaft_pk_v=v_shaft_pk,
        i_cm_pk_a=i_cm_pk,
        edm_risk_flagged=edm_risk,
        violations=tuple(violations),
        passed=len(violations) == 0,
        circulating_bearing_current_risk=circ_bearing_risk,
    )


def evaluate_six_phase_xy_subspace(
    v_dc_v: float,
    f_sw_hz: float,
    l_xy_h: float,
    r_phase_ohm: float,
    f_e_max_hz: float,
    dead_time_s: float,
    i_phase_cont_arms: float,
    max_xy_ripple_ratio: float = 0.10,
    f_e_min_hz: float | None = None,
    e_5th_rms_at_fmax_v: float = 0.0,
    e_7th_rms_at_fmax_v: float = 0.0,
) -> SixPhaseXyAudit:
    """Audit 5th/7th dead-time & rotor PM back-EMF harmonic currents in 6-phase (x, y) subspace.

    Evaluates both low-speed dead-time circulating current at ``f_e_min_hz`` (defaults to
    ``min(50.0, f_e_max_hz)``) and high-speed rotor PM 5th/7th harmonic + dead-time current
    at ``f_e_max_hz``, returning the governing worst-case condition.
    """
    if v_dc_v <= 0.0 or f_sw_hz <= 0.0 or l_xy_h <= 0.0 or r_phase_ohm <= 0.0 or i_phase_cont_arms <= 0.0:
        raise ValueError("Invalid 6-phase (x, y) subspace inputs.")
    if f_e_max_hz <= 0.0 or e_5th_rms_at_fmax_v < 0.0 or e_7th_rms_at_fmax_v < 0.0:
        raise ValueError("f_e_max_hz must be > 0 and PM harmonic EMFs must be >= 0.")
    f_eval_lo = min(50.0, f_e_max_hz) if f_e_min_hz is None else f_e_min_hz
    if f_eval_lo < 0.0 or f_eval_lo > f_e_max_hz:
        raise ValueError("f_e_min_hz must satisfy 0 <= f_e_min_hz <= f_e_max_hz.")

    v_dt_fund_pk = (4.0 / math.pi) * f_sw_hz * dead_time_s * v_dc_v
    v_5_dt = (v_dt_fund_pk / 5.0) / math.sqrt(2.0)
    v_7_dt = (v_dt_fund_pk / 7.0) / math.sqrt(2.0)

    omega_lo = 2.0 * math.pi * f_eval_lo
    e_scale_lo = f_eval_lo / f_e_max_hz
    i_5_lo = (v_5_dt + e_scale_lo * e_5th_rms_at_fmax_v) / math.hypot(r_phase_ohm, 5.0 * omega_lo * l_xy_h)
    i_7_lo = (v_7_dt + e_scale_lo * e_7th_rms_at_fmax_v) / math.hypot(r_phase_ohm, 7.0 * omega_lo * l_xy_h)
    i_tot_lo = math.hypot(i_5_lo, i_7_lo)

    omega_hi = 2.0 * math.pi * f_e_max_hz
    i_5_hi = (v_5_dt + e_5th_rms_at_fmax_v) / math.hypot(r_phase_ohm, 5.0 * omega_hi * l_xy_h)
    i_7_hi = (v_7_dt + e_7th_rms_at_fmax_v) / math.hypot(r_phase_ohm, 7.0 * omega_hi * l_xy_h)
    i_tot_hi = math.hypot(i_5_hi, i_7_hi)

    if i_tot_hi > i_tot_lo:
        i_5, i_7, i_tot, f_eval = i_5_hi, i_7_hi, i_tot_hi, f_e_max_hz
    else:
        i_5, i_7, i_tot, f_eval = i_5_lo, i_7_lo, i_tot_lo, f_eval_lo
    ratio = i_tot / i_phase_cont_arms
    violations: list[str] = []
    if ratio > max_xy_ripple_ratio:
        violations.append(
            f"6-phase (x,y) circulating current at {f_eval:.1f} Hz is {i_tot:.1f} A_rms ({ratio*100:.1f}% of I_cont) > {max_xy_ripple_ratio*100:.1f}%."
        )
    return SixPhaseXyAudit(
        i_xy_5th_rms_a=i_5,
        i_xy_7th_rms_a=i_7,
        i_xy_total_rms_a=i_tot,
        xy_to_cont_ratio=ratio,
        violations=tuple(violations),
        passed=len(violations) == 0,
        f_eval_hz=f_eval,
    )


def evaluate_inter_turn_short_circuit(
    n_series_turns: int,
    r_phase_ohm: float,
    l_slot_leakage_h: float,
    psi_f_wb: float,
    pole_pairs: int,
    n_max_rpm: float,
    a_cu_turn_m2: float,
    i_phase_rated_pk_a: float,
    fault_clearing_s: float = 0.05,
    initial_temp_c: float = 180.0,
    max_fault_temp_c: float = 300.0,
    n_coils_per_path: int = 1,
    parallel_paths: int = 1,
    winding_factor_kw1: float = 0.95,
    coils_per_slot_layers: Literal[1, 2] = 2,
    l_magnetizing_h: float = 0.0,
) -> InterTurnFaultAudit:
    """Screen single-turn short-circuit current, adiabatic melt risk, and local slot MMF demag."""
    if (
        n_series_turns < 1
        or n_coils_per_path < 1
        or parallel_paths < 1
        or coils_per_slot_layers not in (1, 2)
        or not (0.0 < winding_factor_kw1 <= 1.0)
        or l_magnetizing_h < 0.0
        or r_phase_ohm <= 0.0
        or l_slot_leakage_h <= 0.0
        or psi_f_wb <= 0.0
        or a_cu_turn_m2 <= 0.0
        or i_phase_rated_pk_a <= 0.0
    ):
        raise ValueError("Invalid inter-turn fault input parameters.")
    omega_e = pole_pairs * n_max_rpm * 2.0 * math.pi / 60.0
    turns_per_coil = n_series_turns / n_coils_per_path
    r_turn = (parallel_paths * r_phase_ohm) / n_series_turns
    # Slot leakage is uncoupled across separate coils -> scales with n_coils_per_path * parallel_paths / N_s^2
    l_turn_slot = (n_coils_per_path * parallel_paths / (n_series_turns**2)) * l_slot_leakage_h
    l_turn_mag = (n_coils_per_path * parallel_paths / (n_series_turns**2)) * l_magnetizing_h
    l_turn = l_turn_slot + l_turn_mag
    e_turn_pk = omega_e * (psi_f_wb / (n_series_turns * winding_factor_kw1))
    i_turn_pk = e_turn_pk / math.hypot(r_turn, omega_e * l_turn)
    j_turn_rms = (i_turn_pk / math.sqrt(2.0)) / a_cu_turn_m2
    dt_turn, t_final, temp_ok = adiabatic_copper_temp_rise_k(
        j_turn_rms, fault_clearing_s, initial_temp_c, max_allowable_temp_c=max_fault_temp_c
    )
    i_cond_rated_pk = i_phase_rated_pk_a / parallel_paths
    z_slot_eff = turns_per_coil * coils_per_slot_layers
    mmf_ratio = i_turn_pk / (z_slot_eff * i_cond_rated_pk)
    violations: list[str] = []
    if not temp_ok:
        violations.append(
            f"Single-turn fault reaches {t_final:.1f} C > limit {max_fault_temp_c:.1f} C in {fault_clearing_s*1e3:.0f} ms."
        )
    if mmf_ratio > 2.5:
        violations.append(
            f"Single-turn fault MMF ratio {mmf_ratio:.2f}x single-slot rated MMF indicates severe local demag risk."
        )
    return InterTurnFaultAudit(
        i_turn_pk_a=i_turn_pk,
        j_turn_rms_a_m2=j_turn_rms,
        delta_t_turn_k=dt_turn,
        t_turn_final_c=t_final,
        turn_to_rated_mmf_ratio=mmf_ratio,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def evaluate_parallel_path_eccentricity_unbalance(
    e_phase_rms_v: float,
    eccentricity_fraction: float,
    r_branch_ohm: float,
    x_branch_ohm: float,
    parallel_paths: int,
    i_phase_cont_arms: float,
    max_circ_to_cont_ratio: float = 0.05,
    num_phases: Literal[3, 6] = 3,
    winding_connection: Literal["star_isolated", "star_grounded", "delta"] = "star_isolated",
) -> ParallelPathEccentricityAudit:
    """Estimate parallel-branch circulating current under static air-gap eccentricity (Gate 7 DFM)."""
    if e_phase_rms_v < 0.0 or not (0.0 <= eccentricity_fraction < 1.0):
        raise ValueError("e_phase_rms_v >= 0 and 0 <= eccentricity_fraction < 1 required.")
    if r_branch_ohm <= 0.0 or x_branch_ohm < 0.0 or parallel_paths < 1 or i_phase_cont_arms <= 0.0:
        raise ValueError("Invalid branch impedance, parallel_paths, or current limit.")
    if num_phases not in (3, 6) or winding_connection not in ("star_isolated", "star_grounded", "delta"):
        raise ValueError("Invalid num_phases or winding_connection.")
    if parallel_paths == 1 or eccentricity_fraction == 0.0:
        return ParallelPathEccentricityAudit(0.0, 0.0, 0.0, (), True)
    # Opposite-pole branch EMF difference under static eccentricity ~ 2 * eps * E_phase (bounded)
    delta_e_rms = min(e_phase_rms_v, 2.0 * eccentricity_fraction * e_phase_rms_v)
    z_loop = 2.0 * math.hypot(r_branch_ohm, x_branch_ohm)
    i_circ = delta_e_rms / z_loop
    line_to_branch = math.sqrt(3.0) if winding_connection == "delta" else 1.0
    i_branch_rated = (i_phase_cont_arms / line_to_branch) / parallel_paths
    ratio = i_circ / i_branch_rated
    p_loss = float(num_phases) * parallel_paths * (i_circ**2) * r_branch_ohm
    violations: list[str] = []
    if ratio > max_circ_to_cont_ratio:
        violations.append(
            f"Parallel-path eccentricity circulating current {i_circ:.1f} A_rms ({ratio*100:.1f}% of branch I_cont) > {max_circ_to_cont_ratio*100:.1f}%."
        )
    return ParallelPathEccentricityAudit(
        i_circ_rms_a=i_circ,
        circ_to_cont_ratio=ratio,
        p_circ_loss_w=p_loss,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def evaluate_dq_voltage_speed_reachability(
    psi_f_wb: float,
    l_d_total_h: float,
    l_q_total_h: float,
    r_phase_ohm: float,
    pole_pairs: int,
    num_phases: Literal[3, 6],
    v_dc_bus_min_v: float,
    inverter_modulation_index_max: float,
    i_phase_max_arms: float,
    base_speed_rpm: float,
    max_operating_speed_rpm: float,
    target_peak_torque_nm: float,
    target_cont_power_w: float,
    winding_connection: Literal["star_isolated", "star_grounded", "delta"] = "star_isolated",
    dead_time_drop_ll_pk_v: float = 0.0,
    r_ds_on_ohm: float = 0.0,
    i_phase_cont_arms: float | None = None,
    mode: Literal["drive", "regen"] = "drive",
    allow_early_fw_at_base_speed: bool = False,
) -> DqVoltageSpeedAudit:
    """Analytical d-q SVPWM voltage-speed envelope check at base speed and max operating speed.

    ``v_dc_bus_min_v`` is the DC-bus voltage evaluated for the specified ``mode``
    (e.g., low-SOC discharge sag floor ``V_dc_min`` for ``"drive"``, or regen bus
    voltage such as ``V_dc_nom`` / conservative low-SOC regen ``V_dc`` for ``"regen"``).
    Targets (``target_peak_torque_nm``, ``target_cont_power_w``) remain positive magnitudes.
    """
    if (
        psi_f_wb <= 0.0
        or l_d_total_h <= 0.0
        or l_q_total_h <= 0.0
        or r_phase_ohm <= 0.0
        or pole_pairs < 1
        or num_phases not in (3, 6)
    ):
        raise ValueError("Invalid machine d-q electrical parameters.")
    if (
        v_dc_bus_min_v <= 0.0
        or not (0.0 < inverter_modulation_index_max <= 1.103)
        or i_phase_max_arms <= 0.0
        or (i_phase_cont_arms is not None and (i_phase_cont_arms <= 0.0 or i_phase_cont_arms > i_phase_max_arms))
        or base_speed_rpm <= 0.0
        or max_operating_speed_rpm < base_speed_rpm
        or target_peak_torque_nm <= 0.0
        or target_cont_power_w <= 0.0
    ):
        raise ValueError("Invalid voltage, current, speed, or torque/power targets.")
    if winding_connection not in ("star_isolated", "star_grounded", "delta"):
        raise ValueError(f"Unsupported winding_connection: {winding_connection!r}")
    if mode not in ("drive", "regen"):
        raise ValueError(f"Unsupported mode: {mode!r}")

    is_delta = winding_connection == "delta"
    i_cont_rms = i_phase_max_arms if i_phase_cont_arms is None else i_phase_cont_arms
    i_max_pk = (math.sqrt(2.0) * i_phase_max_arms) / (math.sqrt(3.0) if is_delta else 1.0)
    i_cont_pk = (math.sqrt(2.0) * i_cont_rms) / (math.sqrt(3.0) if is_delta else 1.0)
    v_ir_ll = math.sqrt(3.0) * math.sqrt(2.0) * i_phase_max_arms * r_ds_on_ohm
    v_ir_ll_cont = math.sqrt(3.0) * math.sqrt(2.0) * i_cont_rms * r_ds_on_ohm
    if mode == "drive":
        v_ll_avail = max(0.0, inverter_modulation_index_max * v_dc_bus_min_v - dead_time_drop_ll_pk_v - v_ir_ll)
        v_ll_avail_cont = max(
            0.0, inverter_modulation_index_max * v_dc_bus_min_v - dead_time_drop_ll_pk_v - v_ir_ll_cont
        )
    else:
        v_ll_avail = inverter_modulation_index_max * v_dc_bus_min_v + dead_time_drop_ll_pk_v + v_ir_ll
        v_ll_avail_cont = inverter_modulation_index_max * v_dc_bus_min_v + dead_time_drop_ll_pk_v + v_ir_ll_cont
    v_ph_avail = v_ll_avail if is_delta else (v_ll_avail / math.sqrt(3.0))
    v_ph_avail_cont = v_ll_avail_cont if is_delta else (v_ll_avail_cont / math.sqrt(3.0))
    iq_sign = 1.0 if mode == "drive" else -1.0

    torque_k = 0.5 * num_phases * pole_pairs

    def _mtpa_id_for_iq(iq_val: float) -> float:
        d_l = l_q_total_h - l_d_total_h
        if abs(d_l) < 1e-12:
            return 0.0
        return (psi_f_wb - math.sqrt(psi_f_wb**2 + 4.0 * (d_l**2) * (iq_val**2))) / (2.0 * d_l)

    def _torque(id_v: float, iq_v: float) -> float:
        return torque_k * (psi_f_wb * iq_v + (l_d_total_h - l_q_total_h) * id_v * iq_v)

    # Scan along MTPA locus inside i_max_pk to match target_peak_torque_nm or peak achievable
    best_id, best_iq, max_mtpa_t = 0.0, 0.0, 0.0
    n_scan = 400
    target_found = False
    for k in range(1, n_scan + 1):
        iq_cand = i_max_pk * (k / n_scan)
        id_cand = _mtpa_id_for_iq(iq_cand)
        if math.hypot(id_cand, iq_cand) > i_max_pk:
            break
        t_cand = _torque(id_cand, iq_cand)
        if t_cand > max_mtpa_t:
            best_id, best_iq, max_mtpa_t = id_cand, iq_cand, t_cand
        if not target_found and t_cand >= target_peak_torque_nm:
            # Refine via linear interpolation on the previous step
            best_id, best_iq = id_cand, iq_cand
            target_found = True
            break

    omega_base = pole_pairs * base_speed_rpm * 2.0 * math.pi / 60.0
    iq_base = iq_sign * best_iq
    v_d_base = r_phase_ohm * best_id - omega_base * l_q_total_h * iq_base
    v_q_base = r_phase_ohm * iq_base + omega_base * (psi_f_wb + l_d_total_h * best_id)
    v_req_base = math.hypot(v_d_base, v_q_base)
    if allow_early_fw_at_base_speed and (not target_found or v_req_base > v_ph_avail):
        fw_best_v: float | None = None
        fw_best_id = best_id
        fw_best_iq = best_iq
        for k in range(401):
            id_cand = -i_max_pk * (k / 400.0)
            denom = torque_k * (psi_f_wb + (l_d_total_h - l_q_total_h) * id_cand)
            if denom <= 1e-12:
                continue
            iq_req = target_peak_torque_nm / denom
            if iq_req < 0.0 or math.hypot(id_cand, iq_req) > i_max_pk + 1e-12:
                continue
            iq_s = iq_sign * iq_req
            vd_c = r_phase_ohm * id_cand - omega_base * l_q_total_h * iq_s
            vq_c = r_phase_ohm * iq_s + omega_base * (psi_f_wb + l_d_total_h * id_cand)
            vr_c = math.hypot(vd_c, vq_c)
            if fw_best_v is None or vr_c < fw_best_v:
                fw_best_v = vr_c
                fw_best_id = id_cand
                fw_best_iq = iq_req
        if fw_best_v is not None and (not target_found or fw_best_v < v_req_base):
            best_id = fw_best_id
            best_iq = fw_best_iq
            v_req_base = fw_best_v
            target_found = True

    v_margin_pct = ((v_ph_avail - v_req_base) / max(v_ph_avail, 1e-6)) * 100.0
    base_reachable = target_found and (v_req_base <= v_ph_avail)

    # Max speed continuous-power FW/MTPV search inside continuous current circle & voltage ellipse
    omega_max = pole_pairs * max_operating_speed_rpm * 2.0 * math.pi / 60.0
    omega_m_max = max_operating_speed_rpm * 2.0 * math.pi / 60.0
    a_quad = r_phase_ohm**2 + (omega_max * l_q_total_h) ** 2
    t_max_spd = 0.0
    for k in range(401):
        id_cand = -i_cont_pk * (k / 400.0)
        iq_curr = math.sqrt(max(0.0, i_cont_pk**2 - id_cand**2))
        b_quad = 2.0 * iq_sign * r_phase_ohm * omega_max * (psi_f_wb + (l_d_total_h - l_q_total_h) * id_cand)
        c_quad = (r_phase_ohm * id_cand) ** 2 + (omega_max * (psi_f_wb + l_d_total_h * id_cand)) ** 2 - v_ph_avail_cont**2
        disc = b_quad**2 - 4.0 * a_quad * c_quad
        if disc < 0.0:
            continue
        iq_volt = (-b_quad + math.sqrt(disc)) / (2.0 * a_quad)
        if iq_volt < 0.0:
            continue
        iq_feas = min(iq_curr, iq_volt)
        t_cand = _torque(id_cand, iq_feas)
        if t_cand > t_max_spd:
            t_max_spd = t_cand

    p_max_spd = t_max_spd * omega_m_max
    cpsr_ok = p_max_spd >= target_cont_power_w

    violations: list[str] = []
    if not target_found:
        violations.append(
            f"Target peak torque {target_peak_torque_nm:.1f} Nm exceeds max MTPA torque {max_mtpa_t:.1f} Nm within I_max."
        )
    if v_req_base > v_ph_avail:
        violations.append(
            f"Base speed V_req {v_req_base:.1f} V_pk > available V_ph {v_ph_avail:.1f} V_pk."
        )
    if not cpsr_ok:
        violations.append(
            f"Max operating speed power {p_max_spd/1e3:.1f} kW < target continuous power {target_cont_power_w/1e3:.1f} kW."
        )

    return DqVoltageSpeedAudit(
        v_ph_avail_pk_v=v_ph_avail,
        i_branch_max_pk_a=i_max_pk,
        base_speed_v_req_pk_v=v_req_base,
        base_speed_v_margin_pct=v_margin_pct,
        base_speed_torque_reachable=base_reachable,
        max_speed_torque_avail_nm=t_max_spd,
        max_speed_power_avail_w=p_max_spd,
        cpsr_achievable=cpsr_ok,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def evaluate_ucg_and_mtpv_envelope(
    psi_f_wb: float,
    l_d_total_h: float,
    pole_pairs: int,
    n_overspeed_rpm: float,
    v_dc_bus_min_v: float,
    v_dc_bus_max_v: float,
    i_phase_max_arms: float,
    ucg_safe_state: Literal["active_short_circuit", "active_open_circuit"],
    br_cold_to_nom_ratio: float = 1.0,
    winding_connection: Literal["star_isolated", "star_grounded", "delta"] = "star_isolated",
) -> UcgMtpvAudit:
    """Evaluate cold UCG back-EMF diode-rectification onset and MTPV reachability."""
    if psi_f_wb <= 0.0 or l_d_total_h <= 0.0 or pole_pairs < 1 or n_overspeed_rpm <= 0.0:
        raise ValueError("Invalid machine electrical parameters.")
    if v_dc_bus_min_v <= 0.0 or v_dc_bus_max_v < v_dc_bus_min_v or i_phase_max_arms <= 0.0:
        raise ValueError("Invalid DC-bus or phase current limits.")
    omega_ov = pole_pairs * n_overspeed_rpm * 2.0 * math.pi / 60.0
    ll_scale = 1.0 if winding_connection == "delta" else math.sqrt(3.0)
    e_ll_nom = ll_scale * omega_ov * psi_f_wb
    e_ll_cold = e_ll_nom * br_cold_to_nom_ratio

    rpm_per_v = n_overspeed_rpm / max(e_ll_cold, 1e-6)
    onset_min = v_dc_bus_min_v * rpm_per_v
    onset_max = v_dc_bus_max_v * rpm_per_v

    i_ch_branch_pk = psi_f_wb / l_d_total_h
    line_curr_scale = math.sqrt(3.0) if winding_connection == "delta" else 1.0
    i_ch_pk = i_ch_branch_pk * line_curr_scale
    i_ch_cold_pk = i_ch_pk * max(1.0, br_cold_to_nom_ratio)
    mtpv_ok = i_ch_cold_pk <= math.sqrt(2.0) * i_phase_max_arms

    violations: list[str] = []
    if ucg_safe_state == "active_open_circuit" and e_ll_cold > v_dc_bus_max_v:
        violations.append(
            f"Cold UCG back-EMF {e_ll_cold:.1f} V_pk > V_dc_max {v_dc_bus_max_v:.1f} V under AOC safe-state."
        )
    return UcgMtpvAudit(
        e_ll_pk_cold_v=e_ll_cold,
        e_ll_pk_nom_v=e_ll_nom,
        diode_rect_onset_vdc_min_rpm=onset_min,
        diode_rect_onset_vdc_max_rpm=onset_max,
        i_characteristic_pk_a=i_ch_pk,
        mtpv_reachable=mtpv_ok,
        violations=tuple(violations),
        passed=len(violations) == 0,
        i_characteristic_cold_pk_a=i_ch_cold_pk,
    )
