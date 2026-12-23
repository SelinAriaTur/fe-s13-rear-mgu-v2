"""Deterministic SI mesh sizing and Gate 6 mesh-independence helpers for radial-flux PM FEA."""

from __future__ import annotations

import math
from dataclasses import dataclass

MU_0 = 4.0 * math.pi * 1e-7


@dataclass(frozen=True)
class MeshGeometryInputs:
    """Raw SI geometric and electromagnetic parameters for 2D radial-flux PM mesh sizing."""

    airgap_diameter_m: float
    mechanical_airgap_m: float
    slot_opening_m: float
    tooth_width_m: float
    stator_yoke_thickness_m: float
    rotor_yoke_thickness_m: float
    magnet_thickness_m: float
    pole_pairs: int
    num_slots: int
    sector_symmetry: int = 1
    max_harmonic_order: int | None = None
    bridge_thickness_m: float | None = None
    tooth_tip_thickness_m: float | None = None
    magnet_corner_fillet_m: float = 0.0003
    max_electrical_freq_hz: float | None = None
    pwm_freq_hz: float | None = None
    conductor_resistivity_ohm_m: float | None = None
    magnet_resistivity_ohm_m: float | None = None
    metallic_sleeve_resistivity_ohm_m: float | None = None
    metallic_sleeve_thickness_m: float | None = None
    stator_bore_sleeve_thickness_m: float = 0.0
    cfrp_sleeve_resistivity_hoop_ohm_m: float | None = None
    cfrp_sleeve_thickness_m: float | None = None
    element_order: int = 1


@dataclass(frozen=True)
class MeshSizingTargets:
    """Computed SI element sizes, air-gap MovingBand2D split, and quality/convergence bounds."""

    lc_airgap_radial_m: float
    airgap_stator_layers: int
    airgap_moving_band_layers: int
    airgap_rotor_layers: int
    lc_airgap_circ_m: float
    sliding_band_nodes_full_circle: int
    sliding_band_nodes_sector: int
    angular_node_pitch_deg: float
    lc_bridge_or_tip_m: float
    lc_magnet_corner_m: float
    lc_tooth_m: float
    lc_stator_yoke_m: float
    lc_rotor_yoke_m: float
    lc_conductor_m: float | None
    lc_magnet_eddy_m: float | None
    lc_metallic_sleeve_m: float | None
    min_sicn_global: float
    min_sicn_airgap: float
    convergence_refinement_factor: float
    lc_cfrp_sleeve_m: float | None = None
    effective_fluid_airgap_m: float = 0.0


def skin_depth_m(resistivity_ohm_m: float, frequency_hz: float, mu_r: float = 1.0) -> float:
    """Compute electromagnetic skin depth delta = sqrt(2 * rho / (omega * mu)) in meters."""
    if resistivity_ohm_m <= 0.0 or frequency_hz <= 0.0 or mu_r <= 0.0:
        raise ValueError("resistivity_ohm_m, frequency_hz, and mu_r must all be > 0.")
    omega = 2.0 * math.pi * frequency_hz
    return math.sqrt(2.0 * resistivity_ohm_m / (omega * MU_0 * mu_r))


def _validate_inputs(geom: MeshGeometryInputs) -> None:
    positive_fields = [
        ("airgap_diameter_m", geom.airgap_diameter_m),
        ("mechanical_airgap_m", geom.mechanical_airgap_m),
        ("slot_opening_m", geom.slot_opening_m),
        ("tooth_width_m", geom.tooth_width_m),
        ("stator_yoke_thickness_m", geom.stator_yoke_thickness_m),
        ("rotor_yoke_thickness_m", geom.rotor_yoke_thickness_m),
        ("magnet_thickness_m", geom.magnet_thickness_m),
        ("magnet_corner_fillet_m", geom.magnet_corner_fillet_m),
    ]
    for name, val in positive_fields:
        if val <= 0.0:
            raise ValueError(f"{name} must be > 0, got {val}")
    if geom.pole_pairs < 1 or geom.num_slots < 3 or geom.sector_symmetry < 1:
        raise ValueError("pole_pairs >= 1, num_slots >= 3, and sector_symmetry >= 1 are required.")
    if geom.num_slots % geom.sector_symmetry != 0 or (2 * geom.pole_pairs) % geom.sector_symmetry != 0:
        raise ValueError(
            "num_slots and 2*pole_pairs must both be divisible by sector_symmetry."
        )
    if geom.element_order not in (1, 2):
        raise ValueError(f"element_order must be 1 or 2, got {geom.element_order}")
    if geom.stator_bore_sleeve_thickness_m < 0.0 or geom.stator_bore_sleeve_thickness_m >= geom.mechanical_airgap_m:
        raise ValueError(
            "stator_bore_sleeve_thickness_m must satisfy 0 <= t_bore_sleeve < mechanical_airgap_m."
        )


def compute_mesh_sizing(geom: MeshGeometryInputs) -> MeshSizingTargets:
    """Compute deterministic SI Gmsh/MovingBand2D mesh targets from geometry & excitation."""
    _validate_inputs(geom)

    # 3-band MovingBand2D air-gap layout: 2 stator + 1 unmeshed MovingBand2D + 2 rotor (= 5 total)
    stator_layers = 2
    moving_band_layers = 1
    rotor_layers = 2
    total_layers = stator_layers + moving_band_layers + rotor_layers
    eff_fluid_gap = geom.mechanical_airgap_m - geom.stator_bore_sleeve_thickness_m
    h_r = eff_fluid_gap / total_layers

    # Resolve highest significant spatial harmonic (>= 2x slot harmonic) with >= 20 nodes/wavelength
    n_harm_max = geom.max_harmonic_order or (2 * max(geom.num_slots, 2 * geom.pole_pairs))
    circumference = math.pi * geom.airgap_diameter_m
    h_theta_target = min(
        1.5 * h_r,
        geom.slot_opening_m / 6.0,
        circumference / (20.0 * n_harm_max),
    )

    base_quantum = math.lcm(geom.num_slots, 2 * geom.pole_pairs)
    raw_nodes = math.ceil(circumference / h_theta_target)
    quanta_count = max(1, math.ceil(raw_nodes / base_quantum))
    nodes_full = quanta_count * base_quantum
    nodes_sector = nodes_full // geom.sector_symmetry
    lc_circ = circumference / nodes_full

    # Thin saturated iron webs: >= 3-4 elements across bridges and tooth tips, capped at 0.25 mm
    thin_candidates = [0.00025]
    if geom.bridge_thickness_m is not None:
        if geom.bridge_thickness_m <= 0.0:
            raise ValueError("bridge_thickness_m must be > 0 when set.")
        thin_candidates.append(geom.bridge_thickness_m / 3.5)
    if geom.tooth_tip_thickness_m is not None:
        if geom.tooth_tip_thickness_m <= 0.0:
            raise ValueError("tooth_tip_thickness_m must be > 0 when set.")
        thin_candidates.append(geom.tooth_tip_thickness_m / 3.0)
    lc_bridge_tip = min(thin_candidates)

    lc_magnet_corner = min(geom.magnet_thickness_m / 10.0, geom.magnet_corner_fillet_m, 0.00025)

    p2_scale = 1.4 if geom.element_order == 2 else 1.0
    lc_tooth = (geom.tooth_width_m / 6.0) * p2_scale
    lc_stator_yoke = (geom.stator_yoke_thickness_m / 4.0) * p2_scale
    lc_rotor_yoke = (geom.rotor_yoke_thickness_m / 4.0) * p2_scale

    # Eddy-current skin-depth sizing (<= delta / 2.5 at 2*f_sw carrier sideband or f_max)
    f_eddy = (2.0 * geom.pwm_freq_hz) if geom.pwm_freq_hz is not None else geom.max_electrical_freq_hz
    lc_conductor = None
    lc_magnet_eddy = None
    lc_sleeve = (geom.metallic_sleeve_thickness_m / 3.0) if geom.metallic_sleeve_thickness_m is not None else None
    lc_cfrp = (geom.cfrp_sleeve_thickness_m / 3.0) if geom.cfrp_sleeve_thickness_m is not None else None
    if f_eddy is not None and f_eddy > 0.0:
        if geom.conductor_resistivity_ohm_m is not None:
            lc_conductor = min(
                geom.slot_opening_m / 2.0,
                skin_depth_m(geom.conductor_resistivity_ohm_m, f_eddy) / 2.5,
            )
        if geom.magnet_resistivity_ohm_m is not None:
            lc_magnet_eddy = min(
                geom.magnet_thickness_m / 6.0,
                skin_depth_m(geom.magnet_resistivity_ohm_m, f_eddy, mu_r=1.05) / 2.5,
            )
        if geom.metallic_sleeve_resistivity_ohm_m is not None and lc_sleeve is not None:
            lc_sleeve = min(
                lc_sleeve,
                skin_depth_m(geom.metallic_sleeve_resistivity_ohm_m, f_eddy) / 2.5,
            )
        if geom.cfrp_sleeve_resistivity_hoop_ohm_m is not None and lc_cfrp is not None:
            lc_cfrp = min(
                lc_cfrp,
                skin_depth_m(geom.cfrp_sleeve_resistivity_hoop_ohm_m, f_eddy) / 2.5,
            )

    return MeshSizingTargets(
        lc_airgap_radial_m=h_r,
        airgap_stator_layers=stator_layers,
        airgap_moving_band_layers=moving_band_layers,
        airgap_rotor_layers=rotor_layers,
        lc_airgap_circ_m=lc_circ,
        sliding_band_nodes_full_circle=nodes_full,
        sliding_band_nodes_sector=nodes_sector,
        angular_node_pitch_deg=360.0 / nodes_full,
        lc_bridge_or_tip_m=lc_bridge_tip,
        lc_magnet_corner_m=lc_magnet_corner,
        lc_tooth_m=lc_tooth,
        lc_stator_yoke_m=lc_stator_yoke,
        lc_rotor_yoke_m=lc_rotor_yoke,
        lc_conductor_m=lc_conductor,
        lc_magnet_eddy_m=lc_magnet_eddy,
        lc_metallic_sleeve_m=lc_sleeve,
        min_sicn_global=0.45,
        min_sicn_airgap=0.65,
        convergence_refinement_factor=1.5,
        lc_cfrp_sleeve_m=lc_cfrp,
        effective_fluid_airgap_m=eff_fluid_gap,
    )


def check_mesh_convergence(
    coarse: dict[str, float],
    fine: dict[str, float],
    rated_torque_nm: float,
) -> list[str]:
    """Validate Gate 6 mesh-independence tolerances between coarse and 1.5x-2x refined FEA runs."""
    if rated_torque_nm <= 0.0:
        raise ValueError(f"rated_torque_nm must be > 0, got {rated_torque_nm}")

    required = ("t_avg_nm", "t_ripple_pk_pk_nm", "psi_d_wb", "psi_q_wb", "h_demag_patch_a_m")
    for label, metrics in (("coarse", coarse), ("fine", fine)):
        missing = [k for k in required if k not in metrics]
        if missing:
            raise KeyError(f"{label} metrics missing required keys: {missing}")

    errors: list[str] = []

    def _rel_pct(key: str, floor: float) -> float:
        denom = max(abs(fine[key]), floor)
        return abs(fine[key] - coarse[key]) / denom * 100.0

    dt_avg_pct = _rel_pct("t_avg_nm", 1e-6 * rated_torque_nm)
    if dt_avg_pct >= 0.5:
        errors.append(f"t_avg_nm shift {dt_avg_pct:.3f}% >= 0.5% Gate 6 limit.")

    # Torque ripple passes if < 2% relative OR < 0.2% of rated torque (guards near-zero-ripple rotors)
    dripple_abs = abs(fine["t_ripple_pk_pk_nm"] - coarse["t_ripple_pk_pk_nm"])
    dripple_rel_pct = dripple_abs / max(abs(fine["t_ripple_pk_pk_nm"]), 1e-9) * 100.0
    dripple_rated_pct = dripple_abs / rated_torque_nm * 100.0
    if dripple_rel_pct >= 2.0 and dripple_rated_pct >= 0.2:
        errors.append(
            f"t_ripple_pk_pk_nm shift {dripple_rel_pct:.2f}% ({dripple_rated_pct:.3f}% of T_rated) exceeds Gate 6 limit."
        )

    psi_mag_floor = max(1e-6, 0.1 * math.hypot(fine["psi_d_wb"], fine["psi_q_wb"]))
    for psi_key in ("psi_d_wb", "psi_q_wb"):
        dpsi_pct = _rel_pct(psi_key, psi_mag_floor)
        if dpsi_pct >= 0.5:
            errors.append(f"{psi_key} shift {dpsi_pct:.3f}% >= 0.5% Gate 6 limit.")

    dh_pct = _rel_pct("h_demag_patch_a_m", 1000.0)
    if dh_pct >= 2.0:
        errors.append(f"h_demag_patch_a_m shift {dh_pct:.3f}% >= 2.0% Gate 6 limit.")

    for loss_key in ("p_iron_w", "p_eddy_w"):
        if loss_key in coarse and loss_key in fine:
            dloss_pct = _rel_pct(loss_key, 1.0)
            if dloss_pct >= 2.0:
                errors.append(f"{loss_key} shift {dloss_pct:.3f}% >= 2.0% Gate 6 limit.")

    return errors
