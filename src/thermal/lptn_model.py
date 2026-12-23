"""Deterministic SI 11-node coupled thermal LPTN and convection helpers (DEC-017)."""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal, Sequence

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import solve as linalg_solve

from src.materials.material_defaults import AssumedProperty, assumed_constant

SIGMA_SB = 5.670374419e-8


@dataclass(frozen=True)
class FluidProperties:
    """Interpolated SI coolant properties from a validated *_fluid_props.csv table."""

    temp_c: float
    density_kg_m3: float
    specific_heat_j_kgk: float
    thermal_conductivity_w_mk: float
    dynamic_viscosity_pa_s: float
    kinematic_viscosity_m2_s: float
    prandtl_number: float


@dataclass(frozen=True)
class ColdSoakHydraulicAudit:
    """Cold-soak viscosity spike pressure-drop and hydraulic lock audit."""

    temp_c: float
    reynolds_number: float
    pressure_drop_pa: float
    pumping_power_w: float
    violations: tuple[str, ...]
    passed: bool
    coolant_out_peak_c: float | None = None


@dataclass(frozen=True)
class CoolantBoilingAudit:
    """Subcooled Onset of Nucleate Boiling (ONB) and Critical Heat Flux (CHF) margin audit."""

    wall_heat_flux_w_m2: float
    t_sat_c: float
    delta_t_onb_k: float
    t_wall_onb_c: float
    chf_ratio: float
    violations: tuple[str, ...]
    passed: bool


def contact_htc_from_pressure_w_m2k(
    p_contact_pa: float,
    h_zero_pa_w_m2k: float = 200.0,
    h_max_w_m2k: float = 6500.0,
    p_ref_pa: float = 5.0e6,
) -> float:
    """Estimate stator-to-housing contact HTC from shrink-fit radial interface pressure."""
    if h_zero_pa_w_m2k <= 0.0 or h_max_w_m2k < h_zero_pa_w_m2k or p_ref_pa <= 0.0:
        raise ValueError("Invalid contact HTC parameters.")
    if p_contact_pa <= 0.0:
        return h_zero_pa_w_m2k
    return h_zero_pa_w_m2k + (h_max_w_m2k - h_zero_pa_w_m2k) * (1.0 - math.exp(-p_contact_pa / p_ref_pa))

NODE_NAMES: tuple[str, ...] = (
    "housing",
    "stator_yoke",
    "stator_teeth",
    "slot_cu_bottom",
    "slot_cu_top",
    "end_winding_de",
    "end_winding_nde",
    "rotor_sleeve",
    "rotor_magnet",
    "rotor_hub_shaft",
    "bearings",
)


@dataclass(frozen=True)
class CoolantCircuitResult:
    """Bulk coolant mass flow, temperature rise, pressure drop, and pumping power."""

    mass_flow_kg_s: float
    delta_t_coolant_k: float
    t_coolant_in_c: float
    t_coolant_mean_c: float
    t_coolant_out_c: float
    velocity_m_s: float
    reynolds_number: float
    pressure_drop_pa: float
    pumping_power_w: float


@dataclass(frozen=True)
class LptnParameters:
    """Physical geometry, thermal resistances, capacitances, and limits for 11-node LPTN."""

    # Geometry & heat-transfer areas
    r_airgap_m: float
    airgap_clearance_m: float
    stack_length_m: float
    stator_outer_radius_m: float
    housing_outer_radius_m: float
    yoke_thickness_m: float
    tooth_height_m: float
    slot_width_m: float
    slot_height_m: float
    num_slots: int
    end_winding_overhang_m: float
    rotor_sleeve_thickness_m: float
    magnet_thickness_m: float
    # Effective thermal conductivities (W/(m*K))
    k_stator_iron_radial_w_mk: float
    k_housing_w_mk: float
    k_slot_axial_w_mk: float
    k_slot_transverse_w_mk: float
    k_slot_liner_w_mk: float
    slot_liner_thickness_m: float
    k_sleeve_radial_w_mk: float
    k_magnet_radial_w_mk: float
    k_rotor_hub_w_mk: float
    # Interface & convective HTCs (W/(m^2*K))
    h_contact_stator_housing_w_m2k: float
    h_coolant_housing_w_m2k: float
    h_coolant_ew_de_w_m2k: float
    h_coolant_ew_nde_w_m2k: float
    h_coolant_in_slot_w_m2k: float = 0.0
    in_slot_cooled_area_m2: float = 0.0
    h_coolant_shaft_bore_w_m2k: float = 0.0
    shaft_bore_area_m2: float = 0.0
    r_adhesive_k_w: float | None = None
    r_bearing_to_shaft_k_w: float | None = None
    r_bearing_to_housing_k_w: float | None = None
    # Coolant circuit parameters
    coolant_inlet_temp_c: float = 65.0
    coolant_flow_rate_m3_s: float | None = None
    coolant_density_kg_m3: float | None = None
    coolant_specific_heat_j_kgk: float | None = None
    coolant_viscosity_pa_s: float | None = None
    coolant_channel_dh_m: float | None = None
    coolant_channel_length_m: float | None = None
    coolant_parallel_channels: int | None = None
    # Nodal thermal capacitances (J/K) in NODE_NAMES order
    capacitances_j_k: tuple[float, ...] | None = None
    # Component thermal limits (degC)
    max_winding_hotspot_c: float = 200.0
    t_magnet_max_c: float = 220.0
    max_sleeve_temp_c: float | None = 220.0
    max_bearing_temp_c: float | None = 150.0
    max_adhesive_tg_c: float | None = None
    # Air-gap fluid properties (for Taylor-Couette HTC & convection; routed via assumed_constant/adapter when None)
    airgap_fluid_k_w_mk: float | None = None
    airgap_fluid_nu_m2_s: float | None = None
    airgap_emissivity_eff: float | None = None
    airgap_fluid_pr: float | None = None
    # Extended topology, geometry, and coolant limit parameters (P0/P1)
    flux_direction: Literal["radial_inner_rotor", "radial_outer_rotor"] = "radial_inner_rotor"
    tooth_width_m: float | None = None
    rotor_hub_thickness_m: float | None = None
    stator_bore_sleeve_thickness_m: float = 0.0
    k_stator_bore_sleeve_w_mk: float | None = None
    k_stator_iron_axial_w_mk: float | None = None
    end_winding_cooling_topology: Literal["series_de_to_nde", "parallel_inlet"] = "series_de_to_nde"
    coolant_max_bulk_temp_c: float | None = None
    coolant_max_wall_film_temp_c: float | None = None
    phase_separator_thickness_m: float = 0.0
    h_end_cavity_rotor_w_m2k: float = 0.0
    stator_housing_contact_pressure_pa: float | None = None
    housing_coolant_wetted_area_m2: float | None = None
    coolant_channel_cross_section_area_m2: float | None = None
    coolant_laminar_poiseuille_f_re: float = 64.0
    h_ambient_housing_w_m2k: float = 0.0
    t_ambient_c: float | None = None
    assumptions: tuple[Any, ...] = ()

    def __post_init__(self) -> None:
        if self.rotor_hub_thickness_m is None or self.rotor_hub_thickness_m <= 0.0:
            raise ValueError(
                "rotor_hub_thickness_m must be explicitly provided (> 0); silent geometric defaults are forbidden."
            )
        if self.h_ambient_housing_w_m2k < 0.0:
            raise ValueError("h_ambient_housing_w_m2k must be >= 0.")
        tracked = list(self.assumptions)
        scalar_defaults = (
            ("r_adhesive_k_w", "r_adhesive_k_w"),
            ("r_bearing_to_shaft_k_w", "r_bearing_to_shaft_k_w"),
            ("r_bearing_to_housing_k_w", "r_bearing_to_housing_k_w"),
            ("coolant_flow_rate_m3_s", "coolant_liquid_flow_rate_m3_s"),
            ("coolant_density_kg_m3", "coolant_liquid_density_kg_m3"),
            ("coolant_specific_heat_j_kgk", "coolant_liquid_cp_j_kgk"),
            ("coolant_viscosity_pa_s", "coolant_liquid_viscosity_pa_s"),
            ("coolant_channel_dh_m", "coolant_channel_dh_m"),
            ("coolant_channel_length_m", "coolant_channel_length_m"),
            ("airgap_fluid_k_w_mk", "airgap_air_k_w_mk"),
            ("airgap_fluid_nu_m2_s", "windage_air_nu_m2_s"),
            ("airgap_emissivity_eff", "airgap_emissivity_eff"),
            ("airgap_fluid_pr", "airgap_air_pr"),
            ("k_stator_iron_axial_w_mk", "k_stator_iron_axial_w_mk"),
        )
        for attr_name, const_key in scalar_defaults:
            if getattr(self, attr_name) is None:
                val, assump = assumed_constant(const_key)
                object.__setattr__(self, attr_name, val)
                tracked.append(assump)
        if self.k_stator_bore_sleeve_w_mk is None and self.stator_bore_sleeve_thickness_m > 0.0:
            val, assump = assumed_constant("k_stator_bore_sleeve_w_mk")
            object.__setattr__(self, "k_stator_bore_sleeve_w_mk", val)
            tracked.append(assump)
        if self.coolant_parallel_channels is None:
            val, assump = assumed_constant("coolant_parallel_channels")
            object.__setattr__(self, "coolant_parallel_channels", int(val))
            tracked.append(assump)
        if self.h_ambient_housing_w_m2k > 0.0 and self.t_ambient_c is None:
            object.__setattr__(self, "t_ambient_c", self.coolant_inlet_temp_c)
            tracked.append(
                AssumedProperty(
                    name="t_ambient_c",
                    value=float(self.coolant_inlet_temp_c),
                    unit="degC",
                    reason=(
                        "Fallback exterior ambient air temperature set equal to coolant_inlet_temp_c "
                        "(roughly neutral ambient path when regulatory_envelope.t_ambient_max_c is omitted)"
                    ),
                )
            )
        if self.capacitances_j_k is None:
            default_caps = (1800.0, 2400.0, 1400.0, 550.0, 550.0, 450.0, 450.0, 180.0, 950.0, 1600.0, 350.0)
            object.__setattr__(self, "capacitances_j_k", default_caps)
            tracked.append(
                AssumedProperty(
                    name="capacitances_j_k",
                    value=float(sum(default_caps)),
                    unit="J/K",
                    reason="Fallback total 11-node LPTN thermal capacitance when masses/capacitances omitted",
                )
            )
        object.__setattr__(self, "assumptions", tuple(tracked))


@dataclass(frozen=True)
class LptnLossInputs:
    """Loss inputs (W) at reference copper temperature for coupled R_Cu(T) LPTN."""

    p_cu_slot_bottom_ref_w: float
    p_cu_slot_top_ref_w: float
    p_cu_ew_de_ref_w: float
    p_cu_ew_nde_ref_w: float
    t_cu_ref_c: float = 180.0
    alpha_cu_per_k: float = 0.00393
    p_fe_yoke_w: float = 0.0
    p_fe_teeth_w: float = 0.0
    p_rotor_sleeve_w: float = 0.0
    p_rotor_magnet_w: float = 0.0
    p_rotor_hub_w: float = 0.0
    p_windage_w: float = 0.0
    p_bearing_total_w: float = 0.0
    speed_rpm: float = 0.0
    # Optional AC copper loss split (scales inversely with resistivity in proximity regime)
    p_cu_ac_slot_bottom_ref_w: float = 0.0
    p_cu_ac_slot_top_ref_w: float = 0.0
    p_cu_ac_ew_de_ref_w: float = 0.0
    p_cu_ac_ew_nde_ref_w: float = 0.0
    ac_loss_temp_exponent: float = -1.0


@dataclass(frozen=True)
class LptnSteadyStateResult:
    """Converged steady-state 11-node temperatures, energy balance, and limit checks."""

    temperatures_c: dict[str, float]
    t_winding_hotspot_c: float
    t_slot_top_vs_bottom_delta_k: float
    t_magnet_c: float
    t_sleeve_c: float
    t_bearing_c: float
    coolant: CoolantCircuitResult
    h_airgap_total_w_m2k: float
    p_generated_total_w: float
    p_rejected_total_w: float
    energy_balance_rel_error: float
    iterations: int
    thermal_runaway: bool
    violations: tuple[str, ...]
    passed: bool
    coolant_out_peak_c: float | None = None
    p_rejected_ambient_w: float = 0.0


@dataclass(frozen=True)
class LptnTransientResult:
    """Transient 11-node temperature trajectory and peak thermal margin audit."""

    scenario: str
    times_s: tuple[float, ...]
    final_temperatures_c: dict[str, float]
    peak_temperatures_c: dict[str, float]
    t_winding_peak_c: float
    t_magnet_peak_c: float
    t_sleeve_peak_c: float
    t_bearing_peak_c: float
    violations: tuple[str, ...]
    passed: bool
    coolant_out_peak_c: float | None = None


def homogenized_slot_conductivity_w_mk(
    k_cu_net: float,
    conductor_type: Literal["compacted_litz", "hairpin", "stranded"],
    k_copper_w_mk: float = 385.0,
    k_resin_w_mk: float = 0.90,
    k_enamel_w_mk: float = 0.25,
    void_fraction: float = 0.02,
) -> tuple[float, float]:
    """Return (k_axial_w_mk, k_transverse_w_mk) for impregnated stator slot windings."""
    if not (0.0 < k_cu_net < 1.0):
        raise ValueError(f"k_cu_net must be in (0, 1), got {k_cu_net}.")
    if conductor_type not in ("compacted_litz", "hairpin", "stranded"):
        raise ValueError(f"Unsupported conductor_type: {conductor_type!r}")
    if not (0.0 <= void_fraction < 0.5):
        raise ValueError("void_fraction must be in [0, 0.5).")

    k_air = 0.030
    # Effective non-copper matrix conductivity combining resin, enamel barriers, and air voids
    enamel_share = 0.15 if conductor_type == "hairpin" else 0.40
    k_matrix_solid = 1.0 / ((1.0 - enamel_share) / k_resin_w_mk + enamel_share / k_enamel_w_mk)
    k_matrix = 1.0 / ((1.0 - void_fraction) / k_matrix_solid + void_fraction / k_air)

    k_axial = k_cu_net * k_copper_w_mk + (1.0 - k_cu_net) * k_matrix

    # Hashin-Shtrikman lower/upper weighted transverse effective conductivity
    hs_lower = k_matrix + k_cu_net / (
        (1.0 / (k_copper_w_mk - k_matrix)) + (1.0 - k_cu_net) / (2.0 * k_matrix)
    )
    hs_upper = k_copper_w_mk + (1.0 - k_cu_net) / (
        (1.0 / (k_matrix - k_copper_w_mk)) + k_cu_net / (2.0 * k_copper_w_mk)
    )
    # Transverse conduction is matrix-dominated (HS lower bound); hairpins allow minor bar contact bridging
    blend = 0.004 if conductor_type == "hairpin" else (0.002 if conductor_type == "compacted_litz" else 0.0)
    k_transverse = (1.0 - blend) * hs_lower + blend * hs_upper
    return k_axial, k_transverse


def airgap_htc_taylor_couette_w_m2k(
    r_rotor_m: float,
    airgap_m: float,
    speed_rpm: float,
    t_air_c: float = 120.0,
    k_air_w_mk: float = 0.032,
    nu_air_m2_s: float = 2.6e-5,
    emissivity_eff: float = 0.45,
    flux_direction: Literal["radial_inner_rotor", "radial_outer_rotor"] = "radial_inner_rotor",
    pr_fluid: float = 0.71,
) -> tuple[float, float, float]:
    """Return (h_total, h_conv, h_rad) in W/(m^2*K).

    For ``radial_inner_rotor`` uses Becker-Kaye Taylor-Couette correlation; for
    ``radial_outer_rotor`` smoothly transitions from Rayleigh-stabilized laminar
    Couette (Nu=2 below Re_g=30,000) to turbulent Couette (Re_g >= 50,000).
    """
    if r_rotor_m <= 0.0 or airgap_m <= 0.0 or speed_rpm < 0.0 or pr_fluid <= 0.0:
        raise ValueError("r_rotor_m > 0, airgap_m > 0, speed_rpm >= 0, and pr_fluid > 0 required.")

    omega = speed_rpm * 2.0 * math.pi / 60.0
    if flux_direction == "radial_outer_rotor":
        r_mean_bk = max(1e-4, r_rotor_m - 0.5 * airgap_m)
    elif flux_direction == "radial_inner_rotor":
        r_mean_bk = r_rotor_m + 0.5 * airgap_m
    else:
        raise ValueError(f"Unsupported flux_direction: {flux_direction!r}")

    # Geometric factor Fg ~ 1.0 for narrow radial gaps (g / r_m << 1)
    fg = 1.0 + 0.5 * (airgap_m / r_mean_bk)
    ta_m = ((omega**2) * r_mean_bk * (airgap_m**3)) / ((nu_air_m2_s**2) * fg)
    if ta_m < 1700.0:
        nu_inner_bk = 2.0
    elif ta_m < 1.0e4:
        nu_inner_bk = 0.128 * (ta_m**0.367)
    else:
        nu_inner_bk = 0.409 * (ta_m**0.241)

    if flux_direction == "radial_outer_rotor":
        re_g = omega * r_rotor_m * airgap_m / nu_air_m2_s
        # Two-wall Couette boundary layers in series & Rayleigh stabilization -> never exceeds inner-rotor Becker-Kaye
        nu_turb = min(max(2.0, 0.0115 * (re_g**0.8) * (pr_fluid**0.4)), nu_inner_bk)
        if re_g <= 30000.0:
            nu = 2.0
        elif re_g >= 50000.0:
            nu = nu_turb
        else:
            w = (re_g - 30000.0) / 20000.0
            nu = (1.0 - w) * 2.0 + w * nu_turb
    else:
        nu = nu_inner_bk

    h_conv = nu * k_air_w_mk / (2.0 * airgap_m)
    t_k = max(50.0, t_air_c + 273.15)
    h_rad = 4.0 * emissivity_eff * SIGMA_SB * (t_k**3)
    return h_conv + h_rad, h_conv, h_rad


def coolant_energy_balance(
    p_rejected_w: float,
    coolant_inlet_temp_c: float,
    flow_rate_m3_s: float,
    density_kg_m3: float,
    specific_heat_j_kgk: float,
    dynamic_viscosity_pa_s: float,
    hydraulic_diameter_m: float,
    channel_length_m: float,
    n_parallel_channels: int = 1,
    pump_efficiency: float = 0.65,
    channel_cross_section_area_m2: float | None = None,
    laminar_poiseuille_f_re: float = 64.0,
) -> CoolantCircuitResult:
    """Compute coolant bulk Delta T, Darcy-Weisbach pressure drop, and pump power."""
    if flow_rate_m3_s <= 0.0 or density_kg_m3 <= 0.0 or specific_heat_j_kgk <= 0.0:
        raise ValueError("Flow rate, density, and specific heat must be > 0.")
    if hydraulic_diameter_m <= 0.0 or channel_length_m <= 0.0 or n_parallel_channels < 1:
        raise ValueError("Hydraulic diameter, channel length, and n_parallel_channels must be > 0.")
    if channel_cross_section_area_m2 is not None and channel_cross_section_area_m2 <= 0.0:
        raise ValueError("channel_cross_section_area_m2 must be > 0 when provided.")
    if laminar_poiseuille_f_re <= 0.0:
        raise ValueError("laminar_poiseuille_f_re must be > 0.")

    m_dot = density_kg_m3 * flow_rate_m3_s
    delta_t = p_rejected_w / (m_dot * specific_heat_j_kgk)
    t_mean = coolant_inlet_temp_c + 0.5 * delta_t
    t_out = coolant_inlet_temp_c + delta_t

    area_ch = (
        channel_cross_section_area_m2
        if channel_cross_section_area_m2 is not None
        else 0.25 * math.pi * (hydraulic_diameter_m**2)
    )
    vel = (flow_rate_m3_s / n_parallel_channels) / area_ch
    re = density_kg_m3 * vel * hydraulic_diameter_m / dynamic_viscosity_pa_s
    f_darcy = (laminar_poiseuille_f_re / max(re, 1e-6)) if re < 2300.0 else (0.3164 / (re**0.25))
    delta_p = f_darcy * (channel_length_m / hydraulic_diameter_m) * 0.5 * density_kg_m3 * (vel**2)
    p_pump = flow_rate_m3_s * delta_p / pump_efficiency

    return CoolantCircuitResult(
        mass_flow_kg_s=m_dot,
        delta_t_coolant_k=delta_t,
        t_coolant_in_c=coolant_inlet_temp_c,
        t_coolant_mean_c=t_mean,
        t_coolant_out_c=t_out,
        velocity_m_s=vel,
        reynolds_number=re,
        pressure_drop_pa=delta_p,
        pumping_power_w=p_pump,
    )


def load_fluid_props_csv(csv_path: str | Path, temp_c: float) -> FluidProperties:
    """Interpolate SI fluid properties strictly within tabulated *_fluid_props.csv bounds."""
    path = Path(csv_path)
    with path.open("r", encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f"Empty fluid properties CSV: {path}")
    temps = [float(r["temp_c"]) for r in rows]
    if temp_c < min(temps) or temp_c > max(temps):
        raise ValueError(
            f"Requested fluid temp {temp_c} C outside tabulated bounds [{min(temps)}, {max(temps)}] C in {path.name}."
        )
    rho = float(np.interp(temp_c, temps, [float(r["density_kg_m3"]) for r in rows]))
    cp = float(np.interp(temp_c, temps, [float(r["specific_heat_j_kgk"]) for r in rows]))
    k_val = float(np.interp(temp_c, temps, [float(r["thermal_conductivity_w_mk"]) for r in rows]))
    mu = float(np.interp(temp_c, temps, [float(r["dynamic_viscosity_pa_s"]) for r in rows]))
    nu = mu / rho
    pr = mu * cp / k_val
    return FluidProperties(
        temp_c=temp_c,
        density_kg_m3=rho,
        specific_heat_j_kgk=cp,
        thermal_conductivity_w_mk=k_val,
        dynamic_viscosity_pa_s=mu,
        kinematic_viscosity_m2_s=nu,
        prandtl_number=pr,
    )


def convective_htc_channel_w_m2k(
    reynolds_number: float,
    prandtl_number: float,
    k_fluid_w_mk: float,
    hydraulic_diameter_m: float,
    channel_length_m: float,
) -> float:
    """Compute laminar (Graetz entry-length) or turbulent (Gnielinski) channel HTC in W/(m^2*K)."""
    if reynolds_number <= 0.0 or prandtl_number <= 0.0 or k_fluid_w_mk <= 0.0:
        raise ValueError("Reynolds, Prandtl, and k_fluid_w_mk must be > 0.")
    if hydraulic_diameter_m <= 0.0 or channel_length_m <= 0.0:
        raise ValueError("hydraulic_diameter_m and channel_length_m must be > 0.")
    if reynolds_number < 2300.0:
        gz = reynolds_number * prandtl_number * (hydraulic_diameter_m / channel_length_m)
        nu = 3.66 + (0.0668 * gz) / (1.0 + 0.04 * (gz ** (2.0 / 3.0)))
    else:
        re_eff = max(2300.0, reynolds_number)
        f_fric = (0.79 * math.log(re_eff) - 1.64) ** (-2)
        nu = ((f_fric / 8.0) * (re_eff - 1000.0) * prandtl_number) / (
            1.0 + 12.7 * math.sqrt(f_fric / 8.0) * ((prandtl_number ** (2.0 / 3.0)) - 1.0)
        )
    return max(1e-3, nu * k_fluid_w_mk / hydraulic_diameter_m)


def evaluate_cold_soak_hydraulics(
    flow_rate_m3_s: float,
    fluid_props_cold: FluidProperties,
    hydraulic_diameter_m: float,
    channel_length_m: float,
    n_parallel_channels: int = 1,
    max_pressure_drop_pa: float = 250000.0,
    channel_cross_section_area_m2: float | None = None,
    laminar_poiseuille_f_re: float = 64.0,
) -> ColdSoakHydraulicAudit:
    """Check cold-soak viscosity spike pressure drop against pump relief / starvation limit."""
    res = coolant_energy_balance(
        p_rejected_w=0.0,
        coolant_inlet_temp_c=fluid_props_cold.temp_c,
        flow_rate_m3_s=flow_rate_m3_s,
        density_kg_m3=fluid_props_cold.density_kg_m3,
        specific_heat_j_kgk=fluid_props_cold.specific_heat_j_kgk,
        dynamic_viscosity_pa_s=fluid_props_cold.dynamic_viscosity_pa_s,
        hydraulic_diameter_m=hydraulic_diameter_m,
        channel_length_m=channel_length_m,
        n_parallel_channels=n_parallel_channels,
        channel_cross_section_area_m2=channel_cross_section_area_m2,
        laminar_poiseuille_f_re=laminar_poiseuille_f_re,
    )
    violations: list[str] = []
    if res.pressure_drop_pa > max_pressure_drop_pa:
        violations.append(
            f"Cold-soak pressure drop {res.pressure_drop_pa/1e3:.1f} kPa at {fluid_props_cold.temp_c:.0f} C "
            f"> limit {max_pressure_drop_pa/1e3:.1f} kPa (channel starvation / relief trip risk)."
        )
    return ColdSoakHydraulicAudit(
        temp_c=fluid_props_cold.temp_c,
        reynolds_number=res.reynolds_number,
        pressure_drop_pa=res.pressure_drop_pa,
        pumping_power_w=res.pumping_power_w,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def estimate_lptn_capacitances_j_k(
    masses_kg: dict[str, float],
    cp_j_kgk: dict[str, float] | None = None,
) -> tuple[float, ...]:
    """Build 11-node thermal capacitances (J/K) in NODE_NAMES order from component masses."""
    default_cp = {
        "housing": 896.0,
        "stator_yoke": 460.0,
        "stator_teeth": 460.0,
        "slot_cu_bottom": 385.0,
        "slot_cu_top": 385.0,
        "end_winding_de": 385.0,
        "end_winding_nde": 385.0,
        "rotor_sleeve": 1050.0,
        "rotor_magnet": 420.0,
        "rotor_hub_shaft": 500.0,
        "bearings": 470.0,
    }
    if cp_j_kgk:
        default_cp.update(cp_j_kgk)
    caps: list[float] = []
    for name in NODE_NAMES:
        m = masses_kg.get(name)
        if m is None or m <= 0.0:
            raise ValueError(f"Positive mass required for LPTN node {name!r}.")
        caps.append(m * default_cp[name])
    return tuple(caps)


def slot_hotspot_offset_k(
    p_slot_total_w: float,
    num_slots: int,
    slot_width_m: float,
    slot_height_m: float,
    stack_length_m: float,
    k_transverse_w_mk: float,
) -> float:
    """Analytical 1D parabolic internal-generation offset (K) from lumped node to slot center."""
    if (
        p_slot_total_w < 0.0
        or num_slots < 1
        or slot_width_m <= 0.0
        or slot_height_m <= 0.0
        or stack_length_m <= 0.0
        or k_transverse_w_mk <= 0.0
    ):
        raise ValueError("Invalid slot geometry or transverse conductivity.")
    q_vol = p_slot_total_w / (num_slots * slot_width_m * slot_height_m * stack_length_m)
    return q_vol * ((0.5 * slot_width_m) ** 2) / (6.0 * k_transverse_w_mk)


def _cylindrical_radial_resistance(r_a: float, r_b: float, k_w_mk: float, length_m: float) -> float:
    r_in = min(r_a, r_b)
    r_out = max(r_a, r_b)
    if r_out <= r_in + 1e-9:
        return 1e-6
    return math.log(r_out / max(r_in, 1e-6)) / (2.0 * math.pi * k_w_mk * length_m)


def _build_lptn_conductance(
    params: LptnParameters,
    speed_rpm: float,
    t_airgap_est_c: float,
    coolant_flow_factor: float = 1.0,
    stagnant_airgap: bool = False,
    cu_active_fraction: float = 1.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """Assemble 11x11 symmetric conductance matrix G_mat, coolant/ambient sink conductances, and h_gap."""
    n = len(NODE_NAMES)
    k_int = np.zeros((n, n), dtype=float)
    g_sink = np.zeros(n, dtype=float)
    g_amb = np.zeros(n, dtype=float)
    cu_nodes = {3, 4, 5, 6}

    def _connect(i: int, j: int, g_val: float) -> None:
        if g_val <= 0.0:
            return
        scale = cu_active_fraction if (i in cu_nodes or j in cu_nodes) else 1.0
        g_eff = g_val * scale
        k_int[i, i] += g_eff
        k_int[j, j] += g_eff
        k_int[i, j] -= g_eff
        k_int[j, i] -= g_eff

    htc_flow_scale = (max(0.05, coolant_flow_factor) ** 0.8) if coolant_flow_factor > 0.0 else 0.0

    l_stk = params.stack_length_m
    a_gap = 2.0 * math.pi * params.r_airgap_m * l_stk
    a_so = 2.0 * math.pi * params.stator_outer_radius_m * l_stk
    a_ho = 2.0 * math.pi * params.housing_outer_radius_m * l_stk

    a_hs_conv = params.housing_coolant_wetted_area_m2 if params.housing_coolant_wetted_area_m2 is not None else a_ho

    # 0: housing <-> coolant_mean (coolant-side half housing wall + coolant convection)
    r_hs_mid = 0.5 * (params.stator_outer_radius_m + params.housing_outer_radius_m)
    r_hs_wall_in = _cylindrical_radial_resistance(
        params.stator_outer_radius_m, r_hs_mid, params.k_housing_w_mk, l_stk
    )
    r_hs_wall_out = _cylindrical_radial_resistance(
        r_hs_mid, params.housing_outer_radius_m, params.k_housing_w_mk, l_stk
    )
    if params.h_coolant_housing_w_m2k > 0.0 and htc_flow_scale > 0.0:
        h_hs = params.h_coolant_housing_w_m2k * htc_flow_scale
        g_sink[0] = 1.0 / (r_hs_wall_out + 1.0 / (h_hs * a_hs_conv))
    else:
        g_sink[0] = 0.0
    if params.h_ambient_housing_w_m2k > 0.0:
        g_amb[0] = 1.0 / (r_hs_wall_out + 1.0 / (params.h_ambient_housing_w_m2k * a_ho))

    # 1: stator_yoke <-> 0: housing (half yoke + contact + contact-side half housing wall)
    if params.flux_direction == "radial_inner_rotor":
        r_yoke_in = max(1e-4, params.stator_outer_radius_m - params.yoke_thickness_m)
        r_yoke_mid = max(1e-4, params.stator_outer_radius_m - 0.5 * params.yoke_thickness_m)
        r_yoke_half_out = _cylindrical_radial_resistance(
            r_yoke_mid, params.stator_outer_radius_m, params.k_stator_iron_radial_w_mk, l_stk
        )
        r_yoke_half_in = _cylindrical_radial_resistance(
            r_yoke_in, r_yoke_mid, params.k_stator_iron_radial_w_mk, l_stk
        )
        r_rotor_outer = params.r_airgap_m - params.airgap_clearance_m
        r_mag_out = max(1e-4, r_rotor_outer - params.rotor_sleeve_thickness_m)
        r_mag_mid = max(1e-4, r_mag_out - 0.5 * params.magnet_thickness_m)
        r_mag_in = max(1e-4, r_mag_out - params.magnet_thickness_m)
        r_hub_in = max(1e-4, r_mag_in - params.rotor_hub_thickness_m)
        r_slv = (
            _cylindrical_radial_resistance(r_mag_out, r_rotor_outer, params.k_sleeve_radial_w_mk, l_stk)
            if params.rotor_sleeve_thickness_m > 0.0
            else 1e-4
        )
        r_mag_half_gap = _cylindrical_radial_resistance(r_mag_mid, r_mag_out, params.k_magnet_radial_w_mk, l_stk)
        r_mag_half_hub = _cylindrical_radial_resistance(r_mag_in, r_mag_mid, params.k_magnet_radial_w_mk, l_stk)
        r_hub = _cylindrical_radial_resistance(r_hub_in, r_mag_in, params.k_rotor_hub_w_mk, l_stk)
        r_end_outer = r_mag_out
        r_end_inner = r_hub_in
        r_rotor_tc = r_rotor_outer
    else:
        r_yoke_out = params.stator_outer_radius_m + params.yoke_thickness_m
        r_yoke_mid = params.stator_outer_radius_m + 0.5 * params.yoke_thickness_m
        r_yoke_half_out = _cylindrical_radial_resistance(
            params.stator_outer_radius_m, r_yoke_mid, params.k_stator_iron_radial_w_mk, l_stk
        )
        r_yoke_half_in = _cylindrical_radial_resistance(
            r_yoke_mid, r_yoke_out, params.k_stator_iron_radial_w_mk, l_stk
        )
        r_rotor_inner = params.r_airgap_m + params.airgap_clearance_m
        r_mag_in = r_rotor_inner + params.rotor_sleeve_thickness_m
        r_mag_mid = r_mag_in + 0.5 * params.magnet_thickness_m
        r_mag_out = r_mag_in + params.magnet_thickness_m
        r_hub_out = r_mag_out + params.rotor_hub_thickness_m
        r_slv = (
            _cylindrical_radial_resistance(r_rotor_inner, r_mag_in, params.k_sleeve_radial_w_mk, l_stk)
            if params.rotor_sleeve_thickness_m > 0.0
            else 1e-4
        )
        r_mag_half_gap = _cylindrical_radial_resistance(r_mag_in, r_mag_mid, params.k_magnet_radial_w_mk, l_stk)
        r_mag_half_hub = _cylindrical_radial_resistance(r_mag_mid, r_mag_out, params.k_magnet_radial_w_mk, l_stk)
        r_hub = _cylindrical_radial_resistance(r_mag_out, r_hub_out, params.k_rotor_hub_w_mk, l_stk)
        r_end_outer = r_hub_out
        r_end_inner = r_mag_in
        r_rotor_tc = r_rotor_inner

    h_contact = (
        contact_htc_from_pressure_w_m2k(params.stator_housing_contact_pressure_pa)
        if params.stator_housing_contact_pressure_pa is not None
        else params.h_contact_stator_housing_w_m2k
    )
    r_contact = 1.0 / (max(1.0, h_contact) * a_so)
    _connect(1, 0, 1.0 / (r_yoke_half_out + r_contact + r_hs_wall_in))

    # 2: stator_teeth <-> 1: stator_yoke
    w_tooth = params.tooth_width_m if params.tooth_width_m is not None else (0.5 * params.slot_width_m)
    a_teeth = params.num_slots * w_tooth * l_stk
    r_tooth = (0.5 * params.tooth_height_m) / (params.k_stator_iron_radial_w_mk * a_teeth)
    _connect(2, 1, 1.0 / (r_tooth + r_yoke_half_in))

    # 3: slot_cu_bottom & 4: slot_cu_top <-> stator_teeth, stator_yoke, and each other
    # Lumped mean-to-wall conduction distance is W/6 so slot_hotspot_offset_k() recovers W/4 without double-counting
    half_h_slot = 0.5 * params.slot_height_m
    a_wall_half = params.num_slots * 2.0 * half_h_slot * l_stk
    a_yoke_slot = params.num_slots * params.slot_width_m * l_stk
    r_liner_side = params.slot_liner_thickness_m / (params.k_slot_liner_w_mk * a_wall_half)
    r_cu_trans = (params.slot_width_m / 6.0) / (params.k_slot_transverse_w_mk * a_wall_half)
    _connect(3, 2, 1.0 / (r_liner_side + r_cu_trans))
    _connect(4, 2, 1.0 / (r_liner_side + r_cu_trans))

    r_liner_bot = params.slot_liner_thickness_m / (params.k_slot_liner_w_mk * a_yoke_slot)
    r_cu_rad_bot = (params.slot_height_m / 6.0) / (params.k_slot_transverse_w_mk * a_yoke_slot)
    # Centroid-to-centroid radial conduction between bottom (H/4) and top (3H/4) coil sides is H/2
    r_cu_interlayer = (0.5 * params.slot_height_m) / (params.k_slot_transverse_w_mk * a_yoke_slot)
    r_sep = params.phase_separator_thickness_m / (params.k_slot_liner_w_mk * a_yoke_slot)
    _connect(3, 1, 1.0 / (r_liner_bot + r_cu_rad_bot))
    _connect(3, 4, 1.0 / (r_cu_interlayer + r_sep))

    # Optional direct in-slot oil cooling sink on slot_cu_bottom (3) and slot_cu_top (4)
    if params.h_coolant_in_slot_w_m2k > 0.0 and params.in_slot_cooled_area_m2 > 0.0:
        g_oil_slot = (
            0.5 * params.h_coolant_in_slot_w_m2k * htc_flow_scale * params.in_slot_cooled_area_m2 * cu_active_fraction
        )
        g_sink[3] += g_oil_slot
        g_sink[4] += g_oil_slot

    # 5: end_winding_de & 6: end_winding_nde <-> slot_cu_bottom(3) & slot_cu_top(4)
    # k_slot_axial_w_mk is already homogenized over full slot area (a_slot = Qs * w * h), so split 50/50
    a_cu_cross = params.num_slots * params.slot_width_m * params.slot_height_m
    l_axial_half = 0.25 * l_stk + 0.5 * params.end_winding_overhang_m
    g_axial_branch = (params.k_slot_axial_w_mk * 0.5 * a_cu_cross) / l_axial_half
    _connect(5, 3, g_axial_branch)
    _connect(5, 4, g_axial_branch)
    _connect(6, 3, g_axial_branch)
    _connect(6, 4, g_axial_branch)

    # End-winding convective cooling to DE (inlet) and NDE
    a_ew_each = params.num_slots * (params.slot_width_m + params.slot_height_m) * params.end_winding_overhang_m
    g_sink[5] = (
        params.h_coolant_ew_de_w_m2k * htc_flow_scale * a_ew_each * cu_active_fraction
        if (params.h_coolant_ew_de_w_m2k > 0.0 and htc_flow_scale > 0.0)
        else 0.0
    )
    g_sink[6] = (
        params.h_coolant_ew_nde_w_m2k * htc_flow_scale * a_ew_each * cu_active_fraction
        if (params.h_coolant_ew_nde_w_m2k > 0.0 and htc_flow_scale > 0.0)
        else 0.0
    )

    # Air-gap heat transfer (+ optional stator-bore oil-containment sleeve thermal barrier)
    eff_gap = max(1e-5, params.airgap_clearance_m - params.stator_bore_sleeve_thickness_m)
    if stagnant_airgap:
        h_conv = 2.0 * params.airgap_fluid_k_w_mk / (2.0 * eff_gap)
        t_k = max(50.0, t_airgap_est_c + 273.15)
        h_rad = 4.0 * params.airgap_emissivity_eff * SIGMA_SB * (t_k**3)
        h_gap = h_conv + h_rad
    else:
        h_gap, _, _ = airgap_htc_taylor_couette_w_m2k(
            r_rotor_m=r_rotor_tc,
            airgap_m=eff_gap,
            speed_rpm=speed_rpm,
            t_air_c=t_airgap_est_c,
            k_air_w_mk=params.airgap_fluid_k_w_mk,
            nu_air_m2_s=params.airgap_fluid_nu_m2_s,
            emissivity_eff=params.airgap_emissivity_eff,
            flux_direction=params.flux_direction,
            pr_fluid=params.airgap_fluid_pr,
        )
    r_gap_conv = 1.0 / (h_gap * a_gap)
    r_bore_sleeve = (
        params.stator_bore_sleeve_thickness_m / (params.k_stator_bore_sleeve_w_mk * a_gap)
        if params.stator_bore_sleeve_thickness_m > 0.0
        else 0.0
    )
    _connect(2, 7, 1.0 / (r_gap_conv + r_bore_sleeve))

    # 7: rotor_sleeve <-> 8: rotor_magnet
    _connect(7, 8, 1.0 / (r_slv + r_mag_half_gap))

    # 8: rotor_magnet <-> 9: rotor_hub_shaft (magnet half + adhesive + hub)
    _connect(8, 9, 1.0 / (r_mag_half_hub + params.r_adhesive_k_w + r_hub))

    # Optional rotor end-face cavity convection to housing end-bells
    if params.h_end_cavity_rotor_w_m2k > 0.0:
        a_end_faces = 2.0 * math.pi * max(1e-6, r_end_outer**2 - r_end_inner**2)
        _connect(8, 0, params.h_end_cavity_rotor_w_m2k * a_end_faces)

    # Optional hollow-shaft rotor cooling sink
    if params.h_coolant_shaft_bore_w_m2k > 0.0 and params.shaft_bore_area_m2 > 0.0:
        g_sink[9] = (
            params.h_coolant_shaft_bore_w_m2k * htc_flow_scale * params.shaft_bore_area_m2
        )

    # 10: bearings <-> 9: rotor_hub_shaft & 0: housing
    _connect(10, 9, 1.0 / params.r_bearing_to_shaft_k_w)
    _connect(10, 0, 1.0 / params.r_bearing_to_housing_k_w)

    g_mat = k_int + np.diag(g_sink + g_amb)
    return g_mat, g_sink, g_amb, h_gap


def _build_loss_vector(
    params: LptnParameters,
    losses: LptnLossInputs,
    t_nodes_c: np.ndarray,
    stall_cu_multiplier: float = 1.0,
    em_losses_active: bool = True,
    zero_speed_stall: bool = False,
    br_temp_coef_pct_per_k: float = 0.0,
    t_mag_ref_c: float | None = None,
) -> np.ndarray:
    """Compute temperature-coupled 11-node heat generation vector (W)."""
    p = np.zeros(len(NODE_NAMES), dtype=float)
    if not em_losses_active:
        return p

    torque_iq_scale = 1.0
    if br_temp_coef_pct_per_k != 0.0:
        t_ref_m = 20.0 if t_mag_ref_c is None else t_mag_ref_c
        br_ratio = max(0.3, 1.0 + (br_temp_coef_pct_per_k / 100.0) * (float(t_nodes_c[8]) - t_ref_m))
        torque_iq_scale = 1.0 / (br_ratio**2)

    denom_cu_ref = max(0.2, 1.0 + losses.alpha_cu_per_k * (losses.t_cu_ref_c - 20.0))

    def _p_cu(p_dc_ref: float, p_ac_ref: float, t_c: float) -> float:
        r_ratio = max(0.2, (1.0 + losses.alpha_cu_per_k * (t_c - 20.0)) / denom_cu_ref)
        p_dc = p_dc_ref * r_ratio
        # Zero-speed DC stall has no fundamental AC eddy/proximity excitation
        p_ac = 0.0 if (zero_speed_stall or p_ac_ref <= 0.0) else p_ac_ref * (r_ratio**losses.ac_loss_temp_exponent)
        return (p_dc + p_ac) * stall_cu_multiplier * torque_iq_scale

    p[3] = _p_cu(losses.p_cu_slot_bottom_ref_w, losses.p_cu_ac_slot_bottom_ref_w, float(t_nodes_c[3]))
    p[4] = _p_cu(losses.p_cu_slot_top_ref_w, losses.p_cu_ac_slot_top_ref_w, float(t_nodes_c[4]))
    p[5] = _p_cu(losses.p_cu_ew_de_ref_w, losses.p_cu_ac_ew_de_ref_w, float(t_nodes_c[5]))
    p[6] = _p_cu(losses.p_cu_ew_nde_ref_w, losses.p_cu_ac_ew_nde_ref_w, float(t_nodes_c[6]))
    if zero_speed_stall:
        return p

    p[1] = losses.p_fe_yoke_w
    p[2] = losses.p_fe_teeth_w + 0.5 * losses.p_windage_w
    p[7] = losses.p_rotor_sleeve_w + 0.5 * losses.p_windage_w
    p[8] = losses.p_rotor_magnet_w
    p[9] = losses.p_rotor_hub_w
    p[10] = losses.p_bearing_total_w
    return p


def _wetted_node_indices(params: LptnParameters) -> tuple[int, ...]:
    """Return node indices with active physical liquid/coolant contact."""
    idxs: list[int] = []
    if params.housing_coolant_wetted_area_m2 is not None or params.h_coolant_housing_w_m2k >= 200.0:
        idxs.append(0)
    if params.h_coolant_in_slot_w_m2k > 0.0 and params.in_slot_cooled_area_m2 > 0.0:
        idxs.extend((3, 4))
    if params.h_coolant_ew_de_w_m2k > 0.0:
        idxs.append(5)
    if params.h_coolant_ew_nde_w_m2k > 0.0:
        idxs.append(6)
    if params.h_coolant_shaft_bore_w_m2k > 0.0 and params.shaft_bore_area_m2 > 0.0:
        idxs.append(9)
    return tuple(idxs)


def _sink_weights(params: LptnParameters) -> np.ndarray:
    w = np.full(len(NODE_NAMES), 0.5, dtype=float)
    w[5] = 0.0
    if params.end_winding_cooling_topology == "parallel_inlet":
        w[6] = 0.0
    else:
        w[6] = 1.0
    return w


def _coupled_coolant_state(
    params: LptnParameters,
    t_nodes_c: np.ndarray,
    g_sink: np.ndarray,
    flow_factor: float = 1.0,
) -> tuple[CoolantCircuitResult, np.ndarray]:
    """Solve coupled coolant energy balance without violating the 2nd Law at low flow."""
    flow = max(1e-7, params.coolant_flow_rate_m3_s * max(flow_factor, 1e-4))
    m_dot = params.coolant_density_kg_m3 * flow
    w = _sink_weights(params)
    denom = m_dot * params.coolant_specific_heat_j_kgk + float(np.sum(g_sink * w))
    numer = float(np.sum(g_sink * (t_nodes_c - params.coolant_inlet_temp_c)))
    delta_t = numer / max(denom, 1e-9)
    p_rejected = m_dot * params.coolant_specific_heat_j_kgk * delta_t
    coolant = coolant_energy_balance(
        p_rejected_w=p_rejected,
        coolant_inlet_temp_c=params.coolant_inlet_temp_c,
        flow_rate_m3_s=flow,
        density_kg_m3=params.coolant_density_kg_m3,
        specific_heat_j_kgk=params.coolant_specific_heat_j_kgk,
        dynamic_viscosity_pa_s=params.coolant_viscosity_pa_s,
        hydraulic_diameter_m=params.coolant_channel_dh_m,
        channel_length_m=params.coolant_channel_length_m,
        n_parallel_channels=params.coolant_parallel_channels,
        channel_cross_section_area_m2=params.coolant_channel_cross_section_area_m2,
        laminar_poiseuille_f_re=params.coolant_laminar_poiseuille_f_re,
    )
    t_sink = params.coolant_inlet_temp_c + w * coolant.delta_t_coolant_k
    return coolant, t_sink


def _sink_temp_vector(params: LptnParameters, coolant: CoolantCircuitResult) -> np.ndarray:
    """Map inlet, mean, and outlet coolant temperatures to the 11 LPTN nodes."""
    return params.coolant_inlet_temp_c + _sink_weights(params) * coolant.delta_t_coolant_k


def _check_thermal_limits(
    params: LptnParameters,
    t_winding_max: float,
    t_magnet_max: float,
    t_sleeve_max: float,
    t_bearing_max: float,
    coolant_out_c: float | None = None,
    t_housing_c: float | None = None,
    wetted_node_temps_c: Sequence[float] | None = None,
) -> list[str]:
    violations: list[str] = []
    if t_winding_max > params.max_winding_hotspot_c:
        violations.append(
            f"Winding hotspot {t_winding_max:.1f} C > max_winding_hotspot_c {params.max_winding_hotspot_c:.1f} C."
        )
    if t_magnet_max > params.t_magnet_max_c:
        violations.append(
            f"Magnet temperature {t_magnet_max:.1f} C > t_magnet_max_c {params.t_magnet_max_c:.1f} C."
        )
    if params.max_sleeve_temp_c is not None and t_sleeve_max > params.max_sleeve_temp_c:
        violations.append(
            f"Sleeve temperature {t_sleeve_max:.1f} C > max_sleeve_temp_c {params.max_sleeve_temp_c:.1f} C."
        )
    if params.max_bearing_temp_c is not None and t_bearing_max > params.max_bearing_temp_c:
        violations.append(
            f"Bearing temperature {t_bearing_max:.1f} C > max_bearing_temp_c {params.max_bearing_temp_c:.1f} C."
        )
    if params.max_adhesive_tg_c is not None and t_magnet_max > params.max_adhesive_tg_c:
        violations.append(
            f"Magnet adhesive temp {t_magnet_max:.1f} C > max_adhesive_tg_c {params.max_adhesive_tg_c:.1f} C."
        )
    if params.coolant_max_bulk_temp_c is not None and coolant_out_c is not None:
        if coolant_out_c > params.coolant_max_bulk_temp_c:
            violations.append(
                f"Coolant outlet {coolant_out_c:.1f} C > boiling/bulk limit {params.coolant_max_bulk_temp_c:.1f} C."
            )
    if params.coolant_max_wall_film_temp_c is not None:
        if wetted_node_temps_c:
            t_wall_max = max(wetted_node_temps_c)
        elif t_housing_c is not None:
            t_wall_max = t_housing_c
        else:
            t_wall_max = t_winding_max
        if t_wall_max > params.coolant_max_wall_film_temp_c:
            violations.append(
                f"Wetted wall film {t_wall_max:.1f} C > coolant coking/film limit {params.coolant_max_wall_film_temp_c:.1f} C."
            )
    return violations


def solve_lptn_steady_state(
    params: LptnParameters,
    losses: LptnLossInputs,
    max_iterations: int = 100,
    tol_k: float = 1e-5,
    br_temp_coef_pct_per_k: float = 0.0,
    t_mag_ref_c: float | None = None,
) -> LptnSteadyStateResult:
    """Solve coupled R_Cu(T) + Br(T) + coolant-delta-T 11-node LPTN to steady state."""
    t_vec = np.full(len(NODE_NAMES), params.coolant_inlet_temp_c + 40.0, dtype=float)
    runaway = False
    iters = 0
    h_gap = 0.0
    g_mat = np.eye(len(NODE_NAMES))
    g_sink = np.zeros(len(NODE_NAMES))
    g_amb = np.zeros(len(NODE_NAMES))
    p_vec = np.zeros(len(NODE_NAMES))
    t_amb = params.t_ambient_c if params.t_ambient_c is not None else 0.0
    coolant, t_sink = _coupled_coolant_state(params, t_vec, g_sink)

    for it in range(1, max_iterations + 1):
        iters = it
        t_gap_est = 0.5 * float(t_vec[2] + t_vec[7])
        g_mat, g_sink, g_amb, h_gap = _build_lptn_conductance(params, losses.speed_rpm, t_gap_est)
        p_vec = _build_loss_vector(
            params,
            losses,
            t_vec,
            br_temp_coef_pct_per_k=br_temp_coef_pct_per_k,
            t_mag_ref_c=t_mag_ref_c,
        )
        coolant, t_sink = _coupled_coolant_state(params, t_vec, g_sink)
        rhs = p_vec + g_sink * t_sink + g_amb * t_amb
        t_solved = linalg_solve(g_mat, rhs, assume_a="pos")

        if np.max(t_solved) > 1000.0 or not np.all(np.isfinite(t_solved)):
            runaway = True
            t_vec = t_solved
            break

        diff = float(np.max(np.abs(t_solved - t_vec)))
        t_vec = 0.8 * t_solved + 0.2 * t_vec
        if diff < tol_k:
            p_vec = _build_loss_vector(
                params,
                losses,
                t_vec,
                br_temp_coef_pct_per_k=br_temp_coef_pct_per_k,
                t_mag_ref_c=t_mag_ref_c,
            )
            coolant, t_sink = _coupled_coolant_state(params, t_vec, g_sink)
            t_vec = linalg_solve(g_mat, p_vec + g_sink * t_sink + g_amb * t_amb, assume_a="pos")
            p_vec = _build_loss_vector(
                params,
                losses,
                t_vec,
                br_temp_coef_pct_per_k=br_temp_coef_pct_per_k,
                t_mag_ref_c=t_mag_ref_c,
            )
            coolant, t_sink = _coupled_coolant_state(params, t_vec, g_sink)
            break
    else:
        runaway = True

    p_gen = float(np.sum(p_vec))
    p_rej_coolant = float(np.sum(g_sink * (t_vec - t_sink)))
    p_rej_ambient = float(np.sum(g_amb * (t_vec - t_amb)))
    p_rej = p_rej_coolant + p_rej_ambient
    rel_err = abs(p_gen - p_rej) / max(abs(p_gen), 1.0)

    temps = {name: float(t_vec[idx]) for idx, name in enumerate(NODE_NAMES)}
    p_slot_active = float(p_vec[3] + p_vec[4])
    dt_slot_off = slot_hotspot_offset_k(
        p_slot_active,
        params.num_slots,
        params.slot_width_m,
        params.slot_height_m,
        params.stack_length_m,
        params.k_slot_transverse_w_mk,
    )
    t_wdg_max = max(
        temps["slot_cu_bottom"] + dt_slot_off,
        temps["slot_cu_top"] + dt_slot_off,
        temps["end_winding_de"],
        temps["end_winding_nde"],
    )
    delta_top_bot = temps["slot_cu_top"] - temps["slot_cu_bottom"]

    violations: list[str] = []
    if runaway:
        violations.append("LPTN thermal runaway / non-convergence detected.")
    if rel_err >= 1e-4:
        violations.append(f"LPTN energy balance error {rel_err:.2e} >= 1e-4.")
    wetted_temps = [float(t_vec[i]) for i in _wetted_node_indices(params)]
    violations.extend(
        _check_thermal_limits(
            params,
            t_winding_max=t_wdg_max,
            t_magnet_max=temps["rotor_magnet"],
            t_sleeve_max=temps["rotor_sleeve"],
            t_bearing_max=temps["bearings"],
            coolant_out_c=coolant.t_coolant_out_c,
            t_housing_c=temps["housing"],
            wetted_node_temps_c=wetted_temps,
        )
    )

    return LptnSteadyStateResult(
        temperatures_c=temps,
        t_winding_hotspot_c=t_wdg_max,
        t_slot_top_vs_bottom_delta_k=delta_top_bot,
        t_magnet_c=temps["rotor_magnet"],
        t_sleeve_c=temps["rotor_sleeve"],
        t_bearing_c=temps["bearings"],
        coolant=coolant,
        h_airgap_total_w_m2k=h_gap,
        p_generated_total_w=p_gen,
        p_rejected_total_w=p_rej,
        energy_balance_rel_error=rel_err,
        iterations=iters,
        thermal_runaway=runaway,
        violations=tuple(violations),
        passed=len(violations) == 0,
        p_rejected_ambient_w=p_rej_ambient,
    )


def solve_lptn_transient(
    params: LptnParameters,
    losses: LptnLossInputs,
    initial_temperatures_c: dict[str, float],
    duration_s: float,
    scenario: Literal["peak_pulse", "locked_rotor_stall", "heat_soak_back"] = "peak_pulse",
    stall_phase_loss_multiplier: float = 2.0,
    stall_coolant_flow_factor: float = 0.5,
    soak_coolant_flow_factor: float = 0.05,
    n_output_points: int = 50,
    single_phase_stall_concentration: bool = False,
    num_phases: Literal[3, 6] = 3,
    br_temp_coef_pct_per_k: float = 0.0,
    t_mag_ref_c: float | None = None,
) -> LptnTransientResult:
    """Integrate stiff 11-node LPTN ODE (Radau) for peak pulse, stall, or heat soak-back."""
    if duration_s <= 0.0 or n_output_points < 2:
        raise ValueError("duration_s must be > 0 and n_output_points >= 2.")
    if scenario not in ("peak_pulse", "locked_rotor_stall", "heat_soak_back"):
        raise ValueError(f"Unsupported transient scenario: {scenario!r}")
    if num_phases not in (3, 6):
        raise ValueError("num_phases must be 3 or 6.")
    if len(params.capacitances_j_k) != len(NODE_NAMES):
        raise ValueError(f"capacitances_j_k must have length {len(NODE_NAMES)}.")

    c_vec = np.asarray(params.capacitances_j_k, dtype=float).copy()
    y0 = np.array([initial_temperatures_c[name] for name in NODE_NAMES], dtype=float)

    zero_stall = False
    cu_frac = 1.0
    if scenario == "peak_pulse":
        flow_fac = 1.0
        stagnant = False
        stall_mult = 1.0
        em_active = True
        speed = losses.speed_rpm
    elif scenario == "locked_rotor_stall":
        flow_fac = stall_coolant_flow_factor
        stagnant = True
        em_active = True
        speed = 0.0
        zero_stall = True
        if single_phase_stall_concentration:
            # Active single-phase DC stall concentrates stall_phase_loss_multiplier*cu_frac loss into cu_frac of copper
            cu_frac = 1.0 / num_phases
            c_vec[3:7] = c_vec[3:7] * cu_frac
            stall_mult = stall_phase_loss_multiplier * cu_frac
        else:
            stall_mult = 1.0
    else:
        flow_fac = soak_coolant_flow_factor
        stagnant = True
        stall_mult = 0.0
        em_active = False
        speed = 0.0

    t_amb = params.t_ambient_c if params.t_ambient_c is not None else 0.0

    def _ode_rhs(_t: float, y: np.ndarray) -> np.ndarray:
        t_gap_est = 0.5 * float(y[2] + y[7])
        g_mat, g_sink, g_amb, _ = _build_lptn_conductance(
            params,
            speed_rpm=speed,
            t_airgap_est_c=t_gap_est,
            coolant_flow_factor=flow_fac,
            stagnant_airgap=stagnant,
            cu_active_fraction=cu_frac,
        )
        p_vec = _build_loss_vector(
            params,
            losses,
            y,
            stall_cu_multiplier=stall_mult,
            em_losses_active=em_active,
            zero_speed_stall=zero_stall,
            br_temp_coef_pct_per_k=br_temp_coef_pct_per_k,
            t_mag_ref_c=t_mag_ref_c,
        )
        _, t_sink = _coupled_coolant_state(params, y, g_sink, flow_factor=flow_fac)
        q_net = p_vec + g_sink * t_sink + g_amb * t_amb - g_mat @ y
        return q_net / c_vec

    t_eval = np.linspace(0.0, duration_s, n_output_points)
    sol = solve_ivp(_ode_rhs, (0.0, duration_s), y0, method="Radau", t_eval=t_eval, rtol=1e-6, atol=1e-8)
    if not sol.success:
        raise RuntimeError(f"Transient LPTN solver failed: {sol.message}")

    final_temps = {name: float(sol.y[idx, -1]) for idx, name in enumerate(NODE_NAMES)}
    peak_temps = {name: float(np.max(sol.y[idx, :])) for idx, name in enumerate(NODE_NAMES)}
    dt_slot_peak_off = 0.0
    if em_active:
        for k in range(sol.y.shape[1]):
            p_k = _build_loss_vector(
                params,
                losses,
                sol.y[:, k],
                stall_cu_multiplier=stall_mult,
                em_losses_active=em_active,
                zero_speed_stall=zero_stall,
                br_temp_coef_pct_per_k=br_temp_coef_pct_per_k,
                t_mag_ref_c=t_mag_ref_c,
            )
            p_slot_k = float(p_k[3] + p_k[4]) / max(cu_frac, 1e-6)
            dt_slot_peak_off = max(
                dt_slot_peak_off,
                slot_hotspot_offset_k(
                    p_slot_k,
                    params.num_slots,
                    params.slot_width_m,
                    params.slot_height_m,
                    params.stack_length_m,
                    params.k_slot_transverse_w_mk,
                ),
            )
    t_wdg_pk = max(
        peak_temps["slot_cu_bottom"] + dt_slot_peak_off,
        peak_temps["slot_cu_top"] + dt_slot_peak_off,
        peak_temps["end_winding_de"],
        peak_temps["end_winding_nde"],
    )

    _, g_sink_ref, _, _ = _build_lptn_conductance(
        params,
        speed_rpm=speed,
        t_airgap_est_c=0.5 * float(peak_temps["stator_teeth"] + peak_temps["rotor_sleeve"]),
        coolant_flow_factor=flow_fac,
        stagnant_airgap=stagnant,
        cu_active_fraction=cu_frac,
    )
    coolant_out_peak = params.coolant_inlet_temp_c
    for k in range(sol.y.shape[1]):
        c_state, _ = _coupled_coolant_state(params, sol.y[:, k], g_sink_ref, flow_factor=flow_fac)
        coolant_out_peak = max(coolant_out_peak, c_state.t_coolant_out_c)
    wetted_peak_temps = [peak_temps[NODE_NAMES[i]] for i in _wetted_node_indices(params)]

    violations = _check_thermal_limits(
        params,
        t_winding_max=t_wdg_pk,
        t_magnet_max=peak_temps["rotor_magnet"],
        t_sleeve_max=peak_temps["rotor_sleeve"],
        t_bearing_max=peak_temps["bearings"],
        coolant_out_c=coolant_out_peak,
        t_housing_c=peak_temps["housing"],
        wetted_node_temps_c=wetted_peak_temps,
    )

    return LptnTransientResult(
        scenario=scenario,
        times_s=tuple(float(t) for t in sol.t),
        final_temperatures_c=final_temps,
        peak_temperatures_c=peak_temps,
        t_winding_peak_c=t_wdg_pk,
        t_magnet_peak_c=peak_temps["rotor_magnet"],
        t_sleeve_peak_c=peak_temps["rotor_sleeve"],
        t_bearing_peak_c=peak_temps["bearings"],
        violations=tuple(violations),
        passed=len(violations) == 0,
        coolant_out_peak_c=coolant_out_peak,
    )


def solve_lptn_duty_cycle(
    params: LptnParameters,
    schedule: Sequence[tuple[float, LptnLossInputs]],
    initial_temperatures_c: dict[str, float],
    n_cycles: int = 1,
    points_per_segment: int = 20,
    br_temp_coef_pct_per_k: float = 0.0,
    t_mag_ref_c: float | None = None,
    converge_periodic: bool = False,
    periodic_tol_k: float = 0.5,
    max_periodic_cycles: int = 30,
) -> LptnTransientResult:
    """Integrate periodic multi-segment drive/regen mission duty cycle in 11-node LPTN."""
    if not schedule or n_cycles < 1 or points_per_segment < 2 or periodic_tol_k <= 0.0 or max_periodic_cycles < 1:
        raise ValueError("Invalid duty cycle schedule, cycle counts, or convergence settings.")

    curr_temps = dict(initial_temperatures_c)
    all_times: list[float] = []
    peak_temps = dict(initial_temperatures_c)
    t_offset = 0.0
    coolant_out_peak = params.coolant_inlet_temp_c

    t_wdg_pk = -1e9
    periodic_converged = not converge_periodic
    last_max_drift = float("inf")
    total_iters = max(n_cycles, max_periodic_cycles) if converge_periodic else n_cycles
    for cyc_idx in range(total_iters):
        cycle_start_temps = dict(curr_temps)
        for seg_dur, seg_losses in schedule:
            res = solve_lptn_transient(
                params,
                seg_losses,
                curr_temps,
                duration_s=seg_dur,
                scenario="peak_pulse",
                n_output_points=points_per_segment,
                br_temp_coef_pct_per_k=br_temp_coef_pct_per_k,
                t_mag_ref_c=t_mag_ref_c,
            )
            all_times.extend(t_offset + t for t in res.times_s)
            t_offset += seg_dur
            curr_temps = dict(res.final_temperatures_c)
            t_wdg_pk = max(t_wdg_pk, res.t_winding_peak_c)
            if res.coolant_out_peak_c is not None:
                coolant_out_peak = max(coolant_out_peak, res.coolant_out_peak_c)
            for k, v in res.peak_temperatures_c.items():
                peak_temps[k] = max(peak_temps[k], v)
        if converge_periodic:
            last_max_drift = max(abs(curr_temps[n] - cycle_start_temps[n]) for n in NODE_NAMES)
            if (cyc_idx + 1 >= n_cycles) and (last_max_drift <= periodic_tol_k):
                periodic_converged = True
                break

    wetted_peak_temps = [peak_temps[NODE_NAMES[i]] for i in _wetted_node_indices(params)]
    violations = _check_thermal_limits(
        params,
        t_winding_max=t_wdg_pk,
        t_magnet_max=peak_temps["rotor_magnet"],
        t_sleeve_max=peak_temps["rotor_sleeve"],
        t_bearing_max=peak_temps["bearings"],
        coolant_out_c=coolant_out_peak,
        t_housing_c=peak_temps["housing"],
        wetted_node_temps_c=wetted_peak_temps,
    )
    if converge_periodic and not periodic_converged:
        violations.append(
            f"Duty-cycle periodic steady state did not converge within {max_periodic_cycles} cycles "
            f"(max drift {last_max_drift:.2f} K > tol {periodic_tol_k:.2f} K)."
        )
    return LptnTransientResult(
        scenario="duty_cycle",
        times_s=tuple(all_times),
        final_temperatures_c=curr_temps,
        peak_temperatures_c=peak_temps,
        t_winding_peak_c=t_wdg_pk,
        t_magnet_peak_c=peak_temps["rotor_magnet"],
        t_sleeve_peak_c=peak_temps["rotor_sleeve"],
        t_bearing_peak_c=peak_temps["bearings"],
        violations=tuple(violations),
        passed=len(violations) == 0,
        coolant_out_peak_c=coolant_out_peak,
    )


def evaluate_coolant_onb_and_chf_margin(
    p_wall_w: float,
    wetted_area_m2: float,
    t_wall_c: float,
    system_pressure_pa: float = 1.5e5,
    fluid_family: Literal["water_glycol", "dielectric_oil"] = "water_glycol",
    q_chf_w_m2: float | None = None,
    t_sat_override_c: float | None = None,
) -> CoolantBoilingAudit:
    """Evaluate Bergles-Rohsenow subcooled Onset of Nucleate Boiling (ONB) and CHF margin."""
    if p_wall_w < 0.0 or wetted_area_m2 <= 0.0 or system_pressure_pa <= 0.0:
        raise ValueError("p_wall_w >= 0, wetted_area_m2 > 0, and system_pressure_pa > 0 required.")
    if fluid_family not in ("water_glycol", "dielectric_oil"):
        raise ValueError(f"Unsupported fluid_family: {fluid_family!r}")

    q_flux = p_wall_w / wetted_area_m2
    p_bar = max(0.2, system_pressure_pa / 1.0e5)
    if t_sat_override_c is not None:
        t_sat = t_sat_override_c
    elif fluid_family == "water_glycol":
        t_sat = 107.0 + 24.0 * math.log(p_bar)
    else:
        t_sat = 210.0 + 18.0 * math.log(p_bar)

    if q_flux > 0.0:
        exp_br = 0.463 * (p_bar**0.0234)
        delta_t_onb = 0.556 * ((q_flux / (1082.0 * (p_bar**1.156))) ** exp_br)
    else:
        delta_t_onb = 0.0
    t_onb = t_sat + delta_t_onb

    chf_lim = (8.0e5 if fluid_family == "water_glycol" else 2.5e5) if q_chf_w_m2 is None else q_chf_w_m2
    chf_ratio = q_flux / max(chf_lim, 1.0)
    violations: list[str] = []
    if t_wall_c >= t_onb:
        violations.append(f"Wall temp {t_wall_c:.1f} C >= ONB threshold {t_onb:.1f} C (nucleate boiling risk).")
    if chf_ratio >= 0.5:
        violations.append(f"Wall heat flux {q_flux/1e3:.1f} kW/m^2 >= 50% CHF limit ({chf_lim/1e3:.1f} kW/m^2).")

    return CoolantBoilingAudit(
        wall_heat_flux_w_m2=q_flux,
        t_sat_c=t_sat,
        delta_t_onb_k=delta_t_onb,
        t_wall_onb_c=t_onb,
        chf_ratio=chf_ratio,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )
