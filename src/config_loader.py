"""Strict Pydantic v2 loader and physics invariant validator for design_requirements.json (v2.3)."""

from __future__ import annotations

import json
import math
import warnings
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Literal, Optional

from pydantic import BaseModel, ConfigDict, Field, model_validator


class StrictBaseModel(BaseModel):
    """Base model forbidding undeclared fields to catch typos loudly."""

    model_config = ConfigDict(extra="forbid", frozen=False)


class ProjectMetadata(StrictBaseModel):
    project_name: str = Field(min_length=1)
    version: str = Field(min_length=1)
    schema_version: Literal["2.3"]
    status: Literal["EXAMPLE", "DRAFT", "FROZEN_BASE", "DESIGN_FREEZE"]
    timestamp_utc: datetime


class LibraryProvenance(StrictBaseModel):
    upstream_repo: Optional[str] = Field(default=None, min_length=1)
    upstream_commit_sha: Optional[str] = Field(default=None, min_length=1)
    library_lock_file: Optional[str] = Field(default=None, min_length=1)


class MachineTopology(StrictBaseModel):
    flux_direction: Literal["radial_inner_rotor", "radial_outer_rotor"]
    rotor_type: Literal["spm_halbach", "spm_radial", "ipm_v", "ipm_delta", "ipm_flat"]
    winding_type: Literal["distributed", "fractional_slot_concentrated"]
    axial_skew_steps: int = Field(default=1, ge=1)
    total_skew_angle_mech_deg: float = Field(default=0.0, ge=0.0)


class RegulatoryEnvelope(StrictBaseModel):
    max_outer_diameter_m: float = Field(gt=0)
    stator_housing_radial_thickness_m: float = Field(ge=0)
    max_axial_length_m: float = Field(gt=0)
    max_active_mass_kg: float = Field(gt=0)
    base_speed_rpm: float = Field(gt=0)
    max_operating_speed_rpm: float = Field(gt=0)
    overspeed_factor: float = Field(ge=1.0)
    t_ambient_min_c: float
    t_ambient_max_c: Optional[float] = None
    min_steel_lamination_thickness_m: float = Field(gt=0)
    mechanical_airgap_min_m: float = Field(gt=0)
    non_active_axial_allowance_m: float = Field(default=0.0, ge=0.0)
    operating_altitude_m: float = Field(default=0.0, ge=0.0)
    banned_materials: list[str]


class OperatingPoint(StrictBaseModel):
    point_id: str = Field(min_length=1)
    speed_rpm: float = Field(gt=0)
    torque_nm: float
    weight: float = Field(gt=0)
    mode: Literal["drive", "regen"]


class DutyCycleAndObjectives(StrictBaseModel):
    continuous_active_power_w: float = Field(gt=0)
    peak_regen_power_w: float = Field(gt=0)
    peak_pulse_duration_s: float = Field(gt=0)
    operating_points: list[OperatingPoint] = Field(min_length=1)
    mass_equivalence_kg_per_kw_loss: float = Field(ge=0)
    housing_mass_overhead_ratio: float = Field(ge=0)


class InverterLossModel(StrictBaseModel):
    r_ds_on_ohm: float = Field(gt=0)
    e_sw_total_j_at_ref: float = Field(ge=0)
    v_ref_v: float = Field(gt=0)
    i_ref_a: float = Field(gt=0)


class ElectricalOperatingLimits(StrictBaseModel):
    v_dc_bus_nominal_v: float = Field(gt=0)
    v_dc_bus_max_v: float = Field(gt=0)
    v_dc_bus_min_v: float = Field(gt=0)
    i_phase_max_arms: float = Field(gt=0)
    i_phase_cont_arms: float = Field(gt=0)
    f_switching_pwm_hz: float = Field(gt=0)
    inverter_modulation_index_max: float = Field(gt=0, le=1.103)
    min_pwm_to_fund_ratio: float = Field(ge=6.0)
    ucg_safe_state: Literal["active_short_circuit", "active_open_circuit"]
    pdiv_min_v_pk: float = Field(gt=0)
    peak_active_power_w: float = Field(gt=0)
    num_phases: Literal[3, 6]
    winding_set_shift_deg: float = Field(ge=0)
    max_voltage_overshoot_factor: float = Field(default=1.6, ge=1.0, le=2.5)
    min_power_factor_rated: Optional[float] = Field(default=None, gt=0.0, le=1.0)
    inverter_loss_model: Optional[InverterLossModel] = None


class ReferenceCoreLoss(StrictBaseModel):
    b_peak_t: float = Field(gt=0)
    frequency_hz: float = Field(gt=0)
    loss_w_kg: float = Field(gt=0)


class StatorSteel(StrictBaseModel):
    catalog_id: Optional[str] = None
    grade_name: str = Field(min_length=1)
    lamination_thickness_m: float = Field(gt=0)
    stacking_factor_kst: float = Field(gt=0, le=1.0)
    mass_density_kg_m3: float = Field(gt=0)
    electrical_resistivity_ohm_m: Optional[float] = Field(default=None, gt=0)
    b_saturation_knee_t: float = Field(
        gt=0,
        description=(
            "Lamination B-H saturation knee (T) where incremental permeability rolls off steeply "
            "(NOT full saturation polarization J_s at 16-40 kA/m). Gate 7 holds Core Magnetic Saturation "
            "at PENDING if peak-load FEA bulk tooth or yoke B_steel exceeds this knee until confirmed."
        ),
    )
    reference_core_loss: ReferenceCoreLoss
    core_loss_build_factor: float = Field(ge=1.0)


class RotorCoreAndShaft(StrictBaseModel):
    catalog_id: Optional[str] = None
    core_material_name: str = Field(min_length=1)
    is_magnetic: bool
    mass_density_kg_m3: float = Field(gt=0)
    yield_strength_pa: float = Field(gt=0)
    youngs_modulus_pa: float = Field(gt=0)
    cte_per_k: float
    shaft_material_name: str = Field(min_length=1)
    shaft_youngs_modulus_pa: float = Field(gt=0)
    shaft_yield_strength_pa: float = Field(gt=0)
    shaft_inner_diameter_m: float = Field(ge=0)
    shaft_outer_diameter_min_m: float = Field(gt=0)
    bearing_span_m: Optional[float] = Field(default=None, gt=0)
    bearing_radial_stiffness_n_m: Optional[float] = Field(default=None, gt=0)
    housing_material_name: Optional[str] = Field(default=None, min_length=1)
    housing_cte_per_k: Optional[float] = None
    housing_yield_strength_pa: Optional[float] = Field(default=None, gt=0)
    shaft_ultimate_strength_pa: Optional[float] = Field(default=None, gt=0)
    shaft_mass_density_kg_m3: Optional[float] = Field(default=None, gt=0)
    overhang_length_m: Optional[float] = Field(default=None, gt=0)
    bearing_min_l10h_hours: Optional[float] = Field(default=None, gt=0)
    sc_mech_safety_factor_min: Optional[float] = Field(default=None, ge=1.0)


class PermanentMagnet(StrictBaseModel):
    catalog_id: Optional[str] = None
    grade_name: str = Field(min_length=1)
    mass_density_kg_m3: float = Field(gt=0)
    remanence_br_20c_t: float = Field(gt=0)
    coercivity_hcj_20c_a_m: float = Field(gt=0)
    t_magnet_max_c: float
    remanence_br_tmax_t: float = Field(gt=0)
    coercivity_hcj_tmax_a_m: float = Field(gt=0)
    knee_field_hk_tmax_a_m: Optional[float] = Field(default=None, gt=0)
    recoil_permeability_mu_r: float = Field(default=1.05, ge=1.0, le=1.3)
    temp_coef_br_pct_per_k: float
    temp_coef_hcj_pct_per_k: float
    electrical_resistivity_ohm_m: float = Field(gt=0)
    max_continuous_temp_c: float
    axial_segment_length_m: Optional[float] = Field(default=None, gt=0)
    youngs_modulus_pa: Optional[float] = Field(default=None, gt=0)
    cte_parallel_per_k: Optional[float] = None
    cte_perp_per_k: Optional[float] = None
    compressive_strength_pa: Optional[float] = Field(default=None, gt=0)
    flexural_strength_pa: Optional[float] = Field(default=None, gt=0)


class RotorSleeve(StrictBaseModel):
    catalog_id: Optional[str] = None
    material_type: str = Field(min_length=1)
    mass_density_kg_m3: float = Field(gt=0)
    allowable_hoop_stress_pa: float = Field(gt=0)
    youngs_modulus_hoop_pa: float = Field(gt=0)
    cte_hoop_per_k: float
    max_operating_temp_c: float
    safety_factor_min: float = Field(ge=1.2)
    radial_thickness_m: Optional[float] = Field(gt=0)
    youngs_modulus_radial_pa: Optional[float] = Field(default=None, gt=0)
    cte_radial_per_k: Optional[float] = None
    allowable_radial_tensile_stress_pa: Optional[float] = Field(default=None, gt=0)
    electrical_resistivity_hoop_ohm_m: Optional[float] = Field(default=None, gt=0)
    cure_temp_c: Optional[float] = None


class WindingAndCooling(StrictBaseModel):
    conductor_type: Literal["compacted_litz", "hairpin", "stranded"]
    winding_connection: Literal["star_isolated", "star_grounded", "delta"]
    parallel_paths_max: Optional[int] = Field(ge=1)
    strand_or_bar_height_m: Optional[float] = Field(gt=0)
    slot_liner_thickness_m: float = Field(ge=0)
    phase_separator_thickness_m: float = Field(ge=0)
    wedge_height_m: float = Field(ge=0)
    packing_efficiency_max: float = Field(gt=0, le=1.0)
    end_winding_overhang_est_m: float = Field(ge=0)
    cooling_method: str = Field(min_length=1)
    coolant_type: str = Field(min_length=1)
    coolant_inlet_temp_c: float
    insulation_temp_class_c: float = Field(gt=0)
    max_winding_hotspot_c: float = Field(gt=0)
    max_current_density_a_m2: float = Field(gt=0)
    max_peak_current_density_a_m2: Optional[float] = Field(default=None, gt=0)
    in_slot_cooling_area_fraction: float = Field(default=0.0, ge=0.0, le=0.5)
    stator_bore_sleeve_thickness_m: float = Field(default=0.0, ge=0.0, le=0.005)
    coolant_flow_rate_m3_s: Optional[float] = Field(default=None, gt=0)
    coolant_specific_heat_j_kgk: Optional[float] = Field(default=None, gt=0)
    coolant_density_kg_m3: Optional[float] = Field(default=None, gt=0)
    max_bearing_temp_c: Optional[float] = Field(default=None, gt=0)
    max_adhesive_tg_c: Optional[float] = Field(default=None, gt=0)
    coolant_max_bulk_temp_c: Optional[float] = None
    coolant_max_wall_film_temp_c: Optional[float] = None
    coils_per_slot_layers: Optional[Literal[1, 2]] = None


class DemagnetizationFaultCase(StrictBaseModel):
    case_id: str = Field(min_length=1)
    current_source: Literal["fixed_vector", "solve_transient_ode"]
    i_d_pk_a: Optional[float]
    i_q_pk_a: Optional[float]
    rotor_temp_c: float
    stator_temp_c: float


class DesignRequirements(StrictBaseModel):
    """Top-level validated design requirements contract (schema v2.3)."""

    project_metadata: ProjectMetadata
    library_provenance: Optional[LibraryProvenance] = None
    machine_topology: MachineTopology
    regulatory_envelope: RegulatoryEnvelope
    duty_cycle_and_objectives: DutyCycleAndObjectives
    electrical_operating_limits: ElectricalOperatingLimits
    stator_steel: StatorSteel
    rotor_core_and_shaft: RotorCoreAndShaft
    permanent_magnet: PermanentMagnet
    rotor_sleeve: Optional[RotorSleeve]
    winding_and_cooling: WindingAndCooling
    demagnetization_fault_cases: list[DemagnetizationFaultCase] = Field(min_length=6)
    open_parameters_for_sweep: list[str]

    @model_validator(mode="after")
    def _check_cross_field_invariants(self) -> "DesignRequirements":
        env = self.regulatory_envelope
        duty = self.duty_cycle_and_objectives
        elec = self.electrical_operating_limits
        rotor = self.rotor_core_and_shaft
        mag = self.permanent_magnet
        wind = self.winding_and_cooling
        topo = self.machine_topology

        if not (elec.v_dc_bus_min_v <= elec.v_dc_bus_nominal_v <= elec.v_dc_bus_max_v):
            raise ValueError("DC-bus limits must satisfy min <= nominal <= max.")
        if env.max_outer_diameter_m <= 2.0 * env.stator_housing_radial_thickness_m:
            raise ValueError("max_outer_diameter_m must exceed 2 * stator_housing_radial_thickness_m.")
        if env.base_speed_rpm > env.max_operating_speed_rpm:
            raise ValueError("base_speed_rpm cannot exceed max_operating_speed_rpm.")
        if self.stator_steel.lamination_thickness_m < env.min_steel_lamination_thickness_m:
            raise ValueError("stator_steel.lamination_thickness_m violates min_steel_lamination_thickness_m floor.")
        if duty.continuous_active_power_w > elec.peak_active_power_w:
            raise ValueError("continuous_active_power_w cannot exceed peak_active_power_w.")
        for op in duty.operating_points:
            if op.speed_rpm > env.max_operating_speed_rpm:
                raise ValueError(f"{op.point_id}: speed_rpm {op.speed_rpm} exceeds max_operating_speed_rpm.")
            p_op_w = abs(op.torque_nm) * (op.speed_rpm * 2.0 * math.pi / 60.0)
            if op.mode == "drive":
                if op.torque_nm < 0.0:
                    raise ValueError(f"{op.point_id}: drive operating point cannot have negative torque.")
                if p_op_w > elec.peak_active_power_w * 1.01:
                    raise ValueError(f"{op.point_id}: drive power {p_op_w:.0f} W exceeds peak_active_power_w.")
            else:
                if op.torque_nm > 0.0:
                    raise ValueError(f"{op.point_id}: regen operating point cannot have positive torque.")
                if p_op_w > duty.peak_regen_power_w * 1.01:
                    raise ValueError(f"{op.point_id}: regen power {p_op_w:.0f} W exceeds peak_regen_power_w.")
        if elec.i_phase_cont_arms > elec.i_phase_max_arms:
            raise ValueError("i_phase_cont_arms cannot exceed i_phase_max_arms.")
        if wind.max_winding_hotspot_c > wind.insulation_temp_class_c:
            raise ValueError("max_winding_hotspot_c cannot exceed insulation_temp_class_c.")
        if (
            wind.max_peak_current_density_a_m2 is not None
            and wind.max_peak_current_density_a_m2 < wind.max_current_density_a_m2
        ):
            raise ValueError("max_peak_current_density_a_m2 cannot be lower than max_current_density_a_m2.")
        if mag.t_magnet_max_c > mag.max_continuous_temp_c:
            raise ValueError("t_magnet_max_c cannot exceed max_continuous_temp_c.")
        br_lin = mag.remanence_br_20c_t * (1.0 + (mag.temp_coef_br_pct_per_k / 100.0) * (mag.t_magnet_max_c - 20.0))
        if br_lin <= 0.0 or abs(mag.remanence_br_tmax_t - br_lin) / br_lin > 0.15:
            raise ValueError(
                f"permanent_magnet.remanence_br_tmax_t ({mag.remanence_br_tmax_t:.3f} T) inconsistent with linear Br(T_max) ({br_lin:.3f} T)."
            )
        hcj_lin = mag.coercivity_hcj_20c_a_m * (1.0 + (mag.temp_coef_hcj_pct_per_k / 100.0) * (mag.t_magnet_max_c - 20.0))
        if hcj_lin <= 0.0 or abs(mag.coercivity_hcj_tmax_a_m - hcj_lin) / hcj_lin > 0.25:
            raise ValueError(
                f"permanent_magnet.coercivity_hcj_tmax_a_m ({mag.coercivity_hcj_tmax_a_m:.0f} A/m) inconsistent with linear HcJ(T_max) ({hcj_lin:.0f} A/m)."
            )
        if env.t_ambient_min_c >= mag.t_magnet_max_c:
            raise ValueError("t_ambient_min_c must be strictly below t_magnet_max_c.")
        if env.t_ambient_min_c >= wind.max_winding_hotspot_c:
            raise ValueError("t_ambient_min_c must be strictly below max_winding_hotspot_c.")
        if env.t_ambient_max_c is not None:
            if env.t_ambient_max_c < env.t_ambient_min_c:
                raise ValueError("t_ambient_max_c cannot be lower than t_ambient_min_c.")
            if env.t_ambient_max_c >= mag.t_magnet_max_c:
                raise ValueError("t_ambient_max_c must be strictly below t_magnet_max_c.")
            if env.t_ambient_max_c >= wind.max_winding_hotspot_c:
                raise ValueError("t_ambient_max_c must be strictly below max_winding_hotspot_c.")
        if wind.coolant_inlet_temp_c >= wind.max_winding_hotspot_c:
            raise ValueError("coolant_inlet_temp_c must be strictly below max_winding_hotspot_c.")
        if wind.coolant_inlet_temp_c >= mag.t_magnet_max_c:
            raise ValueError("coolant_inlet_temp_c must be strictly below t_magnet_max_c.")
        if rotor.shaft_inner_diameter_m >= rotor.shaft_outer_diameter_min_m:
            raise ValueError("shaft_inner_diameter_m must be strictly smaller than shaft_outer_diameter_min_m.")
        if (
            env.non_active_axial_allowance_m > 0.0
            and (env.non_active_axial_allowance_m + 2.0 * wind.end_winding_overhang_est_m)
            >= env.max_axial_length_m
        ):
            raise ValueError(
                "non_active_axial_allowance_m + 2*end_winding_overhang_est_m must leave positive stack length inside max_axial_length_m."
            )
        if topo.axial_skew_steps == 1 and topo.total_skew_angle_mech_deg != 0.0:
            raise ValueError("total_skew_angle_mech_deg must be 0.0 when axial_skew_steps == 1.")
        if topo.axial_skew_steps > 1 and topo.total_skew_angle_mech_deg <= 0.0:
            raise ValueError("total_skew_angle_mech_deg must be > 0 when axial_skew_steps > 1.")
        if (
            mag.knee_field_hk_tmax_a_m is not None
            and mag.knee_field_hk_tmax_a_m > mag.coercivity_hcj_tmax_a_m
        ):
            raise ValueError("knee_field_hk_tmax_a_m cannot exceed coercivity_hcj_tmax_a_m.")

        weight_sum = sum(op.weight for op in duty.operating_points)
        if abs(weight_sum - 1.0) > 1e-3:
            raise ValueError(f"operating_points weights must sum to 1.0 (got {weight_sum}).")

        if (
            topo.flux_direction == "radial_inner_rotor"
            and topo.rotor_type.startswith("spm_")
            and self.rotor_sleeve is None
        ):
            raise ValueError("Inner-rotor surface PM topologies require a non-null rotor_sleeve.")
        if (topo.flux_direction == "radial_outer_rotor" or topo.rotor_type.startswith("ipm_")) and (
            self.rotor_sleeve is not None
        ):
            raise ValueError("IPM and radial_outer_rotor topologies must set rotor_sleeve to null.")

        if elec.num_phases == 3 and elec.winding_set_shift_deg != 0.0:
            raise ValueError("3-phase machines require winding_set_shift_deg == 0.0.")
        if elec.num_phases == 6:
            if len(self.demagnetization_fault_cases) < 7:
                raise ValueError("6-phase machines require at least 7 demagnetization_fault_cases.")
            if abs(elec.winding_set_shift_deg - 30.0) > 1e-6:
                raise ValueError("6-phase asymmetrical machines require winding_set_shift_deg == 30.0.")
            if wind.winding_connection != "star_isolated":
                raise ValueError("6-phase machines require winding_connection == 'star_isolated'.")

        for fc in self.demagnetization_fault_cases:
            if fc.current_source == "fixed_vector":
                if fc.i_d_pk_a is None or fc.i_q_pk_a is None:
                    raise ValueError(f"{fc.case_id}: fixed_vector requires non-null i_d_pk_a and i_q_pk_a.")
                i_mag = math.hypot(fc.i_d_pk_a, fc.i_q_pk_a)
                i_pk_lim = math.sqrt(2.0) * elec.i_phase_max_arms * 1.005
                if i_mag > i_pk_lim:
                    raise ValueError(
                        f"{fc.case_id}: fixed_vector current magnitude {i_mag:.1f} A_pk exceeds inverter ceiling {i_pk_lim:.1f} A_pk."
                    )

        if wind.stator_bore_sleeve_thickness_m >= env.mechanical_airgap_min_m:
            raise ValueError(
                "stator_bore_sleeve_thickness_m must be strictly smaller than mechanical_airgap_min_m."
            )
        if self.rotor_sleeve is not None and self.rotor_sleeve.max_operating_temp_c < mag.t_magnet_max_c:
            raise ValueError(
                "rotor_sleeve.max_operating_temp_c cannot be lower than permanent_magnet.t_magnet_max_c."
            )

        for dotted_key in self.open_parameters_for_sweep:
            val: object = self
            for part in dotted_key.split("."):
                if not isinstance(val, BaseModel) or not hasattr(val, part):
                    raise ValueError(f"Unknown key in open_parameters_for_sweep: {dotted_key!r}")
                val = getattr(val, part)
            if val is not None:
                raise ValueError(
                    f"open_parameters_for_sweep key {dotted_key!r} must have null value, got {val!r}."
                )

        return self


def check_config_plausibility(cfg: DesignRequirements) -> list[str]:
    """Return non-fatal SI unit/range plausibility warnings for key fields.

    These are sanity ranges (not material data) designed to catch order-of-magnitude
    unit slips such as mm entered as m, kA/m entered as A/m, or Kelvin entered as degC.
    """
    issues: list[str] = []
    env = cfg.regulatory_envelope
    elec = cfg.electrical_operating_limits
    stator = cfg.stator_steel
    rotor = cfg.rotor_core_and_shaft
    mag = cfg.permanent_magnet
    sleeve = cfg.rotor_sleeve
    wind = cfg.winding_and_cooling

    def _warn(path: str, msg: str) -> None:
        issues.append(f"{path}: {msg}")

    def _check_mm_slip(path: str, val: float | None, *, hi: float, lo: float | None = None, label: str = "m") -> None:
        if val is None:
            return
        if val > hi:
            _warn(path, f"{val:g} {label} looks like mm, did you mean {val / 1000.0:g} {label}?")
        elif lo is not None and val < lo:
            _warn(path, f"{val:g} {label} is unusually small (< {lo:g} {label}); check units.")

    # Lengths (m)
    _check_mm_slip("regulatory_envelope.max_outer_diameter_m", env.max_outer_diameter_m, hi=5.0, lo=0.01)
    _check_mm_slip("regulatory_envelope.max_axial_length_m", env.max_axial_length_m, hi=5.0, lo=0.005)
    _check_mm_slip("regulatory_envelope.stator_housing_radial_thickness_m", env.stator_housing_radial_thickness_m, hi=0.5)
    _check_mm_slip("regulatory_envelope.non_active_axial_allowance_m", env.non_active_axial_allowance_m, hi=2.0)
    _check_mm_slip("winding_and_cooling.end_winding_overhang_est_m", wind.end_winding_overhang_est_m, hi=0.5)
    _check_mm_slip("rotor_core_and_shaft.shaft_outer_diameter_min_m", rotor.shaft_outer_diameter_min_m, hi=2.0)
    _check_mm_slip("rotor_core_and_shaft.shaft_inner_diameter_m", rotor.shaft_inner_diameter_m, hi=2.0)
    _check_mm_slip("rotor_core_and_shaft.bearing_span_m", rotor.bearing_span_m, hi=2.0)
    _check_mm_slip("stator_steel.lamination_thickness_m", stator.lamination_thickness_m, hi=0.005, lo=1e-5)
    _check_mm_slip("regulatory_envelope.min_steel_lamination_thickness_m", env.min_steel_lamination_thickness_m, hi=0.005, lo=1e-5)
    _check_mm_slip("winding_and_cooling.slot_liner_thickness_m", wind.slot_liner_thickness_m, hi=0.05)
    _check_mm_slip("winding_and_cooling.phase_separator_thickness_m", wind.phase_separator_thickness_m, hi=0.05)
    _check_mm_slip("winding_and_cooling.wedge_height_m", wind.wedge_height_m, hi=0.05)
    _check_mm_slip("winding_and_cooling.strand_or_bar_height_m", wind.strand_or_bar_height_m, hi=0.05)
    if sleeve is not None:
        _check_mm_slip("rotor_sleeve.radial_thickness_m", sleeve.radial_thickness_m, hi=0.05)

    # Air gap (m)
    _check_mm_slip("regulatory_envelope.mechanical_airgap_min_m", env.mechanical_airgap_min_m, hi=0.02, lo=0.0001)

    # Flux density / Br (T)
    for path, val, hi, lo in (
        ("permanent_magnet.remanence_br_20c_t", mag.remanence_br_20c_t, 2.5, 0.05),
        ("permanent_magnet.remanence_br_tmax_t", mag.remanence_br_tmax_t, 2.5, 0.05),
        ("stator_steel.b_saturation_knee_t", stator.b_saturation_knee_t, 3.0, 0.1),
        ("stator_steel.reference_core_loss.b_peak_t", stator.reference_core_loss.b_peak_t, 3.0, 0.1),
    ):
        if val > hi:
            _warn(path, f"{val:g} T looks like kG or mT; did you mean {val / 10.0:g} T (kG) or {val / 1000.0:g} T (mT)?")
        elif val < lo:
            _warn(path, f"{val:g} T is unusually low (< {lo:g} T); check units.")

    # Coercivity HcJ / H_k (A/m)
    for path, val in (
        ("permanent_magnet.coercivity_hcj_20c_a_m", mag.coercivity_hcj_20c_a_m),
        ("permanent_magnet.coercivity_hcj_tmax_a_m", mag.coercivity_hcj_tmax_a_m),
        ("permanent_magnet.knee_field_hk_tmax_a_m", mag.knee_field_hk_tmax_a_m),
    ):
        if val is None:
            continue
        if val < 10_000.0:
            _warn(path, f"{val:g} A/m looks like kA/m, did you mean {val * 1000.0:g} A/m?")
        elif val > 1e7:
            _warn(path, f"{val:g} A/m is unusually high (> 1e7 A/m); check units.")

    # Temperatures (degC)
    if env.t_ambient_min_c > 150.0:
        _warn(
            "regulatory_envelope.t_ambient_min_c",
            f"{env.t_ambient_min_c:g} °C looks like Kelvin, did you mean {env.t_ambient_min_c - 273.15:.1f} °C?",
        )
    elif env.t_ambient_min_c < -100.0 or env.t_ambient_min_c > 100.0:
        _warn(
            "regulatory_envelope.t_ambient_min_c",
            f"{env.t_ambient_min_c:g} °C is outside typical ambient range [-100, 100] °C; check units.",
        )

    for path, val, is_inlet in (
        ("regulatory_envelope.t_ambient_max_c", env.t_ambient_max_c, False),
        ("winding_and_cooling.coolant_inlet_temp_c", wind.coolant_inlet_temp_c, True),
        ("permanent_magnet.t_magnet_max_c", mag.t_magnet_max_c, False),
        ("permanent_magnet.max_continuous_temp_c", mag.max_continuous_temp_c, False),
        ("winding_and_cooling.max_winding_hotspot_c", wind.max_winding_hotspot_c, False),
        ("winding_and_cooling.insulation_temp_class_c", wind.insulation_temp_class_c, False),
        ("rotor_sleeve.max_operating_temp_c", sleeve.max_operating_temp_c if sleeve is not None else None, False),
    ):
        if val is None:
            continue
        if val > 400.0:
            _warn(path, f"{val:g} °C looks like Kelvin, did you mean {val - 273.15:.1f} °C?")
        elif is_inlet and (val < -60.0 or val > 180.0):
            _warn(path, f"{val:g} °C is outside typical coolant inlet range [-60, 180] °C; check units.")
        elif not is_inlet and path != "regulatory_envelope.t_ambient_max_c" and val < 0.0:
            _warn(path, f"{val:g} °C is below 0 °C for a maximum temperature limit; check units.")

    # Voltages (V)
    for path, val, lo, hi in (
        ("electrical_operating_limits.v_dc_bus_min_v", elec.v_dc_bus_min_v, 10.0, 20_000.0),
        ("electrical_operating_limits.v_dc_bus_nominal_v", elec.v_dc_bus_nominal_v, 10.0, 20_000.0),
        ("electrical_operating_limits.v_dc_bus_max_v", elec.v_dc_bus_max_v, 10.0, 20_000.0),
        ("electrical_operating_limits.pdiv_min_v_pk", elec.pdiv_min_v_pk, 50.0, 50_000.0),
    ):
        if val < lo:
            _warn(path, f"{val:g} V looks like kV, did you mean {val * 1000.0:g} V?")
        elif val > hi:
            _warn(path, f"{val:g} V is unusually high (> {hi:g} V); check units.")

    # Speeds (RPM) & overspeed factor
    speed_checks: list[tuple[str, float]] = [
        ("regulatory_envelope.base_speed_rpm", env.base_speed_rpm),
        ("regulatory_envelope.max_operating_speed_rpm", env.max_operating_speed_rpm),
    ]
    for idx, op in enumerate(cfg.duty_cycle_and_objectives.operating_points):
        speed_checks.append((f"duty_cycle_and_objectives.operating_points[{idx}].speed_rpm", op.speed_rpm))
    for path, val in speed_checks:
        if val < 50.0:
            _warn(path, f"{val:g} RPM looks like krpm, did you mean {val * 1000.0:g} RPM?")
        elif val > 250_000.0:
            _warn(path, f"{val:g} RPM is unusually high (> 250000 RPM); check units.")
    if env.overspeed_factor > 3.0:
        _warn(
            "regulatory_envelope.overspeed_factor",
            f"{env.overspeed_factor:g} looks like a percentage, did you mean {env.overspeed_factor / 100.0:g}?",
        )

    # Densities (kg/m^3), current density (A/m^2), and stresses (Pa)
    for path, val in (
        ("stator_steel.mass_density_kg_m3", stator.mass_density_kg_m3),
        ("permanent_magnet.mass_density_kg_m3", mag.mass_density_kg_m3),
        ("rotor_core_and_shaft.mass_density_kg_m3", rotor.mass_density_kg_m3),
    ):
        if val < 100.0:
            _warn(path, f"{val:g} kg/m^3 looks like g/cm^3, did you mean {val * 1000.0:g} kg/m^3?")

    if wind.max_current_density_a_m2 < 1000.0:
        _warn(
            "winding_and_cooling.max_current_density_a_m2",
            f"{wind.max_current_density_a_m2:g} A/m^2 looks like A/mm^2, did you mean {wind.max_current_density_a_m2 * 1e6:g} A/m^2?",
        )

    for path, val in (
        ("rotor_core_and_shaft.yield_strength_pa", rotor.yield_strength_pa),
        ("rotor_core_and_shaft.shaft_yield_strength_pa", rotor.shaft_yield_strength_pa),
        ("rotor_sleeve.allowable_hoop_stress_pa", sleeve.allowable_hoop_stress_pa if sleeve is not None else None),
    ):
        if val is not None and val < 1e5:
            _warn(path, f"{val:g} Pa looks like MPa, did you mean {val * 1e6:g} Pa?")

    return issues


@dataclass(frozen=True)
class Gate3FeasibilityAudit:
    """Zero-geometry Gate 3 physics feasibility pre-check results for DesignRequirements."""

    s_max_va: float
    s_cont_va: float
    p_pk_to_s_max: float
    p_cont_to_s_cont: float
    cpsr: float
    i_cont_to_i_max: float
    dq_mtpa_feasible: bool
    dq_fw_base_feasible: bool
    min_v_ratio_mtpa: Optional[float]
    min_xd_pu_mtpa: Optional[float]
    min_xd_pu_fw_base: Optional[float]
    asc_ich_compatible_with_mtpa: Optional[bool]
    p_max_pwm: int
    t_pk_base_nm: float
    specific_torque_nm_per_kg: float
    specific_power_kw_per_kg: float
    min_package_shear_stress_pa: float
    errors: tuple[str, ...]
    warnings: tuple[str, ...]
    passed: bool


def _linspace(lo: float, hi: float, n: int) -> list[float]:
    if n <= 1 or hi <= lo:
        return [lo]
    step = (hi - lo) / float(n - 1)
    return [lo + i * step for i in range(n)]


def _max_speed_min_v_ratio(
    e0: float,
    xd: float,
    xq: float,
    cpsr: float,
    alpha: float,
    t_cont_norm: float,
    n_id: int = 41,
) -> Optional[float]:
    """Return lowest V_req/V_ph at max speed achieving normalized t_cont_norm inside alpha."""
    best_v: Optional[float] = None
    alpha2 = alpha * alpha
    for i in range(n_id):
        id_n = -alpha * (i / float(n_id - 1))
        denom = e0 + (xd - xq) * id_n
        if denom <= 1e-12:
            continue
        iq_req = t_cont_norm / denom
        iq_lim = math.sqrt(max(0.0, alpha2 - id_n * id_n))
        if iq_req <= iq_lim + 1e-12:
            v_r = math.hypot(-cpsr * xq * iq_req, cpsr * (e0 + xd * id_n))
            if best_v is None or v_r < best_v:
                best_v = v_r
    return best_v


def check_gate3_spec_feasibility(cfg: DesignRequirements) -> Gate3FeasibilityAudit:
    """Run zero-geometry Gate 3 physics feasibility pre-checks on frozen DesignRequirements.

    Checks (pole-pair- and geometry-independent where applicable):
    1. Inverter apparent-power & voltage ceiling at v_dc_bus_min_v (connection-aware).
    2. Dimensionless two-point d-q voltage-speed reachability (base-speed MTPA and early FW).
    3. PWM-to-fundamental pole-pair headroom (f_sw, N_max, min_pwm_to_fund_ratio).
    4. Active mass (T_pk/M_active), D^2*L packaging shear floor, Halbach hub density,
       and cooling-method vs. J_cu consistency.
    """
    env = cfg.regulatory_envelope
    duty = cfg.duty_cycle_and_objectives
    elec = cfg.electrical_operating_limits
    rotor = cfg.rotor_core_and_shaft
    wind = cfg.winding_and_cooling
    topo = cfg.machine_topology

    errors: list[str] = []
    warnings_list: list[str] = []

    # 1. Apparent-power & voltage ceiling at v_dc_bus_min_v
    is_delta = wind.winding_connection == "delta"
    v_ll_pk_min = elec.inverter_modulation_index_max * elec.v_dc_bus_min_v
    v_ph_pk_min = v_ll_pk_min if is_delta else (v_ll_pk_min / math.sqrt(3.0))
    i_scale = math.sqrt(3.0) if is_delta else 1.0
    i_max_branch_pk = (math.sqrt(2.0) * elec.i_phase_max_arms) / i_scale
    i_cont_branch_pk = (math.sqrt(2.0) * elec.i_phase_cont_arms) / i_scale
    s_max_va = 0.5 * elec.num_phases * v_ph_pk_min * i_max_branch_pk
    s_cont_va = 0.5 * elec.num_phases * v_ph_pk_min * i_cont_branch_pk
    s_max_va_vdc_max = s_max_va * (elec.v_dc_bus_max_v / elec.v_dc_bus_min_v)

    p_pk_to_s_max = elec.peak_active_power_w / s_max_va
    p_cont_to_s_cont = duty.continuous_active_power_w / s_cont_va
    cpsr = env.max_operating_speed_rpm / env.base_speed_rpm
    alpha = elec.i_phase_cont_arms / elec.i_phase_max_arms

    apparent_power_error = False
    if elec.peak_active_power_w > s_max_va:
        apparent_power_error = True
        errors.append(
            f"feasibility.apparent_power: peak_active_power_w ({elec.peak_active_power_w / 1e3:.1f} kW) "
            f"exceeds available inverter apparent power S_max ({s_max_va / 1e3:.1f} kVA) at "
            f"v_dc_bus_min_v={elec.v_dc_bus_min_v:.1f} V and i_phase_max_arms={elec.i_phase_max_arms:.1f} A_rms "
            "(impossible even at PF=1.0, eta=1.0)."
        )
    elif p_pk_to_s_max > 0.95:
        warnings_list.append(
            f"feasibility.apparent_power: peak_active_power_w / S_max = {p_pk_to_s_max:.3f} (> 0.95) at "
            f"v_dc_bus_min_v={elec.v_dc_bus_min_v:.1f} V — less than 5% headroom for motor losses and reactive power."
        )

    if duty.continuous_active_power_w > s_cont_va:
        apparent_power_error = True
        errors.append(
            f"feasibility.apparent_power: continuous_active_power_w ({duty.continuous_active_power_w / 1e3:.1f} kW) "
            f"exceeds available continuous apparent power S_cont ({s_cont_va / 1e3:.1f} kVA) at "
            f"v_dc_bus_min_v={elec.v_dc_bus_min_v:.1f} V and i_phase_cont_arms={elec.i_phase_cont_arms:.1f} A_rms."
        )
    elif p_cont_to_s_cont > 0.95:
        warnings_list.append(
            f"feasibility.apparent_power: continuous_active_power_w / S_cont = {p_cont_to_s_cont:.3f} (> 0.95) at "
            f"v_dc_bus_min_v={elec.v_dc_bus_min_v:.1f} V — less than 5% continuous headroom for losses and reactive power."
        )

    if duty.peak_regen_power_w > s_max_va_vdc_max:
        apparent_power_error = True
        errors.append(
            f"feasibility.apparent_power: peak_regen_power_w ({duty.peak_regen_power_w / 1e3:.1f} kW) "
            f"exceeds available inverter apparent power ({s_max_va_vdc_max / 1e3:.1f} kVA) even at "
            f"v_dc_bus_max_v={elec.v_dc_bus_max_v:.1f} V."
        )
    elif duty.peak_regen_power_w > s_max_va:
        warnings_list.append(
            f"feasibility.apparent_power: peak_regen_power_w ({duty.peak_regen_power_w / 1e3:.1f} kW) "
            f"exceeds S_max ({s_max_va / 1e3:.1f} kVA) at v_dc_bus_min_v={elec.v_dc_bus_min_v:.1f} V — "
            "requires DC-bus voltage rise above v_dc_bus_min_v during peak regen."
        )

    # 2. Dimensionless two-point d-q voltage-speed reachability
    t_pk_norm = p_pk_to_s_max
    t_cont_norm = duty.continuous_active_power_w / (cpsr * s_max_va)
    is_spm = topo.rotor_type.startswith("spm_")
    xi_values: tuple[float, ...] = (1.0,) if is_spm else (1.3, 1.8, 2.5)

    dq_mtpa_feasible = False
    dq_fw_base_feasible = False
    min_v_ratio_mtpa: Optional[float] = None
    min_xd_pu_mtpa: Optional[float] = None
    min_xd_pu_fw_base: Optional[float] = None
    asc_ich_ok_found = False

    # Base-speed MTPA scan
    for xi in xi_values:
        if xi == 1.0:
            if t_pk_norm <= 1.0:
                for e0 in _linspace(t_pk_norm, 1.0, 100):
                    if e0 <= 1e-12:
                        continue
                    iq_base = t_pk_norm / e0
                    xd_max_base = math.sqrt(max(0.0, 1.0 - e0 * e0)) / iq_base
                    iq_cont = t_cont_norm / e0
                    if iq_cont > alpha + 1e-12:
                        continue
                    xd_cands: list[float] = []
                    if xd_max_base >= 0.02:
                        xd_cands.extend(_linspace(0.02, xd_max_base, 40))
                    elif xd_max_base > 0.0:
                        xd_cands.append(xd_max_base)
                    xd_opt = e0 * math.sqrt(max(0.0, alpha * alpha - iq_cont * iq_cont)) / (alpha * alpha)
                    xd_opt = min(xd_max_base, xd_opt)
                    if xd_opt > 0.0:
                        xd_cands.append(xd_opt)
                    for xd in xd_cands:
                        v_r = _max_speed_min_v_ratio(e0, xd, xd, cpsr, alpha, t_cont_norm)
                        if v_r is None:
                            continue
                        if min_v_ratio_mtpa is None or v_r < min_v_ratio_mtpa:
                            min_v_ratio_mtpa = v_r
                        if v_r <= 1.0 + 1e-9:
                            dq_mtpa_feasible = True
                            if min_xd_pu_mtpa is None or xd < min_xd_pu_mtpa:
                                min_xd_pu_mtpa = xd
                            if e0 / max(xd, 1e-12) <= alpha + 1e-9:
                                asc_ich_ok_found = True
        else:
            for e0 in _linspace(0.10, 1.25, 30):
                for xd in _linspace(0.05, 1.50, 30):
                    xq = xi * xd
                    dl = xq - xd

                    def _id_mtpa(iq_v: float, _e0: float = e0, _dl: float = dl) -> float:
                        return (_e0 - math.sqrt(_e0 * _e0 + 4.0 * _dl * _dl * iq_v * iq_v)) / (2.0 * _dl)

                    def _t_mtpa(iq_v: float, _e0: float = e0, _dl: float = dl) -> float:
                        id_v = _id_mtpa(iq_v, _e0, _dl)
                        return (_e0 - _dl * id_v) * iq_v

                    # Bisect to find max MTPA iq on unit current circle
                    lo_c, hi_c = 0.0, 1.0
                    for _ in range(25):
                        mid = 0.5 * (lo_c + hi_c)
                        if math.hypot(_id_mtpa(mid), mid) <= 1.0:
                            lo_c = mid
                        else:
                            hi_c = mid
                    iq_max_mtpa = lo_c
                    if _t_mtpa(iq_max_mtpa) < t_pk_norm:
                        continue
                    # Bisect to match t_pk_norm along MTPA
                    lo_t, hi_t = 0.0, iq_max_mtpa
                    for _ in range(25):
                        mid = 0.5 * (lo_t + hi_t)
                        if _t_mtpa(mid) < t_pk_norm:
                            lo_t = mid
                        else:
                            hi_t = mid
                    iq_m = hi_t
                    id_m = _id_mtpa(iq_m)
                    if math.hypot(-xq * iq_m, e0 + xd * id_m) > 1.0 + 1e-9:
                        continue
                    v_r = _max_speed_min_v_ratio(e0, xd, xq, cpsr, alpha, t_cont_norm)
                    if v_r is None:
                        continue
                    if min_v_ratio_mtpa is None or v_r < min_v_ratio_mtpa:
                        min_v_ratio_mtpa = v_r
                    if v_r <= 1.0 + 1e-9:
                        dq_mtpa_feasible = True
                        if min_xd_pu_mtpa is None or xd < min_xd_pu_mtpa:
                            min_xd_pu_mtpa = xd
                        if e0 / max(xd, 1e-12) <= alpha + 1e-9:
                            asc_ich_ok_found = True

    # Base-speed early-FW scan (arbitrary i_d <= 0 allowed at base speed)
    e0_lo = max(0.05, 0.5 * t_pk_norm)
    if e0_lo <= 1.40:
        e0_fw_grid = _linspace(e0_lo, 1.40, 35)
        xd_fw_grid = _linspace(0.05, 1.80, 35)
        for xi in xi_values:
            for e0 in e0_fw_grid:
                for xd in xd_fw_grid:
                    if min_xd_pu_fw_base is not None and xd >= min_xd_pu_fw_base:
                        continue
                    xq = xi * xd
                    base_ok = False
                    for i in range(41):
                        id_n = -(i / 40.0)
                        denom = e0 + (xd - xq) * id_n
                        if denom <= 1e-12:
                            continue
                        iq_req = t_pk_norm / denom
                        if iq_req <= math.sqrt(max(0.0, 1.0 - id_n * id_n)) + 1e-12:
                            if math.hypot(-xq * iq_req, e0 + xd * id_n) <= 1.0 + 1e-9:
                                base_ok = True
                                break
                    if not base_ok:
                        continue
                    v_r = _max_speed_min_v_ratio(e0, xd, xq, cpsr, alpha, t_cont_norm)
                    if v_r is not None and v_r <= 1.0 + 1e-9:
                        dq_fw_base_feasible = True
                        if min_xd_pu_fw_base is None or xd < min_xd_pu_fw_base:
                            min_xd_pu_fw_base = xd

    if dq_mtpa_feasible:
        dq_fw_base_feasible = True
        if min_xd_pu_mtpa is not None and (min_xd_pu_fw_base is None or min_xd_pu_mtpa < min_xd_pu_fw_base):
            min_xd_pu_fw_base = min_xd_pu_mtpa

    asc_ich_compatible_with_mtpa: Optional[bool] = (
        asc_ich_ok_found if (elec.ucg_safe_state == "active_short_circuit" and dq_mtpa_feasible) else None
    )

    if not dq_mtpa_feasible and not dq_fw_base_feasible and not apparent_power_error:
        errors.append(
            f"feasibility.dq_envelope: 0 feasible (psi_f, L_d) pairs exist for {topo.rotor_type} at "
            f"v_dc_bus_min_v={elec.v_dc_bus_min_v:.1f} V even with early field-weakening at base speed "
            f"(P_pk/S_max={p_pk_to_s_max:.3f}, CPSR={cpsr:.2f}, I_cont/I_max={alpha:.3f}). "
            "Adjust i_phase_max_arms, i_phase_cont_arms, v_dc_bus_min_v, inverter_modulation_index_max, "
            "base_speed_rpm, or peak/continuous power targets."
        )
    elif not dq_mtpa_feasible and dq_fw_base_feasible:
        v_r_str = f"{min_v_ratio_mtpa:.3f}" if min_v_ratio_mtpa is not None else "n/a"
        xd_fw_str = f"{min_xd_pu_fw_base:.2f}" if min_xd_pu_fw_base is not None else "n/a"
        spm_note = (
            " (x_d > 0.65 pu is typically unrealizable on surface-PM machines)"
            if (is_spm and min_xd_pu_fw_base is not None and min_xd_pu_fw_base > 0.65)
            else ""
        )
        warnings_list.append(
            f"feasibility.dq_envelope: 0 feasible (psi_f, L_d) pairs exist under base-speed MTPA for "
            f"{topo.rotor_type} (P_pk/S_max={p_pk_to_s_max:.3f}, CPSR={cpsr:.2f}, I_cont/I_max={alpha:.3f}, "
            f"min_v_ratio_mtpa={v_r_str}); Prompt 5.2 evaluate_dq_voltage_speed_reachability() will reject "
            f"all candidates unless early FW at base speed is used (min x_d={xd_fw_str} pu{spm_note}). "
            "Consider adjusting i_phase_max_arms, i_phase_cont_arms, v_dc_bus_min_v, "
            "inverter_modulation_index_max, or base_speed_rpm."
        )
    elif is_spm and dq_mtpa_feasible and min_xd_pu_mtpa is not None and min_xd_pu_mtpa > 0.65:
        warnings_list.append(
            f"feasibility.dq_envelope: lowest-inductance MTPA-feasible SPM solution requires "
            f"x_d >= {min_xd_pu_mtpa:.2f} pu (> 0.65 pu), which may be difficult to achieve physically "
            "with large effective magnetic air gap."
        )

    if elec.ucg_safe_state == "active_short_circuit" and dq_mtpa_feasible and asc_ich_compatible_with_mtpa is False:
        warnings_list.append(
            f"feasibility.dq_envelope: no base-speed-MTPA-feasible (psi_f, L_d) pair also satisfies "
            f"sustained ASC I_ch <= i_phase_cont_arms ({elec.i_phase_cont_arms:.1f} A_rms; e0/x_d <= {alpha:.3f})."
        )

    if elec.inverter_loss_model is not None and not dq_mtpa_feasible and elec.i_phase_cont_arms < 0.55 * elec.inverter_loss_model.i_ref_a:
        warnings_list.append(
            f"feasibility.inverter_rating: i_phase_cont_arms ({elec.i_phase_cont_arms:.1f} A_rms) is "
            f"{elec.i_phase_cont_arms / elec.inverter_loss_model.i_ref_a:.0%} of inverter_loss_model.i_ref_a "
            f"({elec.inverter_loss_model.i_ref_a:.1f} A) — reconcile continuous/peak current bounds against "
            "the locked module's actual AC/switching thermal SOA."
        )

    # 3. PWM-to-fundamental pole-pair room
    p_max_pwm = int(
        math.floor(
            60.0 * elec.f_switching_pwm_hz / (elec.min_pwm_to_fund_ratio * env.max_operating_speed_rpm)
        )
    )
    if p_max_pwm < 2:
        errors.append(
            f"feasibility.pwm_ratio: f_switching_pwm_hz={elec.f_switching_pwm_hz:.0f} Hz and "
            f"min_pwm_to_fund_ratio={elec.min_pwm_to_fund_ratio:.1f} at "
            f"max_operating_speed_rpm={env.max_operating_speed_rpm:.0f} RPM allow only p <= {p_max_pwm} "
            "(cannot fit even a 4-pole PMSM)."
        )
    elif p_max_pwm == 2:
        warnings_list.append(
            f"feasibility.pwm_ratio: f_switching_pwm_hz={elec.f_switching_pwm_hz:.0f} Hz restricts the "
            f"machine to 4-pole (p <= 2) at max_operating_speed_rpm={env.max_operating_speed_rpm:.0f} RPM "
            f"for min_pwm_to_fund_ratio={elec.min_pwm_to_fund_ratio:.1f}, driving thick stator yoke and active mass."
        )

    # 4. Active mass, packaging (D^2*L), hub density, & cooling-vs-J_cu
    omega_base_mech = env.base_speed_rpm * 2.0 * math.pi / 60.0
    t_pk_base_nm = elec.peak_active_power_w / omega_base_mech
    specific_torque_nm_per_kg = t_pk_base_nm / env.max_active_mass_kg
    specific_power_kw_per_kg = (elec.peak_active_power_w / 1000.0) / env.max_active_mass_kg

    od_active_max = env.max_outer_diameter_m - 2.0 * env.stator_housing_radial_thickness_m
    d_g_max = (0.85 if topo.flux_direction == "radial_outer_rotor" else 0.72) * od_active_max
    l_stk_max = env.max_axial_length_m - env.non_active_axial_allowance_m - 2.0 * wind.end_winding_overhang_est_m
    if l_stk_max <= 0.0:
        min_package_shear_stress_pa = math.inf
        errors.append(
            f"feasibility.packaging: max_axial_length_m ({env.max_axial_length_m:.4f} m) leaves non-positive "
            f"active stack length after non_active_axial_allowance_m ({env.non_active_axial_allowance_m:.4f} m) "
            f"and 2*end_winding_overhang_est_m ({2.0 * wind.end_winding_overhang_est_m:.4f} m)."
        )
    else:
        min_package_shear_stress_pa = (2.0 * t_pk_base_nm) / (math.pi * d_g_max * d_g_max * l_stk_max)
        if min_package_shear_stress_pa > 200_000.0:
            errors.append(
                f"feasibility.packaging: implied minimum peak air-gap shear stress is "
                f"{min_package_shear_stress_pa / 1e3:.1f} kPa (> 200 kPa) even filling the full active envelope "
                f"(D_g_max={d_g_max:.3f} m, L_stk_max={l_stk_max:.3f} m, T_pk={t_pk_base_nm:.1f} N*m)."
            )
        elif min_package_shear_stress_pa > 110_000.0:
            warnings_list.append(
                f"feasibility.packaging: tight active envelope implies minimum peak air-gap shear stress "
                f"{min_package_shear_stress_pa / 1e3:.1f} kPa (> 110 kPa) at T_pk={t_pk_base_nm:.1f} N*m."
            )

    if specific_torque_nm_per_kg > 22.0:
        warnings_list.append(
            f"feasibility.active_mass: T_pk / M_active = {specific_torque_nm_per_kg:.1f} N*m/kg "
            f"({specific_power_kw_per_kg:.1f} kW/kg active) is in an extreme motorsport regime — verify "
            "whether max_active_mass_kg is a hard regulatory limit or a soft screening assumption."
        )

    if (
        topo.rotor_type == "spm_halbach"
        and not rotor.is_magnetic
        and rotor.mass_density_kg_m3 > 6500.0
        and specific_torque_nm_per_kg > 18.0
    ):
        warnings_list.append(
            f"feasibility.hub_density: high-density non-magnetic hub ({rotor.mass_density_kg_m3:.0f} kg/m^3) "
            f"adds substantial avoidable rotor mass on a self-shielding spm_halbach rotor at "
            f"{specific_torque_nm_per_kg:.1f} N*m/kg — evaluate a titanium alloy hub (~4,430 kg/m^3)."
        )

    j_cu_a_mm2 = wind.max_current_density_a_m2 / 1e6
    cm = wind.cooling_method.lower()
    if any(tok in cm for tok in ("in_slot", "flooded", "immersion")):
        if j_cu_a_mm2 < 24.0 and specific_torque_nm_per_kg > 18.0:
            warnings_list.append(
                f"feasibility.cooling_jcu: max_current_density_a_m2 ({j_cu_a_mm2:.1f} A/mm^2) is conservative "
                f"for {wind.cooling_method!r} at {specific_torque_nm_per_kg:.1f} N*m/kg (typically 25-30 A/mm^2, "
                "with Stage 5.2b LPTN enforcing the thermal hotspot limit)."
            )
        elif j_cu_a_mm2 > 38.0:
            warnings_list.append(
                f"feasibility.cooling_jcu: max_current_density_a_m2 ({j_cu_a_mm2:.1f} A/mm^2) is very aggressive "
                f"for continuous {wind.cooling_method!r} — verify hotspot and ONB/CHF margins in Stage 5.2b."
            )
    elif any(tok in cm for tok in ("spray", "end_winding", "oil_jet")):
        if j_cu_a_mm2 > 28.0:
            warnings_list.append(
                f"feasibility.cooling_jcu: max_current_density_a_m2 ({j_cu_a_mm2:.1f} A/mm^2) exceeds typical "
                f"28 A/mm^2 continuous guidance for {wind.cooling_method!r}."
            )
    elif any(tok in cm for tok in ("jacket", "water", "glycol")):
        if j_cu_a_mm2 > 22.0:
            warnings_list.append(
                f"feasibility.cooling_jcu: max_current_density_a_m2 ({j_cu_a_mm2:.1f} A/mm^2) exceeds typical "
                f"22 A/mm^2 continuous guidance for {wind.cooling_method!r}."
            )
    elif "air" in cm and "oil" not in cm and "water" not in cm:
        if j_cu_a_mm2 > 12.0:
            warnings_list.append(
                f"feasibility.cooling_jcu: max_current_density_a_m2 ({j_cu_a_mm2:.1f} A/mm^2) exceeds typical "
                f"12 A/mm^2 continuous guidance for air cooling ({wind.cooling_method!r})."
            )

    return Gate3FeasibilityAudit(
        s_max_va=s_max_va,
        s_cont_va=s_cont_va,
        p_pk_to_s_max=p_pk_to_s_max,
        p_cont_to_s_cont=p_cont_to_s_cont,
        cpsr=cpsr,
        i_cont_to_i_max=alpha,
        dq_mtpa_feasible=dq_mtpa_feasible,
        dq_fw_base_feasible=dq_fw_base_feasible,
        min_v_ratio_mtpa=min_v_ratio_mtpa,
        min_xd_pu_mtpa=min_xd_pu_mtpa,
        min_xd_pu_fw_base=min_xd_pu_fw_base,
        asc_ich_compatible_with_mtpa=asc_ich_compatible_with_mtpa,
        p_max_pwm=p_max_pwm,
        t_pk_base_nm=t_pk_base_nm,
        specific_torque_nm_per_kg=specific_torque_nm_per_kg,
        specific_power_kw_per_kg=specific_power_kw_per_kg,
        min_package_shear_stress_pa=min_package_shear_stress_pa,
        errors=tuple(errors),
        warnings=tuple(warnings_list),
        passed=len(errors) == 0,
    )


EXAMPLE_SIMILARITY_WARN_RATIO = 0.70
EXAMPLE_SIMILARITY_BLOCK_RATIO = 0.85


def _flatten_scalar_leaves(obj: Any, prefix: str = "") -> dict[str, Any]:
    leaves: dict[str, Any] = {}
    if isinstance(obj, dict):
        for k, v in obj.items():
            sub_key = f"{prefix}.{k}" if prefix else str(k)
            leaves.update(_flatten_scalar_leaves(v, sub_key))
    elif isinstance(obj, list):
        for idx, item in enumerate(obj):
            sub_key = f"{prefix}[{idx}]"
            leaves.update(_flatten_scalar_leaves(item, sub_key))
    else:
        leaves[prefix] = obj
    return leaves


def compare_with_example_config(
    raw: dict[str, Any],
    example_raw: dict[str, Any],
) -> tuple[int, int]:
    """Return `(identical_count, total_example_leaves)` comparing scalar leaves against the example."""
    ex_leaves = _flatten_scalar_leaves(example_raw)
    cfg_leaves = _flatten_scalar_leaves(raw)
    if not ex_leaves:
        return 0, 0
    identical = sum(
        1
        for k, ex_val in ex_leaves.items()
        if k in cfg_leaves and type(cfg_leaves[k]) is type(ex_val) and cfg_leaves[k] == ex_val
    )
    return identical, len(ex_leaves)


def check_example_similarity(
    raw: dict[str, Any],
    example_path: str | Path,
    *,
    warn_ratio: float = EXAMPLE_SIMILARITY_WARN_RATIO,
    block_ratio: float = EXAMPLE_SIMILARITY_BLOCK_RATIO,
) -> tuple[int, int, str | None, bool]:
    """Check how closely `raw` matches `design_requirements.example.json`.

    Returns `(identical, total, message_or_none, is_blocker)`.
    """
    ex_path = Path(example_path)
    if not ex_path.is_file():
        return 0, 0, None, False
    example_raw = json.loads(ex_path.read_text(encoding="utf-8"))
    identical, total = compare_with_example_config(raw, example_raw)
    if total == 0:
        return 0, 0, None, False
    ratio = identical / total
    if ratio >= block_ratio:
        return (
            identical,
            total,
            f"{identical} of {total} values ({ratio:.0%}) are identical to "
            "design_requirements.example.json — customize project parameters before Gate 3 freeze.",
            True,
        )
    if ratio >= warn_ratio:
        return (
            identical,
            total,
            f"{identical} of {total} values ({ratio:.0%}) are identical to "
            "design_requirements.example.json — verify all fields match your project.",
            False,
        )
    return identical, total, None, False


def load_design_requirements(
    path: str | Path,
    *,
    warn_plausibility: bool = True,
) -> DesignRequirements:
    """Load and strictly validate a v2.3 design_requirements.json file."""
    cfg_path = Path(path)
    with cfg_path.open("r", encoding="utf-8") as f:
        raw = json.load(f)
    cfg = DesignRequirements.model_validate(raw)
    if warn_plausibility:
        for msg in check_config_plausibility(cfg):
            warnings.warn(msg, UserWarning, stacklevel=2)
    return cfg
