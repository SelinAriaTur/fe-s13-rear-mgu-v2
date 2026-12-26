"""Adapters bridging frozen DesignRequirements (v2.3) into FEA, LPTN, and electrical audits."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Literal, Sequence

from src.config_loader import DesignRequirements
from src.fea.em_analysis import sector_boundary_condition
from src.fea.mesh_sizing import MeshGeometryInputs
from src.materials.helpers import remanence_at_temp
from src.materials.material_defaults import (
    AssumedProperty,
    assumed_constant,
    resolve_rotor_hub_conductivity_w_mk,
    resolve_sleeve_conductivity_w_mk,
    resolve_stator_steel_conductivity_w_mk,
)
from src.sizing.electrical_analysis import (
    evaluate_insulation_pdiv,
    evaluate_inverter_electrical_fit,
    evaluate_inverter_loss_and_soa,
    evaluate_ucg_and_mtpv_envelope,
)
from src.thermal.lptn_model import (
    FluidProperties,
    LptnParameters,
    convective_htc_channel_w_m2k,
    coolant_energy_balance,
    estimate_lptn_capacitances_j_k,
    homogenized_slot_conductivity_w_mk,
    load_fluid_props_csv,
)


@dataclass(frozen=True)
class AirgapFluidSelection:
    """Consistent air-gap fluid properties and tracked assumptions shared by LPTN and windage."""

    regime: Literal["flooded_liquid", "spray_mist", "air"]
    density_kg_m3: float
    kinematic_viscosity_m2_s: float
    thermal_conductivity_w_mk: float
    prandtl_number: float
    windage_assumptions: tuple[AssumedProperty, ...]
    thermal_assumptions: tuple[AssumedProperty, ...]


def select_airgap_fluid_properties(
    cfg: DesignRequirements,
    *,
    fluid_props: FluidProperties | None = None,
    fluid_props_csv: str | Path | None = None,
) -> AirgapFluidSelection:
    """Single canonical air-gap fluid property selector shared by windage and LPTN adapters (M2)."""
    wind = cfg.winding_and_cooling
    cm = wind.cooling_method.lower()
    ct = wind.coolant_type.lower()

    fp = fluid_props
    if fp is None and fluid_props_csv is not None:
        fp = load_fluid_props_csv(fluid_props_csv, wind.coolant_inlet_temp_c)

    if wind.stator_bore_sleeve_thickness_m == 0.0 and any(tok in cm for tok in ("flooded", "immersion")):
        if fp is not None:
            return AirgapFluidSelection(
                regime="flooded_liquid",
                density_kg_m3=fp.density_kg_m3,
                kinematic_viscosity_m2_s=fp.kinematic_viscosity_m2_s,
                thermal_conductivity_w_mk=fp.thermal_conductivity_w_mk,
                prandtl_number=fp.prandtl_number,
                windage_assumptions=(),
                thermal_assumptions=(),
            )
        windage_assump: list[AssumedProperty] = []
        thermal_assump: list[AssumedProperty] = []
        if wind.coolant_density_kg_m3 is not None:
            rho_f = wind.coolant_density_kg_m3
        else:
            rho_f, a_rho = assumed_constant("coolant_liquid_density_kg_m3")
            windage_assump.append(a_rho)
            thermal_assump.append(a_rho)
        nu_f, a_nu = assumed_constant("windage_flooded_nu_m2_s")
        windage_assump.append(a_nu)
        thermal_assump.append(a_nu)

        if wind.coolant_specific_heat_j_kgk is not None:
            cp_f = wind.coolant_specific_heat_j_kgk
        else:
            cp_f, a_cp = assumed_constant("coolant_liquid_cp_j_kgk")
            thermal_assump.append(a_cp)
        k_f, a_k = assumed_constant("coolant_oil_k_w_mk" if "oil" in ct else "coolant_water_glycol_k_w_mk")
        thermal_assump.append(a_k)
        pr_f = (rho_f * nu_f) * cp_f / k_f
        thermal_assump.append(
            AssumedProperty(
                name="airgap_fluid_pr",
                value=pr_f,
                unit="dimensionless",
                reason="Derived Pr = rho*nu*cp/k for flooded air-gap fluid from defaults/config",
            )
        )
        return AirgapFluidSelection(
            regime="flooded_liquid",
            density_kg_m3=rho_f,
            kinematic_viscosity_m2_s=nu_f,
            thermal_conductivity_w_mk=k_f,
            prandtl_number=pr_f,
            windage_assumptions=tuple(windage_assump),
            thermal_assumptions=tuple(thermal_assump),
        )

    if wind.stator_bore_sleeve_thickness_m == 0.0 and any(tok in cm for tok in ("spray", "mist")):
        rho_m, a_rho = assumed_constant("windage_spray_mist_density_kg_m3")
        nu_m, a_nu = assumed_constant("windage_spray_mist_nu_m2_s")
        k_m, a_k = assumed_constant("airgap_spray_mist_k_w_mk")
        pr_m, a_pr = assumed_constant("airgap_spray_mist_pr")
        return AirgapFluidSelection(
            regime="spray_mist",
            density_kg_m3=rho_m,
            kinematic_viscosity_m2_s=nu_m,
            thermal_conductivity_w_mk=k_m,
            prandtl_number=pr_m,
            windage_assumptions=(a_rho, a_nu),
            thermal_assumptions=(a_k, a_nu, a_pr),
        )

    rho_a, a_rho = assumed_constant("windage_air_density_kg_m3")
    nu_a, a_nu = assumed_constant("windage_air_nu_m2_s")
    k_a, a_k = assumed_constant("airgap_air_k_w_mk")
    pr_a, a_pr = assumed_constant("airgap_air_pr")
    return AirgapFluidSelection(
        regime="air",
        density_kg_m3=rho_a,
        kinematic_viscosity_m2_s=nu_a,
        thermal_conductivity_w_mk=k_a,
        prandtl_number=pr_a,
        windage_assumptions=(a_rho, a_nu),
        thermal_assumptions=(a_k, a_nu, a_pr),
    )


def _extend_unique_assumptions(target: list[AssumedProperty], items: Sequence[AssumedProperty]) -> None:
    seen = {(a.name, float(a.value), a.reason) for a in target}
    for item in items:
        key = (item.name, float(item.value), item.reason)
        if key not in seen:
            seen.add(key)
            target.append(item)


def _resolve_mechanical_airgap_m(
    cfg: DesignRequirements,
    candidate_mechanical_airgap_m: float | None,
) -> tuple[float, bool]:
    """Resolve iron-to-rotor mechanical air-gap (m): net clearance (gap minus bore sleeve) >= regulatory floor."""
    min_net_gap = cfg.regulatory_envelope.mechanical_airgap_min_m
    bore_sleeve = cfg.winding_and_cooling.stator_bore_sleeve_thickness_m
    if candidate_mechanical_airgap_m is None:
        return min_net_gap + bore_sleeve, False
    net_clearance = candidate_mechanical_airgap_m - bore_sleeve
    if net_clearance < min_net_gap - 1e-9:
        raise ValueError(
            f"candidate_mechanical_airgap_m {candidate_mechanical_airgap_m:.6f} m gives net clearance "
            f"{net_clearance:.6f} m after subtracting stator_bore_sleeve_thickness_m {bore_sleeve:.6f} m "
            f"< regulatory floor {min_net_gap:.6f} m."
        )
    return candidate_mechanical_airgap_m, True


def _resolve_rotor_sleeve_thickness_m(
    cfg: DesignRequirements,
    explicit_thickness_m: float | None,
    *,
    arg_name: str,
) -> tuple[float, str]:
    """Resolve rotor containment sleeve thickness strictly: explicit arg > config > error if sleeve configured."""
    if cfg.rotor_sleeve is None:
        if explicit_thickness_m is not None and explicit_thickness_m != 0.0:
            raise ValueError(
                f"{arg_name} must be None or 0.0 when cfg.rotor_sleeve is null, got {explicit_thickness_m}."
            )
        return 0.0, "unsleeved (cfg.rotor_sleeve is null)"
    if explicit_thickness_m is not None:
        if explicit_thickness_m <= 0.0:
            raise ValueError(
                f"{arg_name} must be > 0 when cfg.rotor_sleeve is configured, got {explicit_thickness_m}."
            )
        return explicit_thickness_m, f"explicit {arg_name}"
    if cfg.rotor_sleeve.radial_thickness_m is not None:
        return cfg.rotor_sleeve.radial_thickness_m, "config rotor_sleeve.radial_thickness_m"
    raise ValueError(
        f"{arg_name} must be provided (> 0) when cfg.rotor_sleeve is configured "
        "and cfg.rotor_sleeve.radial_thickness_m is null."
    )


def build_mesh_geometry_inputs(
    cfg: DesignRequirements,
    airgap_diameter_m: float,
    slot_opening_m: float,
    tooth_width_m: float,
    stator_yoke_thickness_m: float,
    rotor_yoke_thickness_m: float,
    magnet_thickness_m: float,
    pole_pairs: int,
    num_slots: int,
    bridge_thickness_m: float | None = None,
    tooth_tip_thickness_m: float | None = None,
    conductor_resistivity_ohm_m: float = 2.8e-8,
    metallic_sleeve_resistivity_ohm_m: float | None = None,
    cfrp_sleeve_resistivity_hoop_ohm_m: float | None = None,
    has_eccentricity: bool = False,
    element_order: int = 1,
    double_layer: bool | None = None,
    rotor_sleeve_thickness_m: float | None = None,
    candidate_mechanical_airgap_m: float | None = None,
) -> MeshGeometryInputs:
    """Construct MeshGeometryInputs directly from frozen DesignRequirements and candidate geometry."""
    airgap_eff, _ = _resolve_mechanical_airgap_m(cfg, candidate_mechanical_airgap_m)
    resolved_double_layer = (
        (cfg.winding_and_cooling.coils_per_slot_layers != 1)
        if double_layer is None
        else double_layer
    )
    sym, _ = sector_boundary_condition(
        pole_pairs=pole_pairs,
        num_slots=num_slots,
        double_layer=resolved_double_layer,
        has_eccentricity=has_eccentricity,
        for_moving_band=True,
    )
    f_e_max = pole_pairs * (cfg.regulatory_envelope.max_operating_speed_rpm * cfg.regulatory_envelope.overspeed_factor) / 60.0
    sleeve_t, sleeve_source = _resolve_rotor_sleeve_thickness_m(
        cfg, rotor_sleeve_thickness_m, arg_name="rotor_sleeve_thickness_m"
    )
    cfrp_rho = (
        cfg.rotor_sleeve.electrical_resistivity_hoop_ohm_m
        if cfg.rotor_sleeve is not None and cfrp_sleeve_resistivity_hoop_ohm_m is None
        else cfrp_sleeve_resistivity_hoop_ohm_m
    )
    if cfg.rotor_sleeve is None:
        metallic_t: float | None = None
        cfrp_t: float | None = None
    else:
        slv_name = cfg.rotor_sleeve.material_type.lower()
        is_composite = any(
            tok in slv_name for tok in ("cfrp", "carbon", "toray", "hexcel", "glass", "kevlar", "composite")
        )
        metallic_t = (
            sleeve_t
            if (metallic_sleeve_resistivity_ohm_m is not None or (not is_composite and cfrp_rho is None))
            else None
        )
        cfrp_t = (
            sleeve_t
            if (cfrp_rho is not None or (is_composite and metallic_sleeve_resistivity_ohm_m is None))
            else None
        )

    return MeshGeometryInputs(
        airgap_diameter_m=airgap_diameter_m,
        mechanical_airgap_m=airgap_eff,
        slot_opening_m=slot_opening_m,
        tooth_width_m=tooth_width_m,
        stator_yoke_thickness_m=stator_yoke_thickness_m,
        rotor_yoke_thickness_m=rotor_yoke_thickness_m,
        magnet_thickness_m=magnet_thickness_m,
        pole_pairs=pole_pairs,
        num_slots=num_slots,
        sector_symmetry=sym,
        bridge_thickness_m=bridge_thickness_m,
        tooth_tip_thickness_m=tooth_tip_thickness_m,
        max_electrical_freq_hz=f_e_max,
        pwm_freq_hz=cfg.electrical_operating_limits.f_switching_pwm_hz,
        conductor_resistivity_ohm_m=conductor_resistivity_ohm_m,
        magnet_resistivity_ohm_m=cfg.permanent_magnet.electrical_resistivity_ohm_m,
        metallic_sleeve_resistivity_ohm_m=metallic_sleeve_resistivity_ohm_m,
        metallic_sleeve_thickness_m=metallic_t,
        stator_bore_sleeve_thickness_m=cfg.winding_and_cooling.stator_bore_sleeve_thickness_m,
        cfrp_sleeve_resistivity_hoop_ohm_m=cfrp_rho,
        cfrp_sleeve_thickness_m=cfrp_t,
        element_order=element_order,
    )


def build_lptn_parameters(
    cfg: DesignRequirements,
    airgap_diameter_m: float,
    stack_length_m: float,
    stator_outer_radius_m: float,
    yoke_thickness_m: float,
    tooth_height_m: float,
    tooth_width_m: float,
    slot_width_m: float,
    slot_height_m: float,
    num_slots: int,
    magnet_thickness_m: float,
    k_cu_net: float,
    masses_kg: dict[str, float] | None = None,
    h_contact_stator_housing_w_m2k: float | None = None,
    h_coolant_housing_w_m2k: float | None = None,
    h_coolant_ew_de_w_m2k: float | None = None,
    h_coolant_ew_nde_w_m2k: float | None = None,
    h_coolant_in_slot_w_m2k: float | None = None,
    fluid_props_csv: str | Path | None = None,
    end_winding_cooling_topology: Literal["series_de_to_nde", "parallel_inlet"] = "series_de_to_nde",
    coolant_max_bulk_temp_c: float | None = None,
    coolant_max_wall_film_temp_c: float | None = None,
    in_slot_channel_dh_m: float | None = None,
    coolant_channel_dh_m: float | None = None,
    coolant_channel_length_m: float | None = None,
    coolant_parallel_channels: int | None = None,
    coolant_channel_cross_section_area_m2: float | None = None,
    coolant_laminar_poiseuille_f_re: float = 64.0,
    h_coolant_shaft_bore_w_m2k: float | None = None,
    r_adhesive_k_w: float | None = None,
    r_bearing_to_shaft_k_w: float | None = None,
    r_bearing_to_housing_k_w: float | None = None,
    rotor_hub_thickness_m: float | None = None,
    airgap_emissivity_eff: float | None = None,
    k_stator_iron_axial_w_mk: float | None = None,
    k_stator_bore_sleeve_w_mk: float | None = None,
    rotor_sleeve_thickness_m: float | None = None,
    shaft_outer_diameter_m: float | None = None,
    candidate_mechanical_airgap_m: float | None = None,
    h_ambient_housing_w_m2k: float | None = None,
    t_ambient_c: float | None = None,
) -> LptnParameters:
    """Construct geometry- and contract-grounded 11-node LptnParameters from DesignRequirements."""
    wind = cfg.winding_and_cooling
    env = cfg.regulatory_envelope
    mag = cfg.permanent_magnet
    topo = cfg.machine_topology
    airgap_eff, airgap_is_candidate = _resolve_mechanical_airgap_m(cfg, candidate_mechanical_airgap_m)
    cm = wind.cooling_method.lower()
    ct = wind.coolant_type.lower()
    is_air_cooled = ("air" in cm and "oil" not in cm and "water" not in cm) or ("air" in ct)

    kz_slot, kt_slot = homogenized_slot_conductivity_w_mk(k_cu_net, wind.conductor_type)
    if topo.flux_direction == "radial_inner_rotor":
        housing_r_out = stator_outer_radius_m + max(env.stator_housing_radial_thickness_m, 0.002)
    else:
        housing_r_out = max(1e-4, stator_outer_radius_m - max(env.stator_housing_radial_thickness_m, 0.002))

    assumptions: list[AssumedProperty] = []
    if wind.coolant_flow_rate_m3_s is not None:
        flow_rate = wind.coolant_flow_rate_m3_s
    else:
        flow_rate, a_flow = assumed_constant(
            "coolant_air_flow_rate_m3_s" if is_air_cooled else "coolant_liquid_flow_rate_m3_s"
        )
        assumptions.append(a_flow)

    if h_contact_stator_housing_w_m2k is None:
        h_contact_eff, a_hc = assumed_constant("h_contact_stator_housing_w_m2k")
        assumptions.append(a_hc)
    else:
        h_contact_eff = h_contact_stator_housing_w_m2k

    if coolant_channel_dh_m is None:
        ch_dh_eff, a_dh = assumed_constant("coolant_channel_dh_m")
        assumptions.append(a_dh)
    else:
        ch_dh_eff = coolant_channel_dh_m

    if coolant_channel_length_m is None:
        ch_len_eff, a_clen = assumed_constant("coolant_channel_length_m")
        assumptions.append(a_clen)
    else:
        ch_len_eff = coolant_channel_length_m

    if coolant_parallel_channels is None:
        ch_n_val, a_cn = assumed_constant("coolant_parallel_channels")
        ch_n_eff = int(ch_n_val)
        assumptions.append(a_cn)
    else:
        ch_n_eff = coolant_parallel_channels

    if r_adhesive_k_w is None:
        r_adh_eff, a_radh = assumed_constant("r_adhesive_k_w")
        assumptions.append(a_radh)
    else:
        r_adh_eff = r_adhesive_k_w

    if r_bearing_to_shaft_k_w is None:
        r_bs_eff, a_rbs = assumed_constant("r_bearing_to_shaft_k_w")
        assumptions.append(a_rbs)
    else:
        r_bs_eff = r_bearing_to_shaft_k_w

    if r_bearing_to_housing_k_w is None:
        r_bh_eff, a_rbh = assumed_constant("r_bearing_to_housing_k_w")
        assumptions.append(a_rbh)
    else:
        r_bh_eff = r_bearing_to_housing_k_w
    fp: FluidProperties | None = None
    if fluid_props_csv is not None:
        fp = load_fluid_props_csv(fluid_props_csv, wind.coolant_inlet_temp_c)
        rho_c, cp_c, mu_c, k_c = (
            fp.density_kg_m3,
            fp.specific_heat_j_kgk,
            fp.dynamic_viscosity_pa_s,
            fp.thermal_conductivity_w_mk,
        )
    elif is_air_cooled:
        if wind.coolant_density_kg_m3 is not None:
            rho_c = wind.coolant_density_kg_m3
        else:
            rho_c, a = assumed_constant("coolant_air_density_kg_m3")
            assumptions.append(a)
        if wind.coolant_specific_heat_j_kgk is not None:
            cp_c = wind.coolant_specific_heat_j_kgk
        else:
            cp_c, a = assumed_constant("coolant_air_cp_j_kgk")
            assumptions.append(a)
        mu_c, a_mu = assumed_constant("coolant_air_viscosity_pa_s")
        k_c, a_kc = assumed_constant("coolant_air_k_w_mk")
        assumptions.extend([a_mu, a_kc])
    else:
        if wind.coolant_density_kg_m3 is not None:
            rho_c = wind.coolant_density_kg_m3
        else:
            rho_c, a = assumed_constant("coolant_liquid_density_kg_m3")
            assumptions.append(a)
        if wind.coolant_specific_heat_j_kgk is not None:
            cp_c = wind.coolant_specific_heat_j_kgk
        else:
            cp_c, a = assumed_constant("coolant_liquid_cp_j_kgk")
            assumptions.append(a)
        mu_c, a_mu = assumed_constant("coolant_liquid_viscosity_pa_s")
        k_c, a_kc = assumed_constant("coolant_oil_k_w_mk" if "oil" in ct else "coolant_water_glycol_k_w_mk")
        assumptions.extend([a_mu, a_kc])

    d_shaft_bore = cfg.rotor_core_and_shaft.shaft_inner_diameter_m
    has_in_slot = ("in_slot" in cm) and (wind.in_slot_cooling_area_fraction > 0.0)
    has_ew_liquid = any(tok in cm for tok in ("spray", "oil", "flooded", "immersion"))
    has_shaft_liquid = (d_shaft_bore > 0.0) and ("shaft" in cm)
    has_housing_jacket = (not is_air_cooled) and (
        any(tok in cm for tok in ("jacket", "housing", "water", "glycol"))
        or (not has_in_slot and not has_ew_liquid and not has_shaft_liquid)
    )
    n_ch_paths = max(1, int(has_housing_jacket) + int(has_in_slot) + int(has_shaft_liquid))
    flow_per_circuit = flow_rate / n_ch_paths

    housing_wetted_area: float | None = None
    h_amb_eff = 0.0 if h_ambient_housing_w_m2k is None else h_ambient_housing_w_m2k
    if h_coolant_housing_w_m2k is None:
        if is_air_cooled:
            h_housing_eff, a_h = assumed_constant("h_air_cooled_housing_w_m2k")
            assumptions.append(a_h)
        elif has_housing_jacket:
            if fluid_props_csv is not None or (
                wind.coolant_flow_rate_m3_s is not None and wind.coolant_density_kg_m3 is not None
            ):
                hyd = coolant_energy_balance(
                    p_rejected_w=0.0,
                    coolant_inlet_temp_c=wind.coolant_inlet_temp_c,
                    flow_rate_m3_s=flow_per_circuit,
                    density_kg_m3=rho_c,
                    specific_heat_j_kgk=cp_c,
                    dynamic_viscosity_pa_s=mu_c,
                    hydraulic_diameter_m=ch_dh_eff,
                    channel_length_m=ch_len_eff,
                    n_parallel_channels=ch_n_eff,
                    channel_cross_section_area_m2=coolant_channel_cross_section_area_m2,
                    laminar_poiseuille_f_re=coolant_laminar_poiseuille_f_re,
                )
                pr_c = mu_c * cp_c / k_c
                h_housing_eff = convective_htc_channel_w_m2k(
                    hyd.reynolds_number, pr_c, k_c, ch_dh_eff, ch_len_eff
                )
                perim_ch = (
                    (4.0 * coolant_channel_cross_section_area_m2 / ch_dh_eff)
                    if coolant_channel_cross_section_area_m2 is not None
                    else (math.pi * ch_dh_eff)
                )
                housing_wetted_area = ch_n_eff * perim_ch * ch_len_eff
            else:
                h_housing_eff, a_h = assumed_constant("h_jacket_default_w_m2k")
                assumptions.append(a_h)
        else:
            # Non-jacket liquid-cooled motor (e.g. direct oil spray / in-slot oil): exterior housing has ambient air sink
            h_housing_eff = 0.0
            if h_ambient_housing_w_m2k is None:
                h_amb_eff, a_h = assumed_constant("h_housing_ambient_air_w_m2k")
                assumptions.append(a_h)
    else:
        h_housing_eff = h_coolant_housing_w_m2k

    if t_ambient_c is not None:
        t_amb_eff: float | None = t_ambient_c
    elif h_amb_eff > 0.0:
        if env.t_ambient_max_c is not None:
            t_amb_eff = env.t_ambient_max_c
        else:
            t_amb_eff = wind.coolant_inlet_temp_c
            assumptions.append(
                AssumedProperty(
                    name="t_ambient_c",
                    value=float(t_amb_eff),
                    unit="degC",
                    reason=(
                        "Fallback exterior ambient air temperature set equal to coolant_inlet_temp_c "
                        "(roughly neutral ambient path; set regulatory_envelope.t_ambient_max_c or pass t_ambient_c explicitly)"
                    ),
                )
            )
    else:
        t_amb_eff = None

    if h_coolant_ew_de_w_m2k is None:
        if has_ew_liquid:
            h_ew_de, a_ew = assumed_constant("h_ew_spray_default_w_m2k")
            assumptions.append(a_ew)
        else:
            h_ew_de = 0.0
    else:
        h_ew_de = h_coolant_ew_de_w_m2k
    if h_coolant_ew_nde_w_m2k is None:
        h_ew_nde = h_ew_de if has_ew_liquid else 0.0
    else:
        h_ew_nde = h_coolant_ew_nde_w_m2k

    a_cool_cross = wind.in_slot_cooling_area_fraction * slot_width_m * slot_height_m
    if in_slot_channel_dh_m is not None:
        in_slot_dh_eff = in_slot_channel_dh_m
    elif has_in_slot:
        in_slot_dh_eff, a_is_dh = assumed_constant("in_slot_channel_dh_m")
        assumptions.append(a_is_dh)
    else:
        in_slot_dh_eff = 0.0

    if h_coolant_in_slot_w_m2k is None:
        if has_in_slot:
            hyd_slot = coolant_energy_balance(
                p_rejected_w=0.0,
                coolant_inlet_temp_c=wind.coolant_inlet_temp_c,
                flow_rate_m3_s=flow_per_circuit,
                density_kg_m3=rho_c,
                specific_heat_j_kgk=cp_c,
                dynamic_viscosity_pa_s=mu_c,
                hydraulic_diameter_m=in_slot_dh_eff,
                channel_length_m=stack_length_m,
                n_parallel_channels=num_slots,
                channel_cross_section_area_m2=a_cool_cross,
            )
            h_in_slot_eff = convective_htc_channel_w_m2k(
                hyd_slot.reynolds_number, mu_c * cp_c / k_c, k_c, in_slot_dh_eff, stack_length_m
            )
        else:
            h_in_slot_eff = 0.0
    else:
        h_in_slot_eff = h_coolant_in_slot_w_m2k

    k_iron, a_iron = resolve_stator_steel_conductivity_w_mk(
        cfg.stator_steel.catalog_id, cfg.stator_steel.grade_name
    )
    assumptions.append(a_iron)
    k_hub, a_hub = resolve_rotor_hub_conductivity_w_mk(
        cfg.rotor_core_and_shaft.catalog_id, cfg.rotor_core_and_shaft.core_material_name
    )
    assumptions.append(a_hub)
    if cfg.rotor_sleeve is not None:
        k_sleeve, a_slv = resolve_sleeve_conductivity_w_mk(
            cfg.rotor_sleeve.catalog_id, cfg.rotor_sleeve.material_type
        )
        assumptions.append(a_slv)
    else:
        k_sleeve = 12.0

    sleeve_t, sleeve_source = _resolve_rotor_sleeve_thickness_m(
        cfg, rotor_sleeve_thickness_m, arg_name="rotor_sleeve_thickness_m"
    )
    if h_in_slot_eff > 0.0 and wind.in_slot_cooling_area_fraction > 0.0:
        # Circular/micro-channel wetted perimeter = 4 * A_cross / d_h
        in_slot_area = num_slots * (4.0 * a_cool_cross / max(in_slot_dh_eff, 1e-4)) * stack_length_m
    else:
        in_slot_area = 0.0

    shaft_bore_area = (math.pi * d_shaft_bore * stack_length_m) if d_shaft_bore > 0.0 else 0.0
    if h_coolant_shaft_bore_w_m2k is None:
        if has_shaft_liquid:
            hyd_bore = coolant_energy_balance(
                p_rejected_w=0.0,
                coolant_inlet_temp_c=wind.coolant_inlet_temp_c,
                flow_rate_m3_s=flow_per_circuit,
                density_kg_m3=rho_c,
                specific_heat_j_kgk=cp_c,
                dynamic_viscosity_pa_s=mu_c,
                hydraulic_diameter_m=d_shaft_bore,
                channel_length_m=stack_length_m,
                n_parallel_channels=1,
            )
            h_shaft_bore = convective_htc_channel_w_m2k(
                hyd_bore.reynolds_number, mu_c * cp_c / k_c, k_c, d_shaft_bore, stack_length_m
            )
        else:
            h_shaft_bore = 0.0
    else:
        h_shaft_bore = h_coolant_shaft_bore_w_m2k

    r_gap = 0.5 * airgap_diameter_m
    if shaft_outer_diameter_m is not None:
        if shaft_outer_diameter_m < cfg.rotor_core_and_shaft.shaft_outer_diameter_min_m - 1e-9:
            raise ValueError(
                f"shaft_outer_diameter_m {shaft_outer_diameter_m:.6f} m < minimum "
                f"{cfg.rotor_core_and_shaft.shaft_outer_diameter_min_m:.6f} m."
            )
    if rotor_hub_thickness_m is not None:
        if rotor_hub_thickness_m <= 0.0:
            raise ValueError(f"rotor_hub_thickness_m must be > 0, got {rotor_hub_thickness_m}.")
        hub_thickness_eff = rotor_hub_thickness_m
    elif topo.flux_direction == "radial_inner_rotor":
        r_mag_in_geom = r_gap - airgap_eff - sleeve_t - magnet_thickness_m
        shaft_od_eff = (
            shaft_outer_diameter_m
            if shaft_outer_diameter_m is not None
            else cfg.rotor_core_and_shaft.shaft_outer_diameter_min_m
        )
        r_shaft_out_geom = 0.5 * shaft_od_eff
        hub_thickness_eff = r_mag_in_geom - r_shaft_out_geom
        if hub_thickness_eff <= 0.0:
            raise ValueError(
                f"Derived inner-rotor hub thickness <= 0 ({hub_thickness_eff:.6f} m) from r_mag_in={r_mag_in_geom:.6f} m "
                f"and r_shaft_out={r_shaft_out_geom:.6f} m; pass rotor_hub_thickness_m explicitly or fix geometry."
            )
        if shaft_outer_diameter_m is None:
            gap_label = (
                "candidate_mechanical_airgap_m"
                if airgap_is_candidate
                else (
                    "mechanical_airgap_min_m + stator_bore_sleeve_thickness_m"
                    if wind.stator_bore_sleeve_thickness_m > 0.0
                    else "mechanical_airgap_min_m"
                )
            )
            assumptions.append(
                AssumedProperty(
                    name="rotor_hub_thickness_m",
                    value=hub_thickness_eff,
                    unit="m",
                    reason=(
                        f"Derived from shaft_outer_diameter_min_m={shaft_od_eff:.4f} m (config minimum bound), "
                        f"{gap_label}={airgap_eff:.4f} m, "
                        f"sleeve_t={sleeve_t:.4f} m ({sleeve_source}), "
                        f"and magnet_thickness_m={magnet_thickness_m:.4f} m"
                    ),
                )
            )
    else:
        raise ValueError(
            "rotor_hub_thickness_m is required for radial_outer_rotor (outer-rotor back-iron ring thickness "
            "cannot be derived from DesignRequirements without silent geometric defaults)."
        )

    if masses_kg is not None:
        caps = estimate_lptn_capacitances_j_k(masses_kg)
    else:
        rho_steel = cfg.stator_steel.mass_density_kg_m3 * cfg.stator_steel.stacking_factor_kst
        if topo.flux_direction == "radial_inner_rotor":
            r_yoke_in = max(1e-4, stator_outer_radius_m - yoke_thickness_m)
            yoke_vol = math.pi * abs(stator_outer_radius_m**2 - r_yoke_in**2) * stack_length_m
            r_mag_out = max(1e-4, r_gap - airgap_eff - sleeve_t)
            r_mag_in = max(1e-4, r_mag_out - magnet_thickness_m)
            r_hub_in = max(1e-4, r_mag_in - hub_thickness_eff)
            hub_vol = math.pi * max(1e-6, r_mag_in**2 - r_hub_in**2) * stack_length_m
            slv_vol = math.pi * max(0.0, (r_mag_out + sleeve_t) ** 2 - r_mag_out**2) * stack_length_m
        else:
            r_yoke_out = stator_outer_radius_m + yoke_thickness_m
            yoke_vol = math.pi * abs(r_yoke_out**2 - stator_outer_radius_m**2) * stack_length_m
            r_mag_in = r_gap + airgap_eff + sleeve_t
            r_mag_out = r_mag_in + magnet_thickness_m
            hub_vol = math.pi * max(1e-6, (r_mag_out + hub_thickness_eff) ** 2 - r_mag_out**2) * stack_length_m
            slv_vol = math.pi * max(0.0, r_mag_in**2 - (r_mag_in - sleeve_t) ** 2) * stack_length_m
        m_cu_slot = max(1e-3, num_slots * slot_width_m * slot_height_m * stack_length_m * k_cu_net * 8960.0)
        m_ew_each = max(1e-3, m_cu_slot * (wind.end_winding_overhang_est_m / max(stack_length_m, 1e-3)))
        rho_slv = cfg.rotor_sleeve.mass_density_kg_m3 if cfg.rotor_sleeve is not None else 1600.0
        rho_housing, a_rho_h = assumed_constant("housing_density_kg_m3")
        m_bearing_def, a_m_brg = assumed_constant("bearing_mass_kg")
        assumptions.extend([a_rho_h, a_m_brg])
        est_masses = {
            "housing": max(1e-3, math.pi * abs(housing_r_out**2 - stator_outer_radius_m**2) * stack_length_m * rho_housing),
            "stator_yoke": max(1e-3, yoke_vol * rho_steel),
            "stator_teeth": max(1e-3, num_slots * tooth_width_m * tooth_height_m * stack_length_m * rho_steel),
            "slot_cu_bottom": 0.5 * m_cu_slot,
            "slot_cu_top": 0.5 * m_cu_slot,
            "end_winding_de": m_ew_each,
            "end_winding_nde": m_ew_each,
            "rotor_sleeve": max(1e-4, slv_vol * rho_slv),
            "rotor_magnet": max(1e-3, math.pi * abs(r_mag_out**2 - r_mag_in**2) * stack_length_m * mag.mass_density_kg_m3),
            "rotor_hub_shaft": max(1e-3, hub_vol * cfg.rotor_core_and_shaft.mass_density_kg_m3),
            "bearings": m_bearing_def,
        }
        caps = estimate_lptn_capacitances_j_k(est_masses)

    k_housing_def, a_kh = assumed_constant("k_housing_w_mk")
    k_liner_def, a_kl = assumed_constant("k_slot_liner_w_mk")
    k_mag_def, a_km = assumed_constant("k_magnet_radial_w_mk")
    assumptions.extend([a_kh, a_kl, a_km])

    ag = select_airgap_fluid_properties(cfg, fluid_props=fp)
    _extend_unique_assumptions(assumptions, ag.thermal_assumptions)

    if airgap_emissivity_eff is None:
        eps_eff, a_eps = assumed_constant("airgap_emissivity_eff")
        assumptions.append(a_eps)
    else:
        eps_eff = airgap_emissivity_eff

    if k_stator_iron_axial_w_mk is None:
        k_iron_ax_eff, a_kax = assumed_constant("k_stator_iron_axial_w_mk")
        assumptions.append(a_kax)
    else:
        k_iron_ax_eff = k_stator_iron_axial_w_mk

    if k_stator_bore_sleeve_w_mk is not None:
        k_bore_slv_eff: float | None = k_stator_bore_sleeve_w_mk
    elif wind.stator_bore_sleeve_thickness_m > 0.0:
        k_bore_slv_eff, a_kbs = assumed_constant("k_stator_bore_sleeve_w_mk")
        assumptions.append(a_kbs)
    else:
        k_bore_slv_eff = None

    return LptnParameters(
        r_airgap_m=r_gap,
        airgap_clearance_m=airgap_eff,
        stack_length_m=stack_length_m,
        stator_outer_radius_m=stator_outer_radius_m,
        housing_outer_radius_m=housing_r_out,
        yoke_thickness_m=yoke_thickness_m,
        tooth_height_m=tooth_height_m,
        slot_width_m=slot_width_m,
        slot_height_m=slot_height_m,
        num_slots=num_slots,
        end_winding_overhang_m=wind.end_winding_overhang_est_m,
        rotor_sleeve_thickness_m=sleeve_t,
        magnet_thickness_m=magnet_thickness_m,
        k_stator_iron_radial_w_mk=k_iron,
        k_housing_w_mk=k_housing_def,
        k_slot_axial_w_mk=kz_slot,
        k_slot_transverse_w_mk=kt_slot,
        k_slot_liner_w_mk=k_liner_def,
        slot_liner_thickness_m=max(wind.slot_liner_thickness_m, 1e-6),
        k_sleeve_radial_w_mk=k_sleeve,
        k_magnet_radial_w_mk=k_mag_def,
        k_rotor_hub_w_mk=k_hub,
        h_contact_stator_housing_w_m2k=h_contact_eff,
        h_coolant_housing_w_m2k=h_housing_eff,
        h_coolant_ew_de_w_m2k=h_ew_de,
        h_coolant_ew_nde_w_m2k=h_ew_nde,
        h_coolant_in_slot_w_m2k=h_in_slot_eff,
        in_slot_cooled_area_m2=in_slot_area,
        h_coolant_shaft_bore_w_m2k=h_shaft_bore,
        shaft_bore_area_m2=shaft_bore_area,
        r_adhesive_k_w=r_adh_eff,
        r_bearing_to_shaft_k_w=r_bs_eff,
        r_bearing_to_housing_k_w=r_bh_eff,
        coolant_inlet_temp_c=wind.coolant_inlet_temp_c,
        coolant_flow_rate_m3_s=flow_rate,
        coolant_density_kg_m3=rho_c,
        coolant_specific_heat_j_kgk=cp_c,
        coolant_viscosity_pa_s=mu_c,
        coolant_channel_dh_m=ch_dh_eff,
        coolant_channel_length_m=ch_len_eff,
        coolant_parallel_channels=ch_n_eff,
        capacitances_j_k=caps,
        max_winding_hotspot_c=wind.max_winding_hotspot_c,
        t_magnet_max_c=mag.t_magnet_max_c,
        max_sleeve_temp_c=cfg.rotor_sleeve.max_operating_temp_c if cfg.rotor_sleeve is not None else None,
        max_bearing_temp_c=wind.max_bearing_temp_c,
        max_adhesive_tg_c=wind.max_adhesive_tg_c,
        airgap_fluid_k_w_mk=ag.thermal_conductivity_w_mk,
        airgap_fluid_nu_m2_s=ag.kinematic_viscosity_m2_s,
        airgap_emissivity_eff=eps_eff,
        airgap_fluid_pr=ag.prandtl_number,
        flux_direction=topo.flux_direction,
        tooth_width_m=tooth_width_m,
        rotor_hub_thickness_m=hub_thickness_eff,
        stator_bore_sleeve_thickness_m=wind.stator_bore_sleeve_thickness_m,
        k_stator_bore_sleeve_w_mk=k_bore_slv_eff,
        k_stator_iron_axial_w_mk=k_iron_ax_eff,
        end_winding_cooling_topology=end_winding_cooling_topology,
        coolant_max_bulk_temp_c=(
            coolant_max_bulk_temp_c if coolant_max_bulk_temp_c is not None else wind.coolant_max_bulk_temp_c
        ),
        coolant_max_wall_film_temp_c=(
            coolant_max_wall_film_temp_c
            if coolant_max_wall_film_temp_c is not None
            else wind.coolant_max_wall_film_temp_c
        ),
        phase_separator_thickness_m=wind.phase_separator_thickness_m,
        housing_coolant_wetted_area_m2=housing_wetted_area,
        coolant_channel_cross_section_area_m2=coolant_channel_cross_section_area_m2,
        coolant_laminar_poiseuille_f_re=coolant_laminar_poiseuille_f_re,
        h_ambient_housing_w_m2k=h_amb_eff,
        t_ambient_c=t_amb_eff,
        assumptions=tuple(assumptions),
    )


def build_cfrp_sleeve_kwargs(
    cfg: DesignRequirements,
    r_hub_in_m: float,
    r_hub_out_m: float,
    r_mag_out_m: float,
    stack_length_m: float,
    radial_interference_m: float,
    t_sc_pk_nm: float,
    radial_thickness_m: float | None = None,
    cure_temp_c: float | None = None,
) -> dict[str, object]:
    """Build keyword dict for evaluate_cfrp_sleeve_4corner() from DesignRequirements."""
    if cfg.rotor_sleeve is None:
        raise ValueError("build_cfrp_sleeve_kwargs requires non-null cfg.rotor_sleeve.")
    slv = cfg.rotor_sleeve
    t_slv = radial_thickness_m if radial_thickness_m is not None else slv.radial_thickness_m
    if t_slv is None or t_slv <= 0.0:
        raise ValueError("radial_thickness_m must be provided when cfg.rotor_sleeve.radial_thickness_m is null.")
    env = cfg.regulatory_envelope
    mag = cfg.permanent_magnet
    rot = cfg.rotor_core_and_shaft

    # Select physically matching magnet CTE: radial poles expand by cte_parallel; Halbach averages both
    if cfg.machine_topology.rotor_type == "spm_halbach" and mag.cte_parallel_per_k is not None and mag.cte_perp_per_k is not None:
        mag_cte = 0.5 * (mag.cte_parallel_per_k + mag.cte_perp_per_k)
    elif mag.cte_parallel_per_k is not None:
        mag_cte = mag.cte_parallel_per_k
    elif mag.cte_perp_per_k is not None:
        mag_cte = mag.cte_perp_per_k
    else:
        mag_cte = 1.2e-5

    slv_name = slv.material_type.lower()
    is_composite = any(tok in slv_name for tok in ("cfrp", "carbon", "toray", "hexcel", "glass", "kevlar", "composite"))
    e_radial = (
        slv.youngs_modulus_radial_pa
        if slv.youngs_modulus_radial_pa is not None
        else (1.0e10 if is_composite else slv.youngs_modulus_hoop_pa)
    )
    cte_radial = (
        slv.cte_radial_per_k
        if slv.cte_radial_per_k is not None
        else (3.0e-5 if is_composite else slv.cte_hoop_per_k)
    )
    resolved_cure = cure_temp_c if cure_temp_c is not None else slv.cure_temp_c

    return {
        "r_hub_in_m": r_hub_in_m,
        "r_hub_out_m": r_hub_out_m,
        "r_mag_out_m": r_mag_out_m,
        "r_sleeve_out_m": r_mag_out_m + t_slv,
        "stack_length_m": stack_length_m,
        "radial_interference_m": radial_interference_m,
        "t_cold_c": env.t_ambient_min_c,
        "t_hot_c": mag.t_magnet_max_c,
        "n_overspeed_rpm": env.max_operating_speed_rpm * env.overspeed_factor,
        "t_sc_pk_nm": t_sc_pk_nm,
        "hub_density_kg_m3": rot.mass_density_kg_m3,
        "hub_youngs_modulus_pa": rot.youngs_modulus_pa,
        "hub_poisson": 0.30,
        "hub_cte_per_k": rot.cte_per_k,
        "mag_density_kg_m3": mag.mass_density_kg_m3,
        "mag_youngs_modulus_pa": mag.youngs_modulus_pa if mag.youngs_modulus_pa is not None else 1.40e11,
        "mag_poisson": 0.24,
        "mag_cte_per_k": mag_cte,
        "mag_compressive_strength_pa": mag.compressive_strength_pa if mag.compressive_strength_pa is not None else 8.0e8,
        "mag_allowable_hoop_tension_pa": mag.flexural_strength_pa if mag.flexural_strength_pa is not None else 0.0,
        "sleeve_density_kg_m3": slv.mass_density_kg_m3,
        "sleeve_e_hoop_pa": slv.youngs_modulus_hoop_pa,
        "sleeve_e_radial_pa": e_radial,
        "sleeve_nu_theta_r": 0.28 if is_composite else 0.30,
        "sleeve_cte_hoop_per_k": slv.cte_hoop_per_k,
        "sleeve_cte_radial_per_k": cte_radial,
        "sleeve_allowable_hoop_stress_pa": slv.allowable_hoop_stress_pa,
        "sleeve_safety_factor_min": slv.safety_factor_min,
        "sleeve_allowable_radial_tensile_stress_pa": slv.allowable_radial_tensile_stress_pa,
        "cure_temp_c": resolved_cure,
        "hub_yield_strength_pa": rot.yield_strength_pa,
    }


def build_windage_kwargs(
    cfg: DesignRequirements,
    rotor_outer_radius_m: float,
    stack_length_m: float,
    speed_rpm: float | None = None,
    fluid_props_csv: str | Path | None = None,
    shaft_outer_diameter_m: float | None = None,
    candidate_mechanical_airgap_m: float | None = None,
) -> tuple[dict[str, object], list[AssumedProperty]]:
    """Build keyword dict for evaluate_windage_loss() plus tracked AssumedProperty defaults."""
    env = cfg.regulatory_envelope
    wind = cfg.winding_and_cooling
    mech_gap_eff, gap_is_candidate = _resolve_mechanical_airgap_m(cfg, candidate_mechanical_airgap_m)
    eff_gap = max(1e-5, mech_gap_eff - wind.stator_bore_sleeve_thickness_m)
    windage_assumptions: list[AssumedProperty] = []
    if wind.stator_bore_sleeve_thickness_m > 0.0:
        rough, a_rough = assumed_constant("windage_roughness_bore_sleeve")
    else:
        rough, a_rough = assumed_constant("windage_roughness_slotted_stator")
    windage_assumptions.append(a_rough)

    ag = select_airgap_fluid_properties(cfg, fluid_props_csv=fluid_props_csv)
    windage_assumptions.extend(ag.windage_assumptions)

    shaft_od_min = cfg.rotor_core_and_shaft.shaft_outer_diameter_min_m
    if shaft_outer_diameter_m is not None:
        if shaft_outer_diameter_m < shaft_od_min - 1e-9:
            raise ValueError(
                f"shaft_outer_diameter_m {shaft_outer_diameter_m:.6f} m < minimum {shaft_od_min:.6f} m."
            )
        r_shaft_m = 0.5 * shaft_outer_diameter_m
    else:
        r_shaft_m = 0.5 * shaft_od_min
        gap_label = (
            "candidate_mechanical_airgap_m"
            if gap_is_candidate
            else (
                "mechanical_airgap_min_m + stator_bore_sleeve_thickness_m"
                if wind.stator_bore_sleeve_thickness_m > 0.0
                else "mechanical_airgap_min_m"
            )
        )
        windage_assumptions.append(
            AssumedProperty(
                name="windage_r_shaft_m",
                value=r_shaft_m,
                unit="m",
                reason=(
                    f"Derived from shaft_outer_diameter_min_m={shaft_od_min:.4f} m (config minimum bound) "
                    f"with airgap clearance from {gap_label}={mech_gap_eff:.4f} m"
                ),
            )
        )

    return (
        {
            "rotor_outer_radius_m": rotor_outer_radius_m,
            "airgap_clearance_m": eff_gap,
            "stack_length_m": stack_length_m,
            "speed_rpm": env.max_operating_speed_rpm if speed_rpm is None else speed_rpm,
            "fluid_density_kg_m3": ag.density_kg_m3,
            "fluid_kinematic_viscosity_m2_s": ag.kinematic_viscosity_m2_s,
            "stator_roughness_factor": rough,
            "r_shaft_m": r_shaft_m,
            "flux_direction": cfg.machine_topology.flux_direction,
        },
        windage_assumptions,
    )


def build_shaft_rotordynamics_kwargs(
    cfg: DesignRequirements,
    rotor_effective_mass_kg: float,
    t_sc_pk_nm: float,
    bearing_pitch_diameter_m: float,
    bearing_dynamic_capacity_c_n: float,
    bearing_max_dm_n_mm_rpm: float,
    *,
    shaft_outer_diameter_m: float | None = None,
    bearing_span_m: float | None = None,
    bearing_radial_stiffness_n_m: float | None = None,
    overhang_length_m: float | None = None,
    shaft_ultimate_strength_pa: float | None = None,
    t_rated_nm: float | None = None,
    pole_pairs: int | None = None,
    rotor_polar_inertia_kg_m2: float | None = None,
    torsion_shaft_length_m: float | None = None,
    load_polar_inertia_kg_m2: float | None = None,
    dwell_speeds_rpm: Sequence[float] | None = None,
    rotor_mounting: Literal["simply_supported", "cantilever"] = "simply_supported",
    bearing_outer_ring_rotating: bool = False,
    ump_radial_force_n: float = 0.0,
    external_radial_load_n: float = 0.0,
    axial_thrust_n: float = 0.0,
    include_timoshenko_shear: bool = True,
    bearing_min_l10h_hours: float | None = None,
    safety_factor_sc: float | None = None,
    balance_grade_g_mm_s: float | None = None,
    torsion_kt: float | None = None,
    bending_kt: float | None = None,
    shaft_poisson: float | None = None,
    critical_speed_margin_min: float | None = None,
    torsional_separation_margin: float | None = None,
    axial_preload_n: float | None = None,
    iso281_x_factor: float | None = None,
    iso281_y_factor: float | None = None,
    iso281_e_threshold: float | None = None,
    bearing_exponent_p: float | None = None,
    bearing_friction_coeff: float | None = None,
    lubricant_kinematic_viscosity_m2_s: float | None = None,
    palmgren_f0: float | None = None,
    slot_ripple_order: int | None = None,
) -> tuple[dict[str, object], list[AssumedProperty]]:
    """Build keyword dict for evaluate_shaft_and_rotordynamics() plus tracked AssumedProperty defaults."""
    env = cfg.regulatory_envelope
    rot = cfg.rotor_core_and_shaft
    assumptions: list[AssumedProperty] = []

    if shaft_outer_diameter_m is not None:
        if shaft_outer_diameter_m < rot.shaft_outer_diameter_min_m - 1e-9:
            raise ValueError(
                f"shaft_outer_diameter_m {shaft_outer_diameter_m:.6f} m < minimum "
                f"{rot.shaft_outer_diameter_min_m:.6f} m."
            )
        shaft_od_eff = shaft_outer_diameter_m
    else:
        shaft_od_eff = rot.shaft_outer_diameter_min_m
        assumptions.append(
            AssumedProperty(
                name="shaft_outer_diameter_m",
                value=shaft_od_eff,
                unit="m",
                reason=(
                    f"Derived from shaft_outer_diameter_min_m={rot.shaft_outer_diameter_min_m:.4f} m "
                    "(config minimum bound)"
                ),
            )
        )

    span_eff = bearing_span_m if bearing_span_m is not None else rot.bearing_span_m
    if span_eff is None:
        raise ValueError(
            "bearing_span_m must be provided when cfg.rotor_core_and_shaft.bearing_span_m is null."
        )
    stiff_eff = (
        bearing_radial_stiffness_n_m
        if bearing_radial_stiffness_n_m is not None
        else rot.bearing_radial_stiffness_n_m
    )
    if stiff_eff is None:
        raise ValueError(
            "bearing_radial_stiffness_n_m must be provided when "
            "cfg.rotor_core_and_shaft.bearing_radial_stiffness_n_m is null."
        )

    overhang_eff = overhang_length_m if overhang_length_m is not None else rot.overhang_length_m
    su_eff = (
        shaft_ultimate_strength_pa
        if shaft_ultimate_strength_pa is not None
        else rot.shaft_ultimate_strength_pa
    )
    if su_eff is not None and t_rated_nm is None:
        raise ValueError(
            "t_rated_nm is required whenever shaft_ultimate_strength_pa is provided "
            "(omitting it would assume zero mean torsion in the Goodman HCF check)."
        )

    def _resolve_const(explicit: float | None, const_key: str) -> float:
        if explicit is not None:
            return explicit
        val, assump = assumed_constant(const_key)
        assumptions.append(assump)
        return val

    if bearing_min_l10h_hours is not None:
        l10h_eff = bearing_min_l10h_hours
    elif rot.bearing_min_l10h_hours is not None:
        l10h_eff = rot.bearing_min_l10h_hours
    else:
        l10h_eff = _resolve_const(None, "bearing_min_l10h_hours")

    if safety_factor_sc is not None:
        sf_sc_eff = safety_factor_sc
    elif rot.sc_mech_safety_factor_min is not None:
        sf_sc_eff = rot.sc_mech_safety_factor_min
    else:
        sf_sc_eff = _resolve_const(None, "shaft_safety_factor_sc")

    dwells_eff = (
        tuple(float(s) for s in dwell_speeds_rpm)
        if dwell_speeds_rpm is not None
        else tuple(op.speed_rpm for op in cfg.duty_cycle_and_objectives.operating_points)
    )

    kwargs: dict[str, object] = {
        "shaft_outer_diameter_m": shaft_od_eff,
        "shaft_inner_diameter_m": rot.shaft_inner_diameter_m,
        "shaft_youngs_modulus_pa": rot.shaft_youngs_modulus_pa,
        "shaft_yield_strength_pa": rot.shaft_yield_strength_pa,
        "bearing_span_m": span_eff,
        "bearing_radial_stiffness_n_m": stiff_eff,
        "rotor_effective_mass_kg": rotor_effective_mass_kg,
        "n_max_rpm": env.max_operating_speed_rpm,
        "n_overspeed_rpm": env.max_operating_speed_rpm * env.overspeed_factor,
        "t_sc_pk_nm": t_sc_pk_nm,
        "bearing_pitch_diameter_m": bearing_pitch_diameter_m,
        "bearing_dynamic_capacity_c_n": bearing_dynamic_capacity_c_n,
        "bearing_max_dm_n_mm_rpm": bearing_max_dm_n_mm_rpm,
        "bearing_min_l10h_hours": l10h_eff,
        "balance_grade_g_mm_s": _resolve_const(balance_grade_g_mm_s, "shaft_balance_grade_g_mm_s"),
        "ump_radial_force_n": ump_radial_force_n,
        "torsion_kt": _resolve_const(torsion_kt, "shaft_torsion_kt"),
        "safety_factor_sc": sf_sc_eff,
        "critical_speed_margin_min": _resolve_const(
            critical_speed_margin_min, "shaft_critical_speed_margin_min"
        ),
        "bearing_exponent_p": _resolve_const(bearing_exponent_p, "bearing_exponent_p"),
        "bearing_friction_coeff": _resolve_const(bearing_friction_coeff, "bearing_friction_coeff"),
        "axial_preload_n": _resolve_const(axial_preload_n, "bearing_axial_preload_n"),
        "iso281_x_factor": _resolve_const(iso281_x_factor, "bearing_iso281_x_factor"),
        "iso281_y_factor": _resolve_const(iso281_y_factor, "bearing_iso281_y_factor"),
        "iso281_e_threshold": _resolve_const(iso281_e_threshold, "bearing_iso281_e_threshold"),
        "external_radial_load_n": external_radial_load_n,
        "axial_thrust_n": axial_thrust_n,
        "lubricant_kinematic_viscosity_m2_s": _resolve_const(
            lubricant_kinematic_viscosity_m2_s, "bearing_lubricant_kinematic_viscosity_m2_s"
        ),
        "palmgren_f0": _resolve_const(palmgren_f0, "bearing_palmgren_f0"),
        "shaft_poisson": _resolve_const(shaft_poisson, "shaft_poisson"),
        "include_timoshenko_shear": include_timoshenko_shear,
        "rotor_polar_inertia_kg_m2": rotor_polar_inertia_kg_m2,
        "torsion_shaft_length_m": torsion_shaft_length_m,
        "pole_pairs": pole_pairs,
        "bending_kt": _resolve_const(bending_kt, "shaft_bending_kt"),
        "shaft_ultimate_strength_pa": su_eff,
        "num_phases": cfg.electrical_operating_limits.num_phases,
        "load_polar_inertia_kg_m2": load_polar_inertia_kg_m2,
        "rotor_mounting": rotor_mounting,
        "bearing_outer_ring_rotating": bearing_outer_ring_rotating,
        "t_rated_nm": t_rated_nm,
        "overhang_length_m": overhang_eff,
        "dwell_speeds_rpm": dwells_eff,
        "torsional_separation_margin": _resolve_const(
            torsional_separation_margin, "shaft_torsional_separation_margin"
        ),
        "slot_ripple_order": slot_ripple_order,
    }
    return kwargs, assumptions


def run_electrical_spec_precheck(
    cfg: DesignRequirements,
    pole_pairs: int,
    psi_f_nom_wb: float,
    l_d_total_h: float,
    efficiency_est: float = 0.96,
    power_factor_rated: float = 0.90,
    t_mag_nom_c: float = 20.0,
    r_th_jc_per_switch_k_w: float = 0.25,
    v_dc_regen_v: float | None = None,
) -> dict[str, object]:
    """Run coupled PDIV, cont/peak/regen inverter fit, SOA, and cold UCG/MTPV precheck.

    ``v_dc_regen_v`` sets the DC-bus voltage evaluated for peak regeneration (defaults
    to ``cfg.electrical_operating_limits.v_dc_bus_nominal_v`` rather than the low-SOC
    discharge sag floor ``v_dc_bus_min_v``).
    """
    elec = cfg.electrical_operating_limits
    env = cfg.regulatory_envelope
    wind = cfg.winding_and_cooling
    mag = cfg.permanent_magnet
    duty = cfg.duty_cycle_and_objectives
    v_dc_regen_eff = elec.v_dc_bus_nominal_v if v_dc_regen_v is None else v_dc_regen_v
    if v_dc_regen_eff <= 0.0:
        raise ValueError("v_dc_regen_v must be positive.")

    is_oil = any(tok in wind.cooling_method.lower() for tok in ("in_slot_oil", "flooded", "immersion"))
    pdiv = evaluate_insulation_pdiv(
        v_dc_bus_max_v=elec.v_dc_bus_max_v,
        pdiv_min_v_pk=elec.pdiv_min_v_pk,
        max_voltage_overshoot_factor=elec.max_voltage_overshoot_factor,
        operating_altitude_m=env.operating_altitude_m,
        operating_temp_c=wind.max_winding_hotspot_c,
        is_oil_immersed=is_oil,
        oil_has_entrained_gas="spray" in wind.cooling_method.lower() or "mist" in wind.cooling_method.lower(),
        apply_temp_dielectric_derating=True,
    )

    n_overspeed = env.max_operating_speed_rpm * env.overspeed_factor
    f_e_max = pole_pairs * env.max_operating_speed_rpm / 60.0
    inv = evaluate_inverter_electrical_fit(
        p_mech_w=duty.continuous_active_power_w,
        efficiency_est=efficiency_est,
        v_dc_bus_min_v=elec.v_dc_bus_min_v,
        inverter_modulation_index_max=elec.inverter_modulation_index_max,
        i_phase_limit_arms=elec.i_phase_cont_arms,
        num_phases=elec.num_phases,
        power_factor=power_factor_rated,
        f_switching_pwm_hz=elec.f_switching_pwm_hz,
        f_elec_max_hz=f_e_max,
        min_pwm_to_fund_ratio=elec.min_pwm_to_fund_ratio,
        min_power_factor_rated=elec.min_power_factor_rated,
        v_dc_bus_max_v=elec.v_dc_bus_max_v,
        mode="drive",
    )
    inv_peak = evaluate_inverter_electrical_fit(
        p_mech_w=elec.peak_active_power_w,
        efficiency_est=efficiency_est,
        v_dc_bus_min_v=elec.v_dc_bus_min_v,
        inverter_modulation_index_max=elec.inverter_modulation_index_max,
        i_phase_limit_arms=elec.i_phase_max_arms,
        num_phases=elec.num_phases,
        power_factor=power_factor_rated,
        f_switching_pwm_hz=elec.f_switching_pwm_hz,
        f_elec_max_hz=f_e_max,
        min_pwm_to_fund_ratio=elec.min_pwm_to_fund_ratio,
        min_power_factor_rated=elec.min_power_factor_rated,
        v_dc_bus_max_v=elec.v_dc_bus_max_v,
        mode="drive",
    )
    inv_regen = (
        evaluate_inverter_electrical_fit(
            p_mech_w=duty.peak_regen_power_w,
            efficiency_est=efficiency_est,
            v_dc_bus_min_v=v_dc_regen_eff,
            inverter_modulation_index_max=elec.inverter_modulation_index_max,
            i_phase_limit_arms=elec.i_phase_max_arms,
            num_phases=elec.num_phases,
            power_factor=power_factor_rated,
            f_switching_pwm_hz=elec.f_switching_pwm_hz,
            f_elec_max_hz=f_e_max,
            min_pwm_to_fund_ratio=elec.min_pwm_to_fund_ratio,
            min_power_factor_rated=elec.min_power_factor_rated,
            v_dc_bus_max_v=elec.v_dc_bus_max_v,
            mode="regen",
        )
        if duty.peak_regen_power_w > 0.0
        else None
    )

    br_cold = remanence_at_temp(mag.remanence_br_20c_t, mag.temp_coef_br_pct_per_k, env.t_ambient_min_c)
    br_nom = remanence_at_temp(mag.remanence_br_20c_t, mag.temp_coef_br_pct_per_k, t_mag_nom_c)
    br_ratio = br_cold / max(br_nom, 1e-6)
    ucg = evaluate_ucg_and_mtpv_envelope(
        psi_f_wb=psi_f_nom_wb,
        l_d_total_h=l_d_total_h,
        pole_pairs=pole_pairs,
        n_overspeed_rpm=n_overspeed,
        v_dc_bus_min_v=elec.v_dc_bus_min_v,
        v_dc_bus_max_v=elec.v_dc_bus_max_v,
        i_phase_max_arms=elec.i_phase_max_arms,
        ucg_safe_state=elec.ucg_safe_state,
        br_cold_to_nom_ratio=br_ratio,
        winding_connection=wind.winding_connection,
    )

    i_ch_arms = ucg.i_characteristic_pk_a / math.sqrt(2.0)
    asc_steady_current_ok = (
        True if elec.ucg_safe_state != "active_short_circuit" else (i_ch_arms <= elec.i_phase_cont_arms)
    )
    inv_soa = None
    if elec.inverter_loss_model is not None:
        ilm = elec.inverter_loss_model
        inv_soa = evaluate_inverter_loss_and_soa(
            i_phase_rms_a=inv.i_line_req_arms,
            v_dc_v=elec.v_dc_bus_nominal_v,
            f_switching_pwm_hz=elec.f_switching_pwm_hz,
            num_phases=elec.num_phases,
            r_ds_on_ref_ohm=ilm.r_ds_on_ohm,
            e_sw_total_j_at_ref=ilm.e_sw_total_j_at_ref,
            v_ref_v=ilm.v_ref_v,
            i_ref_a=ilm.i_ref_a,
            v_dc_bus_min_v=elec.v_dc_bus_min_v,
            m_i_max=elec.inverter_modulation_index_max,
            i_ch_arms=i_ch_arms if elec.ucg_safe_state == "active_short_circuit" else None,
            i_phase_cont_arms=elec.i_phase_cont_arms,
            r_th_jc_per_switch_k_w=r_th_jc_per_switch_k_w,
            t_coolant_inv_c=wind.coolant_inlet_temp_c,
        )

    all_passed = (
        pdiv.passed
        and inv.passed
        and inv_peak.passed
        and (inv_regen is None or inv_regen.passed)
        and ucg.passed
        and asc_steady_current_ok
        and (inv_soa is None or inv_soa.passed)
    )
    return {
        "pdiv": pdiv,
        "inverter_fit": inv,
        "inverter_fit_peak": inv_peak,
        "inverter_fit_regen": inv_regen,
        "inverter_soa": inv_soa,
        "ucg_mtpv": ucg,
        "asc_steady_current_ok": asc_steady_current_ok,
        "all_passed": all_passed,
    }


def build_shaft_hub_shrink_fit_kwargs(
    cfg: DesignRequirements,
    geom: object,
    *,
    radial_interference_m: float,
    t_sc_pk_nm: float,
    fit_length_m: float | None = None,
    shaft_cte_per_k: float = 1.15e-5,
    shaft_poisson: float = 0.28,
    hub_poisson: float = 0.30,
    mu_friction: float = 0.15,
    max_assembly_temp_c: float | None = None,
) -> dict[str, object]:
    """Build kwargs for evaluate_shrink_fits() grounded strictly in actual CAD shaft-hub contact radius.

    Prevents evaluating a shrink-fit at a floating rotor hub bore that does not touch the shaft.
    """
    from src.cad.geometry_model import RadialMotorCadGeometry

    if not isinstance(geom, RadialMotorCadGeometry):
        raise TypeError("geom must be a RadialMotorCadGeometry instance.")
    if geom.flux_direction != "radial_inner_rotor":
        raise ValueError(
            "build_shaft_hub_shrink_fit_kwargs is only applicable to radial_inner_rotor topologies."
        )
    if radial_interference_m < 0.0:
        raise ValueError("radial_interference_m must be >= 0.")

    rot = cfg.rotor_core_and_shaft
    env = cfg.regulatory_envelope
    mag = cfg.permanent_magnet
    r_inner_id_m = 0.5 * geom.shaft_inner_diameter_m
    # Actual physical contact interface is ALWAYS shaft OD, never a floating hub bore.
    r_interface_m = 0.5 * geom.shaft_outer_diameter_m
    if geom.has_hub_web:
        r_outer_od_m = 0.5 * geom.rotor_inner_diameter_m
        resolved_fit_len = (
            fit_length_m
            if fit_length_m is not None
            else float(geom.hub_web_total_axial_thickness_m or geom.active_stack_length_m)
        )
    else:
        r_outer_od_m = 0.5 * geom.rotor_core_outer_diameter_m
        resolved_fit_len = fit_length_m if fit_length_m is not None else geom.active_stack_length_m

    shaft_rho = (
        rot.shaft_mass_density_kg_m3
        if rot.shaft_mass_density_kg_m3 is not None
        else rot.mass_density_kg_m3
    )
    return {
        "r_inner_id_m": r_inner_id_m,
        "r_interface_m": r_interface_m,
        "r_outer_od_m": r_outer_od_m,
        "fit_length_m": resolved_fit_len,
        "radial_interference_m": radial_interference_m,
        "t_cold_c": env.t_ambient_min_c,
        "t_hot_c": mag.t_magnet_max_c,
        "inner_density_kg_m3": shaft_rho,
        "inner_e_pa": rot.shaft_youngs_modulus_pa,
        "inner_poisson": shaft_poisson,
        "inner_cte_per_k": shaft_cte_per_k,
        "inner_yield_pa": rot.shaft_yield_strength_pa,
        "outer_density_kg_m3": rot.mass_density_kg_m3,
        "outer_e_pa": rot.youngs_modulus_pa,
        "outer_poisson": hub_poisson,
        "outer_cte_per_k": rot.cte_per_k,
        "outer_yield_pa": rot.yield_strength_pa,
        "t_sc_pk_nm": t_sc_pk_nm,
        "n_overspeed_rpm": env.max_operating_speed_rpm * env.overspeed_factor,
        "mu_friction": mu_friction,
        "max_assembly_temp_c": max_assembly_temp_c,
    }


def build_hub_web_rotordynamics_kwargs(
    cfg: DesignRequirements,
    geom: object,
    *,
    rotor_body_mass_kg: float,
    rotor_polar_inertia_kg_m2: float,
    rotor_transverse_inertia_kg_m2: float,
    bearing_span_m: float | None = None,
    bearing_radial_stiffness_n_m: float | None = None,
    web_poisson: float = 0.30,
    shaft_poisson: float | None = None,
) -> tuple[dict[str, object], dict[str, object], list[AssumedProperty]]:
    """Build (web_stiffness_kwargs, coupled_rotordynamics_kwargs, assumptions) from config & CAD."""
    from src.cad.geometry_model import RadialMotorCadGeometry

    if not isinstance(geom, RadialMotorCadGeometry):
        raise TypeError("geom must be a RadialMotorCadGeometry instance.")
    if not geom.has_hub_web or geom.hub_web_axial_thickness_m is None:
        raise ValueError(
            "build_hub_web_rotordynamics_kwargs requires a hub_web RadialMotorCadGeometry "
            "(has_hub_web=True and hub_web_axial_thickness_m set)."
        )

    rot = cfg.rotor_core_and_shaft
    env = cfg.regulatory_envelope
    assumptions: list[AssumedProperty] = []

    span_eff = (
        bearing_span_m
        if bearing_span_m is not None
        else (geom.bearing_span_m if geom.bearing_span_m is not None else rot.bearing_span_m)
    )
    if span_eff is None:
        raise ValueError("bearing_span_m must be set in config, CAD geometry, or arguments.")
    stiff_eff = (
        bearing_radial_stiffness_n_m
        if bearing_radial_stiffness_n_m is not None
        else rot.bearing_radial_stiffness_n_m
    )
    if stiff_eff is None:
        raise ValueError("bearing_radial_stiffness_n_m must be set in config or arguments.")

    if shaft_poisson is None:
        sh_nu, a_nu = assumed_constant("shaft_poisson")
        assumptions.append(a_nu)
    else:
        sh_nu = shaft_poisson

    sh_rho = (
        rot.shaft_mass_density_kg_m3
        if rot.shaft_mass_density_kg_m3 is not None
        else rot.mass_density_kg_m3
    )
    web_kw: dict[str, object] = {
        "r_shaft_out_m": 0.5 * geom.shaft_outer_diameter_m,
        "r_hub_in_m": 0.5 * geom.rotor_inner_diameter_m,
        "web_thickness_m": float(geom.hub_web_axial_thickness_m),
        "web_youngs_modulus_pa": rot.youngs_modulus_pa,
        "web_poisson": web_poisson,
        "web_count": geom.hub_web_count,
        "web_axial_spacing_m": float(geom.hub_web_axial_spacing_m or 0.0),
        "lighten_fraction": geom.hub_web_lighten_fraction,
    }
    rotor_kw: dict[str, object] = {
        "bearing_span_m": span_eff,
        "bearing_radial_stiffness_n_m": stiff_eff,
        "shaft_outer_diameter_m": geom.shaft_outer_diameter_m,
        "shaft_inner_diameter_m": geom.shaft_inner_diameter_m,
        "shaft_youngs_modulus_pa": rot.shaft_youngs_modulus_pa,
        "shaft_density_kg_m3": sh_rho,
        "shaft_poisson": sh_nu,
        "rotor_body_mass_kg": rotor_body_mass_kg,
        "rotor_polar_inertia_kg_m2": rotor_polar_inertia_kg_m2,
        "rotor_transverse_inertia_kg_m2": rotor_transverse_inertia_kg_m2,
        "n_overspeed_rpm": env.max_operating_speed_rpm * env.overspeed_factor,
        "bearing_journal_diameter_m": geom.bearing_journal_diameter_m,
        "hub_length_m": geom.active_stack_length_m,
    }
    return web_kw, rotor_kw, assumptions
