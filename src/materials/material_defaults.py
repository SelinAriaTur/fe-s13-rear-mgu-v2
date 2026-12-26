"""Canonical material property lookups and explicit default-assumption tracking (SI units).

Replaces fragile free-text substring heuristics (e.g., matching 'ti' inside 'lamination'
or 'martensitic') with catalog_id-first and word-bounded alloy lookups, raising ValueError
on unrecognized materials and recording every assumed default for Design Report transparency.
"""

from __future__ import annotations

import re
from typing import Optional

from pydantic import BaseModel, ConfigDict, Field


class AssumedProperty(BaseModel):
    """Explicit record of an assumed physical default used when not provided in config/CSVs."""

    model_config = ConfigDict(extra="forbid")

    name: str = Field(min_length=1)
    value: float
    unit: str = Field(min_length=1)
    reason: str = Field(min_length=1)


# Single canonical table of engineering fallback defaults: (value, SI unit, rationale)
DEFAULT_PHYSICAL_CONSTANTS: dict[str, tuple[float, str, str]] = {
    "k_housing_w_mk": (160.0, "W/(m*K)", "Default Al-alloy housing radial conductivity (e.g., Al 6061/7075)"),
    "k_slot_liner_w_mk": (0.18, "W/(m*K)", "Default aramid/polyimide slot liner conductivity (e.g., Nomex 410)"),
    "k_magnet_radial_w_mk": (10.0, "W/(m*K)", "Default sintered rare-earth magnet thermal conductivity (SmCo/NdFeB)"),
    "h_contact_stator_housing_w_m2k": (4500.0, "W/(m^2*K)", "Default shrink-fit stator-to-housing contact conductance"),
    "h_jacket_default_w_m2k": (3500.0, "W/(m^2*K)", "Fallback liquid cooling jacket HTC when flow/fluid CSV omitted"),
    "h_ew_spray_default_w_m2k": (1800.0, "W/(m^2*K)", "Fallback end-winding liquid spray HTC when not supplied"),
    "h_housing_ambient_air_w_m2k": (20.0, "W/(m^2*K)", "Fallback exterior housing natural/forced air convection HTC"),
    "h_air_cooled_housing_w_m2k": (120.0, "W/(m^2*K)", "Fallback forced-air finned housing convection HTC"),
    "coolant_liquid_flow_rate_m3_s": (2.5e-4, "m^3/s", "Default liquid coolant volumetric flow rate when omitted in config"),
    "coolant_air_flow_rate_m3_s": (0.04, "m^3/s", "Default cooling air volumetric flow rate when omitted in config"),
    "coolant_liquid_density_kg_m3": (850.0, "kg/m^3", "Fallback dielectric oil density when fluid CSV & config omitted"),
    "coolant_liquid_cp_j_kgk": (2000.0, "J/(kg*K)", "Fallback dielectric oil specific heat when fluid CSV & config omitted"),
    "coolant_liquid_viscosity_pa_s": (0.008, "Pa*s", "Fallback liquid coolant dynamic viscosity when fluid CSV omitted"),
    "coolant_oil_k_w_mk": (0.14, "W/(m*K)", "Fallback dielectric oil thermal conductivity when fluid CSV omitted"),
    "coolant_water_glycol_k_w_mk": (0.40, "W/(m*K)", "Fallback water-glycol thermal conductivity when fluid CSV omitted"),
    "coolant_air_density_kg_m3": (1.0, "kg/m^3", "Fallback cooling air density at operating temperature"),
    "coolant_air_cp_j_kgk": (1008.0, "J/(kg*K)", "Fallback cooling air specific heat"),
    "coolant_air_viscosity_pa_s": (2.1e-5, "Pa*s", "Fallback cooling air dynamic viscosity"),
    "coolant_air_k_w_mk": (0.030, "W/(m*K)", "Fallback cooling air thermal conductivity"),
    "housing_density_kg_m3": (2700.0, "kg/m^3", "Default Al-alloy housing density for LPTN thermal capacitance"),
    "bearing_mass_kg": (0.8, "kg", "Default hybrid bearing set mass for LPTN thermal capacitance"),
    "r_adhesive_k_w": (0.015, "K/W", "Default magnet-to-hub adhesive bond thermal resistance"),
    "r_bearing_to_shaft_k_w": (0.12, "K/W", "Default bearing-to-shaft thermal resistance"),
    "r_bearing_to_housing_k_w": (0.08, "K/W", "Default bearing-to-housing thermal resistance"),
    "coolant_channel_dh_m": (0.006, "m", "Default housing coolant channel hydraulic diameter"),
    "coolant_channel_length_m": (1.2, "m", "Default housing coolant circuit effective length"),
    "coolant_parallel_channels": (2.0, "count", "Default number of parallel coolant jacket channels"),
    "windage_flooded_nu_m2_s": (4.0e-6, "m^2/s", "Default flooded dielectric oil kinematic viscosity for windage"),
    "windage_spray_mist_density_kg_m3": (5.0, "kg/m^3", "Default air-oil spray mist effective density in air gap"),
    "windage_spray_mist_nu_m2_s": (1.5e-5, "m^2/s", "Default air-oil spray mist kinematic viscosity for windage"),
    "windage_air_density_kg_m3": (0.95, "kg/m^3", "Default hot air-gap gas density (~120 C) for windage"),
    "windage_air_nu_m2_s": (2.6e-5, "m^2/s", "Default hot air-gap gas kinematic viscosity (~120 C) for windage"),
    "windage_roughness_bore_sleeve": (1.05, "dimensionless", "Smooth stator-bore sleeve roughness factor for windage"),
    "windage_roughness_slotted_stator": (1.35, "dimensionless", "Slotted stator bore roughness factor for windage"),
    "airgap_air_k_w_mk": (0.032, "W/(m*K)", "Default hot air-gap gas thermal conductivity (~120 C)"),
    "airgap_air_pr": (0.71, "dimensionless", "Default hot air-gap gas Prandtl number (~120 C)"),
    "airgap_spray_mist_k_w_mk": (0.032, "W/(m*K)", "Conservative air-dominated thermal conductivity for air-oil spray mist gap"),
    "airgap_spray_mist_pr": (0.71, "dimensionless", "Conservative air-dominated Prandtl number for air-oil spray mist gap"),
    "airgap_emissivity_eff": (0.45, "dimensionless", "Default effective radiative emissivity across air gap"),
    "k_stator_iron_axial_w_mk": (1.5, "W/(m*K)", "Default laminated stator core axial through-stack thermal conductivity"),
    "k_stator_bore_sleeve_w_mk": (0.20, "W/(m*K)", "Default composite/polymer stator-bore oil-containment sleeve thermal conductivity"),
    "in_slot_channel_dh_m": (0.002, "m", "Default direct in-slot cooling micro-channel hydraulic diameter"),
    "shaft_balance_grade_g_mm_s": (2.5, "mm/s", "Default ISO 21940-11 balance quality grade G2.5 for electric motor rotors (G1 only for special high-speed rotors)"),
    "shaft_torsion_kt": (1.6, "dimensionless", "Default shaft torsional stress concentration factor Kt (keyway/spline/shoulder)"),
    "shaft_bending_kt": (1.5, "dimensionless", "Default shaft bending stress concentration factor Kt (shoulder fillet)"),
    "shaft_poisson": (0.30, "dimensionless", "Default shaft alloy steel Poisson ratio"),
    "shaft_critical_speed_margin_min": (1.30, "dimensionless", "Default minimum 1st bending critical speed ratio N_cr1 / N_overspeed"),
    "shaft_torsional_separation_margin": (0.15, "dimensionless", "Default +/-15% torsional Campbell separation margin around steady dwell speeds"),
    "shaft_safety_factor_sc": (1.25, "dimensionless", "Default fallback shaft peak short-circuit safety factor when sc_mech_safety_factor_min omitted in config"),
    "bearing_min_l10h_hours": (5000.0, "h", "Default fallback bearing minimum L10h life when bearing_min_l10h_hours omitted in config"),
    "bearing_axial_preload_n": (400.0, "N", "Default bearing axial preload force for ISO 281 equivalent dynamic load"),
    "bearing_iso281_x_factor": (0.56, "dimensionless", "Default ISO 281 radial factor X (deep-groove ball bearing; override for angular-contact/roller bearings)"),
    "bearing_iso281_y_factor": (1.60, "dimensionless", "Default ISO 281 axial factor Y (deep-groove ball bearing; override for angular-contact/roller bearings)"),
    "bearing_iso281_e_threshold": (0.35, "dimensionless", "Default ISO 281 axial/radial threshold e (deep-groove ball bearing; override per bearing catalog)"),
    "bearing_exponent_p": (3.0, "dimensionless", "Default ISO 281 life exponent p (3.0 for ball bearings; 10/3 for roller bearings)"),
    "bearing_friction_coeff": (0.0015, "dimensionless", "Default bearing load-dependent Coulomb friction coefficient"),
    "bearing_lubricant_kinematic_viscosity_m2_s": (1.5e-5, "m^2/s", "Default bearing lubricant kinematic viscosity at operating temperature (15 cSt)"),
    "bearing_palmgren_f0": (2.0, "dimensionless", "Default Palmgren viscous drag factor f0 (grease/oil-mist lubricated ball bearing)"),
    "rotor_modal_damping_ratio": (0.02, "dimensionless", "Default structural/bearing modal damping ratio zeta for synchronous unbalance response"),
    "shrink_fit_edge_concentration_factor": (1.5, "dimensionless", "Default elastic edge contact-pressure concentration factor at finite shrink-fit hub seat ends"),
    "unbalance_magnet_mass_scatter_frac": (0.005, "dimensionless", "Default magnet segment mass scatter fraction (+/-0.5%) for initial unbalance budget"),
    "unbalance_magnet_radial_tol_m": (5.0e-5, "m", "Default radial/positional magnet seating tolerance (50 um) for initial unbalance budget"),
    "unbalance_hub_tir_m": (2.5e-5, "m", "Default rotor hub total indicator runout TIR (25 um) for initial unbalance budget"),
    "unbalance_shrink_fit_ecc_m": (1.5e-5, "m", "Default shrink-fit radial seating eccentricity (15 um) for initial unbalance budget"),
    "unbalance_shrink_fit_tilt_rad": (2.0e-4, "rad", "Default shrink-fit angular cocking/squareness error (0.2 mrad) for couple unbalance budget"),
}


def assumed_constant(key: str, *, custom_reason: Optional[str] = None) -> tuple[float, AssumedProperty]:
    """Fetch a named default from DEFAULT_PHYSICAL_CONSTANTS and return its AssumedProperty record."""
    val, unit, base_reason = DEFAULT_PHYSICAL_CONSTANTS[key]
    return val, AssumedProperty(name=key, value=val, unit=unit, reason=custom_reason or base_reason)


# Datasheet-backed conductivities strictly matching data/materials/catalog.yaml si_properties:
# catalog_id -> (k_w_mk, reason)
CATALOG_DATASHEET_K_W_MK: dict[str, tuple[float, str]] = {
    "tatasteel_no10_1270n": (
        23.0,
        "Datasheet value via catalog.yaml (TataSteel_Hi-Lite-NO10-1270N_010mm.pdf)",
    ),
    "tatasteel_no20_1350n": (
        23.0,
        "Datasheet value via catalog.yaml (TataSteel_Hi-Lite-NO20-1350N_020mm.pdf)",
    ),
    "vac_vacodur_49": (
        32.0,
        "Datasheet value via catalog.yaml (VAC_VACODUR-49.pdf)",
    ),
    "vac_vacodur_50": (
        32.0,
        "Datasheet value via catalog.yaml (VAC_VACOFLUX-VACODUR_CoFe-Brochure.pdf)",
    ),
    "vac_vacodur_s_plus": (
        32.0,
        "Datasheet value via catalog.yaml (VAC_VACOFLUX-VACODUR_CoFe-Brochure.pdf)",
    ),
    "vac_vacoflux_48": (
        33.0,
        "Datasheet value via catalog.yaml (VAC_VACOFLUX-48.pdf)",
    ),
    "vac_vacoflux_50": (
        30.0,
        "Datasheet value via catalog.yaml (VAC_VACOFLUX-VACODUR_CoFe-Brochure.pdf)",
    ),
    "sandmeyer_17_4ph": (
        18.3,
        "Datasheet value via catalog.yaml (Sandmeyer_17-4PH_Stainless_TDS.pdf, at 100 C)",
    ),
    "smiths_al_6061": (
        166.0,
        "Datasheet value via catalog.yaml (Smiths_Aluminium-6061_TDS.pdf)",
    ),
    "smiths_al_7075": (
        134.0,
        "Datasheet value via catalog.yaml (Smiths_Aluminium-7075_TDS.pdf, conservative min of 134-160 W/(m*K) range)",
    ),
    "specialmetals_inconel_718": (
        11.08,
        "Datasheet value via catalog.yaml (SpecialMetals_Inconel-718_TDS.pdf, at 21 C)",
    ),
}

# Engineering defaults for catalog IDs whose source PDFs omit thermal conductivity:
ENGINEERING_DEFAULT_K_BY_CATALOG_ID: dict[str, tuple[float, str]] = {
    "jfe_super_core_10jnex900": (
        19.0,
        "Engineering default — no datasheet value in catalog.yaml for 'jfe_super_core_10jnex900'",
    ),
    "jfe_super_core_10jnhf600": (
        26.0,
        "Engineering default — no datasheet value in catalog.yaml for 'jfe_super_core_10jnhf600'",
    ),
    "jfe_super_core_20jnhf1300": (
        26.0,
        "Engineering default — no datasheet value in catalog.yaml for 'jfe_super_core_20jnhf1300'",
    ),
    "jfe_20jneh1200": (
        26.0,
        "Engineering default — no datasheet value in catalog.yaml for 'jfe_20jneh1200'",
    ),
    "thyssenkrupp_020_130y320": (
        26.0,
        "Engineering default — no datasheet value in catalog.yaml for 'thyssenkrupp_020_130y320'",
    ),
    "aperam_afk502r": (
        32.0,
        "Engineering default — no datasheet value in catalog.yaml for 'aperam_afk502r'",
    ),
    "aksteel_17_4ph": (
        18.0,
        "Engineering default — no datasheet value in catalog.yaml for 'aksteel_17_4ph'",
    ),
    "toray_t1000g": (
        0.65,
        "Engineering default — no datasheet value in catalog.yaml for 'toray_t1000g'",
    ),
    "toray_t1100g": (
        0.65,
        "Engineering default — no datasheet value in catalog.yaml for 'toray_t1100g'",
    ),
    "hexcel_im7_cfrp": (
        0.65,
        "Engineering default — no datasheet value in catalog.yaml for 'hexcel_im7_cfrp'",
    ),
}

_STATOR_LAMINATION_IDS = frozenset({
    "jfe_super_core_10jnex900",
    "jfe_super_core_10jnhf600",
    "jfe_super_core_20jnhf1300",
    "jfe_20jneh1200",
    "tatasteel_no10_1270n",
    "tatasteel_no20_1350n",
    "thyssenkrupp_020_130y320",
    "vac_vacodur_49",
    "vac_vacodur_50",
    "vac_vacodur_s_plus",
    "vac_vacoflux_48",
    "vac_vacoflux_50",
    "aperam_afk502r",
})
_ROTOR_CORE_IDS = _STATOR_LAMINATION_IDS | frozenset({
    "aksteel_17_4ph",
    "sandmeyer_17_4ph",
    "smiths_al_6061",
    "smiths_al_7075",
    "specialmetals_inconel_718",
})
_SLEEVE_IDS = frozenset({
    "toray_t1000g",
    "toray_t1100g",
    "hexcel_im7_cfrp",
    "specialmetals_inconel_718",
})


def _lookup_catalog_or_default_k(
    catalog_id: Optional[str],
    allowed_ids: frozenset[str],
    prop_name: str,
) -> Optional[tuple[float, AssumedProperty]]:
    if not catalog_id or catalog_id not in allowed_ids:
        return None
    if catalog_id in CATALOG_DATASHEET_K_W_MK:
        k, reason = CATALOG_DATASHEET_K_W_MK[catalog_id]
    elif catalog_id in ENGINEERING_DEFAULT_K_BY_CATALOG_ID:
        k, reason = ENGINEERING_DEFAULT_K_BY_CATALOG_ID[catalog_id]
    else:
        return None
    return k, AssumedProperty(name=prop_name, value=k, unit="W/(m*K)", reason=reason)


# Ordered grade-alias patterns mapping catalog_id -> compiled regex (M4a).
# Specific vendor variants (e.g., aksteel_17_4ph) are ordered before generic grade aliases (sandmeyer_17_4ph).
CATALOG_GRADE_ALIAS_PATTERNS: tuple[tuple[str, re.Pattern[str]], ...] = (
    ("tatasteel_no10_1270n", re.compile(r"\bno10(?:[-\s]?1270n)?\b", re.IGNORECASE)),
    ("tatasteel_no20_1350n", re.compile(r"\bno20(?:[-\s]?1350n)?\b", re.IGNORECASE)),
    ("vac_vacodur_49", re.compile(r"\bvacodur[-\s]?49\b", re.IGNORECASE)),
    ("vac_vacodur_50", re.compile(r"\bvacodur[-\s]?50\b", re.IGNORECASE)),
    ("vac_vacodur_s_plus", re.compile(r"\bvacodur[-\s]?s[-\s]?plus\b", re.IGNORECASE)),
    ("vac_vacoflux_48", re.compile(r"\bvacoflux[-\s]?48\b", re.IGNORECASE)),
    ("vac_vacoflux_50", re.compile(r"\bvacoflux[-\s]?50\b", re.IGNORECASE)),
    ("jfe_super_core_10jnex900", re.compile(r"\b10jnex900\b", re.IGNORECASE)),
    ("jfe_super_core_10jnhf600", re.compile(r"\b10jnhf600\b", re.IGNORECASE)),
    ("jfe_super_core_20jnhf1300", re.compile(r"\b20jnhf1300\b", re.IGNORECASE)),
    ("jfe_20jneh1200", re.compile(r"\b20jneh1200\b", re.IGNORECASE)),
    ("thyssenkrupp_020_130y320", re.compile(r"\b020[-\s]?130y320\b", re.IGNORECASE)),
    ("aperam_afk502r", re.compile(r"\bafk[-\s]?502r\b", re.IGNORECASE)),
    ("aksteel_17_4ph", re.compile(r"\b(?:armco|ak\s*steel)\s+17[-\s_]?4\s*ph\b", re.IGNORECASE)),
    ("sandmeyer_17_4ph", re.compile(r"\b(?:(?:sandmeyer|alloy)\s+)?17[-\s_]?4\s*ph\b|\buns\s*s17400\b", re.IGNORECASE)),
    ("smiths_al_6061", re.compile(r"\b(?:al(?:umin(?:um|ium))?\s*)?6061(?:[-\s]?t\d+)?\b", re.IGNORECASE)),
    ("smiths_al_7075", re.compile(r"\b(?:al(?:umin(?:um|ium))?\s*)?7075(?:[-\s]?t\d+)?\b", re.IGNORECASE)),
    ("specialmetals_inconel_718", re.compile(r"\b(?:inconel[-\s]?718|alloy[-\s]?718|uns\s*n07718)\b", re.IGNORECASE)),
    ("toray_t1000g", re.compile(r"\bt1000g\b", re.IGNORECASE)),
    ("toray_t1100g", re.compile(r"\bt1100g\b", re.IGNORECASE)),
    ("hexcel_im7_cfrp", re.compile(r"\bim7\b", re.IGNORECASE)),
)


def _match_catalog_alias_k(
    material_name: str,
    allowed_ids: frozenset[str],
    prop_name: str,
) -> Optional[tuple[float, AssumedProperty]]:
    for mid, pat in CATALOG_GRADE_ALIAS_PATTERNS:
        if mid not in allowed_ids:
            continue
        if pat.search(material_name):
            hit = _lookup_catalog_or_default_k(mid, allowed_ids, prop_name)
            if hit is not None:
                k, assump = hit
                return k, assump.model_copy(
                    update={"reason": f"{assump.reason}; name matched catalog_id '{mid}'"}
                )
    return None

_TI_PATTERN = re.compile(r"\b(ti[-\s]?6al[-\s]?4v|ti64|titanium|grade\s*5\s*ti)\b", re.IGNORECASE)
_COFE_PATTERN = re.compile(r"\b(vacodur|vacoflux|afk\s*502\w*|hiperco|co[-\s]?fe|cobalt[-\s]?iron)\b", re.IGNORECASE)
_HIGH_SI_PATTERN = re.compile(r"\b(10jnex\w*|jnex\w*|6\.5\s*%?\s*si)\b", re.IGNORECASE)
_SIFE_PATTERN = re.compile(
    r"\b(no10\w*|no20\w*|m270\w*|m250\w*|m235\w*|m19\w*|jnhf\w*|jneh\w*|powercore|si[-\s]?fe|silicon\s+steel|electrical\s+steel|lamination\w*)\b",
    re.IGNORECASE,
)
_STAINLESS_17_4_PATTERN = re.compile(r"\b(17[-\s_]?4\s*ph|uns\s*s17400)\b", re.IGNORECASE)
_UNSPECIFIED_OR_AUSTENITIC_STAINLESS_PATTERN = re.compile(
    r"\b(austenitic|304\w*|316\w*|stainless)\b", re.IGNORECASE
)
_SLEEVE_STAINLESS_PATTERN = re.compile(r"\b(17[-\s_]?4\s*ph|uns\s*s17400|martensitic|austenitic|stainless)\b", re.IGNORECASE)
_STEEL_PATTERN = re.compile(r"\b(300m|4340|4140|en24|34crnimo6|maraging|alloy\s+steel|steel)\b", re.IGNORECASE)
_AL_PATTERN = re.compile(r"\b(al\s*6061\w*|al\s*7075\w*|6061|7075|alumin(?:um|ium))\b", re.IGNORECASE)
_INCONEL_PATTERN = re.compile(r"\b(inconel\s*\d*|alloy\s*718|uns\s*n07718)\b", re.IGNORECASE)
_CFRP_PATTERN = re.compile(r"\b(cfrp|carbon|toray\w*|hexcel\w*|t1000\w*|t1100\w*|im7)\b", re.IGNORECASE)


def resolve_stator_steel_conductivity_w_mk(
    catalog_id: Optional[str],
    grade_name: str,
) -> tuple[float, AssumedProperty]:
    """Resolve stator core radial thermal conductivity via catalog_id, grade alias, or explicit alloy pattern."""
    hit = _lookup_catalog_or_default_k(catalog_id, _STATOR_LAMINATION_IDS, "k_stator_iron_radial_w_mk")
    if hit is not None:
        return hit
    if catalog_id is None:
        alias_hit = _match_catalog_alias_k(grade_name, _STATOR_LAMINATION_IDS, "k_stator_iron_radial_w_mk")
        if alias_hit is not None:
            return alias_hit
    if _HIGH_SI_PATTERN.search(grade_name):
        k, family = 19.0, "6.5% Si-Fe (high-Si)"
    elif _COFE_PATTERN.search(grade_name):
        k, family = 32.0, "Co-Fe alloy"
    elif _SIFE_PATTERN.search(grade_name):
        k, family = 26.0, "Si-Fe electrical steel"
    else:
        raise ValueError(
            f"Unrecognized stator steel material {grade_name!r} (catalog_id={catalog_id!r}); "
            "provide a known catalog_id or pass k_stator_iron_radial_w_mk explicitly."
        )
    return k, AssumedProperty(
        name="k_stator_iron_radial_w_mk",
        value=k,
        unit="W/(m*K)",
        reason=f"Engineering default (alloy family: {family}) for stator_steel.grade_name='{grade_name}'",
    )


def resolve_rotor_hub_conductivity_w_mk(
    catalog_id: Optional[str],
    core_material_name: str,
) -> tuple[float, AssumedProperty]:
    """Resolve rotor hub/core thermal conductivity via catalog_id, grade alias, or explicit alloy pattern."""
    hit = _lookup_catalog_or_default_k(catalog_id, _ROTOR_CORE_IDS, "k_rotor_hub_w_mk")
    if hit is not None:
        return hit
    if catalog_id is None:
        alias_hit = _match_catalog_alias_k(core_material_name, _ROTOR_CORE_IDS, "k_rotor_hub_w_mk")
        if alias_hit is not None:
            return alias_hit
    if _TI_PATTERN.search(core_material_name):
        k, family = 7.0, "Titanium alloy"
    elif _COFE_PATTERN.search(core_material_name):
        k, family = 32.0, "Co-Fe electrical steel"
    elif _HIGH_SI_PATTERN.search(core_material_name):
        k, family = 19.0, "6.5% Si-Fe electrical steel"
    elif _SIFE_PATTERN.search(core_material_name):
        k, family = 26.0, "Si-Fe electrical steel laminations"
    elif _INCONEL_PATTERN.search(core_material_name):
        k, family = 11.4, "Inconel / Ni-superalloy"
    elif _STAINLESS_17_4_PATTERN.search(core_material_name):
        k, family = 18.0, "17-4PH precipitation-hardening stainless steel"
    elif _UNSPECIFIED_OR_AUSTENITIC_STAINLESS_PATTERN.search(core_material_name):
        raise ValueError(
            f"Austenitic or unspecified stainless steel {core_material_name!r} has distinct thermal conductivity "
            "(~15 W/(m*K) vs 18.3 W/(m*K) for 17-4PH); pass k_rotor_hub_w_mk explicitly or specify a known catalog_id."
        )
    elif _STEEL_PATTERN.search(core_material_name):
        k, family = 30.0, "Alloy steel"
    elif _AL_PATTERN.search(core_material_name):
        k, family = 150.0, "Aluminum alloy"
    else:
        raise ValueError(
            f"Unrecognized rotor core/hub material {core_material_name!r} (catalog_id={catalog_id!r}); "
            "provide a known catalog_id or pass k_rotor_hub_w_mk explicitly."
        )
    return k, AssumedProperty(
        name="k_rotor_hub_w_mk",
        value=k,
        unit="W/(m*K)",
        reason=f"Engineering default (alloy family: {family}) for rotor_core_and_shaft.core_material_name='{core_material_name}'",
    )


def resolve_sleeve_conductivity_w_mk(
    catalog_id: Optional[str],
    material_type: str,
) -> tuple[float, AssumedProperty]:
    """Resolve rotor containment sleeve radial thermal conductivity."""
    hit = _lookup_catalog_or_default_k(catalog_id, _SLEEVE_IDS, "k_sleeve_radial_w_mk")
    if hit is not None:
        return hit
    if catalog_id is None:
        alias_hit = _match_catalog_alias_k(material_type, _SLEEVE_IDS, "k_sleeve_radial_w_mk")
        if alias_hit is not None:
            return alias_hit
    if _CFRP_PATTERN.search(material_type):
        k, family = 0.65, "Filament-wound CFRP transverse"
    elif _INCONEL_PATTERN.search(material_type):
        k, family = 11.4, "Inconel 718"
    elif _TI_PATTERN.search(material_type):
        k, family = 7.0, "Titanium alloy"
    elif _SLEEVE_STAINLESS_PATTERN.search(material_type) or _STEEL_PATTERN.search(material_type):
        k, family = 16.0, "Non-magnetic / high-strength steel"
    else:
        raise ValueError(
            f"Unrecognized rotor sleeve material {material_type!r} (catalog_id={catalog_id!r}); "
            "provide a known catalog_id or pass k_sleeve_radial_w_mk explicitly."
        )
    return k, AssumedProperty(
        name="k_sleeve_radial_w_mk",
        value=k,
        unit="W/(m*K)",
        reason=f"Engineering default (alloy family: {family}) for rotor_sleeve.material_type='{material_type}'",
    )


def resolve_shaft_density_kg_m3(
    shaft_material_name: str,
    explicit_density_kg_m3: Optional[float] = None,
) -> tuple[float, Optional[AssumedProperty]]:
    """Resolve rotor shaft density from explicit config/arg or strict alloy pattern."""
    if explicit_density_kg_m3 is not None:
        return explicit_density_kg_m3, None
    if _STAINLESS_17_4_PATTERN.search(shaft_material_name):
        rho, family = 7750.0, "17-4PH precipitation-hardening stainless steel"
    elif _UNSPECIFIED_OR_AUSTENITIC_STAINLESS_PATTERN.search(shaft_material_name):
        raise ValueError(
            f"Austenitic or unspecified stainless steel shaft {shaft_material_name!r} requires explicit density; "
            "specify rotor_core_and_shaft.shaft_mass_density_kg_m3 in config or pass shaft_density_kg_m3."
        )
    elif _TI_PATTERN.search(shaft_material_name):
        rho, family = 4430.0, "Titanium alloy"
    elif _INCONEL_PATTERN.search(shaft_material_name):
        rho, family = 8190.0, "Inconel / Ni-superalloy"
    elif _STEEL_PATTERN.search(shaft_material_name):
        rho, family = 7850.0, "High-strength alloy steel"
    elif _AL_PATTERN.search(shaft_material_name):
        rho, family = 2780.0, "Aluminum alloy"
    else:
        raise ValueError(
            f"Unrecognized shaft material {shaft_material_name!r}; "
            "specify rotor_core_and_shaft.shaft_mass_density_kg_m3 in config or pass shaft_density_kg_m3."
        )
    return rho, AssumedProperty(
        name="shaft_mass_density_kg_m3",
        value=rho,
        unit="kg/m^3",
        reason=f"Engineering default (alloy family: {family}) for shaft_material_name='{shaft_material_name}'",
    )
