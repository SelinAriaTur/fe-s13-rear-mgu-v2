"""Bill of Materials (BOM) and tolerance-propagated weight-range rollup (SI units)."""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Literal, Optional, Sequence

from pydantic import BaseModel, ConfigDict, Field, model_validator

from src.cad.geometry_model import RadialMotorCadGeometry, compute_geometry_volumes_m3
from src.config_loader import DesignRequirements
from src.materials.material_defaults import AssumedProperty, assumed_constant, resolve_shaft_density_kg_m3

COPPER_DENSITY_KG_M3 = 8960.0
INSULATION_POTTING_DENSITY_KG_M3 = 1450.0


class StrictBomModel(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=False)


class MassRangeKg(StrictBomModel):
    """Min / Nominal / Max mass triplet in kilograms."""

    min_kg: float = Field(ge=0.0)
    nom_kg: float = Field(ge=0.0)
    max_kg: float = Field(ge=0.0)

    @model_validator(mode="after")
    def _check_ordering(self) -> "MassRangeKg":
        if not (self.min_kg <= self.nom_kg <= self.max_kg + 1e-12):
            raise ValueError(
                f"MassRangeKg must satisfy min <= nom <= max, got {self.min_kg}, {self.nom_kg}, {self.max_kg}"
            )
        if self.max_kg < self.nom_kg:
            self.max_kg = self.nom_kg
        return self

    @property
    def minus_pct(self) -> float:
        if self.nom_kg <= 0.0:
            return 0.0
        return -100.0 * (self.nom_kg - self.min_kg) / self.nom_kg

    @property
    def plus_pct(self) -> float:
        if self.nom_kg <= 0.0:
            return 0.0
        return 100.0 * (self.max_kg - self.nom_kg) / self.nom_kg

    @property
    def max_band_pct(self) -> float:
        return max(abs(self.minus_pct), abs(self.plus_pct))


class MassToleranceAssumptions(StrictBomModel):
    """Manufacturing & process tolerance assumptions for mass-range propagation."""

    stacking_factor_tol: float = Field(default=0.015, ge=0.0, le=0.2)
    stack_length_tol_m: float = Field(default=0.0005, ge=0.0)
    steel_density_tol_pct: float = Field(default=0.5, ge=0.0, le=10.0)
    rotor_core_tol_pct: float = Field(default=1.5, ge=0.0, le=15.0)
    magnet_tol_pct: float = Field(default=2.0, ge=0.0, le=15.0)
    sleeve_tol_pct: float = Field(default=5.0, ge=0.0, le=25.0)
    copper_min_pct: float = Field(default=-4.0, le=0.0, ge=-25.0)
    copper_max_pct: float = Field(default=7.0, ge=0.0, le=35.0)
    insulation_min_pct: float = Field(default=-15.0, le=0.0, ge=-50.0)
    insulation_max_pct: float = Field(default=25.0, ge=0.0, le=80.0)
    shaft_tol_pct: float = Field(default=1.5, ge=0.0, le=15.0)
    overhead_min_pct: float = Field(default=-10.0, le=0.0, ge=-40.0)
    overhead_max_pct: float = Field(default=15.0, ge=0.0, le=50.0)
    coolant_tol_pct: float = Field(default=10.0, ge=0.0, le=50.0)


class BomLineItem(StrictBomModel):
    """Single Bill-of-Materials line item with SI mass bounds and provenance."""

    item_id: str = Field(min_length=1)
    subsystem: Literal[
        "active_em",
        "winding_insulation",
        "structural_mech",
        "thermal_ancillary",
        "sensors_hv",
        "coolant_wet",
    ]
    part_name: str = Field(min_length=1)
    material_spec: str = Field(min_length=1)
    supplier_or_grade: str = Field(min_length=1)
    catalog_id: Optional[str] = None
    quantity: int = Field(ge=1)
    unit: str = Field(default="pcs", min_length=1)
    key_dimensions_mm: str = Field(min_length=1)
    manufacturing_process: str = Field(min_length=1)
    mass_min_kg: float = Field(ge=0.0)
    mass_nom_kg: float = Field(ge=0.0)
    mass_max_kg: float = Field(ge=0.0)
    mass_basis: Literal[
        "cad_solid_volume",
        "analytical_geometry",
        "supplier_datasheet",
        "overhead_estimate",
    ]
    notes: str = ""

    @model_validator(mode="after")
    def _validate_item_mass(self) -> "BomLineItem":
        if not (self.mass_min_kg <= self.mass_nom_kg <= self.mass_max_kg + 1e-12):
            raise ValueError(
                f"{self.item_id}: mass_min <= mass_nom <= mass_max violated "
                f"({self.mass_min_kg}, {self.mass_nom_kg}, {self.mass_max_kg})."
            )
        if self.mass_max_kg < self.mass_nom_kg:
            self.mass_max_kg = self.mass_nom_kg
        return self


class MassBudgetSummary(StrictBomModel):
    """Rolled-up subsystem mass tiers (RSS and worst-case arithmetic) & density KPIs."""

    active_em_rss_kg: MassRangeKg
    active_em_worst_case_kg: MassRangeKg
    active_plus_insulation_rss_kg: MassRangeKg
    active_plus_insulation_worst_case_kg: MassRangeKg
    dry_assembly_rss_kg: MassRangeKg
    dry_assembly_worst_case_kg: MassRangeKg
    wet_assembly_rss_kg: MassRangeKg
    wet_assembly_worst_case_kg: MassRangeKg
    vehicle_effective_mass_kg: MassRangeKg

    regulatory_active_mass_limit_kg: float = Field(gt=0.0)
    active_mass_margin_nom_kg: float
    active_mass_margin_worst_max_kg: float
    passes_active_mass_nom: bool
    passes_active_mass_worst_case: bool
    mass_declaration_band_pct: float = Field(ge=0.0)
    overhead_estimate_fraction_of_dry: float = Field(ge=0.0, le=1.0)

    specific_power_peak_kw_kg_active: float = Field(gt=0.0)
    specific_power_cont_kw_kg_active: float = Field(gt=0.0)
    specific_power_peak_kw_kg_dry: float = Field(gt=0.0)
    torque_density_peak_nm_l_active: float = Field(gt=0.0)
    torque_density_peak_nm_l_package: float = Field(gt=0.0)


class BomAndMassRollup(StrictBomModel):
    """Complete BOM table, rolled-up weight ranges, and tolerance assumptions."""

    items: list[BomLineItem]
    summary: MassBudgetSummary
    tolerance_assumptions: MassToleranceAssumptions
    assumptions: list[AssumedProperty] = Field(default_factory=list)


def _aggregate_ranges(items: Sequence[BomLineItem]) -> tuple[MassRangeKg, MassRangeKg]:
    nom = sum(i.mass_nom_kg for i in items)
    wc_min = sum(i.mass_min_kg for i in items)
    wc_max = sum(i.mass_max_kg for i in items)

    rss_minus = math.sqrt(sum((i.mass_nom_kg - i.mass_min_kg) ** 2 for i in items))
    rss_plus = math.sqrt(sum((i.mass_max_kg - i.mass_nom_kg) ** 2 for i in items))
    rss_min = max(0.0, nom - rss_minus)
    rss_max = nom + rss_plus

    return (
        MassRangeKg(min_kg=round(rss_min, 5), nom_kg=round(nom, 5), max_kg=round(rss_max, 5)),
        MassRangeKg(min_kg=round(wc_min, 5), nom_kg=round(nom, 5), max_kg=round(wc_max, 5)),
    )


def _sym_bounds(nom: float, pct: float) -> tuple[float, float, float]:
    f = pct / 100.0
    return (round(max(0.0, nom * (1.0 - f)), 5), round(nom, 5), round(nom * (1.0 + f), 5))


def _asym_bounds(nom: float, min_pct: float, max_pct: float) -> tuple[float, float, float]:
    return (
        round(max(0.0, nom * (1.0 + min_pct / 100.0)), 5),
        round(nom, 5),
        round(nom * (1.0 + max_pct / 100.0), 5),
    )


def compute_expected_copper_mass_from_winding(
    num_slots: int,
    turns_per_coil: int,
    coils_per_slot_layers: int,
    a_cu_turn_m2: float,
    stack_length_m: float,
    l_ew_per_turn_m: float,
    density_kg_m3: float = COPPER_DENSITY_KG_M3,
) -> float:
    """Compute exact total stator copper mass (kg) matching the R_dc + R_ew winding model."""
    if num_slots < 3 or turns_per_coil < 1 or coils_per_slot_layers < 1:
        raise ValueError("num_slots >= 3, turns_per_coil >= 1, and coils_per_slot_layers >= 1 required.")
    if a_cu_turn_m2 <= 0.0 or stack_length_m <= 0.0 or l_ew_per_turn_m < 0.0 or density_kg_m3 <= 0.0:
        raise ValueError("Conductor area, stack length, and density must be positive (l_ew >= 0).")
    n_turns_total = 0.5 * num_slots * turns_per_coil * coils_per_slot_layers
    l_mean_turn_m = 2.0 * stack_length_m + l_ew_per_turn_m
    return n_turns_total * a_cu_turn_m2 * l_mean_turn_m * density_kg_m3


def build_bom_and_mass_rollup(
    cfg: DesignRequirements,
    geom: RadialMotorCadGeometry,
    k_cu_net: float,
    peak_torque_nm: float,
    weighted_loss_kw: float,
    cad_volumes_m3: dict[str, float] | None = None,
    custom_non_active_items: Sequence[BomLineItem] | None = None,
    coolant_fill_volume_m3: float | None = None,
    tolerances: MassToleranceAssumptions | None = None,
    shaft_density_kg_m3: float | None = None,
    rotor_is_laminated: bool | None = None,
    l_ew_per_turn_m: float | None = None,
    a_cu_slot_m2: float | None = None,
) -> BomAndMassRollup:
    """Build complete BOM with tolerance-propagated RSS & worst-case weight ranges."""
    tol = tolerances or MassToleranceAssumptions()
    ana_vols = compute_geometry_volumes_m3(
        geom,
        k_cu_net=k_cu_net,
        l_ew_per_turn_m=l_ew_per_turn_m,
        a_cu_slot_m2=a_cu_slot_m2,
    )

    def _vol(key: str, fallback_key: str | None = None) -> tuple[float, Literal["cad_solid_volume", "analytical_geometry"]]:
        if cad_volumes_m3 is not None and key in cad_volumes_m3:
            return cad_volumes_m3[key], "cad_solid_volume"
        fb = fallback_key or key
        return ana_vols[fb], "analytical_geometry"

    items: list[BomLineItem] = []

    # 1. Stator laminations (apply k_st on gross CAD volume if CAD volume provided)
    if cad_volumes_m3 is not None and "stator_core" in cad_volumes_m3:
        v_stat_gross = cad_volumes_m3["stator_core"]
        stat_basis: Literal["cad_solid_volume", "analytical_geometry"] = "cad_solid_volume"
    else:
        v_stat_gross = ana_vols["stator_core_gross"]
        stat_basis = "analytical_geometry"

    kst = cfg.stator_steel.stacking_factor_kst
    kst_min = max(0.5, kst - tol.stacking_factor_tol)
    kst_max = min(1.0, kst + tol.stacking_factor_tol)
    l_stk = geom.active_stack_length_m
    l_min_ratio = max(0.5, (l_stk - tol.stack_length_tol_m) / l_stk)
    l_max_ratio = (l_stk + tol.stack_length_tol_m) / l_stk
    rho_stat = cfg.stator_steel.mass_density_kg_m3
    m_stat_nom = v_stat_gross * kst * rho_stat
    m_stat_min = v_stat_gross * kst_min * l_min_ratio * rho_stat * (1.0 - tol.steel_density_tol_pct / 100.0)
    m_stat_max = v_stat_gross * kst_max * l_max_ratio * rho_stat * (1.0 + tol.steel_density_tol_pct / 100.0)
    n_lams = max(1, round((l_stk * kst) / cfg.stator_steel.lamination_thickness_m))
    items.append(
        BomLineItem(
            item_id="BOM-01",
            subsystem="active_em",
            part_name="Stator Lamination Stack",
            material_spec=f"{cfg.stator_steel.grade_name} ({cfg.stator_steel.lamination_thickness_m*1e3:.3f} mm)",
            supplier_or_grade=cfg.stator_steel.grade_name,
            catalog_id=cfg.stator_steel.catalog_id,
            quantity=n_lams,
            unit="lam_sheets",
            key_dimensions_mm=(
                f"OD {geom.stator_outer_diameter_m*1e3:.2f} / ID {geom.stator_inner_diameter_m*1e3:.2f} "
                f"/ L {l_stk*1e3:.2f} (Qs={geom.num_slots}, k_st={kst:.3f})"
            ),
            manufacturing_process="Wire-EDM / progressive stamping + varnish bonding",
            mass_min_kg=round(m_stat_min, 5),
            mass_nom_kg=round(m_stat_nom, 5),
            mass_max_kg=round(m_stat_max, 5),
            mass_basis=stat_basis,
            notes=f"k_st={kst:.3f} ± {tol.stacking_factor_tol:.3f}, L_stk ± {tol.stack_length_tol_m*1e3:.2f} mm",
        )
    )

    # 2. Rotor core / hub (plus solid hub web when modeled analytically)
    v_rc, rc_basis = _vol("rotor_core")
    is_lam_rotor = cfg.rotor_core_and_shaft.is_magnetic if rotor_is_laminated is None else rotor_is_laminated
    rc_kst = cfg.stator_steel.stacking_factor_kst if is_lam_rotor else 1.0
    m_rc_nom = v_rc * rc_kst * cfg.rotor_core_and_shaft.mass_density_kg_m3
    rc_note = "Magnetic laminated rotor" if cfg.rotor_core_and_shaft.is_magnetic else "Non-magnetic structural hub"
    if geom.has_hub_web and geom.hub_web_axial_thickness_m is not None:
        if rc_basis == "analytical_geometry":
            m_rc_nom += ana_vols["rotor_hub_web"] * cfg.rotor_core_and_shaft.mass_density_kg_m3
        if geom.hub_web_count >= 2 and geom.hub_web_axial_spacing_m is not None:
            rc_note += (
                f"; includes {geom.hub_web_count}x hub webs t={geom.hub_web_axial_thickness_m*1e3:.1f} mm "
                f"@ spacing={geom.hub_web_axial_spacing_m*1e3:.1f} mm "
                f"(lighten={geom.hub_web_lighten_fraction*100:.0f}%)"
            )
        else:
            rc_note += (
                f"; includes hub web t={geom.hub_web_axial_thickness_m*1e3:.1f} mm "
                f"(lighten={geom.hub_web_lighten_fraction*100:.0f}%)"
            )
    rc_min, rc_nom, rc_max = _sym_bounds(m_rc_nom, tol.rotor_core_tol_pct)
    items.append(
        BomLineItem(
            item_id="BOM-02",
            subsystem="active_em",
            part_name="Rotor Core / Hub",
            material_spec=cfg.rotor_core_and_shaft.core_material_name,
            supplier_or_grade=cfg.rotor_core_and_shaft.core_material_name,
            catalog_id=cfg.rotor_core_and_shaft.catalog_id,
            quantity=1,
            unit="assy",
            key_dimensions_mm=(
                f"OD {geom.rotor_core_outer_diameter_m*1e3:.2f} / ID {geom.rotor_core_inner_diameter_m*1e3:.2f} "
                f"/ L {l_stk*1e3:.2f}"
            ),
            manufacturing_process="Laminated stack" if cfg.rotor_core_and_shaft.is_magnetic else "5-axis CNC machined hub",
            mass_min_kg=rc_min,
            mass_nom_kg=rc_nom,
            mass_max_kg=rc_max,
            mass_basis=rc_basis,
            notes=rc_note,
        )
    )

    # 3. Permanent magnets
    v_mag, mag_basis = _vol("magnets")
    m_mag_nom = v_mag * cfg.permanent_magnet.mass_density_kg_m3
    mag_min, mag_nom, mag_max = _sym_bounds(m_mag_nom, tol.magnet_tol_pct)
    n_poles = 2 * geom.pole_pairs
    if geom.rotor_type == "spm_halbach":
        circ_segs = n_poles * geom.halbach_segments_per_pole
    elif geom.rotor_type == "ipm_v":
        circ_segs = n_poles * 2
    elif geom.rotor_type == "ipm_delta":
        circ_segs = n_poles * 3
    else:
        circ_segs = n_poles
    axial_segs = (
        max(1, round(l_stk / geom.magnet_axial_segment_length_m))
        if geom.magnet_axial_segment_length_m is not None
        else 1
    )
    items.append(
        BomLineItem(
            item_id="BOM-03",
            subsystem="active_em",
            part_name="Permanent Magnets (Axially Segmented)",
            material_spec=cfg.permanent_magnet.grade_name,
            supplier_or_grade=cfg.permanent_magnet.grade_name,
            catalog_id=cfg.permanent_magnet.catalog_id,
            quantity=circ_segs * axial_segs,
            unit="segments",
            key_dimensions_mm=(
                f"t={geom.magnet_thickness_m*1e3:.2f}, L_seg={l_stk/axial_segs*1e3:.2f} "
                f"({circ_segs} circ x {axial_segs} axial)"
            ),
            manufacturing_process="Precision ground & insulated magnet slices",
            mass_min_kg=mag_min,
            mass_nom_kg=mag_nom,
            mass_max_kg=mag_max,
            mass_basis=mag_basis,
            notes=f"T_max={cfg.permanent_magnet.t_magnet_max_c:.0f} C",
        )
    )

    # 4. Rotor containment sleeve (inner-rotor SPM only)
    if geom.sleeve_thickness_m > 0.0 and cfg.rotor_sleeve is not None:
        v_slv, slv_basis = _vol("rotor_sleeve")
        m_slv_nom = v_slv * cfg.rotor_sleeve.mass_density_kg_m3
        slv_min, slv_nom, slv_max = _sym_bounds(m_slv_nom, tol.sleeve_tol_pct)
        items.append(
            BomLineItem(
                item_id="BOM-04",
                subsystem="active_em",
                part_name="Rotor Containment Sleeve",
                material_spec=cfg.rotor_sleeve.material_type,
                supplier_or_grade=cfg.rotor_sleeve.material_type,
                catalog_id=cfg.rotor_sleeve.catalog_id,
                quantity=1,
                unit="pcs",
                key_dimensions_mm=(
                    f"OD {geom.rotor_outer_diameter_m*1e3:.2f} / t={geom.sleeve_thickness_m*1e3:.2f} "
                    f"/ L {l_stk*1e3:.2f}"
                ),
                manufacturing_process="Wet filament winding + interference press/grind",
                mass_min_kg=slv_min,
                mass_nom_kg=slv_nom,
                mass_max_kg=slv_max,
                mass_basis=slv_basis,
                notes=f"Min SF={cfg.rotor_sleeve.safety_factor_min:.2f}, max T={cfg.rotor_sleeve.max_operating_temp_c:.0f} C",
            )
        )

    # 5. Stator copper windings (slot active + DE/NDE end-turns)
    v_cu_act = ana_vols["active_copper"]
    v_cu_ew = ana_vols["end_winding_copper"]
    m_cu_act = v_cu_act * COPPER_DENSITY_KG_M3
    m_cu_ew = v_cu_ew * COPPER_DENSITY_KG_M3
    cu_a_min, cu_a_nom, cu_a_max = _asym_bounds(m_cu_act, tol.copper_min_pct, tol.copper_max_pct)
    cu_e_min, cu_e_nom, cu_e_max = _asym_bounds(m_cu_ew, tol.copper_min_pct * 1.5, tol.copper_max_pct * 1.5)
    wind = cfg.winding_and_cooling
    items.append(
        BomLineItem(
            item_id="BOM-05",
            subsystem="active_em",
            part_name="Stator Winding Copper (Active Slot)",
            material_spec=f"OFHC Cu ({wind.conductor_type})",
            supplier_or_grade="Electrolytic Copper ETP/OFHC",
            catalog_id=None,
            quantity=geom.num_slots,
            unit="slot_coils",
            key_dimensions_mm=f"k_cu_net={k_cu_net:.3f}, L_stk={l_stk*1e3:.2f}",
            manufacturing_process="Formed hairpin / compacted Litz insertion",
            mass_min_kg=cu_a_min,
            mass_nom_kg=cu_a_nom,
            mass_max_kg=cu_a_max,
            mass_basis="analytical_geometry",
            notes=f"{wind.winding_connection}, {cfg.electrical_operating_limits.num_phases}-phase",
        )
    )
    items.append(
        BomLineItem(
            item_id="BOM-06",
            subsystem="active_em",
            part_name="Stator Winding Copper (DE + NDE End-Turns)",
            material_spec=f"OFHC Cu ({wind.conductor_type})",
            supplier_or_grade="Electrolytic Copper ETP/OFHC",
            catalog_id=None,
            quantity=2,
            unit="end_crowns",
            key_dimensions_mm=(
                f"Overhang DE={geom.end_winding_overhang_de_m*1e3:.1f} / "
                f"NDE={geom.end_winding_overhang_nde_m*1e3:.1f}"
            ),
            manufacturing_process="CNC coil forming + laser/TIG weld + bus ring",
            mass_min_kg=cu_e_min,
            mass_nom_kg=cu_e_nom,
            mass_max_kg=cu_e_max,
            mass_basis="analytical_geometry",
            notes="Includes end-crown bend allowance",
        )
    )

    # 6. Slot insulation, wedges, VPI resin & magnet adhesive
    v_ins = ana_vols["slot_insulation_and_potting"]
    m_ins_nom = v_ins * INSULATION_POTTING_DENSITY_KG_M3 * 0.45  # Partial slot air/oil void allowance
    ins_min, ins_nom, ins_max = _asym_bounds(m_ins_nom, tol.insulation_min_pct, tol.insulation_max_pct)
    items.append(
        BomLineItem(
            item_id="BOM-07",
            subsystem="winding_insulation",
            part_name="Slot Liners, Wedges, VPI Resin & Magnet Adhesive",
            material_spec=f"Class {wind.insulation_temp_class_c:.0f} C Insulation System",
            supplier_or_grade="Nomex/Kapton + High-Tg Epoxy/BMI",
            catalog_id=None,
            quantity=1,
            unit="kit",
            key_dimensions_mm=(
                f"Liner={wind.slot_liner_thickness_m*1e3:.2f}, Sep={wind.phase_separator_thickness_m*1e3:.2f}, "
                f"Wedge={wind.wedge_height_m*1e3:.2f}"
            ),
            manufacturing_process="Die-cut liners + VPI / trickle impregnation + adhesive cure",
            mass_min_kg=ins_min,
            mass_nom_kg=ins_nom,
            mass_max_kg=ins_max,
            mass_basis="analytical_geometry",
            notes="Variance driven by resin pickup and filleting",
        )
    )

    active_em_items = [i for i in items if i.subsystem == "active_em"]
    active_plus_ins_items = [i for i in items if i.subsystem in ("active_em", "winding_insulation")]
    active_em_rss, active_em_wc = _aggregate_ranges(active_em_items)
    active_ins_rss, active_ins_wc = _aggregate_ranges(active_plus_ins_items)

    # 7. Structural & Non-Active Subsystems (Shaft + Custom or Overhead-Scaled Housing/Endbells/Bearings/Sensors)
    bom_assumptions: list[AssumedProperty] = []
    if custom_non_active_items is not None:
        items.extend(custom_non_active_items)
    else:
        v_sh, sh_basis = _vol("rotor_shaft", "shaft")
        explicit_shaft_rho = (
            shaft_density_kg_m3
            if shaft_density_kg_m3 is not None
            else cfg.rotor_core_and_shaft.shaft_mass_density_kg_m3
        )
        rho_shaft, shaft_assumption = resolve_shaft_density_kg_m3(
            cfg.rotor_core_and_shaft.shaft_material_name,
            explicit_density_kg_m3=explicit_shaft_rho,
        )
        if shaft_assumption is not None:
            bom_assumptions.append(shaft_assumption)
        m_sh_nom = v_sh * rho_shaft
        sh_min, sh_nom, sh_max = _sym_bounds(m_sh_nom, tol.shaft_tol_pct)
        items.append(
            BomLineItem(
                item_id="BOM-08",
                subsystem="structural_mech",
                part_name="Rotor Shaft (Hollow/Solid)",
                material_spec=cfg.rotor_core_and_shaft.shaft_material_name,
                supplier_or_grade=cfg.rotor_core_and_shaft.shaft_material_name,
                catalog_id=None,
                quantity=1,
                unit="pcs",
                key_dimensions_mm=(
                    f"OD {geom.shaft_outer_diameter_m*1e3:.2f} / ID {geom.shaft_inner_diameter_m*1e3:.2f} "
                    f"/ L {geom.resolved_total_shaft_length_m*1e3:.1f}"
                ),
                manufacturing_process="Gun-drilled forging + precision cylindrical grind",
                mass_min_kg=sh_min,
                mass_nom_kg=sh_nom,
                mass_max_kg=sh_max,
                mass_basis=sh_basis,
                notes="Includes active + bearing journal spans",
            )
        )

        # Match total non-active mass to housing_mass_overhead_ratio * active_plus_insulation_nom
        target_overhead_kg = active_ins_rss.nom_kg * cfg.duty_cycle_and_objectives.housing_mass_overhead_ratio
        rem_overhead_kg = max(target_overhead_kg - sh_nom, 0.25 * active_ins_rss.nom_kg)
        overhead_slices = [
            ("BOM-09", "structural_mech", "Stator Housing & Cooling Jacket", "Al 6061-T6 / 7075-T6", 0.55, "5-axis CNC + shrink-fit bore"),
            ("BOM-10", "structural_mech", "DE & NDE Endbells, Seals & Fasteners", "Al 7075-T6 / Ti fasteners", 0.25, "CNC machined + O-ring grooves"),
            ("BOM-11", "thermal_ancillary", "Hybrid Ceramic Bearings & Oil Jets", "Si3N4 / 52100 + PEEK nozzles", 0.12, "Catalog assembly"),
            ("BOM-12", "sensors_hv", "HV Phase Busbars, Resolver & Temp Sensors", "Cu busbars + PT1000 + Resolver", 0.08, "Brazed busbars + potted harness"),
        ]
        for bid, sub, pname, mspec, frac, proc in overhead_slices:
            m_nom = rem_overhead_kg * frac
            b_min, b_nom, b_max = _asym_bounds(m_nom, tol.overhead_min_pct, tol.overhead_max_pct)
            items.append(
                BomLineItem(
                    item_id=bid,
                    subsystem=sub,  # type: ignore[arg-type]
                    part_name=pname,
                    material_spec=mspec,
                    supplier_or_grade="TBD / Detailed 3D CAD",
                    catalog_id=None,
                    quantity=1,
                    unit="assy",
                    key_dimensions_mm=f"Envelope OD {geom.housing_outer_diameter_m*1e3:.1f} x L {geom.total_axial_envelope_m*1e3:.1f}",
                    manufacturing_process=proc,
                    mass_min_kg=b_min,
                    mass_nom_kg=b_nom,
                    mass_max_kg=b_max,
                    mass_basis="overhead_estimate",
                    notes=f"Allocated from housing_mass_overhead_ratio={cfg.duty_cycle_and_objectives.housing_mass_overhead_ratio:.2f}; replace with 3D CAD masses",
                )
            )

    dry_items = [i for i in items if i.subsystem != "coolant_wet"]
    dry_rss, dry_wc = _aggregate_ranges(dry_items)

    # 8. Internal coolant / oil wet fill mass
    if wind.coolant_density_kg_m3 is not None:
        rho_coolant = wind.coolant_density_kg_m3
    else:
        rho_coolant, coolant_assumption = assumed_constant("coolant_liquid_density_kg_m3")
        bom_assumptions.append(coolant_assumption)
    if coolant_fill_volume_m3 is not None:
        v_cool = coolant_fill_volume_m3
    else:
        # Estimate jacket + end-space internal coolant holdup (~12% of housing envelope + 25% end space)
        v_cool = max(0.08 * ana_vols["housing_envelope"] + 0.05 * ana_vols["slot_total"], 5e-5)
    m_cool_nom = v_cool * rho_coolant
    c_min, c_nom, c_max = _sym_bounds(m_cool_nom, tol.coolant_tol_pct)
    items.append(
        BomLineItem(
            item_id=f"BOM-{len(items)+1:02d}",
            subsystem="coolant_wet",
            part_name="Internal Coolant Holdup (Wet Allowance)",
            material_spec=wind.coolant_type,
            supplier_or_grade=wind.coolant_type,
            catalog_id=None,
            quantity=1,
            unit="charge",
            key_dimensions_mm=f"Est. holdup {v_cool*1e3:.2f} L @ {rho_coolant:.0f} kg/m3",
            manufacturing_process="System fill at commissioning",
            mass_min_kg=c_min,
            mass_nom_kg=c_nom,
            mass_max_kg=c_max,
            mass_basis="analytical_geometry",
            notes=f"Cooling method: {wind.cooling_method}",
        )
    )

    wet_rss, wet_wc = _aggregate_ranges(items)

    loss_penalty_kg = weighted_loss_kw * cfg.duty_cycle_and_objectives.mass_equivalence_kg_per_kw_loss
    m_eff = MassRangeKg(
        min_kg=round(dry_rss.min_kg + loss_penalty_kg, 5),
        nom_kg=round(dry_rss.nom_kg + loss_penalty_kg, 5),
        max_kg=round(dry_rss.max_kg + loss_penalty_kg, 5),
    )

    reg_limit = cfg.regulatory_envelope.max_active_mass_kg
    margin_nom = reg_limit - active_ins_rss.nom_kg
    margin_wc = reg_limit - active_ins_wc.max_kg

    overhead_nom = sum(i.mass_nom_kg for i in dry_items if i.mass_basis == "overhead_estimate")
    overhead_frac = (overhead_nom / dry_rss.nom_kg) if dry_rss.nom_kg > 0.0 else 0.0

    p_peak_kw = cfg.electrical_operating_limits.peak_active_power_w / 1000.0
    p_cont_kw = cfg.duty_cycle_and_objectives.continuous_active_power_w / 1000.0
    active_od = (
        geom.stator_outer_diameter_m
        if geom.flux_direction == "radial_inner_rotor"
        else geom.rotor_outer_diameter_m
    )
    vol_active_l = (math.pi * (0.5 * active_od) ** 2 * l_stk) * 1000.0
    vol_pkg_l = (math.pi * (0.5 * geom.housing_outer_diameter_m) ** 2 * geom.total_axial_envelope_m) * 1000.0

    summary = MassBudgetSummary(
        active_em_rss_kg=active_em_rss,
        active_em_worst_case_kg=active_em_wc,
        active_plus_insulation_rss_kg=active_ins_rss,
        active_plus_insulation_worst_case_kg=active_ins_wc,
        dry_assembly_rss_kg=dry_rss,
        dry_assembly_worst_case_kg=dry_wc,
        wet_assembly_rss_kg=wet_rss,
        wet_assembly_worst_case_kg=wet_wc,
        vehicle_effective_mass_kg=m_eff,
        regulatory_active_mass_limit_kg=reg_limit,
        active_mass_margin_nom_kg=round(margin_nom, 4),
        active_mass_margin_worst_max_kg=round(margin_wc, 4),
        passes_active_mass_nom=margin_nom >= 0.0,
        passes_active_mass_worst_case=margin_wc >= 0.0,
        mass_declaration_band_pct=round(dry_rss.max_band_pct, 3),
        overhead_estimate_fraction_of_dry=round(overhead_frac, 4),
        specific_power_peak_kw_kg_active=round(p_peak_kw / max(active_ins_rss.nom_kg, 1e-6), 3),
        specific_power_cont_kw_kg_active=round(p_cont_kw / max(active_ins_rss.nom_kg, 1e-6), 3),
        specific_power_peak_kw_kg_dry=round(p_peak_kw / max(dry_rss.nom_kg, 1e-6), 3),
        torque_density_peak_nm_l_active=round(peak_torque_nm / max(vol_active_l, 1e-6), 3),
        torque_density_peak_nm_l_package=round(peak_torque_nm / max(vol_pkg_l, 1e-6), 3),
    )

    return BomAndMassRollup(
        items=items,
        summary=summary,
        tolerance_assumptions=tol,
        assumptions=bom_assumptions,
    )


def export_bom_csv(rollup: BomAndMassRollup, csv_path: Path) -> Path:
    """Export BOM line items and rolled-up mass summary rows to a UTF-8 CSV."""
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "item_id",
        "subsystem",
        "part_name",
        "material_spec",
        "supplier_or_grade",
        "catalog_id",
        "quantity",
        "unit",
        "key_dimensions_mm",
        "manufacturing_process",
        "mass_min_kg",
        "mass_nom_kg",
        "mass_max_kg",
        "mass_basis",
        "notes",
    ]
    with csv_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for item in rollup.items:
            writer.writerow(item.model_dump())

        s = rollup.summary
        subtotal_rows = [
            ("SUBTOTAL-ACTIVE-EM-RSS", "active_em", "Subtotal Active EM (RSS)", s.active_em_rss_kg),
            ("SUBTOTAL-ACTIVE-INSUL-RSS", "active_em+insul", "Subtotal Active + Insulation (RSS)", s.active_plus_insulation_rss_kg),
            ("SUBTOTAL-DRY-RSS", "dry_assembly", "Total Dry Motor Assembly (RSS)", s.dry_assembly_rss_kg),
            ("SUBTOTAL-DRY-WC", "dry_assembly", "Total Dry Motor Assembly (Worst-Case)", s.dry_assembly_worst_case_kg),
            ("TOTAL-WET-RSS", "wet_assembly", "Total Wet Motor Assembly (RSS)", s.wet_assembly_rss_kg),
            ("VEHICLE-M-EFF", "objective", "Vehicle Effective Mass M_eff", s.vehicle_effective_mass_kg),
        ]
        for rid, sub, label, rng in subtotal_rows:
            writer.writerow(
                {
                    "item_id": rid,
                    "subsystem": sub,
                    "part_name": label,
                    "material_spec": "",
                    "supplier_or_grade": "",
                    "catalog_id": "",
                    "quantity": "",
                    "unit": "kg",
                    "key_dimensions_mm": "",
                    "manufacturing_process": "",
                    "mass_min_kg": f"{rng.min_kg:.5f}",
                    "mass_nom_kg": f"{rng.nom_kg:.5f}",
                    "mass_max_kg": f"{rng.max_kg:.5f}",
                    "mass_basis": "rollup",
                    "notes": f"band=±{rng.max_band_pct:.2f}%",
                }
            )
    return csv_path
