"""Consolidated Stage 7 Engineering Design Report, Gate 7 Sign-off & Deliverables Exporter."""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Literal, Optional, Sequence

from pydantic import BaseModel, ConfigDict, Field, model_validator

from src.cad.dxf_exporter import verify_dxf_file
from src.cad.geometry_model import RadialMotorCadGeometry, compute_geometry_volumes_m3
from src.cad.step_exporter import CadExportManifest, export_step_package, verify_step_file
from src.config_loader import DesignRequirements, RegulatoryEnvelope
from src.fea.em_analysis import (
    BERTOTTI_MAX_REL_ERR_THRESHOLD_PCT,
    BertottiFitQualityCheck,
    check_magnetic_saturation_limits,
)
from src.materials.material_defaults import AssumedProperty
from src.postproc.bom_and_mass import (
    BomAndMassRollup,
    BomLineItem,
    MassToleranceAssumptions,
    build_bom_and_mass_rollup,
    export_bom_csv,
)
from src.postproc.recommendations import (
    EngineeringRecommendation,
    RecommendationContext,
    generate_engineering_recommendations,
)


class StrictReportModel(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=False)


class DocumentControl(StrictReportModel):
    report_id: str = Field(min_length=1)
    revision: str = Field(default="v1.0", min_length=1)
    date_utc: str = Field(
        default_factory=lambda: datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    )
    author: str = Field(default="EM-Design-Workflow Agent", min_length=1)
    reviewer: str = Field(default="AI agent (no PE review)", min_length=1)
    library_lock_sha: Optional[str] = None
    design_status: Literal["CANDIDATE_REVIEW", "DESIGN_FREEZE", "HOLD"] = "CANDIDATE_REVIEW"
    input_artifact_hashes: dict[str, str] = Field(default_factory=dict)


def compute_input_artifact_hashes(
    project_root: Path,
    rel_paths: Sequence[str],
) -> dict[str, str]:
    """Return {posix_rel_path: sha256_hex} for each existing input artifact under project_root."""
    root = project_root.resolve()
    hashes: dict[str, str] = {}
    for rel in rel_paths:
        p = root / rel
        if p.is_file():
            h = hashlib.sha256()
            with p.open("rb") as f:
                for chunk in iter(lambda: f.read(65536), b""):
                    h.update(chunk)
            hashes[Path(rel).as_posix()] = h.hexdigest()
    return hashes


class WaiverRecord(StrictReportModel):
    """Documented engineering-assumption waiver (never valid for statutory limits)."""

    approver: str = Field(min_length=1)
    date: str = Field(min_length=1)
    rationale: str = Field(min_length=1)

    @model_validator(mode="after")
    def _validate_waiver_fields(self) -> "WaiverRecord":
        if not self.approver.strip():
            raise ValueError("WaiverRecord.approver must not be blank.")
        if not self.rationale.strip():
            raise ValueError("WaiverRecord.rationale must not be blank.")
        try:
            datetime.strptime(self.date.strip(), "%Y-%m-%d")
        except ValueError as exc:
            raise ValueError(
                f"WaiverRecord.date must be a valid ISO date YYYY-MM-DD, got {self.date!r}."
            ) from exc
        return self


class ComplianceCheckItem(StrictReportModel):
    constraint_id: str = Field(min_length=1)
    parameter: str = Field(min_length=1)
    required_limit: str = Field(min_length=1)
    achieved_value: str = Field(min_length=1)
    status: Literal["PASS", "FAIL", "WAIVER_REQ", "WAIVER_ACCEPTED", "NOT_VERIFIED"]
    citation: str = Field(min_length=1)
    source_category: Literal["statutory", "engineering_assumption"] = "statutory"
    waiver: Optional[WaiverRecord] = None

    @model_validator(mode="after")
    def _validate_waiver_acceptance(self) -> "ComplianceCheckItem":
        if self.status == "WAIVER_ACCEPTED":
            if self.source_category != "engineering_assumption":
                raise ValueError(
                    f"{self.constraint_id}: WAIVER_ACCEPTED is only allowed for "
                    "source_category='engineering_assumption', never for statutory limits."
                )
            if self.waiver is None:
                raise ValueError(
                    f"{self.constraint_id}: WAIVER_ACCEPTED requires a WaiverRecord "
                    "(approver, date, rationale)."
                )
        return self


def summarize_compliance_statuses(
    compliance_matrix: Sequence[ComplianceCheckItem],
) -> dict[str, int]:
    """Return counts for PASS, FAIL, WAIVER_REQ, WAIVER_ACCEPTED, NOT_VERIFIED, and total rows."""
    counts = {
        "PASS": 0,
        "FAIL": 0,
        "WAIVER_REQ": 0,
        "WAIVER_ACCEPTED": 0,
        "NOT_VERIFIED": 0,
        "total": 0,
    }
    for row in compliance_matrix:
        counts[row.status] += 1
        counts["total"] += 1
    return counts


def _format_compliance_status_counts(counts: dict[str, int]) -> str:
    return (
        f"{counts['PASS']} PASS, {counts['FAIL']} FAIL, "
        f"{counts['WAIVER_REQ']} WAIVER_REQ, {counts['WAIVER_ACCEPTED']} WAIVER_ACCEPTED, "
        f"{counts['NOT_VERIFIED']} NOT_VERIFIED (of {counts['total']})"
    )


def _format_gate7_status_counts(gate7: Sequence["Gate7SignoffItem"]) -> str:
    counts = {"PASS": 0, "WAIVER_ACCEPTED": 0, "FAIL": 0, "PENDING": 0}
    for item in gate7:
        counts[item.status] += 1
    return (
        f"{counts['PASS']} PASS, {counts['WAIVER_ACCEPTED']} WAIVER_ACCEPTED, "
        f"{counts['FAIL']} FAIL, {counts['PENDING']} PENDING (of {len(gate7)})"
    )


class ElectromagneticSummary(StrictReportModel):
    winding_factor_kw1: float = Field(gt=0.0, le=1.0)
    turns_per_phase_series: int = Field(ge=1)
    parallel_paths: int = Field(ge=1)
    net_copper_fill_kcu: float = Field(gt=0.0, le=1.0)
    current_density_cont_a_mm2: float = Field(gt=0.0)
    current_density_peak_a_mm2: float = Field(gt=0.0)
    linear_loading_a_m: float = Field(gt=0.0)
    a_j_product_a2_m3: float = Field(gt=0.0)
    rated_torque_nm: float = Field(gt=0.0)
    peak_torque_nm: float = Field(gt=0.0)
    torque_ripple_pk_pk_pct: float = Field(ge=0.0)
    airgap_flux_density_fundamental_t: float = Field(gt=0.0)
    stator_tooth_flux_density_t: float = Field(gt=0.0)
    stator_yoke_flux_density_t: float = Field(gt=0.0)
    flux_density_source: Optional[Literal["fea", "analytical"]] = None
    flux_density_operating_point: Optional[
        Literal["peak_torque", "worst_case_flux", "rated_load", "no_load"]
    ] = None
    flux_density_torque_nm: Optional[float] = Field(default=None, ge=0.0)
    flux_density_current_arms: Optional[float] = Field(default=None, ge=0.0)
    flux_density_speed_rpm: Optional[float] = Field(default=None, ge=0.0)
    flux_density_magnet_temp_c: Optional[float] = None
    psi_d_no_load_wb: float = Field(gt=0.0)
    ld_saturated_h: float = Field(gt=0.0)
    lq_saturated_h: float = Field(gt=0.0)
    r_dc_20c_ohm: float = Field(gt=0.0)
    r_ew_20c_ohm: float = Field(ge=0.0)
    l_ew_h: float = Field(ge=0.0)
    top_layer_k_ac_max: float = Field(ge=1.0)
    copper_loss_rated_w: float = Field(ge=0.0)
    iron_loss_rated_w: float = Field(ge=0.0)
    magnet_eddy_loss_rated_w: float = Field(ge=0.0)
    sleeve_eddy_loss_rated_w: float = Field(ge=0.0)
    windage_and_bearing_loss_rated_w: float = Field(ge=0.0)
    mission_weighted_efficiency_pct: float = Field(gt=0.0, lt=100.0)
    peak_efficiency_pct: float = Field(gt=0.0, lt=100.0)
    arkkio_vs_park_error_pct: float = Field(ge=0.0)
    mesh_convergence_passed: Optional[bool] = None
    core_loss_fit_max_rel_err_pct: Optional[float] = Field(default=None, ge=0.0)
    core_loss_fit_status: Optional[Literal["PASS", "WARN", "FAIL", "INSUFFICIENT_DATA"]] = None
    core_loss_fit_range_note: Optional[str] = None
    saturation_exceedance_confirmed: bool = False
    expected_copper_mass_kg: Optional[float] = Field(default=None, gt=0.0)
    cad_vs_fea_parity_passed: Optional[bool] = None
    cad_vs_fea_magnet_angles_verified: Optional[bool] = None
    flux_map_lut_path: str = "docs/flux_map_lut.csv"

    @model_validator(mode="after")
    def _check_core_loss_fit_pairing(self) -> "ElectromagneticSummary":
        if (self.core_loss_fit_max_rel_err_pct is None) != (self.core_loss_fit_status is None):
            raise ValueError(
                "core_loss_fit_max_rel_err_pct and core_loss_fit_status must both be provided together or both be None."
            )
        return self


def core_loss_fit_fields_from_check(check: BertottiFitQualityCheck) -> dict[str, Any]:
    """Build ElectromagneticSummary Bertotti fit fields from a BertottiFitQualityCheck."""
    return {
        "core_loss_fit_max_rel_err_pct": check.max_rel_err_pct,
        "core_loss_fit_status": check.status,
        "core_loss_fit_range_note": check.note,
    }


class InverterInsulationSummary(StrictReportModel):
    svpwm_v_ll_pk_req_at_base_v: float = Field(gt=0.0)
    svpwm_v_ll_pk_avail_at_vmin_v: float = Field(gt=0.0)
    svpwm_headroom_pct: float
    power_factor_rated: float = Field(gt=0.0, le=1.0)
    pwm_to_fund_ratio_at_nmax: float = Field(gt=0.0)
    asc_characteristic_current_a_pk: float = Field(gt=0.0)
    cold_ucg_e_ll_pk_v: float = Field(gt=0.0)
    hot_ucg_e_ll_pk_v: float = Field(gt=0.0)
    pdiv_required_surge_v_pk: float = Field(gt=0.0)
    pdiv_margin_pct: float
    adiabatic_pulse_delta_t_k: float = Field(ge=0.0)
    inverter_efficiency_weighted_pct: Optional[float] = Field(default=None, gt=0.0, lt=100.0)
    requires_edm_mitigation: bool = True
    power_factor_waiver: Optional[WaiverRecord] = None
    asc_current_waiver: Optional[WaiverRecord] = None


class FaultCaseResult(StrictReportModel):
    case_id: str = Field(min_length=1)
    current_source: Literal["fixed_vector", "solve_transient_ode"]
    rotor_temp_c: float
    peak_phase_current_a_pk: float = Field(ge=0.0)
    peak_fault_torque_nm: float
    i2t_worst_phase_a2s: Optional[float] = Field(default=None, ge=0.0)
    min_b_parallel_t: float
    max_h_opposing_a_m: float = Field(ge=0.0)
    hk_margin_pct: float
    irreversible_flux_drop_pct: Optional[float] = Field(default=None, ge=0.0)
    sc_mech_sf: Optional[float] = Field(default=None, gt=0.0)
    passed: bool


class ThermalSummary(StrictReportModel):
    steady_winding_hotspot_c: float
    steady_magnet_temp_c: float
    steady_sleeve_or_core_temp_c: Optional[float] = None
    steady_bearing_temp_c: Optional[float] = None
    peak_pulse_winding_hotspot_c: float
    peak_pulse_magnet_temp_c: float
    stall_winding_hotspot_c: Optional[float] = None
    soak_back_magnet_temp_c: Optional[float] = None
    coolant_outlet_temp_c: float
    coolant_delta_p_nom_pa: float = Field(ge=0.0)
    coolant_delta_p_cold_soak_pa: Optional[float] = Field(default=None, ge=0.0)
    winding_cont_margin_k: float
    winding_pulse_margin_k: float
    magnet_margin_k: float
    sleeve_or_bearing_margin_k: Optional[float] = None
    fea_to_lptn_closed: Optional[bool] = None


class MechanicalNvhSummary(StrictReportModel):
    sleeve_min_contact_pressure_mpa: Optional[float] = None
    p_hub_magnet_min_mpa: Optional[float] = None
    sleeve_governing_corner: Optional[str] = None
    sleeve_min_hoop_sf: Optional[float] = None
    sleeve_min_radial_delam_sf: Optional[float] = None
    sleeve_radial_stress_compressive: bool = False
    ipm_bridge_goodman_sf: Optional[float] = None
    shaft_torsion_sf_sc_peak: float = Field(gt=0.0)
    adhesive_shear_sf_sc_peak: Optional[float] = None
    ncr1_rpm: float = Field(gt=0.0)
    ncr1_to_overspeed_ratio: float = Field(gt=0.0)
    bearing_l10h_hours: float = Field(gt=0.0)
    dynamic_airgap_closure_pct: float = Field(ge=0.0)
    dominant_nvh_radial_mode_r: int = Field(ge=0)
    dominant_nvh_freq_hz: float = Field(ge=0.0)
    nvh_min_modal_margin_pct: float
    torsional_crossings_rpm: Optional[dict[int, float]] = None
    transient_torsional_peak_shear_pa: Optional[float] = Field(default=None, ge=0.0)
    transient_torsional_sf: Optional[float] = Field(default=None, gt=0.0)
    transient_torsional_verified: Optional[bool] = None
    ncr_tilting_rpm: Optional[float] = Field(default=None, gt=0.0)
    ncr_tilting_to_overspeed_ratio: Optional[float] = Field(default=None, gt=0.0)
    hub_end_belling_growth_m: Optional[float] = Field(default=None, ge=0.0)
    shrink_fit_combined_sf: Optional[float] = Field(default=None, gt=0.0)
    low_speed_two_plane_balance_valid: Optional[bool] = None

    @model_validator(mode="after")
    def _persist_compressive_radial_flag(self) -> "MechanicalNvhSummary":
        if (
            self.sleeve_min_radial_delam_sf is not None
            and math.isinf(self.sleeve_min_radial_delam_sf)
            and self.sleeve_min_radial_delam_sf > 0.0
        ):
            self.sleeve_radial_stress_compressive = True
        return self


class DfmToleranceSummary(StrictReportModel):
    br_min_torque_drop_pct: float = Field(ge=0.0)
    magnet_angle_2deg_torque_var_pct: float = Field(ge=0.0)
    eccentricity_10pct_ump_n: float = Field(ge=0.0)
    parallel_path_emf_unbalance_pct: float = Field(ge=0.0)
    upper_build_factor_efficiency_drop_pct: float = Field(ge=0.0)
    pareto_candidate_count: int = Field(default=0, ge=0)
    pareto_notes: str = ""


class Gate7SignoffItem(StrictReportModel):
    gate_item: str = Field(min_length=1)
    criterion: str = Field(min_length=1)
    measured: str = Field(min_length=1)
    status: Literal["PASS", "FAIL", "PENDING", "WAIVER_ACCEPTED"]
    waivers: list[WaiverRecord] = Field(default_factory=list)

    @model_validator(mode="after")
    def _require_waivers_when_accepted(self) -> "Gate7SignoffItem":
        if self.status == "WAIVER_ACCEPTED" and not self.waivers:
            raise ValueError(
                f"{self.gate_item}: Gate7SignoffItem with status='WAIVER_ACCEPTED' "
                "requires at least one WaiverRecord."
            )
        return self


class CadManifestSummary(StrictReportModel):
    """Lightweight serializable snapshot of CadExportManifest."""

    topology: str
    units: str = "mm"
    true_magnet_axial_segments: int = 1
    exported_magnet_axial_segments: int = 1
    dxf_files: list[dict[str, Any]] = Field(default_factory=list)
    step_files: list[dict[str, Any]] = Field(default_factory=list)
    analytical_volumes_m3: dict[str, float] = Field(default_factory=dict)
    cad_volumes_m3: dict[str, float] = Field(default_factory=dict)
    step_roundtrip_passed: bool = False
    dxf_check_passed: bool = False
    assembly_interference_passed: Optional[bool] = None
    interference_pairs: list[dict[str, Any]] = Field(default_factory=list)


_DEFAULT_SHAFT_SC_SF_MIN = 1.25


def _torsional_transient_status(
    mc: MechanicalNvhSummary,
    env: RegulatoryEnvelope,
    sc_sf_min: Optional[float] = None,
) -> Literal["PASS", "FAIL", "PENDING", "N/A"]:
    """Evaluate quantitative Stage 6 transient torsional verification status.

    Returns "N/A" when no Campbell crossing in torsional_crossings_rpm lies at
    or below N_overspeed; otherwise checks transient_torsional_sf against
    sc_sf_min (default 1.25), failing if transient_torsional_verified is False
    or SF < required, and returning PENDING when transient_torsional_sf is None.
    """
    n_overspeed_rpm = env.max_operating_speed_rpm * env.overspeed_factor
    has_sub_ov = any(rpm <= n_overspeed_rpm for rpm in (mc.torsional_crossings_rpm or {}).values())
    if not has_sub_ov:
        return "N/A"
    if mc.transient_torsional_verified is False:
        return "FAIL"
    if mc.transient_torsional_sf is None:
        return "PENDING"
    sf_req = sc_sf_min if sc_sf_min is not None else _DEFAULT_SHAFT_SC_SF_MIN
    return "PASS" if mc.transient_torsional_sf >= sf_req else "FAIL"


class DesignDeliverablePackage(StrictReportModel):
    """Master container holding all Stage 1-7 requirements, analyses, CAD, BOM & recs."""

    doc_control: DocumentControl
    requirements: DesignRequirements
    geometry: RadialMotorCadGeometry
    compliance_matrix: list[ComplianceCheckItem] = Field(default_factory=list)
    em_summary: ElectromagneticSummary
    inverter_summary: InverterInsulationSummary
    fault_cases: list[FaultCaseResult] = Field(min_length=1)
    thermal_summary: ThermalSummary
    mechanical_summary: MechanicalNvhSummary
    dfm_summary: DfmToleranceSummary
    bom_and_mass: Optional[BomAndMassRollup] = None
    cad_manifest: Optional[CadManifestSummary] = None
    recommendations: list[EngineeringRecommendation] = Field(default_factory=list)
    gate7_checklist: list[Gate7SignoffItem] = Field(default_factory=list)
    assumptions: list[AssumedProperty] = Field(default_factory=list)
    negative_hk_margin_confirmed: bool = False


@dataclass(frozen=True)
class DeliverableExportResult:
    """Output artifact locations and overall readiness summary."""

    output_dir: Path
    report_md_path: Path
    report_pdf_path: Optional[Path]
    summary_json_path: Path
    bom_csv_path: Path
    cad_manifest_path: Optional[Path]
    gate7_status: Literal["READY_FOR_FREEZE", "HOLD_OPEN_ISSUES"]
    step_verified: bool
    dxf_verified: bool


STAGE_7_HANDOFF_CHECKLIST: tuple[tuple[str, str], ...] = (
    (
        "Electrical / Insulation / Inverter",
        "Confirm 3D FEA / motorette LCR L_ew & R_ew; 2D/3D eddy FEA if high-frequency skin or bundle circulation flagged; "
        "IEC 60034-18-41 aged repetitive-impulse PDIV test (exact SiC dV/dt & IVIC), reinforced vs. basic creepage at HV chassis interfaces, "
        "oil degassing/bubble control if claiming oil-immersed PDIV credit; SiC SOA/SC desat under cold I_sc,pk & I^2t, "
        "<10 us ASC latch, DC-link ripple thermal life, resolver latency calibration, and shaft-voltage / hybrid-bearing EDM test plan.",
    ),
    (
        "Electromagnetics & Fault Transients",
        "Run 3D EM FEA check for axial end-fringing and 3D eddy reaction shielding when L_stk/D_g < 0.5 or is_reaction_limited=True; "
        "run nonlinear FEA recoil re-solve whenever demag patch margin < 5%; correlate dyno / ring-core iron loss and core build factor; "
        "confirm constant-speed fault assumptions, 6-phase healthy-channel clamping if channel2_diode_rectifying=True, and V- vs. helical-skew thrust.",
    ),
    (
        "Thermal & Cooling Hydraulics",
        "Validate 3D CHT CFD & instrumented thermocouples for end-winding spray shadows, VPI top-bar voids, and local coking/boiling flux "
        "(re-run ONB/CHF using Stage 6 FEA losses); sweep bench pressure drop across t_ambient_min_c..T_out_max including minor manifold K-losses "
        "and pump-speed flow derating; confirm hot-corner shrink-fit contact pressure, bearing thermal path, and oil-flooded gap properties if unsealed.",
    ),
    (
        "Mechanical, Rotordynamics & BOM",
        "Run 3D elastoplastic structural FEA on IPM bridge fillets / outer-rotor ring overspeed (with magnet centrifugal load) and 3D stator-housing "
        "modal FEA; verify 3D rotordynamics (gyroscopic whirl, hub-web tilting/conical modes, two-plane balancing validity, unsupported hub-end radial belling, "
        "short-seat shrink-fit fretting & spline stiffness), bearing d_m*N, axial endplay, and shaft-vs-ring delta-CTE "
        "(halving diametral ISO fits); confirm OD-ground sleeve operational delta growth & CFRP creep witness-ring tests; reconcile final 3D CAD masses.",
    ),
)
# Backward-compatible alias for downstream callers importing PHASE_7_HANDOFF_CHECKLIST
PHASE_7_HANDOFF_CHECKLIST = STAGE_7_HANDOFF_CHECKLIST


def evaluate_gate_7_readiness(pkg: DesignDeliverablePackage) -> list[Gate7SignoffItem]:
    """Compute objective Gate 7 sign-off table from quantitative package results."""
    items: list[Gate7SignoffItem] = []
    req = pkg.requirements
    env = req.regulatory_envelope
    elec = req.electrical_operating_limits
    duty = req.duty_cycle_and_objectives
    wind = req.winding_and_cooling
    geom = pkg.geometry

    counts = summarize_compliance_statuses(pkg.compliance_matrix)
    od_ok = geom.housing_outer_diameter_m <= env.max_outer_diameter_m + 1e-6
    ax_ok = geom.total_axial_envelope_m <= env.max_axial_length_m + 1e-6
    net_gap_m = geom.net_mechanical_airgap_m
    gap_floor_ok = net_gap_m >= env.mechanical_airgap_min_m - 1e-6
    has_hard_fail = (
        (counts["FAIL"] > 0)
        or (counts["WAIVER_REQ"] > 0)
        or (not od_ok)
        or (not ax_ok)
        or (not gap_floor_ok)
    )
    has_unverified = counts["NOT_VERIFIED"] > 0
    accepted_reg_waivers = [
        r.waiver
        for r in pkg.compliance_matrix
        if r.status == "WAIVER_ACCEPTED" and r.waiver is not None
    ]
    if has_hard_fail:
        reg_status: Literal["PASS", "FAIL", "PENDING", "WAIVER_ACCEPTED"] = "FAIL"
    elif not pkg.compliance_matrix or has_unverified:
        reg_status = "PENDING"
    elif counts["WAIVER_ACCEPTED"] > 0:
        reg_status = "WAIVER_ACCEPTED"
    else:
        reg_status = "PASS"
    items.append(
        Gate7SignoffItem(
            gate_item="Regulatory & Homologation Audit",
            criterion="Zero FAIL/WAIVER_REQ/NOT_VERIFIED rows & OD/axial/net airgap within envelope limits",
            measured=(
                f"{_format_compliance_status_counts(counts)}, "
                f"OD {geom.housing_outer_diameter_m*1e3:.1f}/{env.max_outer_diameter_m*1e3:.1f} mm, "
                f"L {geom.total_axial_envelope_m*1e3:.1f}/{env.max_axial_length_m*1e3:.1f} mm, "
                f"g_net {net_gap_m*1e3:.2f}/{env.mechanical_airgap_min_m*1e3:.2f} mm"
                if pkg.compliance_matrix
                else (
                    f"No matrix rows supplied, "
                    f"g_net {net_gap_m*1e3:.2f}/{env.mechanical_airgap_min_m*1e3:.2f} mm"
                )
            ),
            status=reg_status,
            waivers=accepted_reg_waivers if reg_status == "WAIVER_ACCEPTED" else [],
        )
    )

    if pkg.bom_and_mass is not None:
        ms = pkg.bom_and_mass.summary
        mass_ok = ms.passes_active_mass_nom
        measured_mass = (
            f"Nom {ms.active_plus_insulation_rss_kg.nom_kg:.3f} kg "
            f"(WC max {ms.active_plus_insulation_worst_case_kg.max_kg:.3f} kg)"
        )
        if pkg.em_summary.expected_copper_mass_kg is not None:
            m_cu_bom = sum(
                it.mass_nom_kg
                for it in pkg.bom_and_mass.items
                if it.item_id in ("BOM-05", "BOM-06") or "winding copper" in it.part_name.lower()
            )
            m_cu_exp = pkg.em_summary.expected_copper_mass_kg
            cu_err_pct = abs(m_cu_bom - m_cu_exp) / m_cu_exp * 100.0
            if cu_err_pct > 3.0:
                mass_ok = False
                measured_mass += (
                    f"; Cu BOM-vs-EM mismatch {cu_err_pct:.1f}% (> 3.0%: "
                    f"BOM {m_cu_bom:.2f} vs EM {m_cu_exp:.2f} kg)"
                )
        items.append(
            Gate7SignoffItem(
                gate_item="Active Mass Budget",
                criterion=f"<= {ms.regulatory_active_mass_limit_kg:.2f} kg & Cu BOM-vs-EM <= 3%",
                measured=measured_mass,
                status="PASS" if mass_ok else "FAIL",
            )
        )
    else:
        items.append(
            Gate7SignoffItem(
                gate_item="Active Mass Budget",
                criterion=f"<= {env.max_active_mass_kg:.2f} kg",
                measured="Not rolled up",
                status="PENDING",
            )
        )

    em = pkg.em_summary
    omega_base = env.base_speed_rpm * 2.0 * math.pi / 60.0
    t_peak_req = elec.peak_active_power_w / max(omega_base, 1e-6)
    t_cont_req = duty.continuous_active_power_w / max(omega_base, 1e-6)
    em_quant_ok = (
        em.arkkio_vs_park_error_pct < 1.0
        and em.peak_torque_nm >= 0.995 * t_peak_req
        and em.rated_torque_nm >= 0.995 * t_cont_req
        and em.net_copper_fill_kcu <= wind.packing_efficiency_max + 1e-6
        and (em.current_density_cont_a_mm2 * 1e6) <= wind.max_current_density_a_m2 * 1.001
        # Optional by requirement: peak J_cu cap only enforced if set in config
        and (wind.max_peak_current_density_a_m2 is None or (em.current_density_peak_a_mm2 * 1e6) <= wind.max_peak_current_density_a_m2 * 1.001)
        # Optional by requirement: parallel_paths_max only enforced if set in config
        and (wind.parallel_paths_max is None or em.parallel_paths <= wind.parallel_paths_max)
    )
    fit_err_fail = (
        (em.core_loss_fit_status == "FAIL")
        or (
            em.core_loss_fit_max_rel_err_pct is not None
            and em.core_loss_fit_max_rel_err_pct > BERTOTTI_MAX_REL_ERR_THRESHOLD_PCT
        )
    )
    fit_err_pending = (
        (em.core_loss_fit_max_rel_err_pct is None)
        or (em.core_loss_fit_status is None)
        or (em.core_loss_fit_status == "INSUFFICIENT_DATA")
    )
    if (not em_quant_ok) or (em.mesh_convergence_passed is False) or fit_err_fail:
        em_status: Literal["PASS", "FAIL", "PENDING"] = "FAIL"
    elif (em.mesh_convergence_passed is None) or fit_err_pending:
        em_status = "PENDING"
    else:
        em_status = "PASS"
    if em.core_loss_fit_status == "INSUFFICIENT_DATA":
        fit_err_str = "INSUFFICIENT_DATA"
    elif em.core_loss_fit_max_rel_err_pct is None:
        fit_err_str = "PENDING"
    elif em.core_loss_fit_status is None:
        fit_err_str = f"{em.core_loss_fit_max_rel_err_pct:.1f}% (status PENDING)"
    else:
        fit_err_str = f"{em.core_loss_fit_max_rel_err_pct:.1f}%"
    items.append(
        Gate7SignoffItem(
            gate_item="2D FEA Accuracy, Torque & Winding Limits",
            criterion=f"Mesh conv, |Arkkio-Park|<1%, Bertotti fit<={BERTOTTI_MAX_REL_ERR_THRESHOLD_PCT:.0f}%, T/k_cu/J_cu/paths ok",
            measured=(
                f"Conv={em.mesh_convergence_passed if em.mesh_convergence_passed is not None else 'PENDING'}, "
                f"diff={em.arkkio_vs_park_error_pct:.2f}%, fit_err={fit_err_str}, "
                f"T={em.rated_torque_nm:.1f}/{em.peak_torque_nm:.1f} Nm, J={em.current_density_cont_a_mm2:.1f} A/mm2"
            ),
            status=em_status,
        )
    )

    sat = check_magnetic_saturation_limits(
        b_tooth_t=em.stator_tooth_flux_density_t,
        b_yoke_t=em.stator_yoke_flux_density_t,
        b_saturation_knee_t=req.stator_steel.b_saturation_knee_t,
    )
    sat_prov_reasons: list[str] = []
    if em.flux_density_source != "fea":
        sat_prov_reasons.append(f"source={em.flux_density_source or 'unsourced'}")
    if em.flux_density_operating_point not in ("peak_torque", "worst_case_flux"):
        sat_prov_reasons.append(f"op={em.flux_density_operating_point or 'unspecified'}")
    missing_op_fields = [
        lbl
        for lbl, val in (
            ("torque", em.flux_density_torque_nm),
            ("current", em.flux_density_current_arms),
            ("speed", em.flux_density_speed_rpm),
            ("T_mag", em.flux_density_magnet_temp_c),
        )
        if val is None
    ]
    if missing_op_fields:
        sat_prov_reasons.append(f"missing {', '.join(missing_op_fields)}")
    if (
        em.flux_density_operating_point == "peak_torque"
        and em.flux_density_torque_nm is not None
        and em.flux_density_torque_nm < 0.95 * em.peak_torque_nm
    ):
        sat_prov_reasons.append(
            f"torque {em.flux_density_torque_nm:.1f} Nm < 95% peak_torque_nm ({em.peak_torque_nm:.1f} Nm)"
        )

    if sat_prov_reasons:
        sat_status: Literal["PASS", "FAIL", "PENDING"] = "PENDING"
        sat_measured = (
            f"B_tooth={em.stator_tooth_flux_density_t:.3f} T, B_yoke={em.stator_yoke_flux_density_t:.3f} T "
            f"(PENDING: peak-load FEA provenance required — {'; '.join(sat_prov_reasons)})"
        )
    else:
        op_summary = (
            f"FEA {em.flux_density_operating_point}: {em.flux_density_torque_nm:.1f} Nm, "
            f"{em.flux_density_current_arms:.1f} Arms, {em.flux_density_speed_rpm:.0f} rpm, "
            f"T_mag={em.flux_density_magnet_temp_c:.0f} C"
        )
        if not sat.requires_human_confirmation:
            sat_status = "PASS"
            sat_measured = (
                f"B_tooth={em.stator_tooth_flux_density_t:.3f} T ({sat.tooth_ratio_to_knee:.2f}x), "
                f"B_yoke={em.stator_yoke_flux_density_t:.3f} T ({sat.yoke_ratio_to_knee:.2f}x) "
                f"<= knee {req.stator_steel.b_saturation_knee_t:.2f} T [{op_summary}]"
            )
        elif em.saturation_exceedance_confirmed:
            sat_status = "PASS"
            sat_measured = (
                f"B_tooth={em.stator_tooth_flux_density_t:.3f} T ({sat.tooth_ratio_to_knee:.2f}x), "
                f"B_yoke={em.stator_yoke_flux_density_t:.3f} T ({sat.yoke_ratio_to_knee:.2f}x) "
                f"> knee {req.stator_steel.b_saturation_knee_t:.2f} T (confirmed by user) [{op_summary}]"
            )
        else:
            sat_status = "PENDING"
            sat_measured = (
                f"B_tooth={em.stator_tooth_flux_density_t:.3f} T ({sat.tooth_ratio_to_knee:.2f}x), "
                f"B_yoke={em.stator_yoke_flux_density_t:.3f} T ({sat.yoke_ratio_to_knee:.2f}x) "
                f"> knee {req.stator_steel.b_saturation_knee_t:.2f} T (confirm to proceed) [{op_summary}]"
            )
    items.append(
        Gate7SignoffItem(
            gate_item="Core Magnetic Saturation",
            criterion=(
                f"Peak-load FEA bulk B_tooth & B_yoke <= saturation knee b_saturation_knee_t "
                f"({req.stator_steel.b_saturation_knee_t:.2f} T, not J_s), or explicitly confirmed by user"
            ),
            measured=sat_measured,
            status=sat_status,
        )
    )

    inv = pkg.inverter_summary
    i_ch_arms = inv.asc_characteristic_current_a_pk / math.sqrt(2.0)
    svpwm_ok = (
        inv.svpwm_headroom_pct >= 0.0
        and inv.svpwm_v_ll_pk_req_at_base_v <= inv.svpwm_v_ll_pk_avail_at_vmin_v + 1e-6
    )
    pdiv_ok = inv.pdiv_margin_pct >= 0.0
    pwm_ok = inv.pwm_to_fund_ratio_at_nmax >= elec.min_pwm_to_fund_ratio - 1e-9
    aoc_ok = (
        (inv.cold_ucg_e_ll_pk_v <= elec.v_dc_bus_max_v + 1e-6)
        if elec.ucg_safe_state == "active_open_circuit"
        else True
    )
    # Waivable engineering-assumption checks: rated PF floor and ASC current allowance
    pf_ok = (
        elec.min_power_factor_rated is None
        or inv.power_factor_rated >= elec.min_power_factor_rated - 1e-9
    )
    asc_lim_arms = (
        getattr(elec, "asc_current_limit_arms", None)
        if getattr(elec, "asc_current_limit_arms", None) is not None
        else elec.i_phase_cont_arms
    )
    asc_ok = (
        True
        if elec.ucg_safe_state != "active_short_circuit"
        else (i_ch_arms <= asc_lim_arms + 1e-6)
    )
    pf_waived = (not pf_ok) and (inv.power_factor_waiver is not None)
    asc_waived = (not asc_ok) and (inv.asc_current_waiver is not None)

    inv_hard_fail = (
        (not (svpwm_ok and pdiv_ok and pwm_ok and aoc_ok))
        or (not pf_ok and not pf_waived)
        or (not asc_ok and not asc_waived)
    )
    inv_waivers: list[WaiverRecord] = []
    inv_waiver_tags: list[str] = []
    if not inv_hard_fail:
        if pf_waived and inv.power_factor_waiver is not None:
            inv_waivers.append(inv.power_factor_waiver)
            inv_waiver_tags.append(
                f"PF waived by {inv.power_factor_waiver.approver} ({inv.power_factor_waiver.date})"
            )
        if asc_waived and inv.asc_current_waiver is not None:
            inv_waivers.append(inv.asc_current_waiver)
            inv_waiver_tags.append(
                f"ASC waived by {inv.asc_current_waiver.approver} ({inv.asc_current_waiver.date})"
            )
    if inv_hard_fail:
        inv_status: Literal["PASS", "FAIL", "PENDING", "WAIVER_ACCEPTED"] = "FAIL"
    elif inv_waivers:
        inv_status = "WAIVER_ACCEPTED"
    else:
        inv_status = "PASS"
    inv_measured = (
        f"SVPWM {inv.svpwm_headroom_pct:+.1f}%, PDIV {inv.pdiv_margin_pct:+.1f}%, "
        f"PF {inv.power_factor_rated:.2f}, PWM {inv.pwm_to_fund_ratio_at_nmax:.1f}, I_ch {i_ch_arms:.0f} Arms"
    )
    if inv_waiver_tags:
        inv_measured += f" [{'; '.join(inv_waiver_tags)}]"
    items.append(
        Gate7SignoffItem(
            gate_item="Inverter SVPWM, UCG/ASC & PDIV Co-Design",
            criterion="SVPWM >= 0%, PDIV >= 0%, PWM ratio/PF/UCG safe state ok (PF/ASC waivable)",
            measured=inv_measured,
            status=inv_status,
            waivers=inv_waivers,
        )
    )

    sc_sf_req = req.rotor_core_and_shaft.sc_mech_safety_factor_min
    required_ids = {c.case_id for c in req.demagnetization_fault_cases}
    if not pkg.fault_cases:
        items.append(
            Gate7SignoffItem(
                gate_item="Fault Demagnetization & T_sc_pk Survival",
                criterion=(
                    f"All contract cases PASS, recoil drop < 1.0%, "
                    f"mech SF >= {sc_sf_req:.2f}" if sc_sf_req is not None else
                    "All contract cases PASS, recoil drop < 1.0%, mech SF >= config requirement"
                ),
                measured=f"No fault cases evaluated; missing={sorted(required_ids)}",
                status="FAIL",
            )
        )
    else:
        present_ids = {f.case_id for f in pkg.fault_cases}
        missing_faults = sorted(required_ids - present_ids)
        failed_faults = [f.case_id for f in pkg.fault_cases if not f.passed]
        min_hk = min(f.hk_margin_pct for f in pkg.fault_cases)
        computed_drops = [f.irreversible_flux_drop_pct for f in pkg.fault_cases if f.irreversible_flux_drop_pct is not None]
        max_flux_drop = max(computed_drops) if computed_drops else None
        computed_sfs = [f.sc_mech_sf for f in pkg.fault_cases if f.sc_mech_sf is not None]
        min_sc_sf = min(computed_sfs) if computed_sfs else None
        any_sc_sf_missing = any(f.sc_mech_sf is None for f in pkg.fault_cases)

        # Recompute demag pass/fail strictly from quantitative fields (never trust self-reported passed=True).
        # Aligned with Gate 6: positive H_k margin (with no >=1% flux drop) OR computed recoil drop < 1.0%.
        # Negative H_k margin with irreversible_flux_drop_pct=None is FAIL.
        demag_failed_ids = [
            f.case_id
            for f in pkg.fault_cases
            if not (
                # Optional by physics: recoil re-solve not required when H_k margin > 0
                (f.hk_margin_pct > 0.0 and (f.irreversible_flux_drop_pct is None or f.irreversible_flux_drop_pct < 1.0))
                or (f.hk_margin_pct <= 0.0 and f.irreversible_flux_drop_pct is not None and f.irreversible_flux_drop_pct < 1.0)
            )
        ]
        sc_sf_failed = (
            sc_sf_req is not None
            and any((f.sc_mech_sf is not None) and (f.sc_mech_sf < sc_sf_req) for f in pkg.fault_cases)
        )
        has_neg_hk_recoil = any(
            f.hk_margin_pct <= 0.0
            and f.irreversible_flux_drop_pct is not None
            and f.irreversible_flux_drop_pct < 1.0
            for f in pkg.fault_cases
        )
        hard_fail = bool(missing_faults) or bool(failed_faults) or bool(demag_failed_ids) or sc_sf_failed
        if hard_fail:
            fault_status: Literal["PASS", "FAIL", "PENDING"] = "FAIL"
        elif (sc_sf_req is None) or any_sc_sf_missing or (has_neg_hk_recoil and not pkg.negative_hk_margin_confirmed):
            fault_status = "PENDING"
        else:
            fault_status = "PASS"

        drop_str = f"{max_flux_drop:.2f}%" if max_flux_drop is not None else "N/A"
        sf_str = f"{min_sc_sf:.2f}" if (min_sc_sf is not None and not any_sc_sf_missing) else (
            f"{min_sc_sf:.2f} (incomplete)" if min_sc_sf is not None else "PENDING"
        )
        confirm_note = (
            " (confirm negative H_k margin)"
            if (not hard_fail and has_neg_hk_recoil and not pkg.negative_hk_margin_confirmed)
            else ""
        )
        items.append(
            Gate7SignoffItem(
                gate_item="Fault Demagnetization & T_sc_pk Survival",
                criterion=(
                    f"All contract cases PASS, recoil drop < 1.0% (confirm if H_k<=0%), mech SF >= {sc_sf_req:.2f}"
                    if sc_sf_req is not None
                    else "All contract cases PASS, recoil drop < 1.0%, mech SF >= config requirement (MISSING)"
                ),
                measured=(
                    f"min H_k={min_hk:+.1f}%, max drop={drop_str}, min SC SF={sf_str}, "
                    f"missing={missing_faults or '0'}, failed={sorted(set(failed_faults + demag_failed_ids)) or '0'}"
                    f"{confirm_note}"
                ),
                status=fault_status,
            )
        )

    th = pkg.thermal_summary
    t_wdg_lim = wind.max_winding_hotspot_c + 1e-6
    t_mag_lim = req.permanent_magnet.t_magnet_max_c + 1e-6
    t_adh_lim = (wind.max_adhesive_tg_c + 1e-6) if wind.max_adhesive_tg_c is not None else float("inf")
    # Required when sleeve or bearing limit applies; optional by topology/req only when neither is configured
    sleeve_or_bearing_req = (req.rotor_sleeve is not None) or (wind.max_bearing_temp_c is not None)
    sleeve_or_bearing_margin_pending = sleeve_or_bearing_req and (th.sleeve_or_bearing_margin_k is None)
    sleeve_or_bearing_margin_fail = (th.sleeve_or_bearing_margin_k is not None) and (th.sleeve_or_bearing_margin_k < 0.0)
    # Optional by topology: sleeve temp only applies when rotor_sleeve is configured; required -> PENDING if None
    sleeve_temp_pending = (req.rotor_sleeve is not None) and (th.steady_sleeve_or_core_temp_c is None)
    sleeve_temp_fail = (
        (req.rotor_sleeve is not None)
        and (th.steady_sleeve_or_core_temp_c is not None)
        and (th.steady_sleeve_or_core_temp_c > req.rotor_sleeve.max_operating_temp_c + 1e-6)
    )
    # Optional by requirement: bearing temp only applies when max_bearing_temp_c is set; required -> PENDING if None
    bearing_temp_pending = (wind.max_bearing_temp_c is not None) and (th.steady_bearing_temp_c is None)
    bearing_temp_fail = (
        (wind.max_bearing_temp_c is not None)
        and (th.steady_bearing_temp_c is not None)
        and (th.steady_bearing_temp_c > wind.max_bearing_temp_c + 1e-6)
    )
    # Required Gate 6 transient scenarios (M1): None -> PENDING, out-of-limit -> FAIL
    stall_temp_pending = th.stall_winding_hotspot_c is None
    stall_temp_fail = (th.stall_winding_hotspot_c is not None) and (th.stall_winding_hotspot_c > t_wdg_lim)
    soak_temp_pending = th.soak_back_magnet_temp_c is None
    soak_temp_fail = (th.soak_back_magnet_temp_c is not None) and (th.soak_back_magnet_temp_c > min(t_mag_lim, t_adh_lim))
    th_quant_ok = (
        th.winding_cont_margin_k >= 0.0
        and th.winding_pulse_margin_k >= 0.0
        and th.magnet_margin_k >= 0.0
        and (not sleeve_or_bearing_margin_fail)
        and th.steady_winding_hotspot_c <= t_wdg_lim
        and th.peak_pulse_winding_hotspot_c <= t_wdg_lim
        and (not stall_temp_fail)
        and th.steady_magnet_temp_c <= min(t_mag_lim, t_adh_lim)
        and th.peak_pulse_magnet_temp_c <= min(t_mag_lim, t_adh_lim)
        and (not soak_temp_fail)
        and (not sleeve_temp_fail)
        and (not bearing_temp_fail)
        and (
            # Optional by requirement: coolant_max_bulk_temp_c only enforced if set in config
            wind.coolant_max_bulk_temp_c is None
            or th.coolant_outlet_temp_c <= wind.coolant_max_bulk_temp_c + 1e-6
        )
    )
    if (not th_quant_ok) or (th.fea_to_lptn_closed is False):
        th_status: Literal["PASS", "FAIL", "PENDING"] = "FAIL"
    elif (
        (th.fea_to_lptn_closed is None)
        or sleeve_temp_pending
        or bearing_temp_pending
        or sleeve_or_bearing_margin_pending
        or stall_temp_pending
        or soak_temp_pending
    ):
        th_status = "PENDING"
    else:
        th_status = "PASS"
    stall_str = f"{th.stall_winding_hotspot_c:.1f} C" if th.stall_winding_hotspot_c is not None else "PENDING"
    soak_str = f"{th.soak_back_magnet_temp_c:.1f} C" if th.soak_back_magnet_temp_c is not None else "PENDING"
    items.append(
        Gate7SignoffItem(
            gate_item="Coupled Thermal LPTN Closure",
            criterion="FEA-to-LPTN closed & required steady/pulse/1-ph stall/soak-back/coolant limits met",
            measured=(
                f"Closed={th.fea_to_lptn_closed if th.fea_to_lptn_closed is not None else 'PENDING'}, "
                f"Wdg={th.steady_winding_hotspot_c:.1f} C, Mag={th.steady_magnet_temp_c:.1f} C, "
                f"Stall={stall_str}, Soak={soak_str}"
            ),
            status=th_status,
        )
    )

    mc = pkg.mechanical_summary
    slv_ok = True
    if req.rotor_sleeve is not None:
        slv_sf_req = req.rotor_sleeve.safety_factor_min
        delam_req_met = True
        if req.rotor_sleeve.allowable_radial_tensile_stress_pa is not None:
            delam_req_met = mc.sleeve_radial_stress_compressive or (
                mc.sleeve_min_radial_delam_sf is not None
                and mc.sleeve_min_radial_delam_sf >= slv_sf_req
            )
        elif mc.sleeve_min_radial_delam_sf is not None:
            delam_req_met = mc.sleeve_radial_stress_compressive or (
                mc.sleeve_min_radial_delam_sf >= slv_sf_req
            )
        slv_ok = (
            mc.sleeve_min_contact_pressure_mpa is not None
            and mc.sleeve_min_contact_pressure_mpa > 0.0
            and mc.p_hub_magnet_min_mpa is not None
            and mc.p_hub_magnet_min_mpa > 0.0
            and mc.sleeve_min_hoop_sf is not None
            and mc.sleeve_min_hoop_sf >= slv_sf_req
            and delam_req_met
        )
    else:
        # Unsleeved IPM or outer-rotor topologies must prove Goodman bridge/ring SF >= 1.2
        slv_ok = mc.ipm_bridge_goodman_sf is not None and mc.ipm_bridge_goodman_sf >= 1.2
        if mc.sleeve_min_contact_pressure_mpa is not None:
            slv_ok = slv_ok and (mc.sleeve_min_contact_pressure_mpa > 0.0)
        if mc.sleeve_min_radial_delam_sf is not None:
            slv_ok = slv_ok and (
                mc.sleeve_radial_stress_compressive or (mc.sleeve_min_radial_delam_sf >= 1.5)
            )
    # Required Gate 6 adhesive shear check (M1): None -> PENDING, < 1.5 -> FAIL
    adh_sf_pending = mc.adhesive_shear_sf_sc_peak is None
    adh_sf_fail = (mc.adhesive_shear_sf_sc_peak is not None) and (mc.adhesive_shear_sf_sc_peak < 1.5)
    bearing_l10h_req = req.rotor_core_and_shaft.bearing_min_l10h_hours
    bearing_ok = (mc.bearing_l10h_hours >= bearing_l10h_req) if bearing_l10h_req is not None else None
    shaft_ok = (mc.shaft_torsion_sf_sc_peak >= sc_sf_req) if sc_sf_req is not None else None
    gap_ok = mc.dynamic_airgap_closure_pct < 35.0
    nvh_ok = mc.nvh_min_modal_margin_pct >= 15.0
    tor_status = _torsional_transient_status(mc, env, sc_sf_req)
    tor_sf_req = sc_sf_req if sc_sf_req is not None else _DEFAULT_SHAFT_SC_SF_MIN
    torsional_transient_fail = tor_status == "FAIL"
    torsional_transient_pending = tor_status == "PENDING"
    has_web = geom.has_hub_web
    web_tilt_fail = (
        mc.ncr_tilting_to_overspeed_ratio is not None
        and mc.ncr_tilting_to_overspeed_ratio < 1.3
    )
    web_tilt_pending = has_web and (mc.ncr_tilting_to_overspeed_ratio is None)
    web_fit_fail = (
        mc.shrink_fit_combined_sf is not None
        and mc.shrink_fit_combined_sf < tor_sf_req
    )
    web_fit_pending = has_web and (mc.shrink_fit_combined_sf is None)
    web_belling_pending = has_web and (mc.hub_end_belling_growth_m is None)
    mech_hard_fail = (
        (not slv_ok)
        or adh_sf_fail
        or (mc.ncr1_to_overspeed_ratio < 1.3)
        or (shaft_ok is False)
        or (bearing_ok is False)
        or (not gap_ok)
        or (not nvh_ok)
        or torsional_transient_fail
        or web_tilt_fail
        or web_fit_fail
    )
    if mech_hard_fail:
        mech_status: Literal["PASS", "FAIL", "PENDING"] = "FAIL"
    elif (
        (bearing_ok is None)
        or (shaft_ok is None)
        or adh_sf_pending
        or torsional_transient_pending
        or web_tilt_pending
        or web_fit_pending
        or web_belling_pending
    ):
        mech_status = "PENDING"
    else:
        mech_status = "PASS"
    l10h_req_str = f">={bearing_l10h_req:.0f}h" if bearing_l10h_req is not None else "req MISSING"
    adh_sf_str = f"{mc.adhesive_shear_sf_sc_peak:.2f}" if mc.adhesive_shear_sf_sc_peak is not None else "PENDING"
    if tor_status != "N/A":
        tor_criterion = f", tor_trans_SF >= {tor_sf_req:.2f}"
        tor_sf_disp = f" ({mc.transient_torsional_sf:.2f})" if mc.transient_torsional_sf is not None else ""
        tor_measured = f", tor_trans={tor_status}{tor_sf_disp}"
    else:
        tor_criterion = ""
        tor_measured = ""
    web_criterion = ""
    web_measured = ""
    if (
        has_web
        or mc.ncr_tilting_to_overspeed_ratio is not None
        or mc.shrink_fit_combined_sf is not None
        or mc.hub_end_belling_growth_m is not None
    ):
        web_criterion = f", hub_web(N_cr_tilt>=1.3x, fit_SF>={tor_sf_req:.2f}, belling)"
        tilt_s = (
            f"{mc.ncr_tilting_to_overspeed_ratio:.2f}x"
            if mc.ncr_tilting_to_overspeed_ratio is not None
            else ("PENDING" if has_web else "N/A")
        )
        fit_s = (
            f"{mc.shrink_fit_combined_sf:.2f}"
            if mc.shrink_fit_combined_sf is not None
            else ("PENDING" if has_web else "N/A")
        )
        bell_s = (
            f"{mc.hub_end_belling_growth_m*1e3:.3f}mm"
            if mc.hub_end_belling_growth_m is not None
            else ("PENDING" if has_web else "N/A")
        )
        web_measured = f", N_cr_tilt={tilt_s}, fit_SF={fit_s}, belling={bell_s}"
    items.append(
        Gate7SignoffItem(
            gate_item="Mechanical Containment, Shaft & Rotordynamics",
            criterion=f"p_contact > 0 / delam & adh_SF >= 1.5 (required) / bridge >= 1.2, N_cr1 >= 1.3x, L10h {l10h_req_str}, gap < 35%, NVH >= 15%{tor_criterion}{web_criterion}",
            measured=(
                f"N_cr1={mc.ncr1_to_overspeed_ratio:.2f}x, shaft_SF={mc.shaft_torsion_sf_sc_peak:.2f}, "
                f"adh_SF={adh_sf_str}, L10h={mc.bearing_l10h_hours:.0f}h, "
                f"gap_clos={mc.dynamic_airgap_closure_pct:.1f}%, NVH_margin={mc.nvh_min_modal_margin_pct:.1f}%{tor_measured}{web_measured}"
            ),
            status=mech_status,
        )
    )

    if pkg.cad_manifest is not None:
        clash_val = pkg.cad_manifest.assembly_interference_passed
        parity_val = pkg.em_summary.cad_vs_fea_parity_passed
        mag_ang_val = pkg.em_summary.cad_vs_fea_magnet_angles_verified
        cad_hard_fail = (
            (not pkg.cad_manifest.step_roundtrip_passed)
            or (not pkg.cad_manifest.dxf_check_passed)
            or (clash_val is False)
            or (parity_val is False)
            or (mag_ang_val is False)
        )
        cad_pending = (clash_val is None) or (parity_val is None) or (mag_ang_val is None)
        cad_status: Literal["PASS", "FAIL", "PENDING"] = (
            "FAIL" if cad_hard_fail else ("PENDING" if cad_pending else "PASS")
        )
        cad_measured = (
            f"STEP={pkg.cad_manifest.step_roundtrip_passed}, DXF={pkg.cad_manifest.dxf_check_passed}"
        )
        if clash_val is None:
            cad_measured += ", Clashes=PENDING"
        else:
            total_cm3 = sum(
                float(p.get("overlap_volume_cm3", float(p.get("overlap_volume_m3", 0.0)) * 1e6))
                for p in pkg.cad_manifest.interference_pairs
            )
            cad_measured += (
                f", Clashes={len(pkg.cad_manifest.interference_pairs)}"
                + (f" ({total_cm3:.2f} cm^3)" if clash_val is False else "")
            )
        if parity_val is False:
            cad_measured += ", CAD-vs-FEA mismatch"
        elif parity_val is True:
            cad_measured += ", CAD-vs-FEA=PASS"
        else:
            cad_measured += ", CAD-vs-FEA=PENDING"
        if mag_ang_val is False:
            cad_measured += ", MagAngles=FAIL"
        elif mag_ang_val is True:
            cad_measured += ", MagAngles=PASS"
        else:
            cad_measured += ", MagAngles=PENDING"
        items.append(
            Gate7SignoffItem(
                gate_item="CAD Deliverables (STEP AP214 & 2D DXF)",
                criterion="Round-trip OCC STEP, DXF, zero assembly clashes & CAD-vs-FEA geometry+magnet-angle parity pass",
                measured=cad_measured,
                status=cad_status,
            )
        )
    else:
        items.append(
            Gate7SignoffItem(
                gate_item="CAD Deliverables (STEP AP214 & 2D DXF)",
                criterion="Round-trip OCC STEP & DXF verification pass",
                measured="CAD export skipped",
                status="PENDING",
            )
        )

    items.append(
        Gate7SignoffItem(
            gate_item="Upstream Library Provenance",
            criterion="library_lock.json SHA recorded",
            measured=pkg.doc_control.library_lock_sha or "Not provided",
            status="PASS" if pkg.doc_control.library_lock_sha else "PENDING",
        )
    )
    return items


def collect_report_assumptions(*groups: Sequence[AssumedProperty]) -> list[AssumedProperty]:
    """Deduplicate and merge AssumedProperty records from LPTN, windage, shaft, and BOM into one list."""
    seen: set[tuple[str, float, str]] = set()
    merged: list[AssumedProperty] = []
    for grp in groups:
        for item in grp:
            key = (item.name, float(item.value), item.reason)
            if key not in seen:
                seen.add(key)
                merged.append(item)
    return merged


def _build_rec_context(pkg: DesignDeliverablePackage) -> RecommendationContext:
    ms = pkg.bom_and_mass.summary if pkg.bom_and_mass is not None else None
    sleeve_sf: Optional[float] = None
    if pkg.mechanical_summary.sleeve_min_hoop_sf is not None or pkg.mechanical_summary.sleeve_min_radial_delam_sf is not None:
        vals = [
            v
            for v in (
                pkg.mechanical_summary.sleeve_min_hoop_sf,
                pkg.mechanical_summary.sleeve_min_radial_delam_sf,
            )
            if v is not None and math.isfinite(v)
        ]
        sleeve_sf = min(vals) if vals else None

    return RecommendationContext(
        rotor_type=pkg.geometry.rotor_type,
        flux_direction=pkg.geometry.flux_direction,
        v_dc_bus_max_v=pkg.requirements.electrical_operating_limits.v_dc_bus_max_v,
        core_loss_build_factor=pkg.requirements.stator_steel.core_loss_build_factor,
        worst_hk_margin_pct=min((f.hk_margin_pct for f in pkg.fault_cases), default=-100.0),
        any_fault_failed=(not pkg.fault_cases) or any(not f.passed for f in pkg.fault_cases),
        max_irreversible_flux_drop_pct=max(
            (f.irreversible_flux_drop_pct for f in pkg.fault_cases if f.irreversible_flux_drop_pct is not None),
            default=0.0,
        ),
        worst_sc_mech_sf=min(
            (f.sc_mech_sf for f in pkg.fault_cases if f.sc_mech_sf is not None),
            default=0.0,
        ),
        winding_cont_margin_k=pkg.thermal_summary.winding_cont_margin_k,
        winding_pulse_margin_k=pkg.thermal_summary.winding_pulse_margin_k,
        magnet_margin_k=pkg.thermal_summary.magnet_margin_k,
        sleeve_or_bearing_margin_k=pkg.thermal_summary.sleeve_or_bearing_margin_k,
        fea_to_lptn_closed=bool(pkg.thermal_summary.fea_to_lptn_closed),
        cold_soak_delta_p_pa=pkg.thermal_summary.coolant_delta_p_cold_soak_pa,
        sleeve_min_contact_pressure_mpa=pkg.mechanical_summary.sleeve_min_contact_pressure_mpa,
        sleeve_min_sf=sleeve_sf,
        sleeve_sf_req=pkg.requirements.rotor_sleeve.safety_factor_min if pkg.requirements.rotor_sleeve else None,
        ipm_bridge_goodman_sf=pkg.mechanical_summary.ipm_bridge_goodman_sf,
        ncr1_to_overspeed_ratio=pkg.mechanical_summary.ncr1_to_overspeed_ratio,
        airgap_closure_pct=pkg.mechanical_summary.dynamic_airgap_closure_pct,
        nvh_min_modal_margin_pct=pkg.mechanical_summary.nvh_min_modal_margin_pct,
        svpwm_headroom_pct=pkg.inverter_summary.svpwm_headroom_pct,
        pwm_to_fund_ratio_at_nmax=pkg.inverter_summary.pwm_to_fund_ratio_at_nmax,
        pdiv_margin_pct=pkg.inverter_summary.pdiv_margin_pct,
        top_layer_k_ac=pkg.em_summary.top_layer_k_ac_max,
        cold_ucg_e_ll_pk_v=pkg.inverter_summary.cold_ucg_e_ll_pk_v,
        passes_active_mass_nom=ms.passes_active_mass_nom if ms else True,
        passes_active_mass_worst_case=ms.passes_active_mass_worst_case if ms else True,
        active_mass_margin_nom_kg=ms.active_mass_margin_nom_kg if ms else 0.0,
        active_mass_margin_worst_max_kg=ms.active_mass_margin_worst_max_kg if ms else 0.0,
        mass_declaration_band_pct=ms.mass_declaration_band_pct if ms else 0.0,
        overhead_estimate_fraction_of_dry=ms.overhead_estimate_fraction_of_dry if ms else 0.0,
        stator_tooth_flux_density_t=pkg.em_summary.stator_tooth_flux_density_t,
        stator_yoke_flux_density_t=pkg.em_summary.stator_yoke_flux_density_t,
        stator_b_saturation_knee_t=pkg.requirements.stator_steel.b_saturation_knee_t,
        has_hub_web=pkg.geometry.has_hub_web,
        ncr_tilting_to_overspeed_ratio=pkg.mechanical_summary.ncr_tilting_to_overspeed_ratio,
        shrink_fit_combined_sf=pkg.mechanical_summary.shrink_fit_combined_sf,
        low_speed_two_plane_balance_valid=pkg.mechanical_summary.low_speed_two_plane_balance_valid,
    )


def _fmt_opt(val: float | None, fmt: str = ".2f", suffix: str = "") -> str:
    if val is None:
        return "N/A"
    return f"{val:{fmt}}{suffix}"


def _fmt_radial_sf(mc: MechanicalNvhSummary) -> str:
    if mc.sleeve_radial_stress_compressive:
        return "N/A (compressive)"
    sf = mc.sleeve_min_radial_delam_sf
    if sf is not None and math.isinf(sf) and sf > 0.0:
        return "N/A (compressive)"
    return _fmt_opt(sf)


def render_design_report_markdown(pkg: DesignDeliverablePackage) -> str:
    """Render the rich 12-section consolidated Engineering Design Report in Markdown."""
    req = pkg.requirements
    env = req.regulatory_envelope
    elec = req.electrical_operating_limits
    duty = req.duty_cycle_and_objectives
    geom = pkg.geometry
    em = pkg.em_summary
    inv = pkg.inverter_summary
    th = pkg.thermal_summary
    mc = pkg.mechanical_summary
    dfm = pkg.dfm_summary
    dc = pkg.doc_control

    gate7 = pkg.gate7_checklist or evaluate_gate_7_readiness(pkg)
    recs = pkg.recommendations or generate_engineering_recommendations(_build_rec_context(pkg))
    overall_gate = (
        "READY_FOR_FREEZE"
        if all(g.status in ("PASS", "WAIVER_ACCEPTED") for g in gate7)
        else "HOLD_OPEN_ISSUES"
    )

    lines: list[str] = []
    lines.append(f"# Consolidated Electric Machine Design Report — {req.project_metadata.project_name}")
    lines.append("")
    lines.append("## 1. Document Control, Provenance & Executive KPI Scorecard")
    lines.append("")
    lines.append("| Field | Value |")
    lines.append("| :--- | :--- |")
    lines.append(f"| **Report ID / Revision** | `{dc.report_id}` / `{dc.revision}` |")
    lines.append(f"| **Date (UTC)** | `{dc.date_utc}` |")
    lines.append(f"| **Author / Reviewer** | {dc.author} / {dc.reviewer} |")
    lines.append(f"| **Design Status / Gate 7** | `{dc.design_status}` / **{overall_gate}** |")
    lines.append(f"| **Schema & Upstream Lock** | `v{req.project_metadata.schema_version}` / `{dc.library_lock_sha or 'UNPINNED'}` |")
    lines.append(f"| **Topology** | `{geom.flux_direction}` / `{geom.rotor_type}` / `{req.machine_topology.winding_type}` (`{elec.num_phases}`-ph, `2p={2*geom.pole_pairs}`, `Qs={geom.num_slots}`) |")
    lines.append("")

    # Executive KPI Scorecard
    ms = pkg.bom_and_mass.summary if pkg.bom_and_mass is not None else None
    lines.append("### Executive KPI Scorecard")
    lines.append("")
    lines.append("| KPI | Target / Limit | Achieved (Nominal) | Range / Margin |")
    lines.append("| :--- | :--- | :--- | :--- |")
    lines.append(
        f"| **Peak / Continuous Power** | {elec.peak_active_power_w/1e3:.1f} kW / {duty.continuous_active_power_w/1e3:.1f} kW | "
        f"{em.peak_torque_nm:.1f} Nm @ {env.base_speed_rpm:.0f} RPM | Pulse {duty.peak_pulse_duration_s:.1f} s, Regen {duty.peak_regen_power_w/1e3:.1f} kW |"
    )
    lines.append(
        f"| **Speed Envelope** | Base {env.base_speed_rpm:.0f} / Max {env.max_operating_speed_rpm:.0f} RPM | "
        f"Overspeed {env.max_operating_speed_rpm * env.overspeed_factor:.0f} RPM ({env.overspeed_factor:.2f}x) | "
        f"CPSR {env.max_operating_speed_rpm / env.base_speed_rpm:.2f}:1 |"
    )
    lines.append(
        f"| **Mission / Peak Efficiency** | Weighted Duty Cycle | **{em.mission_weighted_efficiency_pct:.2f}%** | Peak **{em.peak_efficiency_pct:.2f}%** |"
    )
    if ms is not None:
        lines.append(
            f"| **Active + Insulation Mass** | <= {ms.regulatory_active_mass_limit_kg:.2f} kg | "
            f"**{ms.active_plus_insulation_rss_kg.nom_kg:.3f} kg** | "
            f"[{ms.active_plus_insulation_rss_kg.min_kg:.3f}, {ms.active_plus_insulation_rss_kg.max_kg:.3f}] kg (RSS), WC max {ms.active_plus_insulation_worst_case_kg.max_kg:.3f} kg |"
        )
        lines.append(
            f"| **Dry / Wet Assembly Mass** | Vehicle `M_eff` | **{ms.dry_assembly_rss_kg.nom_kg:.3f} kg** dry / {ms.wet_assembly_rss_kg.nom_kg:.3f} kg wet | "
            f"`M_eff` = {ms.vehicle_effective_mass_kg.nom_kg:.3f} kg (±{ms.mass_declaration_band_pct:.2f}%) |"
        )
        lines.append(
            f"| **Specific Power & Torque Density** | Active / Dry | **{ms.specific_power_peak_kw_kg_active:.2f} kW/kg** (act.) / {ms.specific_power_peak_kw_kg_dry:.2f} kW/kg (dry) | "
            f"**{ms.torque_density_peak_nm_l_active:.1f} Nm/L** (act.) / {ms.torque_density_peak_nm_l_package:.1f} Nm/L (pkg) |"
        )
    lines.append("")

    # Section 2: Key Design Requirements & Regulatory Compliance
    lines.append("## 2. Key Design Requirements & Regulatory Compliance Matrix")
    lines.append("")
    lines.append(
        f"- **DC-Link Window:** `V_dc_min={elec.v_dc_bus_min_v:.1f} V` | `V_dc_nom={elec.v_dc_bus_nominal_v:.1f} V` | "
        f"`V_dc_max={elec.v_dc_bus_max_v:.1f} V` | `m_i_max={elec.inverter_modulation_index_max:.3f}` | `f_sw={elec.f_switching_pwm_hz/1e3:.1f} kHz`"
    )
    lines.append(
        f"- **Envelope Limits:** `OD_max={env.max_outer_diameter_m*1e3:.1f} mm` | `L_max={env.max_axial_length_m*1e3:.1f} mm` | "
        f"`Housing wall={env.stator_housing_radial_thickness_m*1e3:.1f} mm` | `T_amb_min={env.t_ambient_min_c:.1f} C` | `Min lam={env.min_steel_lamination_thickness_m*1e3:.3f} mm`"
    )
    lines.append("")
    comp_counts = summarize_compliance_statuses(pkg.compliance_matrix)
    comp_summary_str = (
        _format_compliance_status_counts(comp_counts)
        if pkg.compliance_matrix
        else "No compliance rows supplied (PENDING)"
    )
    lines.append(f"- **Compliance Status Summary:** {comp_summary_str}")
    lines.append("")
    lines.append("| ID | Parameter | Required Limit | Achieved Value | Status | Citation |")
    lines.append("| :--- | :--- | :--- | :--- | :---: | :--- |")
    for row in pkg.compliance_matrix:
        lines.append(
            f"| `{row.constraint_id}` | {row.parameter} | {row.required_limit} | {row.achieved_value} | **{row.status}** | {row.citation} |"
        )
    if not pkg.compliance_matrix:
        lines.append("| `N/A` | No compliance rows populated | - | - | PENDING | - |")
    lines.append("")
    accepted_rows = [r for r in pkg.compliance_matrix if r.status == "WAIVER_ACCEPTED" and r.waiver is not None]
    if accepted_rows:
        lines.append("### Accepted Engineering-Assumption Waivers")
        lines.append("")
        lines.append("| Constraint ID | Approver | Date | Rationale |")
        lines.append("| :--- | :--- | :---: | :--- |")
        for ar in accepted_rows:
            assert ar.waiver is not None
            lines.append(f"| `{ar.constraint_id}` | {ar.waiver.approver} | `{ar.waiver.date}` | {ar.waiver.rationale} |")
        lines.append("")

    # Section 3: Final Frozen Geometry & CAD Deliverables
    lines.append("## 3. Final Frozen Geometry & CAD Deliverables Manifest (`STEP` & `DXF`)")
    lines.append("")
    lines.append("| Geometric Parameter | Value (mm) | SI Value (m / ratio) | Tolerance |")
    lines.append("| :--- | ---: | ---: | :--- |")
    lines.append(f"| Housing Outer Diameter | {geom.housing_outer_diameter_m*1e3:.3f} | {geom.housing_outer_diameter_m:.6f} m | Envelope |")
    lines.append(f"| Stator Outer Diameter | {geom.stator_outer_diameter_m*1e3:.3f} | {geom.stator_outer_diameter_m:.6f} m | ±{geom.tolerances.stator_od_tol_m*1e3:.3f} mm |")
    lines.append(f"| Stator Inner Diameter | {geom.stator_inner_diameter_m*1e3:.3f} | {geom.stator_inner_diameter_m:.6f} m | ±{geom.tolerances.stator_id_tol_m*1e3:.3f} mm |")
    lines.append(f"| Rotor Outer / Inner Diameter | {geom.rotor_outer_diameter_m*1e3:.3f} / {geom.rotor_inner_diameter_m*1e3:.3f} | {geom.rotor_outer_diameter_m:.6f} / {geom.rotor_inner_diameter_m:.6f} m | ±{geom.tolerances.rotor_od_tol_m*1e3:.3f} mm |")
    lines.append(f"| Shaft OD / ID / Total Length | {geom.shaft_outer_diameter_m*1e3:.2f} / {geom.shaft_inner_diameter_m*1e3:.2f} / {geom.resolved_total_shaft_length_m*1e3:.1f} | {geom.shaft_outer_diameter_m:.5f} / {geom.shaft_inner_diameter_m:.5f} m | ISO k5/h6 |")
    lines.append(f"| Mechanical Air Gap / Bore Sleeve / Net Clearance | {geom.airgap_mechanical_m*1e3:.3f} / {geom.stator_bore_sleeve_thickness_m*1e3:.3f} / {geom.net_mechanical_airgap_m*1e3:.3f} | {geom.net_mechanical_airgap_m:.6f} m net (floor >= {env.mechanical_airgap_min_m*1e3:.3f} mm) | ±{geom.tolerances.airgap_eccentricity_pct:.1f}% ecc. |")
    lines.append(f"| Active Stack Length / `k_st` | {geom.active_stack_length_m*1e3:.2f} | {geom.active_stack_length_m:.5f} m / {geom.stacking_factor_kst:.3f} | ±{geom.tolerances.stack_length_tol_m*1e3:.2f} mm |")
    lines.append(f"| End-Winding Overhang (DE / NDE) | {geom.end_winding_overhang_de_m*1e3:.2f} / {geom.end_winding_overhang_nde_m*1e3:.2f} | {geom.end_winding_overhang_de_m:.5f} m | Envelope |")
    lines.append(f"| Slot Depth / Tooth Width / Opening | {geom.slot_depth_m*1e3:.2f} / {geom.tooth_width_m*1e3:.2f} / {geom.slot_opening_m*1e3:.2f} | {geom.slot_depth_m:.5f} m | Wire-EDM/Stamp |")
    lines.append(f"| Magnet Thickness / Pole Arc / Sleeve | {geom.magnet_thickness_m*1e3:.2f} / {geom.magnet_pole_arc_ratio:.3f} / {geom.sleeve_thickness_m*1e3:.2f} | {geom.magnet_thickness_m:.5f} m | ±{geom.tolerances.magnet_thickness_tol_m*1e3:.3f} mm |")
    lines.append("")

    if pkg.cad_manifest is not None:
        cm = pkg.cad_manifest
        clash_frag = (
            f"Assembly Interferences = `{'PASS' if cm.assembly_interference_passed else 'FAIL'}` "
            f"({len(cm.interference_pairs)} pair(s)) | "
            if cm.assembly_interference_passed is not None
            else ""
        )
        lines.append(
            f"**CAD Verification:** STEP Round-Trip = `{'PASS' if cm.step_roundtrip_passed else 'FAIL'}` | "
            f"DXF Verification = `{'PASS' if cm.dxf_check_passed else 'FAIL'}` | "
            f"{clash_frag}"
            f"Magnet Axial Segments = `{cm.true_magnet_axial_segments}` (exported in STEP: `{cm.exported_magnet_axial_segments}`)"
        )
        lines.append("")
        lines.append("| File | Format | Units | Solids / Entities | Volume (cm^3) | Bounding Box (mm) | SHA-256 (12 chars) |")
        lines.append("| :--- | :--- | :---: | :---: | ---: | :--- | :--- |")
        for r in [*cm.step_files, *cm.dxf_files]:
            vol_cm3 = f"{r['volume_m3']*1e6:.2f}" if r.get("volume_m3") is not None else "-"
            bmin = r["bbox_min_mm"]
            bmax = r["bbox_max_mm"]
            bb_str = f"[{bmin[0]:.1f}..{bmax[0]:.1f}, {bmin[1]:.1f}..{bmax[1]:.1f}, {bmin[2]:.1f}..{bmax[2]:.1f}]"
            cnt_str = f"{r['solid_count']} / {r['entity_count']}"
            lines.append(
                f"| `{r['relative_path']}` | `{r['format']}` | {r['units']} | {cnt_str} | {vol_cm3} | `{bb_str}` | `{r['sha256'][:12]}` |"
            )
        lines.append("")

    # Section 4: Electromagnetic Performance
    lines.append("## 4. Electromagnetic Performance, Winding & Loss Breakdown")
    lines.append("")
    lines.append("| Parameter | Value | Parameter | Value |")
    lines.append("| :--- | :--- | :--- | :--- |")
    lines.append(f"| Winding Factor `k_w1` / Turns/ph | `{em.winding_factor_kw1:.4f}` / `{em.turns_per_phase_series}` (`a={em.parallel_paths}`) | Net Copper Fill `k_cu` | `{em.net_copper_fill_kcu:.3f}` |")
    lines.append(f"| `J_cu` (Cont / Peak) | `{em.current_density_cont_a_mm2:.2f}` / `{em.current_density_peak_a_mm2:.2f}` A/mm^2 | Linear Loading `A_lin` / `A*J` | `{em.linear_loading_a_m/1e3:.1f} kA/m` / `{em.a_j_product_a2_m3:.2e} A^2/m^3` |")
    lines.append(f"| `B_gap,1` / `B_tooth` / `B_yoke` | `{em.airgap_flux_density_fundamental_t:.3f}` / `{em.stator_tooth_flux_density_t:.3f}` / `{em.stator_yoke_flux_density_t:.3f}` T | Torque Ripple (pk-pk) | `{em.torque_ripple_pk_pk_pct:.2f}%` |")
    if (
        em.flux_density_source is not None
        or em.flux_density_operating_point is not None
        or em.flux_density_torque_nm is not None
    ):
        src_s = em.flux_density_source or "unsourced"
        op_s = em.flux_density_operating_point or "unspecified"
        t_s = f"{em.flux_density_torque_nm:.1f} Nm" if em.flux_density_torque_nm is not None else "N/A"
        i_s = f"{em.flux_density_current_arms:.1f} Arms" if em.flux_density_current_arms is not None else "N/A"
        n_s = f"{em.flux_density_speed_rpm:.0f} rpm" if em.flux_density_speed_rpm is not None else "N/A"
        tm_s = f"{em.flux_density_magnet_temp_c:.0f} C" if em.flux_density_magnet_temp_c is not None else "N/A"
        lines.append(
            f"| Flux-Density Source / Op Point | `{src_s}` / `{op_s}` | Operating Conditions | `{t_s}`, `{i_s}`, `{n_s}`, `T_mag={tm_s}` |"
        )
    else:
        lines.append("| Flux-Density Source / Op Point | `unsourced (PENDING)` | Operating Conditions | Missing provenance fields |")
    lines.append(f"| `psi_d` (no-load) / `L_d` / `L_q` | `{em.psi_d_no_load_wb*1e3:.2f} mWb` / `{em.ld_saturated_h*1e6:.1f} uH` / `{em.lq_saturated_h*1e6:.1f} uH` | End-Turn `R_ew` / `L_ew` | `{em.r_ew_20c_ohm*1e3:.3f} mOhm` / `{em.l_ew_h*1e6:.2f} uH` |")
    lines.append(f"| Rated Losses (`Cu` / `Fe` / `Mag` / `Slv` / `Wind`) | `{em.copper_loss_rated_w:.0f}` / `{em.iron_loss_rated_w:.0f}` / `{em.magnet_eddy_loss_rated_w:.0f}` / `{em.sleeve_eddy_loss_rated_w:.0f}` / `{em.windage_and_bearing_loss_rated_w:.0f}` W | Top-Layer `k_AC` | `{em.top_layer_k_ac_max:.3f}` |")
    conv_label = "PASS" if em.mesh_convergence_passed is True else ("FAIL" if em.mesh_convergence_passed is False else "PENDING")
    lines.append(f"| Arkkio vs. Park Error | `{em.arkkio_vs_park_error_pct:.3f}%` | Gate 6 Mesh Independence | `{conv_label}` |")
    if em.core_loss_fit_max_rel_err_pct is not None:
        lines.append(f"| Core-Loss Bertotti Fit Max Rel. Error | `{em.core_loss_fit_max_rel_err_pct:.2f}%` (limit `<= {BERTOTTI_MAX_REL_ERR_THRESHOLD_PCT:.1f}%`) | Fit Range / Notes | `{em.core_loss_fit_range_note or 'Operating band'}` |")
    lines.append("")

    # Section 5: Inverter Co-Design & Insulation
    lines.append("## 5. Inverter Co-Design, Insulation PDIV & Controls Handoff")
    lines.append("")
    lines.append("| Interface Parameter | Value | Limit / Notes |")
    lines.append("| :--- | :--- | :--- |")
    lines.append(f"| SVPWM Voltage at Base Speed | `{inv.svpwm_v_ll_pk_req_at_base_v:.1f} V_ll,pk` vs `{inv.svpwm_v_ll_pk_avail_at_vmin_v:.1f} V` | Headroom `{inv.svpwm_headroom_pct:+.2f}%` at `V_dc_min` |")
    lines.append(f"| Rated Power Factor / PWM Ratio | `cos(phi)={inv.power_factor_rated:.3f}` / `f_sw/f_e_max={inv.pwm_to_fund_ratio_at_nmax:.1f}` | Min ratio `{elec.min_pwm_to_fund_ratio:.1f}` |")
    lines.append(f"| ASC Characteristic Current `I_ch` | `{inv.asc_characteristic_current_a_pk:.1f} A_pk` | Safe state: `{elec.ucg_safe_state}` |")
    lines.append(f"| UCG Open-Circuit `E_ll,pk` (Cold / Hot) | `{inv.cold_ucg_e_ll_pk_v:.1f} V` / `{inv.hot_ucg_e_ll_pk_v:.1f} V` | `V_dc_max={elec.v_dc_bus_max_v:.1f} V` |")
    lines.append(f"| IEC 60034-18-41 PDIV Surge | `{inv.pdiv_required_surge_v_pk:.0f} V_pk` req vs `{elec.pdiv_min_v_pk:.0f} V_pk` | Margin `{inv.pdiv_margin_pct:+.1f}%` |")
    lines.append(f"| Adiabatic Pulse `Delta T_cu` / MCU Eff. | `{inv.adiabatic_pulse_delta_t_k:.1f} K` / `{_fmt_opt(inv.inverter_efficiency_weighted_pct, '.2f', '%')}` | EDM Mitigation: `{'YES' if inv.requires_edm_mitigation else 'NO'}` |")
    if inv.power_factor_waiver is not None:
        w = inv.power_factor_waiver
        lines.append(f"| Power Factor Waiver (`WAIVER_ACCEPTED`) | `{w.approver}` (`{w.date}`) | {w.rationale} |")
    if inv.asc_current_waiver is not None:
        w = inv.asc_current_waiver
        lines.append(f"| ASC Current Waiver (`WAIVER_ACCEPTED`) | `{w.approver}` (`{w.date}`) | {w.rationale} |")
    lines.append("")

    # Section 6: Worst-Case Fault & Demagnetization Matrix
    lines.append("## 6. Worst-Case Fault & Demagnetization Audit")
    lines.append("")
    lines.append("| Case ID | Source | `T_rot` (C) | `I_pk` (A) | `T_sc,pk` (Nm) | `min B_par` (T) | `H_k` Margin (%) | `Irrev. Drop` (%) | `SC Mech SF` | Status |")
    lines.append("| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: |")
    for fc in pkg.fault_cases:
        sf_cell = f"{fc.sc_mech_sf:.2f}" if fc.sc_mech_sf is not None else "PENDING"
        drop_cell = f"{fc.irreversible_flux_drop_pct:.3f}%" if fc.irreversible_flux_drop_pct is not None else "N/A"
        st_cell = "FAIL" if not fc.passed else ("PASS (recoil)" if fc.hk_margin_pct <= 0.0 else "PASS")
        lines.append(
            f"| `{fc.case_id}` | `{fc.current_source}` | {fc.rotor_temp_c:.1f} | {fc.peak_phase_current_a_pk:.1f} | "
            f"{fc.peak_fault_torque_nm:.1f} | {fc.min_b_parallel_t:.3f} | {fc.hk_margin_pct:+.2f}% | {drop_cell} | {sf_cell} | **{st_cell}** |"
        )
    lines.append("")

    # Section 7: Thermal Analysis
    lines.append("## 7. Coupled Thermal LPTN & Hydraulics Summary")
    lines.append("")
    lines.append("| Thermal Metric | Steady Continuous | Transient Peak Pulse | Limit / Margin |")
    lines.append("| :--- | ---: | ---: | :--- |")
    lines.append(f"| Winding Hotspot | {th.steady_winding_hotspot_c:.1f} C | {th.peak_pulse_winding_hotspot_c:.1f} C | Limit {req.winding_and_cooling.max_winding_hotspot_c:.1f} C (Cont `{th.winding_cont_margin_k:+.1f} K`, Pulse `{th.winding_pulse_margin_k:+.1f} K`) |")
    lines.append(f"| Rotor Magnet Hotspot | {th.steady_magnet_temp_c:.1f} C | {th.peak_pulse_magnet_temp_c:.1f} C | Limit {req.permanent_magnet.t_magnet_max_c:.1f} C (Margin `{th.magnet_margin_k:+.1f} K`) |")
    lines.append(f"| Sleeve / Bearing Temp | {_fmt_opt(th.steady_sleeve_or_core_temp_c, '.1f', ' C')} | Bearing {_fmt_opt(th.steady_bearing_temp_c, '.1f', ' C')} | Margin `{_fmt_opt(th.sleeve_or_bearing_margin_k, '+.1f', ' K')}` |")
    lptn_closed_label = "YES" if th.fea_to_lptn_closed is True else ("NO" if th.fea_to_lptn_closed is False else "PENDING")
    lines.append(f"| Stall / Post-Peak Soak-Back | Stall {_fmt_opt(th.stall_winding_hotspot_c, '.1f', ' C')} | Soak-back {_fmt_opt(th.soak_back_magnet_temp_c, '.1f', ' C')} | FEA-to-LPTN Closed: `{lptn_closed_label}` |")
    lines.append(f"| Coolant Outlet / `Delta P` | {th.coolant_outlet_temp_c:.1f} C | {th.coolant_delta_p_nom_pa/1e3:.1f} kPa (Cold {_fmt_opt(th.coolant_delta_p_cold_soak_pa/1e3 if th.coolant_delta_p_cold_soak_pa else None, '.1f', ' kPa')}) | Inlet {req.winding_and_cooling.coolant_inlet_temp_c:.1f} C |")
    lines.append("")

    # Section 8: Mechanical Integrity & NVH
    lines.append("## 8. Mechanical Integrity, Rotordynamics & NVH Summary")
    lines.append("")
    lines.append("| Mechanical / NVH Metric | Achieved | Requirement / Notes |")
    lines.append("| :--- | :--- | :--- |")
    if mc.sleeve_min_contact_pressure_mpa is not None:
        lines.append(
            f"| Sleeve 4-Corner Contact Pressure | `{mc.sleeve_min_contact_pressure_mpa:.2f} MPa` ({mc.sleeve_governing_corner or 'governing'}), hub-mag `{_fmt_opt(mc.p_hub_magnet_min_mpa, '.2f', ' MPa')}` | "
            f"Hoop SF `{_fmt_opt(mc.sleeve_min_hoop_sf)}` *(uniform model, excludes end-web effect)* / Radial SF `{_fmt_radial_sf(mc)}` |"
        )
    if mc.ipm_bridge_goodman_sf is not None:
        lines.append(f"| IPM Bridge / Ring Goodman SF | `{mc.ipm_bridge_goodman_sf:.2f}` | Min `>= 1.2` |")
    lines.append(f"| Shaft Torsion SF (Cold `T_sc,pk`) / Adhesive SF | `{mc.shaft_torsion_sf_sc_peak:.2f}` / `{_fmt_opt(mc.adhesive_shear_sf_sc_peak)}` | Survives worst-case fault torque |")
    lines.append(f"| 1st Bending Critical Speed `N_cr1` | `{mc.ncr1_rpm:.0f} RPM` (`{mc.ncr1_to_overspeed_ratio:.2f}x` overspeed) | Target `>= 1.30x` |")
    lines.append(f"| Bearing `L10h` / Dynamic Airgap Closure | `{mc.bearing_l10h_hours:.0f} h` / `{mc.dynamic_airgap_closure_pct:.1f}%` | Mechanical gap `{geom.airgap_mechanical_m*1e3:.3f} mm`, net clearance `{geom.net_mechanical_airgap_m*1e3:.3f} mm` (floor `{env.mechanical_airgap_min_m*1e3:.3f} mm`) |")
    lines.append(f"| Dominant NVH Radial Mode & Modal Margin | Mode `r={mc.dominant_nvh_radial_mode_r}` @ `{mc.dominant_nvh_freq_hz:.0f} Hz` | Modal separation `{mc.nvh_min_modal_margin_pct:.1f}%` |")
    crossings_str = (
        ", ".join(f"`{k}*fe` @ `{rpm:.0f} RPM`" for k, rpm in sorted(mc.torsional_crossings_rpm.items()))
        if mc.torsional_crossings_rpm
        else "N/A"
    )
    sc_sf_min = req.rotor_core_and_shaft.sc_mech_safety_factor_min
    tor_status = _torsional_transient_status(mc, env, sc_sf_min)
    tor_sf_req = sc_sf_min if sc_sf_min is not None else _DEFAULT_SHAFT_SC_SF_MIN
    peak_shear_str = (
        f"{mc.transient_torsional_peak_shear_pa / 1e6:.1f} MPa"
        if mc.transient_torsional_peak_shear_pa is not None
        else "N/A"
    )
    tor_sf_str = f"{mc.transient_torsional_sf:.2f}" if mc.transient_torsional_sf is not None else "N/A"
    if tor_status == "PASS":
        tor_ver_str = f"PASS (SF {tor_sf_str} >= {tor_sf_req:.2f})"
    elif tor_status == "FAIL":
        tor_ver_str = f"FAIL (SF {tor_sf_str} vs >= {tor_sf_req:.2f})"
    elif tor_status == "PENDING":
        tor_ver_str = f"PENDING (Stage 6 transient torsional SF >= {tor_sf_req:.2f} required)"
    else:
        tor_ver_str = "N/A (no crossings <= N_overspeed)"
    lines.append(
        f"| Torsional Campbell Crossings & Stage 6 Transient Check | {crossings_str} | "
        f"Peak shear `{peak_shear_str}`, SF `{tor_sf_str}` - `{tor_ver_str}` |"
    )
    if (
        geom.has_hub_web
        or mc.ncr_tilting_to_overspeed_ratio is not None
        or mc.hub_end_belling_growth_m is not None
        or mc.shrink_fit_combined_sf is not None
        or mc.low_speed_two_plane_balance_valid is not None
    ):
        tilt_rpm_s = f"{mc.ncr_tilting_rpm:.0f} RPM" if mc.ncr_tilting_rpm is not None else "N/A"
        tilt_rat_s = f"{mc.ncr_tilting_to_overspeed_ratio:.2f}x" if mc.ncr_tilting_to_overspeed_ratio is not None else "PENDING"
        bell_s = f"{mc.hub_end_belling_growth_m*1e3:.3f} mm" if mc.hub_end_belling_growth_m is not None else "PENDING"
        fit_s = f"{mc.shrink_fit_combined_sf:.2f}" if mc.shrink_fit_combined_sf is not None else "PENDING"
        bal_s = (
            "YES" if mc.low_speed_two_plane_balance_valid is True
            else ("NO (high-speed trim req)" if mc.low_speed_two_plane_balance_valid is False else "N/A")
        )
        lines.append(
            f"| Hub-Web Tilting Mode, Belling & Combined Shrink-Fit | "
            f"`N_cr,tilt` {tilt_rpm_s} (`{tilt_rat_s}`), Belling `{bell_s}` *(rotor end minus web center)* | "
            f"Combined Fit SF `{fit_s}`, Low-Speed 2-Plane Bal `{bal_s}` |"
        )
    lines.append("")

    # Section 9: DFM & Pareto
    lines.append("## 9. DFM Tolerance Stack-Up & Pareto Optimization")
    lines.append("")
    lines.append(f"- **`Br_min` Torque Drop:** `{dfm.br_min_torque_drop_pct:.2f}%` | **Magnet `±2 deg` Torque Variance:** `{dfm.magnet_angle_2deg_torque_var_pct:.2f}%`")
    lines.append(f"- **10% Eccentricity UMP Radial Force:** `{dfm.eccentricity_10pct_ump_n:.1f} N` | **Parallel-Path EMF Unbalance:** `{dfm.parallel_path_emf_unbalance_pct:.2f}%`")
    lines.append(f"- **Upper Build-Factor Efficiency Drop:** `{dfm.upper_build_factor_efficiency_drop_pct:.2f}%` | **Pareto Candidates Evaluated:** `{dfm.pareto_candidate_count}` ({dfm.pareto_notes or 'NSGA-II'})")
    lines.append("")

    # Section 10: BOM & Weight-Range Rollup
    lines.append("## 10. Bill of Materials (BOM) & Weight-Range Rollup")
    lines.append("")
    if pkg.bom_and_mass is not None:
        bom = pkg.bom_and_mass
        lines.append("| ID | Subsystem | Component | Material / Spec | Qty | Key Dimensions (mm) | Min (kg) | Nom (kg) | Max (kg) | Basis |")
        lines.append("| :--- | :--- | :--- | :--- | :---: | :--- | ---: | ---: | ---: | :--- |")
        for it in bom.items:
            lines.append(
                f"| `{it.item_id}` | `{it.subsystem}` | {it.part_name} | {it.material_spec} | {it.quantity} | "
                f"{it.key_dimensions_mm} | {it.mass_min_kg:.3f} | **{it.mass_nom_kg:.3f}** | {it.mass_max_kg:.3f} | `{it.mass_basis}` |"
            )
        lines.append("")
        s = bom.summary
        lines.append("### Mass Rollup Tiers (RSS vs. Worst-Case Arithmetic)")
        lines.append("")
        lines.append("| Mass Tier | Min (kg) | Nominal (kg) | Max (kg) | Band | Notes |")
        lines.append("| :--- | ---: | ---: | ---: | :---: | :--- |")
        lines.append(f"| Active EM Only (RSS) | {s.active_em_rss_kg.min_kg:.3f} | **{s.active_em_rss_kg.nom_kg:.3f}** | {s.active_em_rss_kg.max_kg:.3f} | ±{s.active_em_rss_kg.max_band_pct:.2f}% | Steel + Rotor Core + Magnets + Sleeve + Cu |")
        lines.append(f"| Active + Insulation (RSS) | {s.active_plus_insulation_rss_kg.min_kg:.3f} | **{s.active_plus_insulation_rss_kg.nom_kg:.3f}** | {s.active_plus_insulation_rss_kg.max_kg:.3f} | ±{s.active_plus_insulation_rss_kg.max_band_pct:.2f}% | Limit `{s.regulatory_active_mass_limit_kg:.2f} kg`, Margin `{s.active_mass_margin_nom_kg:+.3f} kg` |")
        lines.append(f"| Active + Insulation (Worst-Case) | {s.active_plus_insulation_worst_case_kg.min_kg:.3f} | {s.active_plus_insulation_worst_case_kg.nom_kg:.3f} | {s.active_plus_insulation_worst_case_kg.max_kg:.3f} | ±{s.active_plus_insulation_worst_case_kg.max_band_pct:.2f}% | WC Margin `{s.active_mass_margin_worst_max_kg:+.3f} kg` |")
        lines.append(f"| Total Dry Assembly (RSS) | {s.dry_assembly_rss_kg.min_kg:.3f} | **{s.dry_assembly_rss_kg.nom_kg:.3f}** | {s.dry_assembly_rss_kg.max_kg:.3f} | ±{s.dry_assembly_rss_kg.max_band_pct:.2f}% | Includes shaft, housing, bearings, sensors |")
        lines.append(f"| Total Wet Assembly (RSS) | {s.wet_assembly_rss_kg.min_kg:.3f} | **{s.wet_assembly_rss_kg.nom_kg:.3f}** | {s.wet_assembly_rss_kg.max_kg:.3f} | ±{s.wet_assembly_rss_kg.max_band_pct:.2f}% | Includes internal coolant holdup |")
        lines.append(f"| Vehicle Effective Mass `M_eff` | {s.vehicle_effective_mass_kg.min_kg:.3f} | **{s.vehicle_effective_mass_kg.nom_kg:.3f}** | {s.vehicle_effective_mass_kg.max_kg:.3f} | ±{s.vehicle_effective_mass_kg.max_band_pct:.2f}% | Weighted loss eq. `{duty.mass_equivalence_kg_per_kw_loss:.2f} kg/kW` |")
        lines.append("")
    else:
        lines.append("_BOM rollup not computed._")
        lines.append("")

    # Section 11: Prototyping & Next Design Iteration Recommendations
    lines.append("## 11. Prototyping Plan & Next Design Iteration Recommendations")
    lines.append("")
    for rec in recs:
        lines.append(f"### `{rec.rec_id}` [{rec.priority}] ({rec.category}) — {rec.title}")
        lines.append(f"- **Domain / Owner:** {rec.domain} | `{rec.target_owner}`")
        lines.append(f"- **Trigger:** `{rec.trigger_metric}`")
        lines.append(f"- **Rationale:** {rec.rationale}")
        for act in rec.action_items:
            lines.append(f"  - {act}")
        lines.append("")

    # Section 12: Baseline v3 & Gate 7 Sign-off
    lines.append("## 12. Baseline v3 Freeze Block & Gate 7 Sign-Off")
    lines.append("")
    lines.append(f"- **Gate 7 Status Summary:** {_format_gate7_status_counts(gate7)}")
    lines.append("")
    lines.append("| Gate 7 Item | Criterion | Measured | Status |")
    lines.append("| :--- | :--- | :--- | :---: |")
    for g in gate7:
        lines.append(f"| {g.gate_item} | {g.criterion} | {g.measured} | **{g.status}** |")
    lines.append("")
    all_assumptions: list[AssumedProperty] = list(pkg.assumptions)
    if pkg.bom_and_mass is not None:
        all_assumptions.extend(pkg.bom_and_mass.assumptions)
    if all_assumptions:
        lines.append("### Assumed Engineering Defaults")
        lines.append("")
        lines.append("| Property | Assumed Value | Unit | Basis / Reason |")
        lines.append("| :--- | ---: | :--- | :--- |")
        for a in all_assumptions:
            lines.append(f"| `{a.name}` | `{a.value:g}` | `{a.unit}` | {a.reason} |")
        lines.append("")
    lines.append("### 12.1 Engineering Sign-Off & 3D / Test Handoff Checklist")
    lines.append("")
    for domain_title, check_body in STAGE_7_HANDOFF_CHECKLIST:
        lines.append(f"- [ ] **{domain_title}:** {check_body}")
    lines.append("")
    lines.append(f"- **MCU Controls Handoff:** `{em.flux_map_lut_path}` (amplitude-invariant Park peak currents `(i_d_pk, i_q_pk)` -> `psi_d, psi_q, T_e`).")
    lines.append(f"- **3D CAD / Structural / CFD Handoff:** `cad/step/motor_assembly.step`, individual part STEPs, `cad/dxf/*.dxf`, and `cad/cad_manifest.json`.")
    lines.append("")
    return "\n".join(lines)


def render_design_report_pdf(pkg: DesignDeliverablePackage, pdf_path: Path) -> Path | None:
    """Render a styled engineering PDF report via reportlab; return None if reportlab missing."""
    try:
        from reportlab.lib import colors
        from reportlab.lib.pagesizes import A4
        from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
        from reportlab.lib.units import mm
        from reportlab.platypus import (
            Paragraph,
            SimpleDocTemplate,
            Spacer,
            Table,
            TableStyle,
        )
    except ImportError:
        return None

    pdf_path.parent.mkdir(parents=True, exist_ok=True)
    doc = SimpleDocTemplate(
        str(pdf_path),
        pagesize=A4,
        leftMargin=16 * mm,
        rightMargin=16 * mm,
        topMargin=18 * mm,
        bottomMargin=16 * mm,
        title=f"EM Design Report - {pkg.requirements.project_metadata.project_name}",
        author=pkg.doc_control.author,
    )

    styles = getSampleStyleSheet()
    navy = colors.HexColor("#102A43")
    slate = colors.HexColor("#486581")
    tint = colors.HexColor("#F0F4F8")
    grid_col = colors.HexColor("#BCCCDC")

    h1 = ParagraphStyle("H1", parent=styles["Heading1"], fontName="Helvetica-Bold", fontSize=15, textColor=navy, spaceAfter=6)
    h2 = ParagraphStyle("H2", parent=styles["Heading2"], fontName="Helvetica-Bold", fontSize=11.5, textColor=navy, spaceBefore=10, spaceAfter=4)
    body = ParagraphStyle("Body", parent=styles["Normal"], fontName="Helvetica", fontSize=8.5, leading=11, textColor=colors.black)
    cell = ParagraphStyle("Cell", parent=styles["Normal"], fontName="Helvetica", fontSize=7.5, leading=9.5, textColor=colors.black)
    cell_hdr = ParagraphStyle("CellHdr", parent=cell, fontName="Helvetica-Bold", textColor=colors.white)

    def _p(txt: str, header: bool = False) -> Paragraph:
        safe = str(txt).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
        return Paragraph(safe, cell_hdr if header else cell)

    def _styled_table(rows: list[list[str]], col_fracs: list[float]) -> Table:
        widths = [f * doc.width for f in col_fracs]
        data = [[_p(c, header=(r_idx == 0)) for c in row] for r_idx, row in enumerate(rows)]
        tbl = Table(data, colWidths=widths, repeatRows=1)
        style_cmds = [
            ("BACKGROUND", (0, 0), (-1, 0), navy),
            ("TEXTCOLOR", (0, 0), (-1, 0), colors.white),
            ("VALIGN", (0, 0), (-1, -1), "TOP"),
            ("GRID", (0, 0), (-1, -1), 0.4, grid_col),
            ("LEFTPADDING", (0, 0), (-1, -1), 4),
            ("RIGHTPADDING", (0, 0), (-1, -1), 4),
            ("TOPPADDING", (0, 0), (-1, -1), 3),
            ("BOTTOMPADDING", (0, 0), (-1, -1), 3),
        ]
        for r_idx in range(1, len(rows)):
            if r_idx % 2 == 0:
                style_cmds.append(("BACKGROUND", (0, r_idx), (-1, r_idx), tint))
        tbl.setStyle(TableStyle(style_cmds))
        return tbl

    def _header_footer(canvas: object, doc_obj: object) -> None:
        canvas.saveState()  # type: ignore[attr-defined]
        canvas.setFont("Helvetica", 7.5)  # type: ignore[attr-defined]
        canvas.setFillColor(slate)  # type: ignore[attr-defined]
        canvas.drawString(
            16 * mm,
            A4[1] - 12 * mm,
            f"{pkg.requirements.project_metadata.project_name} | {pkg.doc_control.report_id} ({pkg.doc_control.revision})",
        )  # type: ignore[attr-defined]
        canvas.drawRightString(A4[0] - 16 * mm, 10 * mm, f"Page {doc_obj.page}")  # type: ignore[attr-defined]
        canvas.restoreState()  # type: ignore[attr-defined]

    story: list[Any] = []
    req = pkg.requirements
    em = pkg.em_summary
    inv = pkg.inverter_summary
    th = pkg.thermal_summary
    mc = pkg.mechanical_summary
    geom = pkg.geometry
    gate7 = pkg.gate7_checklist or evaluate_gate_7_readiness(pkg)
    recs = pkg.recommendations or generate_engineering_recommendations(_build_rec_context(pkg))
    overall_gate = (
        "READY_FOR_FREEZE"
        if all(g.status in ("PASS", "WAIVER_ACCEPTED") for g in gate7)
        else "HOLD_OPEN_ISSUES"
    )

    story.append(Paragraph(f"Consolidated Electric Machine Design Report: {req.project_metadata.project_name}", h1))
    story.append(
        Paragraph(
            f"Report: {pkg.doc_control.report_id} ({pkg.doc_control.revision}) | "
            f"Topology: {geom.flux_direction} / {geom.rotor_type} (2p={2*geom.pole_pairs}, Qs={geom.num_slots}) | "
            f"Gate 7 Status: <b>{overall_gate}</b>",
            body,
        )
    )
    story.append(Spacer(1, 4 * mm))

    # Executive Summary Table
    story.append(Paragraph("1. Executive KPI Scorecard & Key Requirements", h2))
    ms = pkg.bom_and_mass.summary if pkg.bom_and_mass is not None else None
    kpi_rows = [
        ["Metric", "Target / Limit", "Nominal Achieved", "Range / Margin"],
        ["Peak / Cont. Power", f"{req.electrical_operating_limits.peak_active_power_w/1e3:.1f} / {req.duty_cycle_and_objectives.continuous_active_power_w/1e3:.1f} kW", f"{em.peak_torque_nm:.1f} Nm @ {req.regulatory_envelope.base_speed_rpm:.0f} RPM", f"Regen {req.duty_cycle_and_objectives.peak_regen_power_w/1e3:.1f} kW"],
        ["Efficiency (Weighted / Peak)", "Mission Duty Cycle", f"{em.mission_weighted_efficiency_pct:.2f}%", f"Peak {em.peak_efficiency_pct:.2f}%"],
        ["SVPWM / PDIV Headroom", f"m_i <= {req.electrical_operating_limits.inverter_modulation_index_max:.3f} / {req.electrical_operating_limits.pdiv_min_v_pk:.0f} Vpk", f"SVPWM {inv.svpwm_headroom_pct:+.1f}%", f"PDIV {inv.pdiv_margin_pct:+.1f}%"],
        ["Thermal Hotspots (Wdg / Mag)", f"<= {req.winding_and_cooling.max_winding_hotspot_c:.0f} C / {req.permanent_magnet.t_magnet_max_c:.0f} C", f"{th.steady_winding_hotspot_c:.1f} C / {th.steady_magnet_temp_c:.1f} C", f"Margins {th.winding_cont_margin_k:+.1f} K / {th.magnet_margin_k:+.1f} K"],
        [
            "Bulk B_steel (Tooth / Yoke)",
            f"Knee <= {req.stator_steel.b_saturation_knee_t:.2f} T (not J_s)",
            f"{em.stator_tooth_flux_density_t:.3f} / {em.stator_yoke_flux_density_t:.3f} T",
            (
                f"{em.flux_density_source}/{em.flux_density_operating_point} "
                f"{em.flux_density_torque_nm:.0f} Nm, {em.flux_density_current_arms:.0f} A, "
                f"{em.flux_density_speed_rpm:.0f} rpm, {em.flux_density_magnet_temp_c:.0f} C"
                if (
                    em.flux_density_source is not None
                    and em.flux_density_operating_point is not None
                    and em.flux_density_torque_nm is not None
                    and em.flux_density_current_arms is not None
                    and em.flux_density_speed_rpm is not None
                    and em.flux_density_magnet_temp_c is not None
                )
                else f"PENDING ({em.flux_density_source or 'unsourced'}/{em.flux_density_operating_point or 'unspecified'})"
            ),
        ],
    ]
    if ms is not None:
        kpi_rows.append(["Active+Insul Mass", f"<= {ms.regulatory_active_mass_limit_kg:.2f} kg", f"{ms.active_plus_insulation_rss_kg.nom_kg:.3f} kg", f"RSS [{ms.active_plus_insulation_rss_kg.min_kg:.2f}, {ms.active_plus_insulation_rss_kg.max_kg:.2f}] kg"])
        kpi_rows.append(["Dry / Wet / M_eff Mass", "System Rollup", f"{ms.dry_assembly_rss_kg.nom_kg:.3f} / {ms.wet_assembly_rss_kg.nom_kg:.3f} kg", f"M_eff {ms.vehicle_effective_mass_kg.nom_kg:.3f} kg (±{ms.mass_declaration_band_pct:.2f}%)"])
    story.append(_styled_table(kpi_rows, [0.25, 0.25, 0.24, 0.26]))

    # Regulatory Compliance Summary Table
    comp_counts_pdf = summarize_compliance_statuses(pkg.compliance_matrix)
    comp_summary_pdf = (
        _format_compliance_status_counts(comp_counts_pdf)
        if pkg.compliance_matrix
        else "No compliance rows supplied (PENDING)"
    )
    story.append(Paragraph("2. Regulatory Compliance Summary", h2))
    story.append(Paragraph(f"Compliance Status Summary: {comp_summary_pdf}.", body))
    if pkg.compliance_matrix:
        comp_rows = [["ID", "Parameter", "Required Limit", "Achieved Value", "Status", "Citation"]]
        for cr in pkg.compliance_matrix:
            comp_rows.append([
                cr.constraint_id,
                cr.parameter,
                cr.required_limit,
                cr.achieved_value,
                cr.status,
                cr.citation,
            ])
        story.append(_styled_table(comp_rows, [0.10, 0.20, 0.19, 0.20, 0.13, 0.18]))

    # Fault & Demag Table
    story.append(Paragraph("3. Fault Envelope & Demagnetization Safety Margins", h2))
    fault_rows = [["Case ID", "Source", "T_rot (C)", "I_pk (A)", "T_sc,pk (Nm)", "H_k Margin", "Irrev. Drop", "SC Mech SF", "Status"]]
    for fc in pkg.fault_cases:
        drop_cell = f"{fc.irreversible_flux_drop_pct:.3f}%" if fc.irreversible_flux_drop_pct is not None else "N/A"
        st_cell = "FAIL" if not fc.passed else ("PASS (recoil)" if fc.hk_margin_pct <= 0.0 else "PASS")
        fault_rows.append([
            fc.case_id,
            fc.current_source,
            f"{fc.rotor_temp_c:.0f}",
            f"{fc.peak_phase_current_a_pk:.1f}",
            f"{fc.peak_fault_torque_nm:.1f}",
            f"{fc.hk_margin_pct:+.2f}%",
            drop_cell,
            f"{fc.sc_mech_sf:.2f}" if fc.sc_mech_sf is not None else "PENDING",
            st_cell,
        ])
    story.append(_styled_table(fault_rows, [0.13, 0.17, 0.08, 0.10, 0.12, 0.10, 0.10, 0.10, 0.10]))

    # BOM & Weight Range Table
    if pkg.bom_and_mass is not None:
        story.append(Paragraph("4. Bill of Materials & Weight-Range Rollup", h2))
        bom_rows = [["ID", "Part", "Material", "Qty", "Min (kg)", "Nom (kg)", "Max (kg)", "Basis"]]
        for it in pkg.bom_and_mass.items:
            bom_rows.append([
                it.item_id,
                it.part_name,
                it.material_spec,
                str(it.quantity),
                f"{it.mass_min_kg:.3f}",
                f"{it.mass_nom_kg:.3f}",
                f"{it.mass_max_kg:.3f}",
                it.mass_basis,
            ])
        story.append(_styled_table(bom_rows, [0.09, 0.24, 0.21, 0.07, 0.09, 0.09, 0.09, 0.12]))

    # CAD Manifest Table
    if pkg.cad_manifest is not None:
        story.append(Paragraph("5. CAD Deliverables Manifest (STEP AP214 & 2D DXF, mm)", h2))
        cad_rows = [["File", "Format", "Solids/Ents", "Vol (cm^3)", "SHA-256 (12)"]]
        for r in [*pkg.cad_manifest.step_files, *pkg.cad_manifest.dxf_files]:
            vstr = f"{r['volume_m3']*1e6:.2f}" if r.get("volume_m3") is not None else "-"
            cad_rows.append([r["relative_path"], r["format"], f"{r['solid_count']}/{r['entity_count']}", vstr, r["sha256"][:12]])
        story.append(_styled_table(cad_rows, [0.34, 0.18, 0.14, 0.14, 0.20]))

    # Recommendations Table
    story.append(Paragraph("6. Prototyping & Next Design Iteration Recommendations", h2))
    rec_rows = [["ID", "Priority", "Category", "Title & Key Actions", "Owner"]]
    for rec in recs:
        txt = f"{rec.title} — Trigger: {rec.trigger_metric}. Actions: " + "; ".join(rec.action_items[:2])
        rec_rows.append([rec.rec_id, rec.priority, rec.category, txt, rec.target_owner])
    story.append(_styled_table(rec_rows, [0.09, 0.13, 0.15, 0.47, 0.16]))

    # Gate 7 Checklist
    story.append(Paragraph("7. Gate 7 Readiness Checklist", h2))
    story.append(Paragraph(f"Gate 7 Status Summary: {_format_gate7_status_counts(gate7)}.", body))
    g_rows = [["Gate Item", "Criterion", "Measured", "Status"]]
    for g in gate7:
        g_rows.append([g.gate_item, g.criterion, g.measured, g.status])
    story.append(_styled_table(g_rows, [0.27, 0.30, 0.31, 0.12]))

    # Mechanical & NVH Summary note
    story.append(Spacer(1, 3 * mm))
    slv_p = f"{mc.sleeve_min_contact_pressure_mpa:.1f} MPa" if mc.sleeve_min_contact_pressure_mpa is not None else "N/A"
    hub_p = f"{mc.p_hub_magnet_min_mpa:.1f} MPa" if mc.p_hub_magnet_min_mpa is not None else "N/A"
    slv_hsf = f"{mc.sleeve_min_hoop_sf:.2f}" if mc.sleeve_min_hoop_sf is not None else "N/A"
    slv_dsf = _fmt_radial_sf(mc)
    ipm_sf = f"{mc.ipm_bridge_goodman_sf:.2f}" if mc.ipm_bridge_goodman_sf is not None else "N/A"
    adh_sf = f"{mc.adhesive_shear_sf_sc_peak:.2f}" if mc.adhesive_shear_sf_sc_peak is not None else "N/A"
    tor_status_pdf = _torsional_transient_status(mc, req.regulatory_envelope, req.rotor_core_and_shaft.sc_mech_safety_factor_min)
    tor_pdf_detail = ""
    if mc.transient_torsional_sf is not None:
        tor_pdf_detail = f" (SF={mc.transient_torsional_sf:.2f}"
        if mc.transient_torsional_peak_shear_pa is not None:
            tor_pdf_detail += f", peak shear={mc.transient_torsional_peak_shear_pa / 1e6:.1f} MPa"
        tor_pdf_detail += ")"
    story.append(
        Paragraph(
            f"Mechanics & NVH: Sleeve p_min={slv_p}, hub-mag p_min={hub_p} (hoop SF={slv_hsf} [uniform model, excludes end-web effect], delam SF={slv_dsf}), "
            f"IPM bridge SF={ipm_sf}, Adhesive SC SF={adh_sf}, "
            f"N_cr1={mc.ncr1_rpm:.0f} RPM ({mc.ncr1_to_overspeed_ratio:.2f}x overspeed), "
            f"Shaft SC SF={mc.shaft_torsion_sf_sc_peak:.2f}, Bearing L10h={mc.bearing_l10h_hours:.0f} h, "
            f"Airgap closure={mc.dynamic_airgap_closure_pct:.1f}%, Dominant NVH r={mc.dominant_nvh_radial_mode_r} @ {mc.dominant_nvh_freq_hz:.0f} Hz"
            + (
                f", Torsional transient={tor_status_pdf}{tor_pdf_detail}"
                if mc.torsional_crossings_rpm
                else ""
            )
            + (
                f", Hub-Web N_cr_tilt={f'{mc.ncr_tilting_to_overspeed_ratio:.2f}x' if mc.ncr_tilting_to_overspeed_ratio is not None else 'PENDING'}"
                f", belling={f'{mc.hub_end_belling_growth_m*1e3:.3f} mm' if mc.hub_end_belling_growth_m is not None else 'PENDING'} (end-vs-web)"
                f", fit_SF={f'{mc.shrink_fit_combined_sf:.2f}' if mc.shrink_fit_combined_sf is not None else 'PENDING'}"
                + (
                    f", 2-plane_bal={'OK' if mc.low_speed_two_plane_balance_valid else 'TRIM_REQ'}"
                    if mc.low_speed_two_plane_balance_valid is not None
                    else ""
                )
                if (
                    geom.has_hub_web
                    or mc.ncr_tilting_to_overspeed_ratio is not None
                    or mc.hub_end_belling_growth_m is not None
                    or mc.shrink_fit_combined_sf is not None
                    or mc.low_speed_two_plane_balance_valid is not None
                )
                else ""
            )
            + ".",
            body,
        )
    )
    story.append(Paragraph("8. Engineering Sign-Off & 3D / Test Handoff Checklist", h2))
    handoff_rows = [["Domain", "Required 3D FEA / CFD / Test Verification before Manufacturing Release"]]
    for d_title, d_body in PHASE_7_HANDOFF_CHECKLIST:
        handoff_rows.append([d_title, d_body])
    story.append(_styled_table(handoff_rows, [0.24, 0.76]))

    doc.build(story, onFirstPage=_header_footer, onLaterPages=_header_footer)
    return pdf_path


def export_design_deliverables_package(
    pkg: DesignDeliverablePackage,
    output_dir: Path,
    generate_cad: bool = True,
    generate_pdf: bool = True,
    custom_non_active_items: list[BomLineItem] | None = None,
    mass_tolerances: MassToleranceAssumptions | None = None,
    l_ew_per_turn_m: float | None = None,
    a_cu_slot_m2: float | None = None,
) -> DeliverableExportResult:
    """Orchestrate STEP/DXF CAD export, verification, BOM rollup, recs, and Markdown/PDF/JSON reports."""
    output_dir.mkdir(parents=True, exist_ok=True)
    cad_manifest_path: Optional[Path] = None
    cad_volumes: Optional[dict[str, float]] = None
    step_ok = False
    dxf_ok = False

    if generate_cad:
        cad_dir = output_dir / "cad"
        manifest: CadExportManifest = export_step_package(
            geom=pkg.geometry,
            output_dir=cad_dir,
            project_name=pkg.requirements.project_metadata.project_name,
            k_cu_net=pkg.em_summary.net_copper_fill_kcu,
            also_export_dxf=True,
        )
        cad_manifest_path = Path(manifest.manifest_path)
        cad_volumes = manifest.cad_volumes_m3

        asm_step = cad_dir / "step" / "motor_assembly.step"
        expected_r_mm = 0.5 * pkg.geometry.housing_outer_diameter_m * 1000.0
        expected_z_mm = pkg.geometry.resolved_total_shaft_length_m * 1000.0
        step_res = verify_step_file(asm_step, expected_max_radius_mm=expected_r_mm, expected_z_span_mm=expected_z_mm)
        step_ok = step_res.passed

        cross_dxf = cad_dir / "dxf" / "motor_cross_section_2d.dxf"
        dxf_res = verify_dxf_file(
            cross_dxf,
            expected_layers=("STATOR_LAM", "ROTOR_CORE", "MAGNETS", "SHAFT"),
            expected_outer_diameter_mm=pkg.geometry.housing_outer_diameter_m * 1000.0,
        )
        dxf_ok = dxf_res.passed

        pkg = pkg.model_copy(
            update={
                "cad_manifest": CadManifestSummary(
                    topology=manifest.topology,
                    units=manifest.units,
                    true_magnet_axial_segments=manifest.true_magnet_axial_segments,
                    exported_magnet_axial_segments=manifest.exported_magnet_axial_segments,
                    dxf_files=[r.__dict__ for r in manifest.dxf_files],
                    step_files=[r.__dict__ for r in manifest.step_files],
                    analytical_volumes_m3=manifest.analytical_volumes_m3,
                    cad_volumes_m3=manifest.cad_volumes_m3,
                    step_roundtrip_passed=step_ok,
                    dxf_check_passed=dxf_ok,
                    assembly_interference_passed=manifest.assembly_interference_passed,
                    interference_pairs=list(manifest.interference_pairs),
                )
            }
        )

    # Compute BOM & weight-range rollup (using CAD solid volumes if exported)
    if pkg.bom_and_mass is None:
        weighted_loss_kw = (
            pkg.em_summary.copper_loss_rated_w
            + pkg.em_summary.iron_loss_rated_w
            + pkg.em_summary.magnet_eddy_loss_rated_w
            + pkg.em_summary.sleeve_eddy_loss_rated_w
            + pkg.em_summary.windage_and_bearing_loss_rated_w
        ) / 1000.0
        bom = build_bom_and_mass_rollup(
            cfg=pkg.requirements,
            geom=pkg.geometry,
            k_cu_net=pkg.em_summary.net_copper_fill_kcu,
            peak_torque_nm=pkg.em_summary.peak_torque_nm,
            weighted_loss_kw=weighted_loss_kw,
            cad_volumes_m3=cad_volumes,
            custom_non_active_items=custom_non_active_items,
            tolerances=mass_tolerances,
            l_ew_per_turn_m=l_ew_per_turn_m,
            a_cu_slot_m2=a_cu_slot_m2,
        )
        pkg = pkg.model_copy(update={"bom_and_mass": bom})

    assert pkg.bom_and_mass is not None
    bom_csv_path = export_bom_csv(pkg.bom_and_mass, output_dir / "bom_and_mass_rollup.csv")

    if not pkg.recommendations:
        recs = generate_engineering_recommendations(_build_rec_context(pkg))
        pkg = pkg.model_copy(update={"recommendations": recs})

    gate7 = evaluate_gate_7_readiness(pkg)
    pkg = pkg.model_copy(update={"gate7_checklist": gate7})
    gate7_status: Literal["READY_FOR_FREEZE", "HOLD_OPEN_ISSUES"] = (
        "READY_FOR_FREEZE"
        if all(g.status in ("PASS", "WAIVER_ACCEPTED") for g in gate7)
        else "HOLD_OPEN_ISSUES"
    )

    report_md_path = output_dir / "design_report_v1.md"
    report_md_path.write_text(render_design_report_markdown(pkg), encoding="utf-8")

    report_pdf_path: Optional[Path] = None
    if generate_pdf:
        report_pdf_path = render_design_report_pdf(pkg, output_dir / "design_report_v1.pdf")

    summary_json_path = output_dir / "design_package_summary.json"
    summary_json_path.write_text(pkg.model_dump_json(indent=2) + "\n", encoding="utf-8")

    return DeliverableExportResult(
        output_dir=output_dir,
        report_md_path=report_md_path,
        report_pdf_path=report_pdf_path,
        summary_json_path=summary_json_path,
        bom_csv_path=bom_csv_path,
        cad_manifest_path=cad_manifest_path,
        gate7_status=gate7_status,
        step_verified=step_ok,
        dxf_verified=dxf_ok,
    )
