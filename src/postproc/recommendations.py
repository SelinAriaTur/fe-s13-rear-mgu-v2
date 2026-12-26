"""Rule-based prototyping, validation, and next-iteration engineering recommendations."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal, Optional

from pydantic import BaseModel, ConfigDict, Field


class EngineeringRecommendation(BaseModel):
    """Structured engineering recommendation for prototyping or next design iteration."""

    model_config = ConfigDict(extra="forbid", frozen=False)

    rec_id: str = Field(min_length=1)
    category: Literal["PROTOTYPING", "NEXT_ITERATION", "VALIDATION_TEST", "DFM_PROCUREMENT"]
    priority: Literal["P0_CRITICAL", "P1_HIGH", "P2_MEDIUM"]
    domain: str = Field(min_length=1)
    title: str = Field(min_length=1)
    trigger_metric: str = Field(min_length=1)
    rationale: str = Field(min_length=1)
    action_items: list[str] = Field(min_length=1)
    target_owner: str = Field(min_length=1)


@dataclass(frozen=True)
class RecommendationContext:
    """Quantitative multi-physics metrics driving recommendation rules."""

    rotor_type: str
    flux_direction: str
    v_dc_bus_max_v: float
    core_loss_build_factor: float

    # Demagnetization & Faults
    worst_hk_margin_pct: float
    any_fault_failed: bool
    max_irreversible_flux_drop_pct: float
    worst_sc_mech_sf: float

    # Thermal
    winding_cont_margin_k: float
    winding_pulse_margin_k: float
    magnet_margin_k: float
    sleeve_or_bearing_margin_k: Optional[float]
    fea_to_lptn_closed: bool
    cold_soak_delta_p_pa: Optional[float]

    # Mechanical & NVH
    sleeve_min_contact_pressure_mpa: Optional[float]
    sleeve_min_sf: Optional[float]
    sleeve_sf_req: Optional[float]
    ipm_bridge_goodman_sf: Optional[float]
    ncr1_to_overspeed_ratio: float
    airgap_closure_pct: float
    nvh_min_modal_margin_pct: float

    # Electrical & Inverter
    svpwm_headroom_pct: float
    pwm_to_fund_ratio_at_nmax: float
    pdiv_margin_pct: float
    top_layer_k_ac: float
    cold_ucg_e_ll_pk_v: float

    # Mass & BOM
    passes_active_mass_nom: bool
    passes_active_mass_worst_case: bool
    active_mass_margin_nom_kg: float
    active_mass_margin_worst_max_kg: float
    mass_declaration_band_pct: float
    overhead_estimate_fraction_of_dry: float

    # Optional Magnetic Saturation Exception Check
    stator_tooth_flux_density_t: Optional[float] = None
    stator_yoke_flux_density_t: Optional[float] = None
    stator_b_saturation_knee_t: Optional[float] = None

    # Optional Hub-Web / Flexible Attachment Checks
    has_hub_web: bool = False
    ncr_tilting_to_overspeed_ratio: Optional[float] = None
    shrink_fit_combined_sf: Optional[float] = None
    low_speed_two_plane_balance_valid: Optional[bool] = None


_PRIORITY_ORDER = {"P0_CRITICAL": 0, "P1_HIGH": 1, "P2_MEDIUM": 2}


def generate_engineering_recommendations(ctx: RecommendationContext) -> list[EngineeringRecommendation]:
    """Evaluate quantitative physics margins and emit prioritized recommendations."""
    raw: list[EngineeringRecommendation] = []

    def _add(
        category: Literal["PROTOTYPING", "NEXT_ITERATION", "VALIDATION_TEST", "DFM_PROCUREMENT"],
        priority: Literal["P0_CRITICAL", "P1_HIGH", "P2_MEDIUM"],
        domain: str,
        title: str,
        trigger_metric: str,
        rationale: str,
        action_items: list[str],
        target_owner: str,
    ) -> None:
        raw.append(
            EngineeringRecommendation(
                rec_id="REC-TMP",
                category=category,
                priority=priority,
                domain=domain,
                title=title,
                trigger_metric=trigger_metric,
                rationale=rationale,
                action_items=action_items,
                target_owner=target_owner,
            )
        )

    # 1. Demagnetization & Short-Circuit Survival
    if ctx.any_fault_failed or ctx.worst_hk_margin_pct < 5.0 or ctx.max_irreversible_flux_drop_pct > 0.5:
        _add(
            "NEXT_ITERATION",
            "P0_CRITICAL",
            "Electromagnetics / Demagnetization",
            "Increase 2nd-quadrant knee-field (H_k) demagnetization margin prior to tooling release",
            f"worst_hk_margin={ctx.worst_hk_margin_pct:.2f}%, flux_drop={ctx.max_irreversible_flux_drop_pct:.2f}%",
            "Localized corner demagnetization margin is below 5% or shows >0.5% irreversible recoil flux loss under worst-case fault current at T_max.",
            [
                "Increase magnet radial thickness or chamfer pole corners (0.3-0.5 mm) to relieve tooth-tip slot-opening concentration.",
                "Verify nonlinear 2nd-quadrant recoil re-solve across CASE-04/CASE-05 ODE peaks and check higher-HcJ magnet grade option.",
            ],
            "EM Lead",
        )
    elif ctx.worst_hk_margin_pct < 12.0:
        _add(
            "NEXT_ITERATION",
            "P1_HIGH",
            "Electromagnetics / Demagnetization",
            "Expand fault demagnetization buffer beyond 12% for manufacturing Br spread",
            f"worst_hk_margin={ctx.worst_hk_margin_pct:.2f}% (<12%)",
            "Margin is positive but tight once +/-2 deg magnet orientation and Br_min tolerances stack up.",
            [
                "Re-verify CASE-04/CASE-05 demagnetization at Br_min and +10 K magnet hotspot allowance.",
                "Validate incoming magnet lot BH curve at T_max on pulsed hysteresigraph.",
            ],
            "EM Lead / Magnet Supplier",
        )

    if ctx.worst_sc_mech_sf < 1.5:
        _add(
            "NEXT_ITERATION",
            "P0_CRITICAL" if ctx.worst_sc_mech_sf < 1.15 else "P1_HIGH",
            "Mechanics / Fault Torque",
            "Reinforce shaft/adhesive/sleeve torque path for cold T_sc_pk short-circuit impulse",
            f"worst_sc_mech_sf={ctx.worst_sc_mech_sf:.2f} (<1.50)",
            "Cold-soak 2-phase L-L or 3-phase ASC peak torque creates low margin against shaft yield, adhesive shear, or sleeve slip.",
            [
                "Increase shaft OD/wall thickness or upgrade adhesive bond area / surface preparation specification.",
                "Qualify adhesive lap-shear coupons at both t_ambient_min_c and t_magnet_max_c.",
            ],
            "Mechanical Lead",
        )

    # 1b. Magnetic Saturation Above Material Knee
    if ctx.stator_b_saturation_knee_t is not None and ctx.stator_b_saturation_knee_t > 0.0:
        b_knee = ctx.stator_b_saturation_knee_t
        tooth_over = ctx.stator_tooth_flux_density_t is not None and ctx.stator_tooth_flux_density_t > b_knee
        yoke_over = ctx.stator_yoke_flux_density_t is not None and ctx.stator_yoke_flux_density_t > b_knee
        if tooth_over or yoke_over:
            is_p0 = yoke_over or (
                ctx.stator_tooth_flux_density_t is not None
                and ctx.stator_tooth_flux_density_t > 1.05 * b_knee
            )
            tooth_str = (
                f"{ctx.stator_tooth_flux_density_t:.3f} T"
                if ctx.stator_tooth_flux_density_t is not None
                else "N/A"
            )
            yoke_str = (
                f"{ctx.stator_yoke_flux_density_t:.3f} T"
                if ctx.stator_yoke_flux_density_t is not None
                else "N/A"
            )
            _add(
                "NEXT_ITERATION",
                "P0_CRITICAL" if is_p0 else "P1_HIGH",
                "Electromagnetics / Magnetic Saturation",
                "Confirm or relieve stator core magnetic saturation above material knee",
                f"B_tooth={tooth_str}, B_yoke={yoke_str}, b_saturation_knee_t={b_knee:.3f} T",
                "Operating bulk tooth or yoke flux density exceeds the core alloy saturation knee, causing steep MMF/magnetizing current rise and nonlinear core-loss amplification.",
                [
                    "Confirm with the principal engineer whether to accept saturation above the material knee (set saturation_exceedance_confirmed=True on ElectromagneticSummary).",
                    "Otherwise widen stator teeth / deepen yoke or upgrade to a higher-saturation electrical steel.",
                ],
                "EM Lead",
            )

    # 2. Thermal & Cooling
    min_thermal_margin = min(ctx.winding_cont_margin_k, ctx.winding_pulse_margin_k, ctx.magnet_margin_k)
    if not ctx.fea_to_lptn_closed:
        _add(
            "NEXT_ITERATION",
            "P0_CRITICAL",
            "Thermal",
            "Complete Stage 6 FEA-to-LPTN loss closure before prototype release",
            "fea_to_lptn_closed=False",
            "LPTN temperatures have not been re-verified using full 2D/3D-corrected FEA core, magnet eddy, and AC copper losses.",
            [
                "Feed Stage 6 build-factor iron losses, PWM eddy losses, and R_ew/k_AC losses into src/thermal/lptn_model.py.",
                "Re-verify steady continuous, 10 s peak pulse, 1-phase stall, and post-peak soak-back hotspots.",
            ],
            "Thermal Lead",
        )
    if min_thermal_margin < 15.0:
        _add(
            "NEXT_ITERATION",
            "P0_CRITICAL" if min_thermal_margin < 0.0 else "P1_HIGH",
            "Thermal",
            "Increase winding/magnet thermal headroom via CHT CFD and flow distribution",
            f"min_thermal_margin={min_thermal_margin:.1f} K (<15 K)",
            "Continuous/pulse winding or magnet hotspot sits close to insulation class or T_magnet_max limit.",
            [
                "Run 3D conjugate heat transfer (CHT) CFD on DE/NDE end-winding oil spray jets and slot channels.",
                "Instrument prototype stator slots (top and bottom bar) with >=6 Type-K/PT1000 sensors for thermal calibration.",
            ],
            "Thermal / CFD Team",
        )
    if ctx.sleeve_or_bearing_margin_k is not None and ctx.sleeve_or_bearing_margin_k < 15.0:
        _add(
            "NEXT_ITERATION",
            "P0_CRITICAL" if ctx.sleeve_or_bearing_margin_k < 0.0 else "P1_HIGH",
            "Thermal / Materials",
            "Verify sleeve matrix Tg / bearing / adhesive temperature ceiling under heat soak-back",
            f"sleeve_or_bearing_margin={ctx.sleeve_or_bearing_margin_k:.1f} K (<15 K)",
            "Post-peak heat soak-back can push CFRP matrix, adhesive, or bearing grease near Tg/limit.",
            [
                "Specify high-Tg BMI/cyanate-ester resin cure schedule and run DMA Tg verification on witness ring.",
                "Ensure post-shutdown coolant pump run-on strategy in MCU/VCU calibration.",
            ],
            "Materials / Thermal Lead",
        )
    if ctx.cold_soak_delta_p_pa is not None and ctx.cold_soak_delta_p_pa > 150000.0:
        _add(
            "PROTOTYPING",
            "P1_HIGH",
            "Thermal / Hydraulics",
            "Validate cold-soak oil pump bypass and pressure drop at t_ambient_min_c",
            f"cold_soak_delta_p={ctx.cold_soak_delta_p_pa/1e5:.2f} bar (>1.5 bar)",
            "High cold oil viscosity creates elevated jacket/channel pressure drop at low ambient start-up.",
            [
                "Bench-test cooling jacket pressure drop across t_ambient_min_c to 90 C fluid temperatures.",
                "Confirm housing seal pressure rating and relief-valve cracking pressure.",
            ],
            "Thermal / Test Lead",
        )

    # 3. Mechanical Containment, Rotordynamics & NVH
    if ctx.sleeve_min_contact_pressure_mpa is not None and ctx.sleeve_min_contact_pressure_mpa < 15.0:
        _add(
            "NEXT_ITERATION",
            "P0_CRITICAL" if ctx.sleeve_min_contact_pressure_mpa <= 0.0 else "P1_HIGH",
            "Rotor Containment",
            "Increase cold/hot rotor sleeve preload margin against overspeed lift-off",
            f"min_p_contact={ctx.sleeve_min_contact_pressure_mpa:.2f} MPa (<15 MPa)",
            "Combined centrifugal + delta-CTE shrink relaxes contact pressure near lift-off threshold.",
            [
                "Increase radial interference preload or sleeve wall thickness and re-run 4-corner Lekhnitskii check.",
                "Measure outer-diameter growth in spin-pit overspeed test up to 1.2x N_max.",
            ],
            "Mechanical Lead",
        )
    if ctx.sleeve_min_sf is not None and ctx.sleeve_sf_req is not None and ctx.sleeve_min_sf < max(ctx.sleeve_sf_req + 0.2, 1.8):
        _add(
            "PROTOTYPING",
            "P0_CRITICAL" if ctx.sleeve_min_sf < ctx.sleeve_sf_req else "P1_HIGH",
            "Rotor Containment",
            "Qualify filament-wound sleeve burst and radial interlaminar strength on witness rings",
            f"sleeve_min_sf={ctx.sleeve_min_sf:.2f} (req={ctx.sleeve_sf_req:.2f})",
            "Laminate hoop and radial interlaminar stresses require empirical knock-down verification on production winding tension.",
            [
                "Perform NOL-ring tensile and short-beam shear tests on filament-wound witness specimens.",
                "Specify 100% ultrasonic NDT inspection of cured CFRP sleeve before final OD grind.",
            ],
            "Mechanical / Composite Supplier",
        )
    if ctx.ipm_bridge_goodman_sf is not None and ctx.ipm_bridge_goodman_sf < 1.8:
        _add(
            "NEXT_ITERATION",
            "P0_CRITICAL" if ctx.ipm_bridge_goodman_sf < 1.2 else "P1_HIGH",
            "Rotor Mechanics",
            "Refine IPM bridge fillets and run 3D elastoplastic fatigue check",
            f"ipm_bridge_goodman_sf={ctx.ipm_bridge_goodman_sf:.2f} (<1.8)",
            "High-cycle centrifugal stress concentration at IPM bridge corners reduces Goodman fatigue margin.",
            [
                "Run 3D structural FEA with exact wire-EDM/punch fillet radius and edge surface finish factor.",
            ],
            "Mechanical Lead",
        )
    if ctx.ncr1_to_overspeed_ratio < 1.5:
        _add(
            "PROTOTYPING",
            "P0_CRITICAL" if ctx.ncr1_to_overspeed_ratio < 1.3 else "P1_HIGH",
            "Rotordynamics",
            "Perform impact hammer modal & spin-up balancing to confirm N_cr1 separation",
            f"N_cr1/N_overspeed={ctx.ncr1_to_overspeed_ratio:.2f} (<1.50)",
            "First bending critical speed margin relies on assumed bearing stiffness and shrink-fit stiffening.",
            [
                "Execute rotor-shaft assembly tap test (free-free & mounted) to calibrate Timoshenko FEA stiffness.",
                "Mandate two-plane dynamic balancing to ISO 1940-1 G0.4 at operating speed.",
            ],
            "NVH / Mechanical Lead",
        )
    if ctx.ncr_tilting_to_overspeed_ratio is not None and ctx.ncr_tilting_to_overspeed_ratio < 1.5:
        _add(
            "NEXT_ITERATION",
            "P0_CRITICAL" if ctx.ncr_tilting_to_overspeed_ratio < 1.3 else "P1_HIGH",
            "Rotordynamics / Hub Web",
            "Increase rotor-to-shaft tilting (conical) critical speed margin",
            f"N_cr_tilt/N_overspeed={ctx.ncr_tilting_to_overspeed_ratio:.2f} (<1.50)",
            "A single central hub web has low tilting stiffness relative to rotor diametral inertia, pulling the conical BW/FW whirl modes toward operating speed.",
            [
                "Evaluate twin spaced hub webs (hub_web_count=2) or full-length hub support against the active mass budget.",
                "Sweep bearing radial stiffness and confirm hub-web stiffness with a 3D elastic FEA model.",
            ],
            "Mechanical / Rotordynamics Lead",
        )
    if ctx.low_speed_two_plane_balance_valid is False:
        _add(
            "PROTOTYPING",
            "P1_HIGH",
            "Rotordynamics / Balancing",
            "Plan high-speed trim balancing and maximize correction-plane axial span",
            "low_speed_two_plane_balance_valid=False",
            "Flexible-mode amplification or short correction-plane leverage prevents low-speed two-plane balancing from holding at maximum operating speed.",
            [
                "Add accessible two-plane balance rings spaced as wide as possible on the rotor hub ends.",
                "Specify multi-speed / high-speed trim balancing in the prototype build plan.",
            ],
            "Manufacturing / Mechanical Lead",
        )
    if ctx.shrink_fit_combined_sf is not None and ctx.shrink_fit_combined_sf < 1.5:
        _add(
            "NEXT_ITERATION",
            "P0_CRITICAL" if ctx.shrink_fit_combined_sf < 1.25 else "P1_HIGH",
            "Mechanical / Shrink Fit",
            "Increase combined torque-plus-bending shrink-fit margin and mitigate fretting",
            f"shrink_fit_combined_sf={ctx.shrink_fit_combined_sf:.2f} (<1.50)",
            "Short hub-web seat length under peak SC torque and couple unbalance bending elevates edge pressure peaks, micro-slip, and fretting wear.",
            [
                "Extend axial seat length, switch to twin spaced webs, or add a positive torque-transfer feature (spline/key/pin).",
                "Evaluate anti-fretting coatings for dissimilar shaft-hub alloy pairs (e.g., Ti on steel).",
            ],
            "Mechanical Lead",
        )
    if ctx.airgap_closure_pct > 30.0:
        _add(
            "NEXT_ITERATION",
            "P0_CRITICAL" if ctx.airgap_closure_pct > 60.0 else "P1_HIGH",
            "Tolerance / Airgap",
            "Tighten concentricity tolerances to guard dynamic air-gap clearance",
            f"airgap_closure={ctx.airgap_closure_pct:.1f}% (>30%)",
            "Combined thermal expansion, centrifugal growth, bearing play, and shaft deflection consume >30% of mechanical gap.",
            [
                "Add tight pilot spigots on DE/NDE endbells and measure runout post-shrink-fit.",
            ],
            "Mechanical / DFM Lead",
        )
    if ctx.nvh_min_modal_margin_pct < 15.0:
        _add(
            "NEXT_ITERATION",
            "P1_HIGH",
            "NVH / Acoustics",
            "Run 3D coupled stator-housing modal FEA against radial Maxwell pressure harmonics",
            f"nvh_modal_margin={ctx.nvh_min_modal_margin_pct:.1f}% (<15%)",
            "Dominant radial force harmonic or PWM sideband lies within 15% of analytical stator shell mode.",
            [
                "Evaluate housing rib stiffening or axial/stepped magnet skew optimization in 3D structural FEA.",
            ],
            "NVH Lead",
        )

    # 4. Electrical, Inverter Co-Design & PDIV
    if ctx.svpwm_headroom_pct < 5.0:
        _add(
            "NEXT_ITERATION",
            "P0_CRITICAL" if ctx.svpwm_headroom_pct < 0.0 else "P1_HIGH",
            "Inverter Co-Design",
            "Verify low-SOC SVPWM voltage headroom with measured L_ew and dead-time drop",
            f"svpwm_headroom={ctx.svpwm_headroom_pct:.2f}% (<5%)",
            "Low-SOC bus floor leaves tight voltage margin against terminal back-EMF + inductive reactance + inverter drop.",
            [
                "Extract 3D end-turn inductance L_ew via 3D magnetostatic FEA and re-verify base-speed torque at V_dc_min.",
            ],
            "EM / Controls Lead",
        )
    if ctx.pwm_to_fund_ratio_at_nmax < 15.0:
        _add(
            "NEXT_ITERATION",
            "P1_HIGH",
            "Inverter / PWM Harmonics",
            "Assess synchronous PWM / carrier harmonic losses at maximum speed",
            f"f_sw/f_e_max={ctx.pwm_to_fund_ratio_at_nmax:.1f} (<15)",
            "Low carrier-to-fundamental ratio amplifies PWM ripple currents, rotor sleeve/magnet eddy heating, and sideband NVH.",
            [
                "Verify SiC switching loss thermal budget for higher f_sw or implement synchronized space-vector modulation above base speed.",
            ],
            "Power Electronics Lead",
        )
    if ctx.pdiv_margin_pct < 20.0:
        _add(
            "PROTOTYPING",
            "P0_CRITICAL" if ctx.pdiv_margin_pct < 0.0 else "P1_HIGH",
            "Insulation / HV Safety",
            "Execute IEC 60034-18-41 SiC surge PDIV qualification on impregnated motorettes",
            f"pdiv_margin={ctx.pdiv_margin_pct:.1f}% (<20%)",
            "Fast SiC dV/dt cable reflections and high-temperature/altitude operation reduce partial discharge inception margin.",
            [
                "Build 3-slot motorette coupons with exact slot liner, phase separator, magnet wire, and VPI process.",
                "Test repetitive impulse PDIV at T_winding_max and thermal-aged conditions.",
            ],
            "Insulation / Test Lead",
        )
    if ctx.top_layer_k_ac > 1.5:
        _add(
            "NEXT_ITERATION",
            "P1_HIGH",
            "Winding AC Losses",
            "Mitigate slot-opening AC copper proximity hotspot in top conductor layer",
            f"top_layer_k_ac={ctx.top_layer_k_ac:.2f} (>1.50)",
            "High-frequency slot leakage drives disproportionate AC Joule heating near the tooth tips.",
            [
                "Increase radial distance from slot opening to top turn or refine strand/layer transposition.",
            ],
            "EM / Winding Lead",
        )
    if ctx.cold_ucg_e_ll_pk_v > ctx.v_dc_bus_max_v:
        _add(
            "PROTOTYPING",
            "P1_HIGH",
            "Fault Protection / Inverter",
            "Validate hardware Active Short-Circuit (ASC) latching & cold UCG transition",
            f"cold_ucg_E_ll_pk={ctx.cold_ucg_e_ll_pk_v:.0f} V > V_dc_max={ctx.v_dc_bus_max_v:.0f} V",
            "Cold overspeed open-circuit back-EMF exceeds DC-bus max, requiring deterministic ASC gate-drive engagement.",
            [
                "HIL/bench-verify inverter gate-drive fail-safe ASC latch latency (<10 us) and SiC SOA under cold overspeed fault.",
            ],
            "Power Electronics Lead",
        )
    if ctx.v_dc_bus_max_v >= 600.0:
        _add(
            "PROTOTYPING",
            "P2_MEDIUM",
            "Bearing / EDM Reliability",
            "Incorporate SiC shaft-voltage mitigation and hybrid ceramic bearing validation",
            f"V_dc_max={ctx.v_dc_bus_max_v:.0f} V (>=600 V)",
            "High-dV/dt SiC drives induce capacitive shaft voltage capable of fluting steel bearing raceways.",
            [
                "Confirm hybrid Si3N4 ceramic bearings and/or conductive shaft grounding ring in prototype BOM.",
                "Measure shaft-to-housing common-mode voltage on dyno across PWM frequencies.",
            ],
            "Mechanical / PE Lead",
        )

    # 5. Mass, BOM & DFM
    if not ctx.passes_active_mass_worst_case:
        _add(
            "DFM_PROCUREMENT",
            "P0_CRITICAL" if not ctx.passes_active_mass_nom else "P1_HIGH",
            "Mass Budget & BOM",
            "Recover active mass margin under worst-case manufacturing tolerances",
            f"active_margin_nom={ctx.active_mass_margin_nom_kg:+.3f} kg, worst_max={ctx.active_mass_margin_worst_max_kg:+.3f} kg",
            "Upper-bound stacking factor, stack length, and resin pickup tolerances push active mass close to or over the limit.",
            [
                "Audit end-winding overhang reduction and lamination stacking-factor guarantee with core stamper.",
                "Weigh first-article lamination stack, magnets, and wound stator prior to housing assembly.",
            ],
            "Chief Engineer / Manufacturing",
        )
    if ctx.mass_declaration_band_pct > 3.0:
        _add(
            "DFM_PROCUREMENT",
            "P1_HIGH",
            "Mass Homologation / Tolerance",
            "Tighten weight-range scatter below +/-3% declaration band",
            f"mass_band=+/-{ctx.mass_declaration_band_pct:.2f}% (>3.0%)",
            "Wide tolerance band on copper end-turn growth, VPI resin pickup, or housing allowances exceeds +/-3% declaration target.",
            [
                "Control VPI impregnation resin mass via pre/post weight screening and tighten housing CNC wall tolerances.",
            ],
            "Manufacturing / Quality",
        )
    if ctx.overhead_estimate_fraction_of_dry > 0.15:
        _add(
            "NEXT_ITERATION",
            "P2_MEDIUM",
            "3D CAD / Mass Maturity",
            "Replace overhead-estimated housing/ancillary masses with detailed 3D CAD solids",
            f"overhead_estimate_share={ctx.overhead_estimate_fraction_of_dry*100:.1f}% (>15%)",
            "Housing, endbells, bearings, and busbars currently use parametric overhead ratios rather than final 3D CAD BOM weights.",
            [
                "Import exported STEP assembly into 3D mechanical CAD, design mounting flanges/cooling ports, and feed exact solid masses back into bom_and_mass.py.",
            ],
            "Mechanical CAD Lead",
        )
    if ctx.core_loss_build_factor > 1.2:
        _add(
            "VALIDATION_TEST",
            "P2_MEDIUM",
            "Core Loss Qualification",
            "Measure punched/wire-EDM stator core loss build factor via Epstein / ring test",
            f"core_loss_build_factor={ctx.core_loss_build_factor:.2f} (>1.20)",
            "Manufacturing edge damage and housing shrink-fit compressive stress strongly influence high-frequency core loss.",
            [
                "Perform wound toroidal ring test on laser/EDM/stamped stator core before and after housing shrink-fit.",
            ],
            "EM / Materials Lead",
        )

    # 6. Mandatory Prototyping & Next-Iteration Roadmap (Always Emitted)
    _add(
        "PROTOTYPING",
        "P1_HIGH",
        "Prototype Build & Sub-Assembly Coupons",
        "Execute staged prototype risk-reduction coupons before full A-sample build",
        "Standard Gate 7 Prototype Gate",
        "Coupon testing de-risks insulation PDIV, core loss build factor, and rotor containment before committing full A-sample hardware.",
        [
            "Build 1x stator motorette for PDIV, surge, thermal potting conductivity, and end-winding L_ew impedance check.",
            "Build 1x dummy/live rotor assembly for cold/hot spin-pit overspeed (1.2x N_max) and adhesive/sleeve witness test.",
            "Confirm first-article stator and rotor lamination stack k_st and dimensional CMM inspection against exported DXFs.",
        ],
        "Prototype Build Team",
    )
    _add(
        "VALIDATION_TEST",
        "P1_HIGH",
        "Dyno Characterization & MCU Calibration",
        "Validate 2D FEA flux_map_lut.csv and efficiency map on back-to-back dynamometer",
        "Standard Gate 7 Dyno Gate",
        "Empirical flux-linkage LUT calibration ensures accurate MTPA/MTPV and thermal derating in vehicle deployment.",
        [
            "Measure open-circuit back-EMF (amplitude, THD, d-axis alignment) across speed and temperature.",
            "Map steady-state (i_d, i_q) flux linkages and losses across full torque-speed envelope to reconcile against docs/flux_map_lut.csv.",
            "Execute controlled low-speed and high-speed ASC fault tests with phase current and shaft torque telemetry.",
        ],
        "Dyno Test & Controls Team",
    )
    _add(
        "NEXT_ITERATION",
        "P2_MEDIUM",
        "3D Multiphysics Handoff (EM / CHT CFD / Structural NVH)",
        "Close 2D-to-3D fidelity gaps during B-sample / Iteration-2 refinement",
        "Standard Gate 7 3D Handoff",
        "2D FEA + 11-node LPTN rely on analytical 3D end-turn L_ew/R_ew, axial magnet segmentation, and lumped HTCs.",
        [
            "3D EM FEA (ElmerFEM): refine end-winding inductance L_ew, end-plate eddy losses, and axial flux fringing.",
            "3D CHT CFD (OpenFOAM): validate oil spray/jacket HTCs, pressure drop, and top-bar slot hotspot gradients.",
            "3D Structural/Modal FEA (CalculiX): verify shrink-fit contact, housing modal frequencies, and radiated acoustic SPL.",
        ],
        "3D Simulation & Systems Team",
    )

    # Sort by priority then domain and assign clean sequential IDs
    raw.sort(key=lambda r: (_PRIORITY_ORDER[r.priority], r.category, r.domain))
    return [
        r.model_copy(update={"rec_id": f"REC-{idx:02d}"})
        for idx, r in enumerate(raw, start=1)
    ]
