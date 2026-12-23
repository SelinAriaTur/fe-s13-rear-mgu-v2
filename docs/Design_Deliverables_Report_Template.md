# Consolidated Electric Machine Design Report Template — `FE_S13_Rear_MGU_v2`

> **Usage:** Reference structure for Stage 7 final deliverables generated programmatically via `src/postproc/design_report.py` (`export_design_deliverables_package`), backed by `src/cad/` (`STEP` AP214 & `DXF` mm), `src/postproc/bom_and_mass.py`, and `src/postproc/recommendations.py`.

---

## 1. Document Control, Provenance & Executive KPI Scorecard
- **Report ID / Revision / UTC Date:** `RPT-<ID>` / `v1.0` / `<UTC_TIMESTAMP>`
- **Design Status / Gate 7 Readiness:** `DESIGN_FREEZE` | `READY_FOR_FREEZE` / `HOLD_OPEN_ISSUES`
- **Upstream Library Provenance:** `library_lock.json` (`EM-Design-Workflow` commit SHA + SHA-256 material lock)
- **Topology:** `radial_inner_rotor` | `radial_outer_rotor` | `spm_halbach` / `spm_radial` / `ipm_v` / `ipm_delta` / `ipm_flat`

| KPI | Target / Limit | Achieved (Nominal) | Range / Margin |
| :--- | :--- | :--- | :--- |
| Peak / Continuous Power | `____ kW` / `____ kW` | `____ Nm` @ `____ RPM` | Pulse `____ s`, Regen `____ kW` |
| Speed Envelope | Base `____` / Max `____ RPM` | Overspeed `____ RPM` | CPSR `____:1` |
| Mission / Peak Efficiency | Weighted Duty Cycle | `____%` | Peak `____%` |
| Active + Insulation Mass | `<= ____ kg` | `____ kg` | RSS `[min, max] kg`, WC max `____ kg` |
| Dry / Wet / `M_eff` Mass | System Rollup | `____ kg` dry / `____ kg` wet | `M_eff = ____ kg` (`±____%`) |
| Specific Power & Torque Density | Active / Dry | `____ kW/kg` (act.) / `____ kW/kg` (dry) | `____ Nm/L` (act.) / `____ Nm/L` (pkg) |

---

## 2. Key Design Requirements & Regulatory Compliance Matrix
- **DC-Link & Inverter Limits:** `V_dc_min`, `V_dc_nom`, `V_dc_max`, `m_i_max`, `f_sw`, `UCG safe-state`, `PDIV min`
- **Packaging & Thermal Limits:** `max_outer_diameter_m`, `stator_housing_radial_thickness_m`, `max_axial_length_m`, `t_ambient_min_c`, `min_steel_lamination_thickness_m`
- **Compliance Matrix:** `Constraint ID | Parameter | Required Limit | Achieved Value | Status (PASS/FAIL) | Source Citation`

---

## 3. Final Frozen Geometry & CAD Deliverables Manifest (`STEP` AP214 & `DXF`, mm)
- **Frozen Dimensions (`mm` & raw SI `m`):** Housing OD, Stator OD/ID, Rotor OD/ID, Shaft OD/ID/Length, Mechanical Air Gap, Bore Sleeve, Active Stack Length, `k_st`, DE/NDE End-Winding Overhang, Slot Depth/Tooth Width/Opening, Magnet Thickness/Pole Arc/Axial Segments, Sleeve Thickness, and Manufacturing Tolerances.
- **Exported CAD Package (`cad/cad_manifest.json`):**
  - `cad/step/stator_core.step`, `rotor_core.step`, `rotor_magnets.step`, `rotor_sleeve.step` (inner-rotor SPM), `rotor_shaft.step`, `winding_envelope.step`, `housing_envelope.step`, `motor_assembly.step` (`ISO-10303-21` AP214, `SI_UNIT(.MILLI.,.METRE.)`).
  - `cad/dxf/stator_lamination_2d.dxf`, `rotor_lamination_2d.dxf`, `magnet_segment_2d.dxf`, `motor_cross_section_2d.dxf` (`mm`, layered per subsystem).
  - Record solid/entity counts, OCC-measured volume (`cm^3`), bounding box (`mm`), SHA-256, and round-trip verification status.

---

## 4. Electromagnetic Performance, Winding & Loss Breakdown
- `k_w1`, series turns/phase, parallel paths, net `k_cu`, continuous/peak `J_cu`, `A_lin`, `A*J`, `B_gap,1`, `B_tooth`, `B_yoke`, torque ripple `%`, `psi_d`, `L_d`, `L_q`, `R_ew`, `L_ew`, top-layer `k_AC`, loss split (`Cu`, `Fe * build_factor`, `magnet eddy`, `sleeve eddy`, `windage + bearing`), Arkkio vs. Park consistency (`< 1%`), Gate 6 mesh convergence, and `docs/flux_map_lut.csv`.

---

## 5. Inverter Co-Design, Insulation PDIV & Controls Handoff
- Low-SOC `V_dc_min` SVPWM voltage headroom, rated `cos(phi)`, `f_sw / f_e_max`, ASC `I_ch`, cold/hot UCG `E_ll_pk` vs. `V_dc_max`, IEC 60034-18-41 surge PDIV margin, adiabatic pulse `Delta T_cu`, optional weighted MCU efficiency, and SiC bearing EDM mitigation.

---

## 6. Worst-Case Fault & Demagnetization Audit
- Mandatory fault table (`CASE-01`..`CASE-06`/`CASE-07`, hot & cold-soak `solve_transient_ode` peaks): `Case ID | Source | T_rot (C) | I_pk (A) | T_sc,pk (Nm) | min B_par (T) | H_k Margin (%) | SC Mech SF | Status`.

---

## 7. Coupled Thermal LPTN & Hydraulics Summary
- 11-node LPTN continuous, peak-pulse, 1-phase stall, and post-peak heat-soak-back temperatures vs. limits (`max_winding_hotspot_c`, `t_magnet_max_c`, sleeve `Tg`, bearing, adhesive), coolant outlet temperature, nominal & cold-soak `Delta P`, and Stage 6 FEA-to-LPTN closure status.

---

## 8. Mechanical Integrity, Rotordynamics & NVH Summary
- 4-corner orthotropic sleeve containment (`p_contact_min`, governing corner, hoop/radial delamination SF) or IPM bridge / outer-rotor ring Goodman SF, cold `T_sc_pk` shaft torsion & adhesive shear SF, `N_cr1` vs. `1.3x N_overspeed`, bearing `L10h`, dynamic air-gap closure `%`, and dominant NVH radial pressure mode `r` / modal separation.

---

## 9. DFM Tolerance Stack-Up & Pareto Optimization
- `Br_min` torque drop `%`, magnet `±2 deg` torque variance `%`, `10%` air-gap eccentricity UMP (`N`) and parallel-path EMF unbalance `%`, upper-bound `core_loss_build_factor` efficiency drop `%`, and NSGA-II Pareto trade-off summary.

---

## 10. Bill of Materials (BOM) & Weight-Range Rollup (`bom_and_mass_rollup.csv`)
- Component-level BOM (`BOM-01`..`BOM-13`) recording subsystem, material/grade, quantity, key dimensions (`mm`), manufacturing process, `min / nom / max` mass (`kg`), and `mass_basis` (`cad_solid_volume` | `analytical_geometry` | `supplier_datasheet` | `overhead_estimate`).
- Rolled-up **RSS** and **Worst-Case Arithmetic** tiers: Active EM, Active + Insulation (checked against `max_active_mass_kg`), Dry Assembly, Wet Assembly, and Vehicle Effective Mass `M_eff`, plus `±%` mass declaration band.

---

## 11. Prototyping Plan & Next Design Iteration Recommendations (`P0` / `P1` / `P2`)
- Quantitative margin-triggered recommendations (`REC-01`, ...) with category (`PROTOTYPING`, `NEXT_ITERATION`, `VALIDATION_TEST`, `DFM_PROCUREMENT`), priority, trigger metric, rationale, concrete action items, and target owner.
- Standard staged coupon sequence: motorette PDIV & ring-core loss test, rotor spin-pit overspeed & adhesive shear test, back-to-back dyno `flux_map_lut.csv` & ASC validation, and 3D EM / CHT CFD / structural NVH handoff.

---

## 12. Baseline v3 Freeze Block & Gate 7 Sign-Off
- **Assumed Engineering Defaults Table:** Populated via `collect_report_assumptions(lptn_params.assumptions, windage_assumptions, shaft_assumptions, bom.assumptions)` recording parameter name, value, raw SI unit, and fallback provenance/reason across LPTN, windage, shaft/rotordynamics, and BOM.
- Objective Gate 7 Pass/Fail/Pending table + MCU controls LUT (`docs/flux_map_lut.csv`) and CAD (`cad/step/*.step`, `cad/dxf/*.dxf`, `cad/cad_manifest.json`) handoff confirmation.
