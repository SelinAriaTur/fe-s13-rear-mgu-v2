# Baseline Requirements Master — `FE_S13_Rear_MGU_v2`

**Document Status:** `Baseline v1 (Draft — Stage 1)`  
**Machine Scope:** Radial-Flux Permanent Magnet Synchronous Machine (`radial_inner_rotor` | `radial_outer_rotor`)  
**Schema Contract:** `config/design_requirements.json` (v2.3, raw SI units)  
**Upstream Provenance:** `library_lock.json` (pinned snapshot from `EM-Design-Workflow`)

---

## 1. Governance & Source Precedence
1. **Living Specification:** This document records qualitative requirements, trade-off rationale, and citations.
2. **Source Precedence:** `1. Baseline_Requirements_Master` → `2. Official Technical Regulations & Customer Specs` → `3. Verified Supplier Datasheets`.
3. **Frozen Execution Contract:** Local Python sizing, LPTN, and FEA tools read strictly from `config/design_requirements.json` and `data/materials/`.

---

## 2. Operating Domain, Mission Duty Cycle & Inverter Interface
- **Speed Envelope:** Base speed `____` RPM | Max operating speed `____` RPM | Overspeed factor `____`
- **Power & Thermal Targets:** Continuous `____` kW | Peak drive `____` kW (`____` s pulse) | Peak regen `____` kW | Cold ambient floor `____` °C | Operating altitude `____` m (Paschen PDIV)
- **Weighted Mission Points:**
  | Point ID | Speed (RPM) | Torque (Nm) | Weight | Mode |
  | :--- | :---: | :---: | :---: | :---: |
  | `OP1` | | | | `drive` |
- **Vehicle Loss Penalty:** Mass-loss equivalence `____` kg/kW (`mass_equivalence_kg_per_kw_loss`)
- **Inverter Interface:** `V_dc_min` (sag) `____` V | `V_dc_nom` `____` V | `V_dc_max` `____` V | `I_max` `____` Arms | `I_cont` `____` Arms | `f_sw` `____` Hz | SVPWM `m_i_max` `____` | UCG Safe-State `____` | Min PDIV `____` V_pk

---

## 3. Physical Packaging Envelope
- **Max Package OD:** `____` mm (Housing / cooling jacket radial thickness: `____` mm → Max Active Core OD: `____` mm)
- **Max Axial Length:** `____` mm (Estimated end-winding overhang: `____` mm each side; non-active axial allowance for end-bells/bearings/seals/sensor: `____` mm)
- **Airgap & Mass Envelope:** Min mechanical airgap `____` mm | Max active mass `____` kg | Expected housing/shaft overhead ratio `____` (`housing_mass_overhead_ratio`) | Mass declaration tolerance `±____%`

---

## 4. Regulatory Compliance Matrix (Stage 1)
| Constraint ID | System Parameter / Domain | Exact Limit & Units | Exceptions / Conditions | Source & Citation |
| :--- | :--- | :--- | :--- | :--- |
| `REG-01` | | | | |

---

## 5. Locked Materials & Radial-Flux Topology (Stage 2 — Baseline v2)
- **Topology:** `flux_direction` / `rotor_type` / `winding_type` / `num_phases` / `winding_connection`
- **Stator Steel:** Grade, thickness, `k_st`, `core_loss_build_factor`, reference loss
- **Rotor Core & Shaft:** Core material (`is_magnetic`), shaft OD/ID, yield strength, CTE
- **Permanent Magnet:** Grade, `Br`/`HcJ` at 20 °C & `T_max`, `%/K` coefficients, axial segment length
- **Rotor Sleeve (if inner-rotor SPM):** Laminate allowable hoop stress, modulus, hoop CTE, max `T_g`
- **Winding & Cooling:** Conductor type, target `k_cu`, coolant type & inlet temp, max winding hotspot

---

## 6. Worst-Case Fault & Demagnetization Matrix (Stage 3)
| Case ID | Current Source | `i_d_pk_a` | `i_q_pk_a` | `T_rotor` (°C) | `T_stator` (°C) | Notes |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| `CASE-01` | `fixed_vector` | | | | | Peak motoring |
| `CASE-04` | `solve_transient_ode` | `null` | `null` | | | 3-ph ASC transient |

---

## 7. Design Freeze Summary (Stage 7 — Baseline v3)
- Final active, dry, wet & vehicle-effective mass (with RSS/worst-case weight range in `bom_and_mass_rollup.csv`), mission-weighted & peak efficiency, `docs/flux_map_lut.csv` SHA, `T_sc_pk` & demag margins, parametric CAD deliverables (`cad/step/*.step`, `cad/dxf/*.dxf`, `cad/cad_manifest.json`), prototyping/next-iteration recommendations, consolidated `design_report_v1.md`/`.pdf`, and 3D CAD/FEA/CFD handoff sign-off.

---

## Appendix A: Open Design Parameters for Stage 2
- Unconstrained radial-flux topology, stator/rotor/magnet/sleeve/conductor/cooling choices, and sweep variables pending Gate 2 lock (kept separate from Sections 5–7, which are populated in Stages 2, 3, and 7).
