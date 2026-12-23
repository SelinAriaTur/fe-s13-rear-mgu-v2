# Rear MGU Packaging, Kinematic & Mechanical Interface Assumptions (`FE_S13_Rear_MGU_v2`)

**Provenance Tag:** `[Engineering Assumption — Gate 1]`  
**Scope:** Substitutes for confidential **Spark Racing Technology** *Drawing 13* Rear Casing CAD (`SRT-00312449 Rev G.1`, referenced in `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 3.1.3, p. 12 & Drawing 13, p. 70) and proprietary transmission/chassis interface specifications.  
**Date:** 2026-12-23  
**Review Status:** Draft baseline for human review and sign-off at **Decision Gate 1**.

---

## Section 1 — Speed & Kinematic Envelope

| Schema Field / Parameter | Raw SI Value | Practical Equivalent / Range | Basis / Regulatory Alignment |
| :--- | :--- | :--- | :--- |
| `base_speed_rpm` | `785.4 rad/s` *(schema: `7500.0`)* | `7,500 rpm` *(band: `7,500–8,500 rpm`)* | Low-saliency SPM/Halbach CPSR `2.6–2.93`; aligns with rear traction limit at `~115–131 km/h` for `i_gbx ≈ 8.7:1` & `0.710 m` rear tyres |
| `max_operating_speed_rpm` | `2,303.8 rad/s` *(schema: `22000.0`)* | `22,000 rpm` *(trade band: `20,000–24,000 rpm`)* | Far below statutory FIA limit of `100,000 rpm` (`10,472.0 rad/s`, Tech Regs Art. 6.3.1, p. 20) |
| `overspeed_factor` | `1.20` *(dimensionless)* | `26,400 rpm` (`2,764.6 rad/s`) | Aligns with IEC 60034-1 Clause 9.7 (`1.20×`, 2 min) + slipstream + kerb-strike wheelspin transient headroom |
| **Single-Speed Gearbox Ratio (`i_gbx`)** | `8.7` *(dimensionless)* | `8.7:1` *(range: `8.5–8.8:1`)* | Single homologated ratio legal under Tech Regs Art. 9.3 (p. 30, max 6 ratios, 1 homologated set); maps `22,000 rpm` to `335–350 km/h` on `0.710 m` rear tyres (`Art. 13.8`, p. 36; circumference `2.2305 m`) |
| **Advisory Rotor Tip-Speed Ceiling** | `<= 200.0 m/s` at overspeed | Target `150–185 m/s` at `26,400 rpm` | Engineering guideline for containment-sleeve hoop stress, windage drag, and bearing DN control |

---

## Section 2 — Radial & Axial Packaging Envelope (Low-CG Single-Seater)

| Schema Field / Parameter | Raw SI Value | Practical Equivalent / Range | Basis / Notes |
| :--- | :--- | :--- | :--- |
| `max_outer_diameter_m` | `0.215 m` | `215.0 mm` *(range: `200–230 mm`)* | Low-CG envelope above `Z = 0` reference plane inside Spark Rear Casing Volume |
| `stator_housing_radial_thickness_m` | `0.010 m` | `10.0 mm` *(direct oil: `8–12 mm`; jacket: `12–16 mm`)* | Barrel radial wall separating package OD from active stator core OD |
| **Derived Max Active Stator Core OD** | `0.195 m` | `195.0 mm` *(range: `180–205 mm`)* | `max_outer_diameter_m - 2 × stator_housing_radial_thickness_m` |
| `max_axial_length_m` | `0.320 m` | `320.0 mm` *(range: `280–360 mm`)* | Longitudinal rear-casing MGU bay ahead of single-speed reduction gearbox & active differential |
| `non_active_axial_allowance_m` | `0.055 m` *(total both ends)* | `55.0 mm` total *(range: `45–65 mm`)* | End-shields, bearings, seals, max `2` angular position sensors (Tech Regs Art. 8.8.1, p. 24), balancing rings, HV terminal exit |
| **Derived Active Stack Budget** | `<= 0.205 m` *(with `0.030 m/side` overhang)* | `<= 205 mm` *(typical: `150–195 mm`)* | `max_axial_length_m - non_active_axial_allowance_m - 2 × end_winding_overhang` |
| `mechanical_airgap_min_m` | `0.0010 m` | `1.00 mm` *(range: `0.80–1.20 mm`)* | Minimum physical radial running clearance at hot overspeed (magnetic gap adds any rotor sleeve + optional stator-bore oil sleeve) |

---

## Section 3 — Mass, Balancing & Structural Mechanics Targets

| Schema Field / Parameter | Raw SI Value | Practical Equivalent / Range | Basis / Regulatory Alignment |
| :--- | :--- | :--- | :--- |
| `max_active_mass_kg` | `18.0 kg` | `18.0 kg` ceiling *(target: `14.0–16.0 kg` active)* | FIA imposes no standalone MGU mass cap — only `1,048 kg` car minimum incl. `82 kg` driver (Tech Regs Art. 5.1, p. 19) |
| `housing_mass_overhead_ratio` | `0.45` *(dimensionless)* | `45%` of active mass *(range: `35–55%`)* | Billet housing/cartridge + shaft + bearings/seals (`~20–26 kg` total dry MGU mass) |
| **Mass Declaration Tolerance** | `±0.03` *(fraction)* | `±3%` on parts `> 0.100 kg` (`100 g`) | `[FIA REG]` Tech Regs Art. 3.3 (p. 14) |
| **Rotor Balance Grade** | `ISO 21940-11 G2.5` | Target `G1.0` for `22,000–26,400 rpm` | Standard rigid-rotor high-speed traction balancing requirement |
| `sc_mech_safety_factor_min` | `1.25` *(dimensionless)* | `SF >= 1.25` under cold/hot peak SC torque $T_{\text{sc,pk}}$ | Structural survival for shaft torsion/bending, shrink-fits, adhesive & transient torsional crossings |
| `bearing_min_l10h_hours` | `1,080,000 s` *(schema: `300.0` h)* | `300 h` minimum $L_{10h}$ (`>= 10` seasons) | Permitted rolling/plain bearing types per Tech Regs Art. 9.1 (p. 30); conservative margin for sealed single-season MGU (`Sporting Regs Art. 18.3, 18.6`, pp. 23–24) |
| **Non-Variable Rotor Inertia** | `0 DOF` relative motion | Rigidly fixed rotor components | `[FIA REG]` Tech Regs Art. 6.3.1 (p. 20) |

---

## Section 4 — Parked for Stage 2 / Gate 2 (Appendix A)

The following internal engineering choices remain **OPEN** and are intentionally not frozen by this Gate 1 assumption spec:
- `machine_topology` (`flux_direction`, `rotor_type`, `winding_type`, `axial_skew_steps`)
- Stator core, rotor hub/core, shaft, housing, permanent magnet, and rotor containment sleeve material selections
- Rotor angular position sensor technology (max `2` sensors per MGU per Tech Regs Art. 8.8.1, p. 24)
- Bearing supplier/SKU selection (within permitted types under Tech Regs Art. 9.1, p. 30)
