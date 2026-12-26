# Baseline Requirements Master — `FE_S13_Rear_MGU_v2`

**Document Status:** `Baseline v3 (Stage 7 Case-Study Snapshot — HOLD_OPEN_ISSUES; REG-09 & REG-17 Open WAIVER_REQ; REG-33 FAIL)`  
**Machine Scope:** Radial-Flux Permanent Magnet Synchronous Machine (`radial_inner_rotor`)  
**Schema Contract:** `config/design_requirements.json` (v2.3, raw SI units)  
**Upstream Provenance:** `library_lock.json` (pinned snapshot from `EM-Design-Workflow`)

> **Case-Study Caveat (Missing P0 Datasheets):** This baseline locks the **Primary Architecture & Materials** for a **case-study engineering execution**. Because several supplier-restricted `P0` datasets cannot be obtained at this time (VAC `> 1,000 Hz` Co-Fe simulation files, `RECOMA 35E` sub-`20 °C` curve, finished BMI/CE CFRP laminate orthotropic TDS, `Castrol ON DC 15` multi-temperature `rho/cp/k/mu` table, `> 200 °C` adhesive oil-aging & `G_adh(T)` curve, and `d = 35–40 mm` SKF hybrid bearing `k_r` / `n_lim` SKU sheet), those specific fields carry explicit **`[Case Study Assumption]`** tags below. **An actual race-car homologation / production build MUST replace every `[Case Study Assumption]` with measured supplier test data before hardware release.**

---

## 1. Governance & Source Precedence
- Document Status: `Baseline v3 (Stage 7 Complete)`
- Living Specification: Records qualitative requirements, trade-off rationale, and citations.
- Source Precedence: `1. Baseline_Requirements_Master -> 2. Official Technical Regulations & Customer Specs -> 3. Verified Supplier Datasheets.`
- Frozen Execution Contract: Local Python sizing, LPTN, and FEA tools read strictly from `config/design_requirements.json` (Schema v2.3, raw SI units) and `data/materials/`.

---

## 2. Operating Domain, Mission Duty Cycle & Inverter Interface
> Grounded strictly in active files under `docs/references/regulations/` and `docs/references/assumptions/` (`docs/references/rejected/` ignored). Assumption-backed entries are tagged `[Engineering Assumption — Gate 1]`; unspecified items are marked `NOT DEFINED IN SOURCES`.

- **Homologation & Season Allocation Limits:**
  - Strictly `1` rear MGU (sprung mass, wholly inside survival cell or rear main structure), `1` single differential (no torque vectoring), `<= 6` reduction gear ratios (`1` homologated set), reverse gear mandatory (`FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.1, p. 20; Art. 9.1, 9.3, 9.4, 9.5, p. 30).
  - `1` rear MGU / `1` rear MCU / `1` rear GBX per car per season + `2` Floating Spares each per competitor, FIA-sealed (`20`-place grid penalty beyond allocation) (`FIA_FE-Sporting-Regulations_2026-2027.pdf`, Art. 18.3–18.4, 18.6, 18.8–18.9, pp. 23–24).
  - `1` Car homologation valid Seasons 13–16 with `1` MGU Kit Token upgrade across Seasons 14–16 (`FIA_FE-Manufacturer-Registration-Procedure_S13-16-V3.pdf`, Art. 9.8, p. 13).
  - Manufacturer Perimeter customer selling price cap `<= €575,000` excl. VAT (S13), spare parts catalogue `<= 135%`, Mandatory Services `<= €726,000/season` (indexed G7 IMF CPI from S14) (`FIA_FE-Manufacturer-Registration-Procedure_S13-16-V3.pdf`, Art. 6.7, 6.9, 6.10, 6.12, 6.13, pp. 8–10). Annual Manufacturer R&D cost-cap ceiling (*FIA FE Financial Regulations*): `NOT DEFINED IN SOURCES`.
- **Speed Envelope:** Base speed `7,500 rpm` (`785.4 rad/s`; band `7,500–8,500 rpm`) | Max operating speed `22,000 rpm` (`2,303.8 rad/s`; band `20,000–24,000 rpm`; statutory FIA cap `<= 100,000 rpm` / `10,472.0 rad/s`, `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.3.1, p. 20) | Overspeed factor `1.20` (`26,400 rpm` / `2,764.6 rad/s`) | Single-speed reduction `i_gbx = 8.7:1` (`8.5–8.8:1`) on `0.710 m` rear tyres (`FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 13.8, p. 36) | Advisory rotor tip speed `<= 200.0 m/s` at overspeed (`[Engineering Assumption — Gate 1]`, `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 1).
- **Power, Energy & Thermal Targets:**
  - Continuous active power `180,000 W` (`180 kW`; range `160–200 kW`) | Peak pulse duration `10.0 s` (`3–5 s` regen) (`[Engineering Assumption — Gate 1]`, `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 1).
  - Peak drive `<= 350,000 W` (`350 kW` RESS DC cap / `~334.4 kW` shaft out) | Peak regen `<= 350,000 W` (`350 kW` RESS DC cap / `~366.3 kW` shaft in — **governing torque/current sizing corner**) | Race net traction energy `<= 51.25 kWh` (`184.5 MJ`) + `<= 3.50 kWh` Pit Boost + `<= 1.20 kWh` DC-DC (`<= 3.0 kW` green / `<= 1.2 kW` FCY-SC) (`FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.4–7.5, pp. 21–22; `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 1).
  - Cold-soak ambient floor `t_ambient_min_c = -20.0 °C` (`253.15 K`; `0–5 °C` cold-track fluid start), anchored to mandatory `-20 °C to +150 °C` HV cable & connector service rating (`FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.4.1k, p. 14; C.14i, p. 20; `[Engineering Assumption — Gate 1]`, `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4).
  - Hot ambient `t_ambient_max_c = 45.0 °C` (`318.15 K`) track / `80.0 °C` (`353.15 K`) rear bay (`[Engineering Assumption — Gate 1]`, `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4).
  - Operating altitude `operating_altitude_m = 2,400.0 m` (`76,000 Pa` / `760 mbar`, Paschen PDIV & radiator air-density derating; Mexico City E-Prix) (`[Engineering Assumption — Gate 1]`, `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4; `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 2 & Sec. 5.2).
- **Weighted Mission Points (`[Engineering Assumption — Gate 1]`, `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 2):**
  | Point ID | Speed (RPM) | Torque (Nm) | Weight | Mode |
  | :--- | :---: | :---: | :---: | :---: |
  | `OP1_LAUNCH_EXIT` | `8,000` (`837.8 rad/s`) | `+415.0` (`+347,670 W`) | `0.08` | `drive` |
  | `OP2_RACE_ACCEL` | `13,000` (`1,361.4 rad/s`) | `+190.0` (`+258,658 W`) | `0.20` | `drive` |
  | `OP3_CRUISE_EM` | `16,500` (`1,727.9 rad/s`) | `+65.0` (`+112,312 W`) | `0.27` | `drive` |
  | `OP4_TOP_SPEED_FW` | `21,000` (`2,199.1 rad/s`) | `+135.0` (`+296,881 W`) | `0.05` | `drive` |
  | `OP5_PEAK_REGEN` | `14,500` (`1,518.4 rad/s`) | `-230.0` (`-349,240 W`) | `0.14` | `regen` |
  | `OP6_LIFT_REGEN` | `9,500` (`994.8 rad/s`) | `-80.0` (`-79,587 W`) | `0.26` | `regen` |
  *(Check: weights sum to **`1.00`** — `0.60` drive / `0.40` regen; 45-min rear net energy `41.35 kWh`, weighted `RMS = 222.7 kW`.)*
- **Vehicle Loss Penalty:** `mass_equivalence_kg_per_kw_loss = 4.0 kg/kW` (`4.0 × 10^-3 kg/W`; range `3.0–6.0 kg/kW`) (`[Engineering Assumption — Gate 1]`, `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 3).
- **Inverter Interface:**
  - `V_dc_min` (sag) `620.0 V` (`580–650 V`; BMS hard cut-off `450 V`) `[Engineering Assumption — Gate 1]` | `V_dc_nom` `820.0 V` (`750–820 V`) `[Engineering Assumption — Gate 1]` | `V_dc_max` `1,000.0 V` (`FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.6, p. 22 — **MGU phases exempt**; `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.12, p. 19).
  - External DC-link capacitance `<= 0.001 F` (`<= 1 mF`, `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.1, p. 21) | Non-MGU DC-bus load `>= 255 Ω` (`Art. 6.3.2, p. 20`) | Active bus discharge `< 60 V` within `2 s` (`FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.12, p. 19).
  - `num_phases ∈ {3, 6}` (both `3`-phase and asymmetric `6`-phase `30°` in scope per `REG-23`) | `I_max` `380.0 A_rms` (`537.4 A_pk`) & `I_cont` `230.0 A_rms` (`325.3 A_pk`) for 6-phase *(updated v2.1 from `340/195 A_rms`; thermally validated on `Wolfspeed CAS380M17HM3` with `f_sw·E_sw` + `R_th,jc + R_th,cf`: `T_vj = 82.5–86.7 °C` cont, `118.6–131.4 °C` 10 s peak)* | `f_sw` `20,000.0 Hz` (`20–24 kHz`; `min_pwm_to_fund_ratio >= 12.0`) | SVPWM `m_i_max = 0.95` (`V_ll_pk = 589.0 V`, `V_ph_pk = 340.1 V`, `V_ph_rms = 240.5 V` @ `620 V`) | `min_power_factor_rated = 0.88` (`[Engineering Assumption — Gate 1/v2.1]`, `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 9).
  - **UCG Safe-State:** `active_short_circuit` (`ASC`) (`[Engineering Assumption — Gate 1]`, principal-engineer decision, `REG-17`).
  - **Min PDIV Floor:** `pdiv_min_v_pk = 2,900.0 V_pk` (`2,500–3,200 V_pk`, `max_voltage_overshoot_factor = 1.6`) (`[Engineering Assumption — Gate 1]`, `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 9).
  - **Optional Inverter Loss Parameters (`inverter_loss_model`):** `NOT DEFINED IN SOURCES` (parked in Appendix A for Stage 2 / Gate 2 SiC module selection).
- **Cooling Medium Restrictions:** Phase-change cooling **forbidden** in Manufacturer Perimeter except `<= 0.200 kg` (`<= 200 g`) total per car inside electronic boxes (`FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 1.72, p. 9; Art. 6.5.1, p. 20); PFAS / fluorinated dielectric fluids (3M Novec, Fluorinert, PFPE, HFE) banned by project policy (`[Engineering Assumption — Gate 1]`, `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4); nominal sidepod radiator coolant inlet boundary `60.0–65.0 °C` (`333.15–338.15 K`) at `45 °C / 2,400 m` (`[Engineering Assumption — Gate 1]`, `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4).

---

## 3. Physical Packaging Envelope
- **Max Package OD (`max_outer_diameter_m`):** `0.215 m` (`215.0 mm`; range `200–230 mm`) | **Housing / cooling jacket radial thickness (`stator_housing_radial_thickness_m`):** `0.010 m` (`10.0 mm`; direct oil `8–12 mm`, jacket `12–16 mm`) → **Max Active Core OD:** `0.195 m` (`195.0 mm`; range `180–205 mm`) (`[Engineering Assumption — Gate 1]`, `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 2; must respect FIA Drawing 13 Manufacturer Volumes per `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 3.1.3–3.1.4, pp. 12–13 & Drawing 13, p. 70).
- **Max Axial Length (`max_axial_length_m`):** `0.320 m` (`320.0 mm`; range `280–360 mm`) | **Estimated end-winding overhang:** `0.030 m` (`30.0 mm`) each side (`0.060 m` total, provisional) | **Non-active axial allowance (`non_active_axial_allowance_m`):** `0.055 m` (`55.0 mm` total both ends; range `45–65 mm` for end-shields, bearings, seals, max `2` angular sensors per `Art. 8.8.1, p. 24`, balancing rings, HV terminal exit) → **Derived max active stack length `L_stk <= 0.205 m` (`205 mm`)** (`[Engineering Assumption — Gate 1]`, `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 2).
- **Airgap & Mass Envelope:** Min mechanical airgap `0.0010 m` (`1.00 mm`; range `0.80–1.20 mm`) | Max active mass `24.0 kg` soft screening ceiling *(updated v2.1 from `18.0 kg` so `M_eff` selects the true vehicle-level optimum)* | Expected housing/shaft overhead ratio `0.45` (`housing_mass_overhead_ratio`, range `0.35–0.55` → `~20–26 kg` total dry MGU) (`[Engineering Assumption — Gate 1]`, `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 2–3) | Complete car min mass `>= 1,048.0 kg` incl. `>= 82.0 kg` driver, `44–46%` front split (`FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 5.1–5.2, p. 19) | Parts catalogue mass declaration tolerance **`±3%`** for parts `> 0.100 kg` (`> 100 g`) (`FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 3.3, p. 14).
- **Structural & Rotordynamics Targets:** `0 DOF` non-variable rotor inertia (`FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.3.1, p. 20) | `sc_mech_safety_factor_min = 1.25` under cold/hot $T_{\text{sc,pk}}$ | Rotor balance `ISO 21940-11 G2.5` (target `G1.0`) | `bearing_min_l10h_hours = 300.0 h` (`1,080,000 s`; permitted bearing types per `Tech Regs Art. 9.1, p. 30`) (`[Engineering Assumption — Gate 1]`, `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 3).

---

## 4. Regulatory Compliance Matrix (Stage 1)
> Extracted strictly from active files in `docs/references/regulations/` and `docs/references/assumptions/` (`docs/references/rejected/` ignored). Items sourced from Gate 1 assumption specs are tagged `[Engineering Assumption — Gate 1]`; unspecified items are marked `NOT DEFINED IN SOURCES`.

| Constraint ID | System Parameter / Domain | Regulatory / Engineering Limit (Exact Value and Units) | Permissible Exceptions or Conditions | Document Source & Article/Page Citation |
| :--- | :--- | :--- | :--- | :--- |
| `REG-01` | Statutory Max Rear MGU Rotor Speed | `<= 100,000 rpm` (`<= 10,472.0 rad/s`) | No exceptions | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.3.1, p. 20 |
| `REG-02` | Operating Speed Envelope (`max_operating_speed_rpm`, `base_speed_rpm`) | `max_operating_speed_rpm = 22,000 rpm` (`2,303.8 rad/s`; band `20,000–24,000 rpm`); `base_speed_rpm = 7,500 rpm` (`785.4 rad/s`; band `7,500–8,500 rpm`); single-speed reduction `i_gbx = 8.7:1` (`8.5–8.8:1`) on `0.710 m` rear tyres | `[Engineering Assumption — Gate 1]` — FIA regs impose no base/operating speed target below `100,000 rpm` | `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 1; `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 13.8, p. 36 |
| `REG-03` | Overspeed Test Factor (`overspeed_factor`) | `1.20` (`26,400 rpm` / `2,764.6 rad/s` at `22,000 rpm` max operating speed) | `[Engineering Assumption — Gate 1]` — aligned with IEC 60034-1 Clause 9.7 (`1.20×`, 2 min); full licensed IEC 60034-1 PDF not in active corpus | `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 1 |
| `REG-04` | Rotor Tip-Speed Ceiling | `<= 200.0 m/s` advisory ceiling at overspeed (target `150–185 m/s` at `26,400 rpm`) | `[Engineering Assumption — Gate 1]` — FIA regs define no rotor tip-speed limit | `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 1 |
| `REG-05` | Non-Variable Rotor Inertia | `0 DOF` relative motion among rotor components; inertia magnitude: `NOT DEFINED IN SOURCES` | No exceptions; rigid assembly required | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.3.1, p. 20 |
| `REG-06` | Structural SC Survival, Balancing & Bearing Life | `sc_mech_safety_factor_min = 1.25` under cold/hot $T_{\text{sc,pk}}$; rotor balance `ISO 21940-11 G2.5` (target `G1.0`); `bearing_min_l10h_hours = 300.0 h` (`1,080,000 s`) | `[Engineering Assumption — Gate 1]` — gearbox/MGU bearings must be ball, cylindrical roller, toroidal, or plain per FIA Tech Regs | `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 3; `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 9.1, p. 30 |
| `REG-07` | Maximum Car / DC-Bus Voltage (`v_dc_bus_max_v`) | `<= 1,000.0 V DC` at all times on Power Bus / car (Voltage Class B: `> 60 V DC` / `> 30 V AC rms`) | **Exception: MGU phases are explicitly exempt from the `1,000 V` limit** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.6, p. 22; `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.12, p. 19; `FIA_Appendix-J-Art-251-Classification-and-Definitions_2027.pdf`, Art. 251-3.1.10, p. 13 |
| `REG-08` | Nominal & Low-SOC Loaded DC-Bus Voltage (`v_dc_bus_nominal_v`, `v_dc_bus_min_v`) | `v_dc_bus_nominal_v = 820.0 V` (`750–820 V`); `v_dc_bus_min_v = 620.0 V` (loaded low-SOC sag band `580–650 V`; absolute BMS cut-off `450 V`) | `[Engineering Assumption — Gate 1]` — confidential Podium AT Manufacturer Data Package unavailable | `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 2, Sec. 4.3, Sec. 9 |
| `REG-09` | SVPWM Modulation Ceiling, Switching Freq., Phase Current & PF | `inverter_modulation_index_max = 0.95` (`V_ll_pk = 589.0 V`, `V_ph_pk = 340.1 V`, `V_ph_rms = 240.5 V` @ `620 V`); `f_switching_pwm_hz = 20,000.0 Hz` (`20–24 kHz`); `min_pwm_to_fund_ratio = 12.0`; `i_phase_max_arms = 380.0 A` / `i_phase_cont_arms = 230.0 A` (6-ph; updated v2.1 for `CAS380M17HM3` AC/switching `T_vj <= 131.4 °C`); `min_power_factor_rated = 0.88` | `[Engineering Assumption — Gate 1/v2.1]` — linear SVPWM ceiling `1.0`, six-step ceiling `1.1027` | `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 9 |
| `REG-10` | External DC-Link Capacitance & Non-MGU Bus Load | External capacitor to RESS `<= 0.001 F` (`<= 1 mF`) per rear PWT, per front PWT, and per DC-DC function; equivalent resistance of all non-MGU devices on DC power bus `>= 255 Ω` at all times | No exceptions (prohibits low-ohm braking choppers) | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.1, p. 21; Art. 6.3.2, p. 20 |
| `REG-11` | Active Bus Discharge & GCB Isolation | Power Bus capacitors `< 60 V` within `2 s` after disconnection of all energy sources; GCB isolates both `+Ue`/`-Ue` poles inside RESS via `>= 2` independent systems (`>= 1` manual + `>= 1` automatic), `< 30 s` hard timeout when moving; control electronics alive `>= 15 min` post-GCB | Active discharge disabled while vehicle is moving with regen available | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 8.4, 8.6, pp. 23–24; `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.4.1g, p. 14; C.12, p. 19; C.17–C.18 Table 2, p. 21; `FIA_Appendix-J-Art-253-Safety-Equipment_2027.pdf`, Art. 253-18, p. 20 |
| `REG-12` | HV Isolation Resistance & Continuous Surveillance | `>= 100 Ω/V` DC (`>= 100 kΩ` @ `1,000 V`) and `>= 500 Ω/V` AC (`>= 500 kΩ` @ `1,000 V`); component-level wet test `>= 500 Ω/V` at `>= 100 V DC`; continuous on-board IMD monitoring (CAN to FIA logger) | Combined AC+DC bus may meet `>= 100 Ω/V` instead of `>= 500 Ω/V` if additional AC single-fault barrier (e.g., robust motor housing / double insulation) is applied | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 8.8.4, p. 25; Art. 8.17–8.19, p. 27; `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.9–C.10, pp. 18–19; C.15d, p. 20; `UNECE_UN-Regulation-No-100-Electric-Power-Train_05-Series-OJ-L-2026-1695.pdf`, para. 5.1.3.1–5.1.3.2, p. 12 |
| `REG-13` | Equipotential Bonding, Touch Voltage & Capacitive Coupling | Bonding resistance `<= 0.1 Ω` between simultaneously touchable exposed conductive parts (`< 0.1 Ω` @ `>= 0.2 A` per UN R100); touch voltage `<= 60 V DC` / `<= 30 V AC rms`; DC capacitive coupling energy `< 0.2 J` at max working voltage; AC body current `<= 5 mA`; bond resistor `>= 500 Ω/V` | Tech Regs Art. 8.15 exempts App. J Art. 266-C.7e (`253-18.7e`) | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 8.15–8.16, p. 27; `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.6.1, p. 16; C.7b/d, C.8, p. 18; `UNECE_UN-Regulation-No-100-Electric-Power-Train_05-Series-OJ-L-2026-1695.pdf`, para. 5.1.2.2, p. 11 |
| `REG-14` | Ingress Protection, HV Connectors & Clearance/Creepage | Equipment `>= IP55` (ISO 20653); HV connectors `>= IP65` mated / `IP2X` unmated (Tech Regs) and `IP67` mated / `IP66` de-mated contact-to-cable (App. J); withstand `1.5 kV @ 98% RH` & `5.0 kV @ 40% RH`; HVIL leading contacts (`< 2 s` discharge); IEC 60664-1 clearance/creepage (electrolyte leakage: `> 0.25 U + 5 mm` terminal-to-terminal, `>= 0.125 U + 5 mm` live-to-chassis, clearance `>= 2.5 mm`); orange HV jacket (`Munsell 8.75R5.75/12.5`) + grounded shield/sense wire (`> 30 mA`) | Snatch-free breakaway waived for components inside survival cell (App. J Art. 266-C.14k exception) | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.2, p. 21; Art. 8.22–8.24, p. 27; Art. 16.4, p. 50; `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.2b, C.3, p. 13; C.4.2, p. 14; C.13–C.14, p. 20 |
| `REG-15` | Partial Discharge Inception Voltage Floor (`pdiv_min_v_pk`) | `>= 2,900.0 V_pk` at sea-level room temperature (range `2,500–3,200 V_pk`; `max_voltage_overshoot_factor = 1.6`) | `[Engineering Assumption — Gate 1]` — licensed IEC 60034-18-41 full standard not in active corpus; FIA regs specify no numeric PDIV floor | `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 9 |
| `REG-16` | Operating Altitude (`operating_altitude_m` / Paschen Derating) | `2,400.0 m` (`76,000 Pa` / `760 mbar` barometric floor; ~22% Paschen PDIV drop & ~24% radiator air-density reduction) | `[Engineering Assumption — Gate 1]` — derived from Gen4 ITT Art. 6k (covers Mexico City E-Prix at `2,240–2,285 m`); not defined in FIA Tech Regs | `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4; `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 2 & Sec. 5.2 |
| `REG-17` | UCG Safe-State Strategy & Fault Shutdown (`ucg_safe_state`) | `ucg_safe_state = active_short_circuit` (`ASC`). Related hard bounds: MCU must detect major faults (short circuits, over/under voltage) & shut down drivetrain; single-locked-wheel stability via single differential; DC bus `<= 1,000 V` with `<= 1 mF` rear cap | `[Engineering Assumption — Gate 1]` — Principal-engineer baseline decision; low-speed ASC braking peak and hot/cold short-circuit demag survival to be verified in Stages 5–6 | `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.5, p. 15; C.6, p. 16; `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.1, p. 21; Art. 7.6, p. 22; `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 8–9 |
| `REG-18` | Minimum Electrical Steel Lamination Thickness (`min_steel_lamination_thickness_m`) | `>= 5.0 × 10^-5 m` (`>= 0.05 mm`) used in any part of the rear MGU | No exceptions | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.3.1, p. 20 |
| `REG-19` | Magnet Lamination / Segmentation Rules (`axial_segment_length_m`) | Minimize `axial_segment_length_m` to the **minimum allowed** (regulatory lamination floor `>= 5.0 × 10^-5 m` / `>= 0.05 mm` and practical sintered-magnet manufacturability / bond-line packing-factor minimum) to minimize rotor eddy-current loss and maximize efficiency; no regulatory ban on axial/circumferential magnet segmentation | `[Engineering Assumption — Gate 1]` — Must respect `>= 0.05 mm` lamination floor and `0 DOF` non-variable rotor inertia; exact manufacturable `axial_segment_length_m` (typically `1.0–4.0 mm` for laminated sintered Sm2Co17/NdFeB) to be locked from supplier datasheets in Stage 2 / Gate 2 | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.3.1, p. 20; Art. 17.1, p. 52 |
| `REG-20` | Internal MGU / Magnet / Electrical Material Exemptions & Commercial Availability | All internal MGU, MCU, and RESS elements (plus seals, fluids, coatings, adhesives, thermal insulation) exempt from structural permitted-material caps — no ban on Co-Fe, NdFeB, or Sm2Co17 | Must be commercially available non-exclusively under normal commercial terms; exclusive MCU power-module supplier contracts forbidden (except in-house modules) | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 17.1, p. 52; Art. 6.3.2, p. 20 |
| `REG-21` | External / Structural Metallic & Composite Material Caps | Metallic specific yield modulus `<= 40 GPa/(g/cm³)` (FIA Test Proc. 03/02); Mg sheet `>= 3 mm`; Cu-Be `<= 2.5%` wt Be; Ni alloys `50% < Ni < 69%`; Ti forbidden on `< 15 mm` male fasteners (excl. common package); PAN CFRP tensile modulus `<= 550 GPa`, density `<= 1,920 kg/m³` (`1.92 g/cm³`), UD/planar prepreg, no CNTs, matrix strictly epoxy / cyanate ester / bismaleimide | Phenolic/PU/polyester/polyimide matrices restricted to front/rear/side impact or intrusion structures; 3D preforms & Z-pinning permitted (no 3D weaves/stitched fabrics) | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 17.1, pp. 52–53 |
| `REG-22` | Manufacturer Perimeter Price Cap & R&D Cost-Cap Rules | Manufacturer Perimeter customer selling price cap `<= €575,000` excl. VAT (S13: MGU, MCU, GBX, Casing/Susp., E&E, Hydraulics); spare parts catalogue `<= 135%` of selling price; Mandatory Services `<= €726,000/season`; Annual Manufacturer R&D cost-cap ceiling: `NOT DEFINED IN SOURCES` | Price caps indexed annually from S14 via G7 IMF CPI; FIA FE Financial Regulations PDF not in active corpus | `FIA_FE-Manufacturer-Registration-Procedure_S13-16-V3.pdf`, Art. 6.7, 6.9, 6.10, 6.12, 6.13, pp. 8–10 |
| `REG-23` | Phase-Count Limits (`num_phases`, `winding_connection`) | `num_phases ∈ {3, 6}` — both `3`-phase and asymmetric `6`-phase (`30°` shift) machines are in scope; no FIA regulatory limit on MGU phase count | `[Engineering Assumption — Gate 1]` — Both `3`-phase and `6`-phase architectures evaluated in Stage 2 trade-off (`Prompt 2.2`) before locking final `num_phases` and `winding_connection` at Gate 2 (Appendix A) | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.1, 6.3.1, p. 20; `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 9 |
| `REG-24` | Rotor Position & MGU Temperature Sensors | Max `2` angular position sensors per MGU; all MGU & fluid temp sensors must be **contact** sensors; hydraulic pressure sensor `VariOhm EPT1200-K-25000-B5E` & direct proportional valves `MOOG E242/E245` | All fitted sensors must be homologated and permanently fitted; direct vehicle-speed sensors (GPS/radar/Pitot) outside common package forbidden; speed/torque sent via CAN per FIA `.dbc` | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 8.8.1, 8.8.4, pp. 24–25; `FIA_Technical-List-112-FE-Gen4-Sensors-and-Valves_v00-2025-06-04.pdf`, p. 1 |
| `REG-25` | Rear Powertrain Count, Gearbox, Differential & Braking | Strictly `1` rear MGU (sprung mass, wholly inside survival cell / rear main structure); `1` single differential (no torque vectoring); `<= 6` reduction gear ratios (`1` homologated set); reverse gear mandatory; no opposite torque demands between axles; braking prevails over acceleration | Single hydraulic/electrical diff lock allowed (`<= 130 bar` rel. if hydraulic) | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 2.3, p. 10; Art. 6.1, p. 20; Art. 9.1, 9.3, 9.4, 9.5, p. 30; Art. 11.2, p. 33 |
| `REG-26` | Season Allocation, FIA Sealing & Homologation Cycle | `1` rear MGU, `1` rear GBX, `1` rear MCU per car/season + `2` Floating Spares each per competitor (FIA-sealed); `1` Car homologation valid Seasons 13–16 with `1` MGU Kit Token upgrade across S14–S16 | Exceeding season allocation incurs `20`-place grid penalty; Floating Part definitively allocated after `25` working days if not returned | `FIA_FE-Sporting-Regulations_2026-2027.pdf`, Art. 18.3–18.4, 18.6, 18.8–18.9, pp. 23–24; `FIA_FE-Manufacturer-Registration-Procedure_S13-16-V3.pdf`, Art. 9.8, p. 13 |
| `REG-27` | Phase-Change Cooling Ban & Stationary Conditioners | Phase-change cooling (solid–liquid–gas state change) **forbidden** within Manufacturer Perimeter | Exception: `<= 0.200 kg` (`<= 200 g`) total per car inside electronic boxes only; blanking devices allowed; external conditioners/blowers only when stationary (removed at 5-min grid signal); dry ice only in basket when stationary | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 1.72–1.73, p. 9; Art. 6.1, 6.5.1, p. 20; `FIA_FE-Sporting-Regulations_2026-2027.pdf`, Art. 17.11a, p. 23; Art. 23.2, p. 29; Art. 26.4, 26.6, pp. 33–34 |
| `REG-28` | Fluorinated / PFAS Dielectric Fluid Restriction | PFAS / fluorinated dielectric fluids (3M Novec, Fluorinert, PFPE, HFE) banned by project policy (not banned by FIA Tech Regs) | `[Engineering Assumption — Gate 1]` — aligned with Dec 2025 3M exit & EU REACH/ECHA universal PFAS restriction; favors PFAS-free synthetic ester or PAO | `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4; `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 5.2 |
| `REG-29` | Maximum Coolant Inlet Temperature Boundary | `60.0–65.0 °C` (`333.15–338.15 K`) nominal sidepod radiator inlet at `45 °C / 2,400 m` | `[Engineering Assumption — Gate 1]` — FIA sets no numeric MGU coolant inlet limit; `cooling_method` & `coolant_type` parked for Stage 2 / Gate 2 | `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4 |
| `REG-30` | Cold-Soak Floor (`t_ambient_min_c`) & Hot Ambient (`t_ambient_max_c`) | `t_ambient_min_c = -20.0 °C` (`253.15 K`) cold soak (`0–5 °C` cold-track fluid start); `t_ambient_max_c = 45.0 °C` (`318.15 K`) track / `80.0 °C` (`353.15 K`) rear bay | `[Engineering Assumption — Gate 1]` — cold floor anchored to mandatory `-20 °C to +150 °C` HV cable & connector service rating | `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.4.1k, p. 14; C.14i, p. 20; `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4 |
| `REG-31` | Vehicle Minimum Mass, Distribution & Parts Mass Tolerance | Complete car `>= 1,048.0 kg` (incl. `>= 82.0 kg` driver + seat + gear); `44–46%` front mass distribution; parts catalogue mass tolerance `±3%` for parts `> 0.100 kg` (`> 100 g`) | No exceptions | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 3.3, p. 14; Art. 5.1–5.2, p. 19 |
| `REG-32` | Active MGU Mass Cap & Housing Mass Overhead | `max_active_mass_kg = 24.0 kg` soft screening ceiling (updated v2.1 from `18.0 kg` so `M_eff` selects the optimum); `housing_mass_overhead_ratio = 0.45` (`0.35–0.55`) | `[Engineering Assumption — Gate 1/v2.1]` — FIA imposes no standalone MGU mass cap | `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 3 |
| `REG-33` | Package OD, Housing Radial Allowance, Axial Length & Mechanical Airgap | Must respect Drawing 13 Manufacturer Volumes; assumed bounds: `max_outer_diameter_m = 0.215 m` (`215 mm`), `stator_housing_radial_thickness_m = 0.010 m` (`10 mm`) → max core OD `0.195 m` (`195 mm`); `max_axial_length_m = 0.320 m` (`320 mm`); `non_active_axial_allowance_m = 0.055 m` (`55 mm` total); `mechanical_airgap_min_m = 0.0010 m` (`1.0 mm`) | `[Engineering Assumption — Gate 1]` — confidential Spark Drawing 13 CAD (`SRT-00312449 Rev G.1`) unavailable; CAD deposit required for rear casing | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 3.1.3–3.1.4, pp. 12–13; Drawing 13, p. 70; `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 2 |
| `REG-34` | Peak Drive/Regen Power & Race Net Energy Caps | Rear PWT `<= 350,000 W` (`350 kW`) discharge (`~334.4 kW` shaft out) & `<= 350,000 W` (`350 kW`) regen (`~366.3 kW` shaft in) at RESS DC terminals; car total `600 kW` (Qualy, Attack Mode, Standing Start, FP final 15 min) / `450 kW` (Race Mode, FP first 30 min) / `700 kW` regen (`350 F + 350 R`); race net energy `<= 51.25 kWh` (`184.5 MJ`) + `<= 3.50 kWh` Pit Boost + `<= 1.20 kWh` DC-DC (`<= 3.0 kW` green / `<= 1.2 kW` FCY-SC) | Exact event energy & Race Mode schedule set per Event Note / Bulletin; Standing Start `600 kW` terminates below `5 kW` & above `110 kph` | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.4–7.5, pp. 21–22; `FIA_FE-Sporting-Regulations_2026-2027.pdf`, Art. 22.3, p. 28; Art. 23.5–23.6, p. 30; Art. 26.20, p. 36; Art. 27.3b–d, p. 37; `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 1 |
| `REG-35` | Continuous Power, Pulse Duration & 6-Point Weighted Duty Cycle | `continuous_active_power_w = 180,000 W` (`180 kW`, band `160–200 kW`); `peak_pulse_duration_s = 10.0 s` (`3–5 s` regen); 6-point weighted duty cycle (`OP1_LAUNCH_EXIT` to `OP6_LIFT_REGEN`, `sum(weight) = 1.00`, `0.60` drive / `0.40` regen, `41.35 kWh` net rear energy / 45 min, `RMS = 222.7 kW`) | `[Engineering Assumption — Gate 1]` — confidential FIA Excel reference duty cycles (*ITT Art. 7.1.1*) unavailable | `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 1–2 |
| `REG-36` | Vehicle Mass-Loss Equivalence & Transport/Fire Compliance | `mass_equivalence_kg_per_kw_loss = 4.0 kg/kW` (`4.0 × 10^-3 kg/W`, range `3.0–6.0 kg/kW`) `[Engineering Assumption — Gate 1]`; RESS UL 94 V-0 fluid-tight fire compartment, Stäubli N00916298 Male Dash 12 flooding port, UN 38.3 (Rev. 8 + Amend. 1) & UN 3480 transport cert | No exceptions for RESS compartment fire/flooding & UN 38.3 transport rules | `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 3; `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.1, 7.3, p. 21; Art. 16.1, p. 50; `UNECE_Manual-of-Tests-and-Criteria-UN-38.3_Rev-8-2023.pdf`, p. 1; `UNECE_Manual-of-Tests-and-Criteria-UN-38.3_Rev-8-Amend-1-2025.pdf`, p. 1 |

---

## 5. Locked Materials & Radial-Flux Topology (Stage 2 — Baseline v2)
> **Locked Decision:** **Primary Architecture & Materials** selected per [2.2_material_topology_brief.md](stage_outputs/2.2_material_topology_brief.md) (`Prompt 2.2`). Every numerical value is expressed in **raw SI units** (`m`, `kg`, `s`, `A`, `T`, `A/m`, `Pa`, `K`/`°C`, `W`, `W/kg`, `Hz`, `Ω·m`, `J/(kg·K)`, `W/(m·K)`). Items not directly printed in active local PDFs/CSVs are explicitly tagged **`[Case Study Assumption]`** and MUST be verified against official supplier test data for any real racing-car production program.
>
> **Environment Caveat (`RECOMA 35E` Racing Floor):** `t_ambient_min_c = -20.0 °C` (`253.15 K`) remains the FIA air-freight / non-energized **mechanical storage** floor (`REG-30`, `App. J Art. 266-C.4.1k`). Because the vehicle **never races below `0.0 °C`**, energized cold-soak electromagnetic & SC checks for `RECOMA 35E` use a **`0.0 °C` (`273.15 K`) racing floor** derived from the actual `20 °C` datasheet/CSV curves and measured reversible coefficients (`α(B_r) = -0.035 %/K`, `α(H_cJ) = -0.25 %/K`).

### 5.1 Locked Radial-Flux Machine Topology
| Parameter | Locked Value (SI / Enum) | Notes / Basis |
| :--- | :--- | :--- |
| `flux_direction` | `radial_inner_rotor` | Keeps `v_tip = 172.8–179.7 m/s` @ `26,400 rpm` (`<= 200.0 m/s`, `REG-04`); preserves OD cooling access (`Prompt 2.2`, Sec. 4.1). |
| `rotor_type` | `spm_halbach` | Highest air-gap shear (`90–105 kPa`), sinusoidal air-gap flux, low rotor eddy loss (`Prompt 2.2`, Sec. 4.2). |
| `winding_type` | `distributed` | Paired with `p = 4` (`8`-pole), `Q_s = 48` slots (`q = 1` slot/pole/phase for asymmetric `6`-ph) (`Prompt 2.2`, Sec. 2.1, 5). |
| `pole_pairs` (`p`) / `stator_slots` (`Q_s`) | `p = 4` (`8`-pole) / `Q_s = 48` | `f_e,max = 1,466.7 Hz` @ `22,000 rpm` (`f_sw / f_e,max = 13.64 >= 12.0`); `1,760.0 Hz` @ `26,400 rpm` overspeed. |
| `axial_skew_steps` | `1` *(unskewed baseline)* | Halbach + asymmetric `6`-ph (`30°`) cancels `5th`/`7th` MMF harmonics; revisit to `2` in Stage 6 only if cogging/ripple exceeds NVH limit. |
| `total_skew_angle_mech_deg` | `0.0` | Unskewed baseline (`axial_skew_steps = 1`). |

### 5.2 Selected Stator Core Alloy
| Field | Value (Raw SI) | Provenance / Citation |
| :--- | :--- | :--- |
| `catalog_id` | `vac_vacoflux_48` | Locked in `library_lock.json` (`selected_materials`). |
| `grade_name` | `VACOFLUX 48` (`0.10 mm`, annealed) | `VAC_VACOFLUX-48.pdf`, pp. 1–2. |
| `lamination_thickness_m` | `1.0e-4` (`0.10 mm`) | Compliant with `REG-18` (`>= 5.0e-5 m`). `VAC_VACOFLUX-48.pdf`, p. 2. |
| `stacking_factor_kst` | `0.93` | `[Case Study Assumption]` — typical `0.92–0.94` for `0.10 mm` DL1/oxidized bonded Co-Fe (`VAC_VACOFLUX-VACODUR_CoFe-Brochure.pdf`, p. 7). |
| `mass_density_kg_m3` | `8120.0` | `VAC_VACOFLUX-48.pdf`, p. 2 (`8.12 g/cm³`). |
| `electrical_resistivity_ohm_m` | `4.2e-7` | `VAC_VACOFLUX-48.pdf`, p. 2 (`0.42 µΩ·m`). |
| `b_saturation_knee_t` | `2.30` (`J_s = 2.30 T`; `B = 2.35 T @ 40 kA/m`) | `VAC_VACOFLUX-48.pdf`, p. 1–2. |
| `reference_core_loss` | `b_peak_t = 1.5`, `frequency_hz = 1000.0`, `loss_w_kg = 38.0` *(also `2.0 T / 1000 Hz = 69.0 W/kg`; `1.5 T / 400 Hz = 11.0 W/kg`)* | `VAC_VACOFLUX-48.pdf`, p. 2. |
| `core_loss_build_factor` | `1.20` | `[Case Study Assumption]` — wire-EDM + `VACSTACK` bonding typical `1.15–1.30` (`Prompt 2.2`, Sec. 2.2). |
| **CSV Coverage Status (`f_e,max = 1,466.7 Hz`)** | **`status: csv_digitized` (`vac_vacoflux48_core_loss.csv`, `24` rows: `50–1,000 Hz`, `B=[1.5, 2.0] T`) — CAVEAT** | **`[Case Study Assumption]`** — local CSV stops at `1,000 Hz` (`n_B = 2`). Production design **must** replace with VAC `50–3,000 Hz, 0.2–2.2 T` simulation file. Zero-blocker fallback for cross-check: `tatasteel_no10_1270n` (`50–10,000 Hz`). |

### 5.3 Selected Rotor Hub / Core, Hollow Shaft, Housing & Hybrid Bearings
| Field | Value (Raw SI) | Provenance / Citation |
| :--- | :--- | :--- |
| **Rotor Hub** `catalog_id` | `null` | `[Case Study Assumption]` — swapped v2.1 from `Inconel 718` (`8,190 kg/m³`) to `Ti-6Al-4V` (`4,430 kg/m³`) for Halbach non-magnetic hub. |
| `core_material_name` | `Ti-6Al-4V Grade 5 (AMS 4928)` | `[Case Study Assumption]` — FIA `REG-21` compliant (`E/ρ = 25.7 <= 40 GPa/(g/cm³)`; Ti ban applies only to `< 15 mm` male fasteners). `k_hub = 7.0 W/(m·K)` default in Stage 5.2b LPTN; verify hot yield `~720 MPa` @ `200 °C` & cold shaft-to-hub shrink-fit. |
| `is_magnetic` | `false` | Non-magnetic hub prevents Halbach inner flux shorting (`Prompt 2.2`, Sec. 2.3). |
| `mass_density_kg_m3` | `4430.0` | `[Case Study Assumption]` — AMS 4928 typical (`4.43 g/cm³`). |
| `yield_strength_pa` | `8.80e8` (`880 MPa` RT; `~720 MPa` @ `200 °C`) | `[Case Study Assumption]` — AMS 4928 minimum RT yield (`~18%` derating checked at `200 °C` in Stage 5.2). |
| `youngs_modulus_pa` | `1.138e11` (`113.8 GPa`) | `[Case Study Assumption]` — AMS 4928 typical. |
| `cte_per_k` | `8.6e-6` | `[Case Study Assumption]` — AMS 4928 typical (verify cold shaft-to-hub shrink-fit vs. `17-4PH` `11.3e-6 /K`). |
| **Hollow Shaft** `shaft_material_name` | `17-4PH Stainless (UNS S17400, Cond. H925)` | `catalog_id`: `sandmeyer_17_4ph` / `aksteel_17_4ph`. `Sandmeyer_17-4PH_Stainless_TDS.pdf`, p. 1; `AKSteel_17-4PH_Bulletin.pdf`, pp. 3–4. |
| `shaft_mass_density_kg_m3` | `7750.0` | `Sandmeyer_17-4PH_Stainless_TDS.pdf`, p. 1. |
| `shaft_youngs_modulus_pa` | `1.96e11` (`196 GPa`) | `AKSteel_17-4PH_Bulletin.pdf`, p. 3. |
| `shaft_yield_strength_pa` | `1.070e9` min (`1.207e9` typ) | `Sandmeyer_17-4PH_Stainless_TDS.pdf`, p. 1 (`1,070 MPa` min). |
| `shaft_ultimate_strength_pa` | `1.170e9` min (`1.310e9` typ) | `Sandmeyer_17-4PH_Stainless_TDS.pdf`, p. 1 (`1,170 MPa` min). |
| `shaft_inner_diameter_m` | `0.022` (`22.0 mm`) | `[Case Study Assumption]` — hollow-bore target `20–26 mm` (`Prompt 2.2`, Sec. 2.3). |
| `shaft_outer_diameter_min_m` | `0.035` (`35.0 mm`) | `[Case Study Assumption]` — matches `d = 35 mm` bearing seat (`Prompt 2.2`, Sec. 2.3). |
| `overhang_length_m` | `0.035` (`35.0 mm`) | `[Case Study Assumption]` — spline/coupler stub to GBX input. |
| `bearing_span_m` | `0.265` (`265.0 mm`) | `[Case Study Assumption]` — inside `max_axial_length_m = 0.320 m` (`REG-33`). |
| `bearing_radial_stiffness_n_m` | `2.5e8` (`250 N/µm`) | `[Case Study Assumption]` — SKF extract stops at `d = 25 mm`; typical `35 mm` super-precision hybrid ACBB (`7007 CD/HCP4A` class). |
| `bearing_min_l10h_hours` | `300.0` (`1,080,000 s`) | `REG-06` (`Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 3); oil-lubricated `Si3N4` hybrid ACBB + `NU` (`SKF_Hybrid-Bearings_Catalog.pdf`, p. 7). |
| **Housing** `housing_material_name` | `Al 7075-T6` | `catalog_id`: `smiths_al_7075`. `Smiths_Aluminium-7075_TDS.pdf`, p. 1 (`rho = 2810 kg/m³`, `k = 134–160 W/(m·K)`). Keep wall `<= 120 °C`. |
| `housing_cte_per_k` | `2.34e-5` | `[Case Study Assumption]` — typical wrought Al 7075-T6 (matches `Smiths_Aluminium-6061_TDS.pdf`, p. 1 value). |
| `housing_yield_strength_pa` | `4.55e8` (`455 MPa`) | `Smiths_Aluminium-7075_TDS.pdf`, p. 1 (`455–465 MPa`). |
| `sc_mech_safety_factor_min` | `1.25` | `REG-06` (`Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 3). |

### 5.4 Selected Rotor Magnet Alloy
| Field | Value (Raw SI) | Provenance / Citation |
| :--- | :--- | :--- |
| `catalog_id` | `arnold_recoma_35e` | Locked in `library_lock.json`. |
| `grade_name` | `RECOMA 35E` (Sintered `Sm2Co17`) | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1. |
| `mass_density_kg_m3` | `8300.0` | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1 (`8.3 Mg/m³`). |
| `remanence_br_20c_t` | `1.190` nom (`1.170` min) | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1 (`CSV 20 °C: 1.1898 T`). |
| `coercivity_hcj_20c_a_m` | `1.800e6` nom (`1.710e6` min) | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1 (`1,800 kA/m`). |
| `t_magnet_max_c` | `200.0` (`473.15 K`) | Design operating ceiling (`T_max_use = 300 °C`, `T_c = 820 °C`, `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1). |
| `remanence_br_tmax_t` | `1.115` | `arnold_recoma35e_demag.csv` (`200 °C` curve). |
| `coercivity_hcj_tmax_a_m` | `9.90e5` (`990 kA/m`) | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1 (`1.80e6 × (1 - 0.0025 × 180)` = linear reversible projection; CSV knee verify below). |
| `knee_field_hk_tmax_a_m` | `-8.457e5` (`H_D5 = -5.085e5 A/m`) | `arnold_recoma35e_demag.csv` (`200 °C` curve; `Prompt 2.2`, Sec. 3.1). |
| `recoil_permeability_mu_r` | `1.05` | `[Case Study Assumption]` — standard sintered `Sm2Co17` linear recoil slope (matches `Prompt 2.1`, Sec. 3). |
| `temp_coef_br_pct_per_k` | `-0.035` *(divide by `100.0` → `-3.5e-4 /K`)* | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1 (`20–200 °C`; CSV `20→100 °C` confirms `-0.0349 %/K`). |
| `temp_coef_hcj_pct_per_k` | `-0.25` *(divide by `100.0` → `-2.5e-3 /K`)* | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1 (`20–200 °C`). |
| `electrical_resistivity_ohm_m` | `9.0e-7` (`90 µΩ·cm`) | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1. |
| `max_continuous_temp_c` | `300.0` | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1. |
| `axial_segment_length_m` | `2.0e-3` (`2.0 mm`) | `[Case Study Assumption]` — aligned with `REG-19` minimize directive (`1.0–2.0 mm` laminated sintered slices; `>= 0.05 mm` FIA floor). |
| `youngs_modulus_pa` | `1.40e11` (`140 GPa`) | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1. |
| `cte_parallel_per_k` | `1.1e-5` | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1 (`20–200 °C`). |
| `cte_perp_per_k` | `1.3e-5` | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1 (`20–200 °C`). |
| `compressive_strength_pa` | `8.00e8` (`800 MPa`) | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1. |
| `flexural_strength_pa` | `1.20e8` (`120 MPa`) | `Arnold_RECOMA-35E_Sm2Co17.pdf`, p. 1. |
| **CSV Coverage Status (`0..200 °C` Racing / `-20 °C` Storage)** | **`status: csv_digitized` (`arnold_recoma35e_demag.csv`, `960` rows: `20..350 °C`) — CAVEAT** | **`[Case Study Assumption]`** — CSV starts at `20 °C`. Racing energized cold floor is **`0.0 °C`**: `B_r(0 °C) = 1.1983 T` (`+0.70%` via `α(B_r) = -0.035 %/K` for worst-case cold flux/SC); demag check conservatively uses measured **`20 °C` curve (`H_cJ = 1.800e6 A/m`)** since `H_cJ(0 °C) ≈ 1.890e6 A/m` (`+5.0%` higher). |

### 5.5 Selected Rotor Sleeve Material (Required for `radial_inner_rotor + spm_halbach`)
| Field | Value (Raw SI) | Provenance / Citation |
| :--- | :--- | :--- |
| `catalog_id` | `null` *(composite laminate; bare fiber reference `toray_t1000g` / `hexcel_im7_cfrp`)* | Locked bare fibers in `library_lock.json` (`Toray_TORAYCA-T1000G_CFRP.pdf`, p. 1; `Hexcel_HexTow-IM7_CFRP.pdf`, p. 1). |
| `material_type` | `cfrp_bmi_laminate` (`PAN IM7 / T1000G + CYCOM 5250-4 BMI`, filament-wound UD) | Compliant with `REG-21` (`E <= 550 GPa`, `rho <= 1,920 kg/m³`, BMI matrix). |
| `mass_density_kg_m3` | `1580.0` | `[Case Study Assumption]` — typical cured IM7/BMI laminate at `V_f ≈ 0.60–0.65` (fiber `1780–1800 kg/m³`). |
| `allowable_hoop_stress_pa` | `1.80e9` (`1,800 MPa`) | `[Case Study Assumption]` — conservative **finished filament-wound laminate** allowable (NOT bare fiber `6.37 GPa`!), after wind/thermal/fatigue knockdowns. |
| `youngs_modulus_hoop_pa` | `1.65e11` (`165 GPa`) | `[Case Study Assumption]` — cured hoop laminate modulus (`V_f ≈ 0.60`, conservative vs. `210–240 GPa` @ `V_f = 0.70–0.75`). |
| `cte_hoop_per_k` | `-0.5e-6` | `[Case Study Assumption]` — typical UD carbon/BMI fiber-dominated hoop CTE. |
| `youngs_modulus_radial_pa` | `9.0e9` (`9.0 GPa`) | `[Case Study Assumption]` — matrix-dominated transverse/radial modulus. |
| `cte_radial_per_k` | `3.5e-5` | `[Case Study Assumption]` — matrix-dominated transverse/radial CTE (`3.0–4.0e-5 /K`). |
| `allowable_radial_tensile_stress_pa` | `5.0e7` (`50 MPa`) | `[Case Study Assumption]` — interlaminar transverse tensile limit for carbon/BMI. |
| `electrical_resistivity_hoop_ohm_m` | `2.5e-5` | `[Case Study Assumption]` — typical finished CFRP hoop resistivity (`1.0–5.0e-5 Ω·m`, `Prompt 2.1`, Sec. 4). |
| `cure_temp_c` | `191.0` | `[Case Study Assumption]` — web-verified `CYCOM 5250-4` BMI cure `177–204 °C` (post-cure `227–232 °C`). |
| `max_operating_temp_c` | `204.0` (`>= t_magnet_max_c = 200.0 °C`) | `[Case Study Assumption]` — `CYCOM 5250-4` BMI continuous service `204 °C` (`232 °C` peak), dry `T_g ≈ 250–300 °C`, wet `T_g ≈ 195–200 °C`. |
| `safety_factor_min` | `1.50` | `[Case Study Assumption]` — composite hoop burst / radial contact margin at `26,400 rpm` overspeed. |
| `radial_thickness_m` | `null` *(swept in Stage 5)* | Sized in Stage 5 4-corner Lamé shrink-fit solver (`1.5–2.5 mm` typical target). |

### 5.6 Locked Phase-Count & Inverter Interface
| Field | Value (Raw SI) | Provenance / Citation |
| :--- | :--- | :--- |
| `num_phases` | `6` | Asymmetric dual 3-phase (`REG-23`); cancels `5th`/`7th` harmonics & halves DC-link ripple inside `<= 1.0 mF` (`Prompt 2.2`, Sec. 5). |
| `winding_set_shift_deg` | `30.0` | Asymmetric 6-phase shift (`30°` electrical). |
| `v_dc_bus_min_v` / `nominal_v` / `max_v` | `620.0` / `820.0` / `1000.0` | `REG-07`, `REG-08` (`FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 9). |
| `inverter_modulation_index_max` | `0.95` | SVPWM-normalized linear limit (`REG-09`; linear max `1.0`, six-step `1.1027`). |
| `min_pwm_to_fund_ratio` | `12.0` (`f_sw = 20,000.0 Hz`, actual `13.64`) | `REG-09`. |
| `ucg_safe_state` | `active_short_circuit` (`ASC`) | `REG-17` (principal-engineer Gate 1 lock). |
| `pdiv_min_v_pk` | `2900.0` | `REG-15` (at sea-level RT; derated for `2,400 m` / `76,000 Pa` altitude, `REG-16`). |
| `max_voltage_overshoot_factor` | `1.6` | `REG-15`. |
| `min_power_factor_rated` | `0.88` | `REG-09`. |
| `inverter_loss_model` (6× `Wolfspeed CAS380M17HM3`, 1/leg) | `v_rated_v = 1700.0`, `i_dc_90c_a = 406.0`, `i_dm_pk_a = 1520.0`, `r_ds_on_25c_ohm = 2.86e-3` *(used as `r_ds_on_ohm` `25 °C` ref for `evaluate_inverter_loss_and_soa` `T_j` scaling; `6.33e-3 Ω` at `175 °C`)*, `r_ds_on_175c_ohm = 6.33e-3`, `v_sd_175c_v = 2.5`, `e_on_j = 8.6e-3`, `e_off_j = 5.0e-3`, `e_rr_j = 2.2e-3` (`@ 900 V, 380 A, 175 °C`), `r_th_jc_fet_k_w = 0.079`, `r_th_jc_diode_k_w = 0.091`, `l_stray_h = 4.9e-9`, `mass_per_module_kg = 0.167`, `t_vj_max_c = 175.0` | **Ingested active PDF:** `docs/references/datasheets/Wolfspeed_CAS380M17HM3-1700V-380A-SiC-Half-Bridge-Module_Rev-4-Sep-2025.pdf`, pp. 1–3 (`catalog_id: null`, project-ingested). |

### 5.7 Locked Winding, Conductor, Insulation & Cooling Architecture
| Field | Value (Raw SI) | Provenance / Citation |
| :--- | :--- | :--- |
| `conductor_type` | `compacted_litz` | `catalog_id`: `elektrisola_profiled_litz_types` / `pack_rupalit_safety_profile` (`Elektrisola_Profiled-Litz-Wire-Types.pdf`, p. 1; `Pack_RUPALIT-Safety-Profile_Datasheet.pdf`, pp. 1–3). |
| `winding_connection` | `star_isolated` | Dual isolated star neutrals (blocks triplen circulating currents, `Prompt 2.2`, Sec. 5). |
| `coils_per_slot_layers` | `2` | Double-layer distributed, short-pitched (`Prompt 2.2`, Sec. 6.1). |
| `parallel_paths_max` | `2` | Exact symmetry at `p = 4, Q_s = 48` (6-phase, `q = 1`). |
| `strand_or_bar_height_m` | `1.0e-4` (`0.10 mm` strand dia.) | Beats skin depth at both `1,467 Hz` (`2.12 mm`) and `20 kHz` PWM (`0.57 mm`); `Pack_RUPALIT-Safety-Profile_Datasheet.pdf`, p. 1 (`0.02–0.80 mm` range). |
| `slot_liner_thickness_m` | `2.5e-4` (`0.25 mm`) | `DuPont_Kapton-CR_TDS.pdf`, pp. 1–4 + `DuPont_Nomex-410_TDS.pdf`, pp. 1–2 (`catalog_id: dupont_kapton_cr` / `dupont_nomex_410`). |
| `phase_separator_thickness_m` | `2.5e-4` (`0.25 mm`) | `[Case Study Assumption]` — composite `Nomex 410` + `Kapton CR` barrier for `>= 2,900 V_pk` @ `2,400 m`. |
| `wedge_height_m` | `1.5e-3` (`1.5 mm`) | `[Case Study Assumption]` — non-conductive slot closure wedge retaining compacted litz. |
| `packing_efficiency_max` | `0.54` | `[Case Study Assumption]` — net `k_cu` (`0.48–0.56` band) after liner, separator, wedge, and in-slot oil ducts (`Prompt 2.2`, Sec. 6.1). |
| `end_winding_overhang_est_m` | `0.035` (`35.0 mm`/side) | `[Case Study Assumption]` — refined from `30 mm` Gate 1 placeholder (`Prompt 2.2`, Sec. 6.1; check `L_stk <= 0.195 m`). |
| `max_current_density_a_m2` | `2.75e7` (`27.5 A/mm²`) | `[Case Study Assumption — v2.1]` — direct in-slot oil-cooled litz screening bound; Stage 5.2b LPTN is the true thermal gate. |
| `max_peak_current_density_a_m2` | `4.8e7` (`48.0 A/mm²`) | `[Case Study Assumption — v2.1]` — `10 s` peak burst screening bound (verify transient pulse in Stage 5.2b LPTN). |
| `in_slot_cooling_area_fraction` | `0.08` (`8%` of slot area) | `[Case Study Assumption]` — internal axial oil cooling channels inside slot bundle. |
| `stator_bore_sleeve_thickness_m` | `4.0e-4` (`0.40 mm`) | `[Case Study Assumption]` — non-magnetic thin-wall PEEK/G11 oil-containment sleeve inside `1.0 mm` mechanical gap (`Prompt 2.2`, Sec. 6.3). |
| `cooling_method` | `direct_in_slot_oil` | Primary direct in-slot + end-winding dielectric oil cooling (single-phase, `REG-27`). |
| `coolant_type` | `castrol_on_dc15` (PFAS-free dielectric oil) | Locked in `library_lock.json` (`REG-28`); `docs/references/datasheets/Castrol_ON-Immersion-DC15_TDS.pdf`, p. 2. |
| `coolant_inlet_temp_c` | `60.0` (`333.15 K`) | `REG-29` (`60.0–65.0 °C` sidepod radiator boundary @ `45 °C / 2,400 m`). |
| `coolant_flow_rate_m3_s` | `3.33e-4` (`20.0 L/min`) | `[Case Study Assumption]` — nominal volumetric flow rate (swept in Stage 5b LPTN). |
| `coolant_specific_heat_j_kgk` | `2240.0` | `Castrol_ON-Immersion-DC15_TDS.pdf`, p. 2 (`@ 40 °C`; **`[Case Study Assumption]`** constant/linearized across `0–140 °C`). |
| `coolant_density_kg_m3` | `835.0` | `Castrol_ON-Immersion-DC15_TDS.pdf`, p. 2 (`@ 15.6 °C`; **`[Case Study Assumption]`** vs. multi-temp table). |
| `coolant_max_bulk_temp_c` | `120.0` | `[Case Study Assumption]` — margin below `154 °C` PMCC / `166 °C` COC flash point (`Castrol_ON-Immersion-DC15_TDS.pdf`, p. 2). |
| `coolant_max_wall_film_temp_c` | `145.0` | `[Case Study Assumption]` — prevents coking & maintains margin below `154 °C` PMCC flash point. |
| `insulation_temp_class_c` | `180.0` *(Class H)* | Capped by local VPI `ELANTAS Elan-tron 4539` (`catalog_id: elantas_elantron_4539`, `ELANTAS_Elan-tron-4539_TDS.pdf`, pp. 2–3). Upgrade to Class `220 °C` VPI recommended for production. |
| `max_winding_hotspot_c` | `180.0` | Class `H` (`180 °C`) hotspot cap matching `Elan-tron 4539`. |
| `max_bearing_temp_c` | `150.0` | `SKF_Hybrid-Bearings_Catalog.pdf`, p. 5 (`S0` ring heat-stabilization limit `<= 150 °C`). |
| `max_adhesive_tg_c` | `220.0` | **`[Case Study Assumption]`** — based on `LOCTITE EA 9394C-2 AERO` / `DELO MONOPOX HT2999` (`220–232 °C` continuous service class; local `EA 9497` caps at `T_g = 116 °C` and is insufficient for `200 °C` bonded SPM!). |

### 5.8 Traceable Citations & Case-Study Audit Notes
- **Active Local PDFs Cited:** `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, `VAC_VACOFLUX-48.pdf`, `VAC_VACOFLUX-VACODUR_CoFe-Brochure.pdf`, `SpecialMetals_Inconel-718_TDS.pdf`, `Sandmeyer_17-4PH_Stainless_TDS.pdf`, `AKSteel_17-4PH_Bulletin.pdf`, `Smiths_Aluminium-7075_TDS.pdf`, `Smiths_Aluminium-6061_TDS.pdf`, `SKF_Hybrid-Bearings_Catalog.pdf`, `Arnold_RECOMA-35E_Sm2Co17.pdf`, `Toray_TORAYCA-T1000G_CFRP.pdf`, `Hexcel_HexTow-IM7_CFRP.pdf`, `Wolfspeed_CAS380M17HM3-1700V-380A-SiC-Half-Bridge-Module_Rev-4-Sep-2025.pdf`, `Elektrisola_Profiled-Litz-Wire-Types.pdf`, `Pack_RUPALIT-Safety-Profile_Datasheet.pdf`, `DuPont_Kapton-CR_TDS.pdf`, `DuPont_Nomex-410_TDS.pdf`, `ELANTAS_Elan-tron-4539_TDS.pdf`, `Castrol_ON-Immersion-DC15_TDS.pdf`.
- **Active Local Digitized CSVs Cited:** `data/materials/vac_vacoflux48_core_loss.csv`, `data/materials/arnold_recoma35e_demag.csv`.
- **Mandatory Production Upgrade List (`[Case Study Assumption]` items):** (1) VAC `50–3,000 Hz, 0.2–2.2 T` `VACOFLUX 48` ring-core loss file; (2) Arnold `RECOMA 35E` verified `0 °C` curve (or `-20 °C` if energized cold test required); (3) Finished `IM7/BMI` filament-wound sleeve orthotropic TDS + `rho_e`; (4) Multi-temp `Castrol ON DC 15` (or `TotalEnergies Quartz EV-Battery D`) `rho, cp, k, mu` CSV + boiling/coking limit; (5) `> 200 °C` magnet adhesive (`LOCTITE EA 9394C-2` / `DELO HT2999`) TDS with `G_adh(T)` & oil aging; (6) SKU-level `d = 35 mm` SKF hybrid bearing `C, C0, P_u, k_r, n_lim` sheet; (7) Class `220 °C` oil-compatible VPI resin TDS.

---

## 6. Worst-Case Fault & Demagnetization Matrix (Stage 3)
> **Stage 3 Boundary (v2.1 Updated):** Motor sizing (`L_d`, `L_q`, `psi_f`) is updated in Stage 5. Provisional `fixed_vector` currents use the locked asymmetric `6`-phase inverter ceiling `I_pk_max = sqrt(2) * i_phase_max_arms = sqrt(2) * 380.0 = 537.4 A_pk` (`hypot(i_d_pk_a, i_q_pk_a) <= 537.4 A_pk`, amplitude-invariant Park peak phase currents per `AGENTS.md` Rule 1). All `fixed_vector` angles **must be re-anchored** from the actual Stage 6 FEA MTPA/FW trajectory. For `solve_transient_ode` cases, `i_d_pk_a` and `i_q_pk_a` are `null` and solved dynamically in Stage 6.
>
> **Cold-Soak Temperature Convention (`RECOMA 35E` Racing Case-Study Assumption):** Because the vehicle never races below `0.0 °C` and `arnold_recoma35e_demag.csv` begins at `20.0 °C`, all `*_COLD` energized fault rows use **`T_rotor = 0.0 °C`** (`B_r(0 °C) = 1.1983 T`, `+0.70%` via `α(B_r) = -0.035 %/K`; `R_Cu` evaluated at `0.0 °C` for worst-case `I_sc_pk` & `T_sc_pk`; demagnetization margin conservatively checked against the measured `20.0 °C` curve `H_cJ = 1.800e6 A/m`). Non-energized `-20.0 °C` air-freight cold soak remains a mechanical sleeve/adhesive preload check (`REG-30`).

### 6.1 Operational Fault Corners
| Case ID | Current Source | i_d_pk_a | i_q_pk_a | T_rotor (°C) | T_stator (°C) | Notes |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| `CASE-01` | `fixed_vector` | `0.0` | `537.4` | `200.0` | `180.0` | Peak transient motoring at low-SOC `V_dc_min = 620.0 V` / `I_pk_max = 537.4 A_pk` (`spm_halbach` seed `[0, +I_pk_max]`). Re-anchor from Stage 6 FEA MTPA trajectory. |
| `CASE-02` | `fixed_vector` | `0.0` | `-537.4` | `200.0` | `180.0` | Max regeneration / dynamic braking (`350 kW` RESS DC / `~366.5 kW` shaft in at `750–820 V`, `spm_halbach` seed `[0, -I_pk_max]`). Re-anchor from Stage 6 FEA regen MTPA. |
| `CASE-03` | `fixed_vector` | `-537.4` | `0.0` | `200.0` | `180.0` | Deep field-weakening / max overspeed (`N_max * overspeed_factor = 26,400 rpm` / `2,764.6 rad/s`, `f_e = 1,760.0 Hz`, pure opposing `d`-axis ceiling `[-I_pk_max, 0]`). Re-anchor from Stage 6 FEA FW trajectory. |
| `CASE-04` | `solve_transient_ode` | `null` | `null` | `200.0` | `180.0` | Symmetrical 3-phase short circuit / `ASC` transient (`REG-17`) from `26,400 rpm` overspeed — **worst hot demagnetization** (`RECOMA 35E` @ `200.0 °C`). Solve peak `I_sc_pk`, `T_sc_pk`, and `t_peak` in Stage 6. |
| `CASE-04_COLD` | `solve_transient_ode` | `null` | `null` | `0.0` | `0.0` | Symmetrical 3-phase short circuit / `ASC` transient from `26,400 rpm` at racing cold floor (`0.0 °C`) — **worst cold `I_sc_pk` & `T_sc_pk`** (lower `R_Cu` + higher `B_r = 1.1983 T`). `[Case Study Assumption]` vs. `-20.0 °C` storage floor. |
| `CASE-05` | `solve_transient_ode` | `null` | `null` | `200.0` | `180.0` | Asymmetrical 2-phase / line-to-line short circuit from `26,400 rpm` overspeed at `200.0 °C` — worst-case electrical inception angle swept in Stage 6. |
| `CASE-05_COLD` | `solve_transient_ode` | `null` | `null` | `0.0` | `0.0` | Asymmetrical 2-phase / line-to-line short circuit from `26,400 rpm` at racing cold floor (`0.0 °C`) — worst-case inception angle + cold `R_Cu` / high `B_r`. `[Case Study Assumption]`. |
| `CASE-06` | `fixed_vector` | `-380.0` | `380.0` | `200.0` | `180.0` | Combined tooth-tip saturation harmonic (with `k_st = 0.93` `B_gross(H)` correction per `AGENTS.md` Rule 1) + high-temp opposing peak current (`beta = 45°`, `hypot = 537.4 A_pk`). Re-anchor from Stage 6 FEA peak-saturation angle. |
| `CASE-07` | `solve_transient_ode` | `null` | `null` | `200.0` | `180.0` | **Mandatory (`num_phases = 6`):** Single-channel 3-phase `ASC` (winding set 1 shorted while set 2 remains open or active) from `26,400 rpm` at `200.0 °C`. Evaluates inter-set mutual coupling fault current & demag. |
| `CASE-07_COLD` | `solve_transient_ode` | `null` | `null` | `0.0` | `0.0` | **Mandatory (`num_phases = 6`):** Single-channel 3-phase `ASC` at racing cold floor (`0.0 °C`, lower `R_Cu` + higher `B_r = 1.1983 T`). `[Case Study Assumption]`. |

### 6.2 Segment Stress Rules (`spm_halbach`, `2.0 mm` Axial Segments)
Armature demagnetizing fields and stator slot-opening harmonics concentrate in localized magnet zones. Stage 6 FEA **must** monitor element-level fields in these zones separately from bulk segment averages:
1. **Halbach Radial-to-Azimuthal Block Transitions (Pole-Edge Corners):** Sharp magnetization-vector rotation (`90°` step for the frozen `2`-seg/pole block-centered `0°/−90°/−180°/−270°` array; `45°` for `4`-seg/pole) between radial and azimuthal blocks concentrates both tangential cross-flux and opposing `d`-axis armature reaction along the outer airgap corner (`r ≈ R_mag_out`, top `0.5–1.0 mm` layer). Monitor **every** radial-block corner element adjacent to the azimuthal block.
2. **Stator Slot-Opening Harmonics (Outer Airgap Skin):** At `Q_s = 48, p = 4` (`q = 1` per 3-phase set), permeance slotting harmonics (`11th`/`13th` and tooth-tip saturation peaks) act on the outer `0.5–1.0 mm` skin of the radial Halbach blocks right beneath the `0.40 mm` bore sleeve + `1.0 mm` mechanical gap. Evaluate with full `k_st = 0.93` gross B-H correction.
3. **Azimuthal Segment Trailing / Leading Corners:** Under peak `i_q` load (`CASE-01` / `CASE-02`) and peak `CASE-04/05/07` fault torque, quadrature armature flux reinforces one pole edge and opposes the opposite pole edge, stressing the outer corner of the azimuthal segments perpendicular to their easy axis.
4. **Axial Segment End-Faces (`axial_segment_length_m = 2.0 mm`):** Verify eddy-current heating at segment ends does not push local surface temperature above `t_magnet_max_c = 200.0 °C` (or trigger `RECOMA 35E` knee shift near `250.0 °C`).

### 6.3 Element-Level FEA Pass/Fail Criteria (`RECOMA 35E` — `arnold_recoma35e_demag.csv`)
All checks evaluate the component of local magnetic field **parallel to each element's easy magnetization axis** (`B_parallel`, `H_opposing = -H_parallel` when opposing):

| Temperature Anchor | IEC `H_D5` (`95% J_r`, Reversible Limit) | Knee Field `H_k` (`90% J_r`, Hard Knee) | CSV Reference `B` @ `H_D5` / `H_k` | Source |
| :--- | :---: | :---: | :---: | :--- |
| **`200.0 °C` (Hot Fault Ceiling)** | **`-508.5 kA/m`** *(CSV bracket: `-510.0 kA/m`)* | **`-845.7 kA/m`** *(CSV bracket: `-852.1 kA/m`)* | `0.42 T` / `-0.07 T` | `arnold_recoma35e_demag.csv` (`200 °C` curve; `J_r = 1.1148 T`) |
| **`20.0 °C` (Conservative Cold-Floor Check)** | **`-780.9 kA/m`** *(CSV row)* | **`-1,415.3 kA/m`** *(CSV row)* | `0.15 T` / `-0.71 T` | `arnold_recoma35e_demag.csv` (`20 °C` curve; `J_r = 1.1898 T`) |

- **PASS (Reversible — No Permanent Loss):**
  - Every magnet element in **all operational & fault cases** (`CASE-01`..`CASE-07_COLD`) satisfies `|H_opposing| < |H_D5|` (`< 508.5 kA/m` @ `200.0 °C`; `< 780.9 kA/m` conservative @ `0.0 °C`) **and** `B_parallel > 0.42 T` (`200.0 °C`) / `> 0.15 T` (`0.0 °C` conservative).
  - Bulk irreversible flux loss `Δψ_m / ψ_m <= 0.5%` after fault removal across the entire rotor.
- **MARGINAL / REVIEW (Localized Corner Knee Only):**
  - `|H_D5| <= |H_opposing| < |H_k|` (`508.5–845.7 kA/m` @ `200.0 °C`) confined strictly to `< 1.0%` of magnet volume at corner/skin monitoring elements, with bulk irreversible flux loss `<= 1.0%`. Requires documented corner-chamfer (`0.3–0.5 mm`) or magnet-thickness margin increase before Gate 6 sign-off.
- **FAIL (Irreversible Demagnetization — Redesign Required):**
  - Any contiguous region `>= 1.0%` of magnet volume exceeds `|H_k|` (`>= 845.7 kA/m` @ `200.0 °C`) or drops below `B_parallel <= -0.07 T` (`200.0 °C`), **or** bulk irreversible flux loss `Δψ_m / ψ_m > 1.0%`.
- **Mechanical & Thermal Fault Coupling (`REG-06`, `REG-17`):**
  - Peak cold/hot fault torque `T_sc_pk` must satisfy `sc_mech_safety_factor_min >= 1.25` on shaft torsion, hub spline, and sleeve/adhesive shear (evaluated in Stage 5/6).
  - Peak `ASC` fault current `I_sc_pk` and steady-state `I_ch` must keep `Wolfspeed CAS380M17HM3` `T_vj <= 175.0 °C` (`I_DM <= 1,520 A_pk` transient, `I_DC <= 406 A @ T_c = 90 °C`).

---

## 7. Design Freeze Summary (Stage 7 — Baseline v3)
> **Status:** `Baseline v3` — Remediated Rank `#3` Design Package compiled from Stage 6, Stage 7.1, 3D Multiphysics, and clash-free 10-part 3D CAD outputs. **Gate 7 Readiness Status: `HOLD_OPEN_ISSUES`** (`7 / 10` automatic checks `PASS`, `3 FAIL` [`REG-33` `0.85 mm` net gap, `REG-09`/`REG-17` `WAIVER_REQ`, `63.8%` net-gap dynamic closure], `0 PENDING` [`CASE-04` `-12.3%` `H_k` margin confirmed on `0.0385%` recoil drop for open-source case study]; see Sec. 7.5 below).

### 7.1 Frozen Candidate Identity & Provenance
| Parameter | Frozen Value |
| :--- | :--- |
| Candidate ID | Rank `#3` (`RETAIN_STAGE6_BASELINE` after Stage 7.1 NSGA-II `1,400`-eval Pareto sweep) |
| Topology | `radial_inner_rotor`, `spm_halbach`, `distributed` double-layer |
| Poles / Slots / Winding | `p = 4` (`8`-pole), `Q_s = 48`, asymmetric `6`-phase (`30°` shift), `star_isolated`, `a = 2`, `N_s = 20`, `k_w1 = 1.0`, unskewed (`axial_skew_steps = 1`) |
| Upstream Provenance | `library_lock.json` scaffold SHA `fcf401fc7407aa880994e406ae89b2126fbd596f` *(Stage 3 frozen `config/design_requirements.json` retains its original `library_provenance` SHA `4716233ffe2e5a12589a76589e8c1ea45ed35dd3`)* |
| Report ID / Revision | `FE_S13_Rear_MGU_v2-DR-v1` / `v1.0` |
| Active Materials | `VACOFLUX 48` (`0.10 mm`, `k_st = 0.93`), `RECOMA 35E` (`Sm2Co17`, `L_seg = 2.0 mm`), `Ti-6Al-4V` hub, `17-4PH H925` shaft, `PAN IM7/T1000G + CYCOM 5250-4 BMI` sleeve, `Al 7075-T6` housing, `OFHC` compacted Litz, `Castrol ON DC 15` oil |

### 7.2 Frozen Geometry (Raw SI `m` and `mm`)
| Dimension | Value (m) | Value (mm) | Limit / Note |
| :--- | ---: | ---: | :--- |
| Housing Outer Diameter (`D_housing`) | `0.20600` | `206.00` | `<= 0.215 m` (`REG-33`) |
| Stator Core OD (`D_so`) | `0.18600` | `186.00` | `<= 0.195 m` (`10 mm` radial housing) |
| Stator Bore / Airgap Diameter (`D_g`) | `0.12200` | `122.00` | `0.40 mm` bore sleeve included in gap stack |
| Mechanical Airgap (`g_mech`) | `0.00125` | `1.25` | `>= 0.0010 m` (`REG-33`) |
| Stator Bore Sleeve Thickness | `0.00040` | `0.40` | Non-magnetic PEEK/G11 containment |
| Rotor Outer Diameter (`D_ro`) | `0.11950` | `119.50` | `v_tip = 165.2 m/s` @ `26,400 rpm` (`<= 200 m/s`) |
| CFRP Sleeve Thickness (`t_sleeve`) | `0.00300` | `3.00` | `SF_hoop = 1.61` *(uniform model, excludes end-web effect; local hot-overspeed est. `1,292 MPa`, `SF = 1.39` < `1.50` req; FEA confirmation pending)* |
| Magnet Radial Thickness (`h_m`) | `0.01300` | `13.00` | `L_seg = 2.0 mm` (75 axial × 16 circ = `1,200` segs) |
| Rotor Hub Inner Diameter (`D_ri`) | `0.07550` | `75.50` | Non-magnetic `Ti-6Al-4V` hub |
| Shaft OD / ID (`D_shaft`) | `0.04800` / `0.02200` | `48.00` / `22.00` | `17-4PH H925` hollow shaft (`L = 315.0 mm`) |
| Active Stack Length (`L_stk`) | `0.15000` | `150.00` | `1,395` laminations @ `0.10 mm`, `k_st = 0.93` |
| Total Package Axial Length (`L_tot`) | `0.27500` | `275.00` | `<= 0.320 m` (`REG-33`; `35 mm` EW/side + `55 mm` non-active) |

### 7.3 BOM & Tolerance-Propagated Mass Rollup (`docs/deliverables/bom_and_mass_rollup.csv`)
| Rollup Category | Min (kg) | Nominal (kg) | Max (kg) | Band / Limit Check |
| :--- | ---: | ---: | ---: | :--- |
| Active EM (RSS) | `23.14` | `23.49` | `23.96` | `+2.00% / -1.48%` (incl. `2×12.5 mm` solid end webs, exact `6.492 kg` Cu parity) |
| Active + Insulation (RSS) | `23.58` | `23.94` | `24.42` | Nominal `<= 24.0 kg` (`+0.064 kg` margin) |
| Active + Insulation (Worst-Case Arithmetic) | `23.18` | `23.94` | `24.98` | **`-0.975 kg` over `24.0 kg` soft ceiling (`REC-02`)** |
| Dry Assembly (RSS) | `32.11` | `32.48` | `32.97` | **`±1.51%` (`<= ±3.0%` FIA Art. 3.3)** |
| Dry Assembly (Worst-Case Arithmetic) | `31.54` | `32.48` | `33.69` | `0.00%` overhead-ratio estimate (`BOM-08..12` from clash-free 3D STEP solids) |
| Wet Assembly (RSS) | `32.27` | `32.63` | `33.12` | `+0.153 kg` `Castrol ON DC 15` holdup |
| Vehicle Effective Mass `M_eff` (RSS) | `54.18` | `54.54` | `55.03` | `mass_equivalence = 4.0 kg/kW` |

- **Density Metrics:** Specific Power `14.622 kW/kg` active peak (`7.520 kW/kg` cont) / `10.776 kW/kg` dry peak; Torque Density `110.19 N·m/L` active peak / `49.00 N·m/L` package peak.

### 7.4 Verified Stage 6, Stage 7.1 & 3D Handoff Multiphysics Summary
- **Electromagnetics & Flux Map (`240`-row LUT, `docs/flux_map_lut.csv`):** GetDP `ListAlt` `nu_iron` probe err `1.42e-8%` (`< 0.1%`), solver-exported `(B, H)` err `<= 8.93e-8%` (`< 1.0%`), Arkkio/Park err `0.25%` rated / `0.61%` LUT max (`< 1.0%`), Bertotti fit err `4.39%` (`<= 10.0%`). **Core Magnetic Saturation (`check_magnetic_saturation_limits()`):** **PASS** — `B_tooth,steel = 1.969 T` (`0.86x`), `B_yoke,steel = 1.668 T` (`0.73x`) vs. `stator_steel.b_saturation_knee_t = 2.30 T` and `vac_vacoflux48_bh.csv` `b_table_max_t = 2.35 T` (`exceeds_knee = False`, `exceeds_table_max = False`). `T_rated = 230.3 N·m`, `T_peak = 449.1 N·m` (`352.7 kW` @ `7,500 rpm`), ripple `0.51%`, 3D GetDP reaction-shielding magnet eddy loss `P_mag,3D = 461.64 W` (vs. Stage 6.3b `8.21 W`), 3D Neumann end-winding `L_ew = 5.80 µH` / `R_ew = 5.388 mΩ`, peak `η_motor = 98.11%` (`η_system = 97.68%`), 820 V 6-point mission `η_motor = 97.39%` (`η_system = 96.80%`; `OP1–OP6` all feasible @ `620 V` & `820 V`).
- **Inverter & Insulation:** SVPWM headroom `+9.34%` @ `620 V`, `f_sw / f_e,max = 13.64` (`>= 12.0`), PDIV margin `+31.0%` (`2,900 V_pk` vs `2,000 V_pk` required @ `2,400 m`), cold overspeed UCG `E_ll_pk = 1,550.7 V` (`> 1,000 V`, mandates `< 10 µs` ASC latch).
- **Faults & Demagnetization:** All 10 contract cases (`CASE-01`..`CASE-07_COLD`) PASS (`CASE-04` hot recoil corner flux drop `0.0385% <= 0.5%`, `CASE-06` `0.0017%`; peak cold `T_sc_pk = -456.3 N·m` in `CASE-04_COLD`; peak cold `I_sc_pk = 1,293.1 A_pk` in `CASE-07_COLD <= 1,520 A_pk` `CAS380M17HM3` `I_DM`).
- **Coupled Thermal LPTN (`fea_to_lptn_closed = True`, updated with `P_mag,3D = 461.64 W`):** `180 kW` steady `T_w = 96.2 °C` (`<= 180`), `T_m = 145.8 °C` (`<= 200`), `T_sl = 144.8 °C` (`<= 204`), `T_brg = 103.6 °C` (`<= 150`), `T_oil_out = 67.2 °C` (`<= 120`); 10 s peak pulse `T_w = 139.0 °C`; 3 s stall `T_w = 151.3 °C`; 120 s soak-back `T_m = 146.8 °C`; hydraulic manifold `ΔP = 1.91 kPa` @ `60 °C` (`19.6 kPa` @ `0 °C`).
- **Mechanics, Rotordynamics, NVH & DFM:** `p_contact_min = 28.83 MPa`, `p_hub_mag_min = 5.66 MPa`, sleeve hoop `SF = 1.61` *(uniform model, excludes end-web effect; local hot-overspeed est. `1,292 MPa`, `SF = 1.39` rotor end / `1.42` web center — below `1.50` req, FEA confirmation pending; radial stress compressive)*, shaft-to-hub shrink-fit (`r_int = 24.0 mm`, `2×12.5 mm` solid end webs @ `z = ±68.75 mm`, `dr = 55 µm`): uniform-T `p_cold = 62.46 MPa`, `p_hot = 83.92 MPa`, combined `SF = 1.86` total-seat (`1.49 >= 1.25` under `1.25×` uneven single-web share), shaft SC torsion `SF = 17.56` on the `48 mm` center span (`SF ≈ 6.0` scaled to the stepped `35 mm` bearing journals, `>= 1.25`), adhesive SC shear `SF = 2.33`, coupled stepped-shaft (`48/35 mm`) + flexible `2×12.5 mm` web gyroscopic `N_cr1,BW = 59,383 rpm` (`2.25× N_ov`) and tilting `N_cr,tilt,BW = 90,980 rpm` (`3.45× N_ov`; `2.25×` @ `215 mm` CAD span, `1.72×` @ `265 mm` config span), hub end belling `0.023 mm` *(rotor end minus web center; full hot-standstill hub radius variation `0.171 mm`, `+95.8 µm` end to `-75.0 µm` mid-bay)*, low-speed 2-plane balance valid (`True`), `L10h = 20,010 h` (`>= 300 h`), dynamic airgap closure **`63.81%` of `0.85 mm` net fluid gap** (frozen Stage 6 gap retained per disposition), 3D `P2 TET10` stator yoke+housing modal `r=2` ovaling `907.4 Hz` (`0.62%` 2-level shift `<= 5.0%`), NVH modal margin `70.9%`, transient torsional `SF = 25.99` (`>= 1.25`). DFM: `Br -3%` torque drop `2.96%`, `±2°` angle var `1.07%`, live full-360° `+10% g_mech` eccentricity UMP (eggshell Maxwell stress) `Fx = +77.7 N` / `|F| = 77.7 N` (analytical `54.7 N`, ratio `1.42`), `a = 2` EMF unbalance `1.50%`, `build_factor = 1.50` `η` drop `0.108%` pts.

### 7.5 Gate 7 Readiness Status & Open Compliance Items (`HOLD_OPEN_ISSUES`)
7 of 10 automatic Gate 7 checks **PASS** (including *Fault Demagnetization & T_sc_pk Survival*, confirmed `2026-12-26` on verified `0.0385%` recoil drop for the open-source case study); **`Regulatory & Homologation Audit`** is **`FAIL`** (`22 PASS, 1 FAIL, 2 WAIVER_REQ, 0 WAIVER_ACCEPTED, 11 NOT_VERIFIED (of 36)`), **`Inverter SVPWM, UCG/ASC & PDIV Co-Design`** is **`FAIL`**, and **`Mechanical Containment, Shaft & Rotordynamics`** is **`FAIL`** (`63.8%` net-gap dynamic closure `> 35%`). Open items:
1. **`REG-33` (`FAIL`) — Net Clear Airgap (`0.85 mm` vs. `1.00 mm`):** Frozen Stage 6 geometry has `1.25 mm` iron-to-sleeve gap minus `0.40 mm` bore sleeve = `0.85 mm` net running clearance (`-0.15 mm` below the `1.00 mm` floor; `63.8%` dynamic closure on `2×12.5 mm` end webs). Marked honestly as `FAIL` (frozen `0.85 mm` retained per review disposition).
2. **`REG-09` (`WAIVER_REQ`) — Rated Power Factor:** Achieved `PF_rated = 0.848` at `180 kW @ 7,500 rpm` vs. assumption target `min_power_factor_rated = 0.88` (`-0.032` delta).
3. **`REG-17` (`WAIVER_REQ`) — Sustained ASC Characteristic Current (`feasibility.dq_envelope`):** Corrected FEA `I_ch = 305.5 A_rms` hot (`319.0 A_rms` cold ODE) vs. continuous phase rating `i_phase_cont_arms = 230.0 A_rms`. Sustained ASC thermal SOA is verified **PASS** on `Wolfspeed CAS380M17HM3` (`T_vj = 121.6 °C` @ `0.04 K/W`, `135.2 °C` @ `0.06 K/W <= 175.0 °C`).
4. **`NOT_VERIFIED` (11 clauses):** `REG-10`, `REG-11`, `REG-12`, `REG-13`, `REG-14` (vehicle/HV hardware test dossiers absent), `REG-22` (no costed BOM pricing sheet or R&D cap PDF), `REG-24` (`BOM-12` sensor SKUs TBD), `REG-25`, `REG-26` (vehicle gearbox/diff & FIA sealing/homologation dossiers absent), `REG-34` (unthrottled LUT peak `352.7 kW` shaft & `OP1` `369.6 kW` est. RESS DC exceed `350 kW` DC cap without a cited MCU DC-power-limiter control spec), and `REG-36` (RESS fire/flooding/UN 38.3 certs absent).

### 7.6 Frozen Deliverables Package Index
- Design Report (Markdown / PDF / JSON): `docs/deliverables/design_report_v1.md`, `docs/deliverables/design_report_v1.pdf`, `docs/deliverables/design_package_summary.json`
- BOM & Mass Rollup: `docs/deliverables/bom_and_mass_rollup.csv`
- CAD Manifest & Exports (verified STEP AP214 & 2D DXF): `docs/deliverables/cad/cad_manifest.json`, `docs/deliverables/cad/step/motor_assembly.step`, `docs/deliverables/cad/dxf/motor_cross_section_2d.dxf`
- MCU Controls Handoff: `docs/flux_map_lut.csv`
- Final AI-Agent-Run Compliance Audit: `docs/gate7_audit.md` (Prompt 7.4)

### 7.7 Case-Study Owner Dispositions & Open Holds (`2026-12-26`)
Status of open Stage 7 items for the open-source case study (`HOLD_OPEN_ISSUES`; no production tooling release):
1. **Demagnetization (`CASE-04` — Confirmed on Recoil `2026-12-26`):** Project owner explicitly confirmed `negative_hk_margin_confirmed = True` for the open-source case study (`CASE-04` localized pole-corner `H_k = -12.31%`, verified nonlinear recoil drop `0.0385% <= 0.5%`, `PASS (recoil)`; `CASE-06` `H_k = +0.34%`, drop `0.0017%`). Pole-corner chamfer refinement (`0.3–0.5 mm`) remains an Iteration 2 task.
2. **Material Curve Coverage & Pruned Lock:** `RECOMA 35E` cold-corner treatment (`0.0 °C` energized racing floor / `-20.0 °C` non-energized storage preload; demag conservatively checked against measured `20.0 °C` curve) and `VACOFLUX 48` `> 1,000 Hz` physically anchored Bertotti `k_c` extrapolation (`4.39%` max rel. err.) are retained for the case study. `library_lock.json` contains `16` active project materials. Production hardware release remains gated on replacing the `7` `[Case Study Assumption]` datasets listed in Sec. 5.8.
3. **Engineering-Assumption Waivers (`REG-09` & `REG-17` — OPEN `WAIVER_REQ`, `WAIVER_ACCEPTED = 0`):** Not marked formally accepted in `docs/gate7_audit.md` or `design_package_summary.json` — kept open as `WAIVER_REQ` (`REG-09`: `PF_rated = 0.848` vs. `0.88`; `REG-17`: `I_ch = 305.5 A_rms` hot vs. `230.0 A_rms` cont; `CAS380M17HM3` thermal SOA `T_vj = 121.6–135.2 °C <= 175.0 °C` passes).
4. **Net Clear Airgap (`REG-33` — `FAIL`) & `11 NOT_VERIFIED` Clauses:** Kept honestly open as `HOLD_OPEN_ISSUES` (`REG-33`: `0.85 mm` net bore-sleeve clearance `< 1.00 mm`, `63.81%` net-gap dynamic closure; `REG-10`–`14`, `22`, `24`–`26`, `34`, `36` require downstream vehicle/HV/pricing/MCU-limiter dossiers).

---

## Appendix A: Open Design Parameters for Stage 2
- **Locked at Gate 1 (principal-engineer direction — revisit only if Stage 5/6 physics forces revision):** `ucg_safe_state = active_short_circuit (ASC)` (`REG-17`).
- **Radial-Flux Machine Topology & Skew:** `flux_direction` (`radial_inner_rotor` vs. `radial_outer_rotor`), `rotor_type` (`spm_halbach` vs. `spm_radial` vs. `ipm_v`/`ipm_delta`/`ipm_flat`), `winding_type` (`distributed` vs. `fractional_slot_concentrated`), pole/slot count (`p`, `Q_s`), `axial_skew_steps`, `total_skew_angle_mech_deg`.
- **Phase Count, Winding & Inverter Co-Design:** `num_phases` (`3` vs. asymmetric `6`-phase `30°` — both in scope per `REG-23`), `winding_connection` (`star_isolated` vs. `star_grounded` vs. `delta`), `coils_per_slot_layers` (`1` vs. `2`), `parallel_paths_max`, SiC power-module voltage class (`1,700 V` vs. `1,200 V`), and optional `inverter_loss_model`.
- **Active Core, Rotor Hub/Shaft, Housing & Bearings:** Stator core alloy (Co-Fe `VACODUR 49`/`VACOFLUX 48` vs. thin Si-Fe `NO10`/`NO20`/`Super Core`, all `>= 0.05 mm` per `REG-18`), `k_st`, `core_loss_build_factor`, rotor hub/core material (`is_magnetic`), shaft alloy & hollow-bore geometry (`shaft_inner_diameter_m`, `shaft_outer_diameter_min_m`, `bearing_span_m`), housing alloy, ceramic hybrid bearing SKU (within permitted types under `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 9.1, p. 30).
- **Permanent Magnet & Containment Sleeve:** Magnet grade (`Sm2Co17` `RECOMA 35E` vs. high-temp `NdFeB` `N42EH`/`VACODYM`), exact manufacturable `axial_segment_length_m` (minimized to the lowest allowed/manufacturable value for highest efficiency per `REG-19`), circumferential segmentation, adhesive grade; rotor containment sleeve laminate (`Torayca T1000G`/`T1100G` PAN CFRP `<= 550 GPa`, `<= 1.92 g/cm³` per `REG-21`, required only for `radial_inner_rotor + spm_*`, `null` for IPM/outer-rotor).
- **Conductor, Insulation & Cooling Architecture:** `conductor_type` (`compacted_litz` vs. `hairpin` vs. `stranded`), strand/bar sizing, net `k_cu`, slot liner/separator/wedge & `stator_bore_sleeve_thickness_m`, insulation thermal class & `max_winding_hotspot_c`, `cooling_method` (direct in-slot/end-winding oil vs. OD spiral jacket), PFAS-free `coolant_type` (`Shell MIDEL 7131`, `Castrol ON DC 15`, or water-glycol per `REG-28`), coolant flow rate & inlet temperature.
- **Position Feedback Sensor:** Sensor technology (resolver vs. inductive/eddy-current) within the `<= 2` angular position sensors per MGU cap (`REG-24`).
- **Deferred External Reference Gaps (track for Gate 1/2 sign-off):** Full licensed IEC PDFs (`60034-18-41`, `60664-1`, `60034-1`, `TS 60034-25`), annual Manufacturer R&D cost-cap ceiling (*FIA FE Financial Regulations*), confidential Spark `Drawing 13` CAD (`SRT-00312449 Rev G.1`) & Podium AT RESS Data Package (currently covered by `[Engineering Assumption — Gate 1]` specs under `docs/references/assumptions/`).
