# Consolidated Electric Machine Design Report — FE_S13_Rear_MGU_v2

## 1. Document Control, Provenance & Executive KPI Scorecard

| Field | Value |
| :--- | :--- |
| **Report ID / Revision** | `FE_S13_Rear_MGU_v2-DR-v1` / `v1.0` |
| **Date (UTC)** | `2026-12-25T11:22:47Z` |
| **Author / Reviewer** | EM-Design-Workflow Agent / Principal Electrical Engineer |
| **Design Status / Gate 7** | `CANDIDATE_REVIEW` / **HOLD_OPEN_ISSUES** |
| **Schema & Upstream Lock** | `v2.3` / `99635d1a8fd2e6fb4edba7779e5f92bace5c47bc` |
| **Topology** | `radial_inner_rotor` / `spm_halbach` / `distributed` (`6`-ph, `2p=8`, `Qs=48`) |

### Executive KPI Scorecard

| KPI | Target / Limit | Achieved (Nominal) | Range / Margin |
| :--- | :--- | :--- | :--- |
| **Peak / Continuous Power** | 350.0 kW / 180.0 kW | 449.1 Nm @ 7500 RPM | Pulse 10.0 s, Regen 350.0 kW |
| **Speed Envelope** | Base 7500 / Max 22000 RPM | Overspeed 26400 RPM (1.20x) | CPSR 2.93:1 |
| **Mission / Peak Efficiency** | Weighted Duty Cycle | **97.70%** | Peak **98.40%** |
| **Active + Insulation Mass** | <= 24.00 kg | **23.801 kg** | [23.446, 24.257] kg (RSS), WC max 24.768 kg |
| **Dry / Wet Assembly Mass** | Vehicle `M_eff` | **34.512 kg** dry / 34.636 kg wet | `M_eff` = 54.762 kg (±2.36%) |
| **Specific Power & Torque Density** | Active / Dry | **14.71 kW/kg** (act.) / 10.14 kW/kg (dry) | **110.2 Nm/L** (act.) / 49.0 Nm/L (pkg) |

## 2. Key Design Requirements & Regulatory Compliance Matrix

- **DC-Link Window:** `V_dc_min=620.0 V` | `V_dc_nom=820.0 V` | `V_dc_max=1000.0 V` | `m_i_max=0.950` | `f_sw=20.0 kHz`
- **Envelope Limits:** `OD_max=215.0 mm` | `L_max=320.0 mm` | `Housing wall=10.0 mm` | `T_amb_min=-20.0 C` | `Min lam=0.050 mm`

- **Compliance Status Summary:** 23 PASS, 0 FAIL, 2 WAIVER_REQ, 11 NOT_VERIFIED (of 36)

| ID | Parameter | Required Limit | Achieved Value | Status | Citation |
| :--- | :--- | :--- | :--- | :---: | :--- |
| `REG-01` | Statutory Max Rear MGU Rotor Speed | `<= 100,000 rpm` (`<= 10,472.0 rad/s`) | Max op 22000 rpm / overspeed 26400 rpm (<= 100,000 rpm) | **PASS** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.3.1, p. 20 |
| `REG-02` | Operating Speed Envelope (`max_operating_speed_rpm`, `base_speed_rpm`) | `max_operating_speed_rpm = 22,000 rpm` (`2,303.8 rad/s`; band `20,000–24,000 rpm`); `base_speed_rpm = 7,500 rpm` (`785.4 rad/s`; band `7,500–8,500 rpm`); single-speed reduction `i_ | base 7500 rpm / max 22000 rpm; OP1-OP6 feas 620V=True, 820V=True | **PASS** | `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 1; `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 13.8, p. 36 |
| `REG-03` | Overspeed Test Factor (`overspeed_factor`) | `1.20` (`26,400 rpm` / `2,764.6 rad/s` at `22,000 rpm` max operating speed) | 1.20x (26400 rpm); sleeve_4c=True, shaft_rd=True | **PASS** | `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 1 |
| `REG-04` | Rotor Tip-Speed Ceiling | `<= 200.0 m/s` advisory ceiling at overspeed (target `150–185 m/s` at `26,400 rpm`) | 165.2 m/s @ 26400 rpm (<= 200.0 m/s) | **PASS** | `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 1 |
| `REG-05` | Non-Variable Rotor Inertia | `0 DOF` relative motion among rotor components; inertia magnitude: `NOT DEFINED IN SOURCES` | 0 DOF rigid rotor (Ti-6Al-4V Grade 5 (AMS 4928), PAN IM7/T1000G + CYCOM 5250-4 BMI Laminate; p_slv=28.83 MPa, p_hub_mag=5.66 MPa, p_sh_cold/hot=15.44/20.87 MPa, adh=True) | **PASS** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.3.1, p. 20 |
| `REG-06` | Structural SC Survival, Balancing & Bearing Life | `sc_mech_safety_factor_min = 1.25` under cold/hot $T_{\text{sc,pk}}$; rotor balance `ISO 21940-11 G2.5` (target `G1.0`); `bearing_min_l10h_hours = 300.0 h` (`1,080,000 s`) | SC torsion SF=17.56, adh SF=2.33, trans tor SF=25.99 (>=1.25), L10h=20010 h (>=300 h) | **PASS** | `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 3; `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 9.1, p. 30 |
| `REG-07` | Maximum Car / DC-Bus Voltage (`v_dc_bus_max_v`) | `<= 1,000.0 V DC` at all times on Power Bus / car (Voltage Class B: `> 60 V DC` / `> 30 V AC rms`) | V_dc_max=1000 V DC (<= 1,000 V DC; MGU phases exempt) | **PASS** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.6, p. 22; `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.12, p. 19; `FIA_Appendix-J-Art-251-Classific |
| `REG-08` | Nominal & Low-SOC Loaded DC-Bus Voltage (`v_dc_bus_nominal_v`, `v_dc_bus_min_v`) | `v_dc_bus_nominal_v = 820.0 V` (`750–820 V`); `v_dc_bus_min_v = 620.0 V` (loaded low-SOC sag band `580–650 V`; absolute BMS cut-off `450 V`) | V_dc_nom=820 V, V_dc_min=620 V; OP1-OP6 feas 620V=True, 820V=True | **PASS** | `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 2, Sec. 4.3, Sec. 9 |
| `REG-09` | SVPWM Modulation Ceiling, Switching Freq., Phase Current & PF | `inverter_modulation_index_max = 0.95` (`V_ll_pk = 589.0 V`, `V_ph_pk = 340.1 V`, `V_ph_rms = 240.5 V` @ `620 V`); `f_switching_pwm_hz = 20,000.0 Hz` (`20–24 kHz`); `min_pwm_to_fun | m_i=0.95 (SVPWM +9.3% @ 620 V), f_sw=20000 Hz (ratio 13.64 >= 12.0), PF_rated=0.848 vs 0.88 | **WAIVER_REQ** | `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 9 |
| `REG-10` | External DC-Link Capacitance & Non-MGU Bus Load | External capacitor to RESS `<= 0.001 F` (`<= 1 mF`) per rear PWT, per front PWT, and per DC-DC function; equivalent resistance of all non-MGU devices on DC power bus `>= 255 Ω` at  | No DC-bus capacitor BOM or non-MGU load resistance test dossier on disk (vehicle/MCU scope) | **NOT_VERIFIED** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.1, p. 21; Art. 6.3.2, p. 20 |
| `REG-11` | Active Bus Discharge & GCB Isolation | Power Bus capacitors `< 60 V` within `2 s` after disconnection of all energy sources; GCB isolates both `+Ue`/`-Ue` poles inside RESS via `>= 2` independent systems (`>= 1` manual  | No active bus discharge (<60 V in 2 s) or GCB isolation test report on disk (vehicle/RESS scope) | **NOT_VERIFIED** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 8.4, 8.6, pp. 23–24; `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.4.1g, p. 14; C.12, p. 19; C.17–C.18 |
| `REG-12` | HV Isolation Resistance & Continuous Surveillance | `>= 100 Ω/V` DC (`>= 100 kΩ` @ `1,000 V`) and `>= 500 Ω/V` AC (`>= 500 kΩ` @ `1,000 V`); component-level wet test `>= 500 Ω/V` at `>= 100 V DC`; continuous on-board IMD monitoring  | No wet hi-pot isolation resistance (>=100/500 Ohm/V) or IMD CAN test report on disk | **NOT_VERIFIED** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 8.8.4, p. 25; Art. 8.17–8.19, p. 27; `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.9–C.10, pp. 18–19;  |
| `REG-13` | Equipotential Bonding, Touch Voltage & Capacitive Coupling | Bonding resistance `<= 0.1 Ω` between simultaneously touchable exposed conductive parts (`< 0.1 Ω` @ `>= 0.2 A` per UN R100); touch voltage `<= 60 V DC` / `<= 30 V AC rms`; DC capa | No 4-wire equipotential bonding (<=0.1 Ohm) or capacitive coupling (<0.2 J) test report on disk | **NOT_VERIFIED** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 8.15–8.16, p. 27; `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.6.1, p. 16; C.7b/d, C.8, p. 18; `UNECE |
| `REG-14` | Ingress Protection, HV Connectors & Clearance/Creepage | Equipment `>= IP55` (ISO 20653); HV connectors `>= IP65` mated / `IP2X` unmated (Tech Regs) and `IP67` mated / `IP66` de-mated contact-to-cable (App. J); withstand `1.5 kV @ 98% RH | No IP55/IP67 connector certificate, humidity withstand test, or HVIL/creepage CAD audit on disk | **NOT_VERIFIED** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.2, p. 21; Art. 8.22–8.24, p. 27; Art. 16.4, p. 50; `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.2b, |
| `REG-15` | Partial Discharge Inception Voltage Floor (`pdiv_min_v_pk`) | `>= 2,900.0 V_pk` at sea-level room temperature (range `2,500–3,200 V_pk`; `max_voltage_overshoot_factor = 1.6`) | PDIV floor 2900 V_pk vs req 2000 V_pk (+31.0% margin) | **PASS** | `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 9 |
| `REG-16` | Operating Altitude (`operating_altitude_m` / Paschen Derating) | `2,400.0 m` (`76,000 Pa` / `760 mbar` barometric floor; ~22% Paschen PDIV drop & ~24% radiator air-density reduction) | Altitude 2400 m (75.6 kPa) applied in PDIV (req 2000 V_pk) & radiator boundary (60 C) | **PASS** | `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4; `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 2 & Sec. 5.2 |
| `REG-17` | UCG Safe-State Strategy & Fault Shutdown (`ucg_safe_state`) | `ucg_safe_state = active_short_circuit` (`ASC`). Related hard bounds: MCU must detect major faults (short circuits, over/under voltage) & shut down drivetrain; single-locked-wheel  | ASC (active_short_circuit): I_ch=305.5 A_rms vs I_cont=230.0 A_rms; Wolfspeed CAS380M17HM3 Tj=121.6/135.2 C <= 175.0 C (SOA=True) | **WAIVER_REQ** | `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.5, p. 15; C.6, p. 16; `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.1, p. 21; Art. 7.6, p. 22; `FIA_ |
| `REG-18` | Minimum Electrical Steel Lamination Thickness (`min_steel_lamination_thickness_m`) | `>= 5.0 × 10^-5 m` (`>= 0.05 mm`) used in any part of the rear MGU | VACOFLUX 48 t=0.10 mm (>= 0.05 mm) | **PASS** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.3.1, p. 20 |
| `REG-19` | Magnet Lamination / Segmentation Rules (`axial_segment_length_m`) | Minimize `axial_segment_length_m` to the **minimum allowed** (regulatory lamination floor `>= 5.0 × 10^-5 m` / `>= 0.05 mm` and practical sintered-magnet manufacturability / bond-l | RECOMA 35E L_seg=2.0 mm (>= 0.05 mm; 75 axial slices, P_mag=8.21 W, T_m=97.9 C <= 200.0 C) | **PASS** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.3.1, p. 20; Art. 17.1, p. 52 |
| `REG-20` | Internal MGU / Magnet / Electrical Material Exemptions & Commercial Availability | All internal MGU, MCU, and RESS elements (plus seals, fluids, coatings, adhesives, thermal insulation) exempt from structural permitted-material caps — no ban on Co-Fe, NdFeB, or S | Verified datasheets on disk (VAC_VACOFLUX-48.pdf, Arnold_RECOMA-35E_Sm2Co17.pdf, Wolfspeed_CAS380M17HM3-1700V-380A-SiC-Half-Bridge-Module_Rev-4-Sep-2025.pdf); internal EM elements exempt per Art. 17.1 (non-exclusive commercial supply contract TBD at homologation) | **PASS** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 17.1, p. 52; Art. 6.3.2, p. 20 |
| `REG-21` | External / Structural Metallic & Composite Material Caps | Metallic specific yield modulus `<= 40 GPa/(g/cm³)` (FIA Test Proc. 03/02); Mg sheet `>= 3 mm`; Cu-Be `<= 2.5%` wt Be; Ni alloys `50% < Ni < 69%`; Ti forbidden on `< 15 mm` male fa | Al 7075-T6 housing, Ti-6Al-4V Grade 5 (AMS 4928) hub (E/rho=25.69 <= 40), 17-4PH Stainless (UNS S17400, Cond. H925) shaft (E/rho=25.29 <= 40), PAN IM7/T1000G + CYCOM 5250-4 BMI Laminate sleeve (rho=1580 <= 1920 kg/m3, E=165 <= 550 GPa, t=3.0 mm, SF=1.61 >= 1.50, CNT banned=True) | **PASS** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 17.1, pp. 52–53 |
| `REG-22` | Manufacturer Perimeter Price Cap & R&D Cost-Cap Rules | Manufacturer Perimeter customer selling price cap `<= €575,000` excl. VAT (S13: MGU, MCU, GBX, Casing/Susp., E&E, Hydraulics); spare parts catalogue `<= 135%` of selling price; Man | No costed BOM pricing sheet vs EUR 575k / EUR 726k caps on disk; R&D cost cap NOT DEFINED IN SOURCES | **NOT_VERIFIED** | `FIA_FE-Manufacturer-Registration-Procedure_S13-16-V3.pdf`, Art. 6.7, 6.9, 6.10, 6.12, 6.13, pp. 8–10 |
| `REG-23` | Phase-Count Limits (`num_phases`, `winding_connection`) | `num_phases ∈ {3, 6}` — both `3`-phase and asymmetric `6`-phase (`30°` shift) machines are in scope; no FIA regulatory limit on MGU phase count | 6-phase 30 deg star_isolated, a=2 | **PASS** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 6.1, 6.3.1, p. 20; `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 9 |
| `REG-24` | Rotor Position & MGU Temperature Sensors | Max `2` angular position sensors per MGU; all MGU & fluid temp sensors must be **contact** sensors; hydraulic pressure sensor `VariOhm EPT1200-K-25000-B5E` & direct proportional va | BOM-12 sensor/resolver SKUs marked TBD; no TL 112 part numbers or sensor count drawing verified on disk | **NOT_VERIFIED** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 8.8.1, 8.8.4, pp. 24–25; `FIA_Technical-List-112-FE-Gen4-Sensors-and-Valves_v00-2025-06-04.pdf`, p. 1 |
| `REG-25` | Rear Powertrain Count, Gearbox, Differential & Braking | Strictly `1` rear MGU (sprung mass, wholly inside survival cell / rear main structure); `1` single differential (no torque vectoring); `<= 6` reduction gear ratios (`1` homologated | No vehicle-level gearbox/single-differential/reverse/braking integration dossier on disk (EM scope only) | **NOT_VERIFIED** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 2.3, p. 10; Art. 6.1, p. 20; Art. 9.1, 9.3, 9.4, 9.5, p. 30; Art. 11.2, p. 33 |
| `REG-26` | Season Allocation, FIA Sealing & Homologation Cycle | `1` rear MGU, `1` rear GBX, `1` rear MCU per car/season + `2` Floating Spares each per competitor (FIA-sealed); `1` Car homologation valid Seasons 13–16 with `1` MGU Kit Token upgr | No FIA season allocation/sealing/homologation dossier on disk (internal life L10h/Class H tracked in REG-06/REG-35) | **NOT_VERIFIED** | `FIA_FE-Sporting-Regulations_2026-2027.pdf`, Art. 18.3–18.4, 18.6, 18.8–18.9, pp. 23–24; `FIA_FE-Manufacturer-Registration-Procedure_S13-16-V3.pdf`, Art. 9.8, p. 13 |
| `REG-27` | Phase-Change Cooling Ban & Stationary Conditioners | Phase-change cooling (solid–liquid–gas state change) **forbidden** within Manufacturer Perimeter | Single-phase direct_in_slot_oil (castrol_on_dc15); 0 g phase-change media; ONB/CHF ss=True, pk=True | **PASS** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 1.72–1.73, p. 9; Art. 6.1, 6.5.1, p. 20; `FIA_FE-Sporting-Regulations_2026-2027.pdf`, Art. 17.11a, p. 23; Art. 23.2, p. 2 |
| `REG-28` | Fluorinated / PFAS Dielectric Fluid Restriction | PFAS / fluorinated dielectric fluids (3M Novec, Fluorinert, PFPE, HFE) banned by project policy (not banned by FIA Tech Regs) | PFAS policy ban active; coolant=castrol_on_dc15 (Castrol_ON-Immersion-DC15_TDS.pdf verified on disk) | **PASS** | `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4; `FIA_Formula_E_Gen4_RESS_and_MCU_Interface_Spec.md`, Sec. 5.2 |
| `REG-29` | Maximum Coolant Inlet Temperature Boundary | `60.0–65.0 °C` (`333.15–338.15 K`) nominal sidepod radiator inlet at `45 °C / 2,400 m` | T_inlet=60.0 C (60-65 C), T_out=66.2 C (<= 120.0 C bulk cap), SS LPTN=True | **PASS** | `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4 |
| `REG-30` | Cold-Soak Floor (`t_ambient_min_c`) & Hot Ambient (`t_ambient_max_c`) | `t_ambient_min_c = -20.0 °C` (`253.15 K`) cold soak (`0–5 °C` cold-track fluid start); `t_ambient_max_c = 45.0 °C` (`318.15 K`) track / `80.0 °C` (`353.15 K`) rear bay | T_min=-20.0 C storage / 0.0 C race, T_max=45.0 C; cold/hot sleeve=True, stator_shrink=True, shaft_shrink=True | **PASS** | `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`, Art. 266-C.4.1k, p. 14; C.14i, p. 20; `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 4 |
| `REG-31` | Vehicle Minimum Mass, Distribution & Parts Mass Tolerance | Complete car `>= 1,048.0 kg` (incl. `>= 82.0 kg` driver + seat + gear); `44–46%` front mass distribution; parts catalogue mass tolerance `±3%` for parts `> 0.100 kg` (`> 100 g`) | Dry mass RSS band ±2.36% (Active EM ±1.91%, Dry WC ±6.09%) <= ±3.0% FIA Art. 3.3 | **PASS** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 3.3, p. 14; Art. 5.1–5.2, p. 19 |
| `REG-32` | Active MGU Mass Cap & Housing Mass Overhead | `max_active_mass_kg = 24.0 kg` soft screening ceiling (updated v2.1 from `18.0 kg` so `M_eff` selects the optimum); `housing_mass_overhead_ratio = 0.45` (`0.35–0.55`) | BOM Active+Insul nom 23.80 kg (<= 24.0 kg; Active EM 23.45 kg, RSS 23.45-24.26 kg, WC max 24.77 kg) | **PASS** | `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 3 |
| `REG-33` | Package OD, Housing Radial Allowance, Axial Length & Mechanical Airgap | Must respect Drawing 13 Manufacturer Volumes; assumed bounds: `max_outer_diameter_m = 0.215 m` (`215 mm`), `stator_housing_radial_thickness_m = 0.010 m` (`10 mm`) → max core OD `0. | OD=206.0 mm (<= 215), L_tot=275.0 mm (<= 320), g_mech=1.25 mm (eff fluid gap 0.85 mm after 0.40 mm bore sleeve) | **PASS** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 3.1.3–3.1.4, pp. 12–13; Drawing 13, p. 70; `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 2 |
| `REG-34` | Peak Drive/Regen Power & Race Net Energy Caps | Rear PWT `<= 350,000 W` (`350 kW`) discharge (`~334.4 kW` shaft out) & `<= 350,000 W` (`350 kW`) regen (`~366.3 kW` shaft in) at RESS DC terminals; car total `600 kW` (Qualy, Attac | Unthrottled LUT peak 352.7 kW shaft @ 7500 rpm; OP1_LAUNCH_EXIT=347.7 kW shaft / 369.1 kW est. RESS DC (> 350.0 kW DC cap); OP5_PEAK_REGEN=349.2 kW shaft / 340.9 kW est. RESS DC (<= 350.0 kW); no MCU DC-power-limiter control spec or race energy telemetry cited on disk | **NOT_VERIFIED** | `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.4–7.5, pp. 21–22; `FIA_FE-Sporting-Regulations_2026-2027.pdf`, Art. 22.3, p. 28; Art. 23.5–23.6, p. 30; Art. 26.20, p.  |
| `REG-35` | Continuous Power, Pulse Duration & 6-Point Weighted Duty Cycle | `continuous_active_power_w = 180,000 W` (`180 kW`, band `160–200 kW`); `peak_pulse_duration_s = 10.0 s` (`3–5 s` regen); 6-point weighted duty cycle (`OP1_LAUNCH_EXIT` to `OP6_LIFT | 180 kW cont (T_w=93.1 <= 180 C), 10.0 s pulse (T_w=133.9 C), 6-pt weighted eta_mot=97.70% / eta_sys=97.11% (OP1-OP6 feas 620V=True, 820V=True) | **PASS** | `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 1–2 |
| `REG-36` | Vehicle Mass-Loss Equivalence & Transport/Fire Compliance | `mass_equivalence_kg_per_kw_loss = 4.0 kg/kW` (`4.0 × 10^-3 kg/W`, range `3.0–6.0 kg/kW`) `[Engineering Assumption — Gate 1]`; RESS UL 94 V-0 fluid-tight fire compartment, Stäubli  | Loss eq. 4.0 kg/kW applied (M_eff=54.76 kg); no RESS UL 94 V-0 fire compartment, Stäubli Dash 12 port, or UN 38.3 transport certificates on disk | **NOT_VERIFIED** | `Mission_Duty_Cycle_and_Environment_Assumptions.md`, Sec. 3; `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.1, 7.3, p. 21; Art. 16.1, p. 50; `UNECE_Manual-of-Tests-an |

## 3. Final Frozen Geometry & CAD Deliverables Manifest (`STEP` & `DXF`)

| Geometric Parameter | Value (mm) | SI Value (m / ratio) | Tolerance |
| :--- | ---: | ---: | :--- |
| Housing Outer Diameter | 206.000 | 0.206000 m | Envelope |
| Stator Outer Diameter | 186.000 | 0.186000 m | ±0.050 mm |
| Stator Inner Diameter | 122.000 | 0.122000 m | ±0.050 mm |
| Rotor Outer / Inner Diameter | 119.500 / 75.500 | 0.119500 / 0.075500 m | ±0.050 mm |
| Shaft OD / ID / Total Length | 48.00 / 22.00 / 315.0 | 0.04800 / 0.02200 m | ISO k5/h6 |
| Mechanical Air Gap / Bore Sleeve | 1.250 / 0.400 | 0.001250 m | ±5.0% ecc. |
| Active Stack Length / `k_st` | 150.00 | 0.15000 m / 0.930 | ±0.50 mm |
| End-Winding Overhang (DE / NDE) | 35.00 / 35.00 | 0.03500 m | Envelope |
| Slot Depth / Tooth Width / Opening | 20.87 / 3.74 / 2.40 | 0.02087 m | Wire-EDM/Stamp |
| Magnet Thickness / Pole Arc / Sleeve | 13.00 / 1.000 / 3.00 | 0.01300 m | ±0.050 mm |

**CAD Verification:** STEP Round-Trip = `PASS` | DXF Verification = `PASS` | Magnet Axial Segments = `75` (exported in STEP: `8`)

| File | Format | Units | Solids / Entities | Volume (cm^3) | Bounding Box (mm) | SHA-256 (12 chars) |
| :--- | :--- | :---: | :---: | ---: | :--- | :--- |
| `step/stator_core.step` | `STEP_AP214` | mm | 1 / 1 | 1505.50 | `[-93.0..93.0, -93.0..93.0, -75.0..75.0]` | `99c33d914e30` |
| `step/rotor_core.step` | `STEP_AP214` | mm | 1 / 1 | 230.44 | `[-43.8..43.8, -43.8..43.8, -75.0..75.0]` | `fc300d712fb7` |
| `step/rotor_shaft.step` | `STEP_AP214` | mm | 1 / 1 | 450.27 | `[-24.0..24.0, -24.0..24.0, -157.5..157.5]` | `f8643521f3ac` |
| `step/rotor_magnets.step` | `STEP_AP214` | mm | 128 / 128 | 615.36 | `[-56.8..56.8, -56.8..56.8, -75.0..75.0]` | `e26566a2afe1` |
| `step/rotor_sleeve.step` | `STEP_AP214` | mm | 1 / 1 | 164.70 | `[-59.8..59.8, -59.8..59.8, -75.0..75.0]` | `8c323fd9c7ec` |
| `step/winding_envelope.step` | `STEP_AP214` | mm | 2 / 2 | 581.71 | `[-81.9..81.9, -81.9..81.9, -110.0..110.0]` | `72c04fe0d0c7` |
| `step/housing_envelope.step` | `STEP_AP214` | mm | 1 / 1 | 1693.32 | `[-103.0..103.0, -103.0..103.0, -137.5..137.5]` | `abe734852cb0` |
| `step/motor_assembly.step` | `STEP_AP214` | mm | 135 / 135 | 5241.28 | `[-103.0..103.0, -103.0..103.0, -157.5..157.5]` | `d5302c3490fe` |
| `dxf/stator_lamination_2d.dxf` | `DXF_R2010` | mm | 0 / 772 | - | `[-102.3..102.3, -102.3..102.3, 0.0..0.0]` | `cbe073a5d818` |
| `dxf/rotor_lamination_2d.dxf` | `DXF_R2010` | mm | 0 / 7 | - | `[-65.7..65.7, -65.7..65.7, 0.0..0.0]` | `c2bade4f23a9` |
| `dxf/magnet_segment_2d.dxf` | `DXF_R2010` | mm | 0 / 13 | - | `[-65.7..65.7, -65.7..65.7, 0.0..0.0]` | `2ca294180fcc` |
| `dxf/motor_cross_section_2d.dxf` | `DXF_R2010` | mm | 0 / 845 | - | `[-113.3..113.3, -113.3..113.3, 0.0..0.0]` | `796f456fe5f1` |

## 4. Electromagnetic Performance, Winding & Loss Breakdown

| Parameter | Value | Parameter | Value |
| :--- | :--- | :--- | :--- |
| Winding Factor `k_w1` / Turns/ph | `1.0000` / `20` (`a=2`) | Net Copper Fill `k_cu` | `0.506` |
| `J_cu` (Cont / Peak) | `18.26` / `30.17` A/mm^2 | Linear Loading `A_lin` / `A*J` | `144.0 kA/m` / `2.63e+12 A^2/m^3` |
| `B_gap,1` / `B_tooth` / `B_yoke` | `0.798` / `1.969` / `1.668` T | Torque Ripple (pk-pk) | `0.51%` |
| `psi_d` (no-load) / `L_d` / `L_q` | `74.81 mWb` / `173.1 uH` / `152.6 uH` | End-Turn `R_ew` / `L_ew` | `4.912 mOhm` / `3.95 uH` |
| Rated Losses (`Cu` / `Fe` / `Mag` / `Slv` / `Wind`) | `4242` / `416` / `8` / `238` / `159` W | Top-Layer `k_AC` | `1.000` |
| Arkkio vs. Park Error | `0.250%` | Gate 6 Mesh Independence | `PASS` |
| Core-Loss Bertotti Fit Max Rel. Error | `4.39%` (limit `<= 15.0%`) | Fit Range / Notes | `PASS: max_rel_err=4.4% <= 10.0% over f=50..1000 Hz, B=1.50..2.00 T (n=6, dof=4).` |

## 5. Inverter Co-Design, Insulation PDIV & Controls Handoff

| Interface Parameter | Value | Limit / Notes |
| :--- | :--- | :--- |
| SVPWM Voltage at Base Speed | `534.0 V_ll,pk` vs `589.0 V` | Headroom `+9.34%` at `V_dc_min` |
| Rated Power Factor / PWM Ratio | `cos(phi)=0.848` / `f_sw/f_e_max=13.6` | Min ratio `12.0` |
| ASC Characteristic Current `I_ch` | `432.1 A_pk` | Safe state: `active_short_circuit` |
| UCG Open-Circuit `E_ll,pk` (Cold / Hot) | `1550.7 V` / `1433.1 V` | `V_dc_max=1000.0 V` |
| IEC 60034-18-41 PDIV Surge | `2000 V_pk` req vs `2900 V_pk` | Margin `+31.0%` |
| Adiabatic Pulse `Delta T_cu` / MCU Eff. | `112.1 K` / `99.40%` | EDM Mitigation: `YES` |

## 6. Worst-Case Fault & Demagnetization Audit

| Case ID | Source | `T_rot` (C) | `I_pk` (A) | `T_sc,pk` (Nm) | `min B_par` (T) | `H_k` Margin (%) | `SC Mech SF` | Status |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | :---: |
| `CASE-01` | `fixed_vector` | 200.0 | 537.4 | 436.2 | 0.094 | +13.11% | 17.56 | **PASS** |
| `CASE-02` | `fixed_vector` | 200.0 | 537.4 | -436.2 | 0.107 | +13.44% | 17.56 | **PASS** |
| `CASE-03` | `fixed_vector` | 200.0 | 537.4 | -0.8 | 0.011 | +5.42% | 17.56 | **PASS** |
| `CASE-04` | `solve_transient_ode` | 200.0 | 897.3 | -392.4 | -0.184 | -12.31% | 17.56 | **PASS** |
| `CASE-04_COLD` | `solve_transient_ode` | 0.0 | 983.9 | -456.3 | -0.205 | +26.93% | 17.56 | **PASS** |
| `CASE-05` | `solve_transient_ode` | 200.0 | 620.5 | -194.9 | 0.172 | +24.67% | 17.56 | **PASS** |
| `CASE-05_COLD` | `solve_transient_ode` | 0.0 | 655.6 | -218.2 | 0.181 | +51.00% | 17.56 | **PASS** |
| `CASE-06` | `fixed_vector` | 200.0 | 537.4 | 337.9 | -0.045 | +0.34% | 17.56 | **PASS** |
| `CASE-07` | `solve_transient_ode` | 200.0 | 1153.8 | -253.6 | 0.037 | +6.82% | 17.56 | **PASS** |
| `CASE-07_COLD` | `solve_transient_ode` | 0.0 | 1293.1 | -300.7 | 0.033 | +39.10% | 17.56 | **PASS** |

## 7. Coupled Thermal LPTN & Hydraulics Summary

| Thermal Metric | Steady Continuous | Transient Peak Pulse | Limit / Margin |
| :--- | ---: | ---: | :--- |
| Winding Hotspot | 93.1 C | 133.9 C | Limit 180.0 C (Cont `+86.9 K`, Pulse `+46.1 K`) |
| Rotor Magnet Hotspot | 97.9 C | 97.9 C | Limit 200.0 C (Margin `+102.1 K`) |
| Sleeve / Bearing Temp | 111.0 C | Bearing 89.1 C | Margin `+60.9 K` |
| Stall / Post-Peak Soak-Back | Stall 145.7 C | Soak-back 97.9 C | FEA-to-LPTN Closed: `YES` |
| Coolant Outlet / `Delta P` | 66.2 C | 1.8 kPa (Cold 27.1 kPa) | Inlet 60.0 C |

## 8. Mechanical Integrity, Rotordynamics & NVH Summary

| Mechanical / NVH Metric | Achieved | Requirement / Notes |
| :--- | :--- | :--- |
| Sleeve 4-Corner Contact Pressure | `28.83 MPa` (cold_overspeed), hub-mag `5.66 MPa` | Hoop SF `1.61` / Radial SF `13421772800000000.00` |
| Shaft Torsion SF (Cold `T_sc,pk`) / Adhesive SF | `17.56` / `2.33` | Survives worst-case fault torque |
| 1st Bending Critical Speed `N_cr1` | `39844 RPM` (`1.51x` overspeed) | Target `>= 1.30x` |
| Bearing `L10h` / Dynamic Airgap Closure | `20010 h` / `29.9%` | Mechanical gap `1.250 mm` |
| Dominant NVH Radial Mode & Modal Margin | Mode `r=24` @ `3000 Hz` | Modal separation `70.9%` |
| Torsional Campbell Crossings & Stage 6 Transient Check | `1*fe` @ `10921 RPM`, `2*fe` @ `5461 RPM`, `6*fe` @ `1820 RPM`, `12*fe` @ `910 RPM` | Peak shear `23.8 MPa`, SF `25.99` - `PASS (SF 25.99 >= 1.25)` |

## 9. DFM Tolerance Stack-Up & Pareto Optimization

- **`Br_min` Torque Drop:** `2.96%` | **Magnet `±2 deg` Torque Variance:** `1.07%`
- **10% Eccentricity UMP Radial Force:** `77.7 N` | **Parallel-Path EMF Unbalance:** `1.50%`
- **Upper Build-Factor Efficiency Drop:** `0.11%` | **Pareto Candidates Evaluated:** `1400` (NSGA-II (40 feasible); decision=RETAIN_STAGE6_BASELINE)

## 10. Bill of Materials (BOM) & Weight-Range Rollup

| ID | Subsystem | Component | Material / Spec | Qty | Key Dimensions (mm) | Min (kg) | Nom (kg) | Max (kg) | Basis |
| :--- | :--- | :--- | :--- | :---: | :--- | ---: | ---: | ---: | :--- |
| `BOM-01` | `active_em` | Stator Lamination Stack | VACOFLUX 48 (0.100 mm) | 1395 | OD 186.00 / ID 122.00 / L 150.00 (Qs=48, k_st=0.930) | 11.093 | **11.369** | 11.649 | `cad_solid_volume` |
| `BOM-02` | `active_em` | Rotor Core / Hub | Ti-6Al-4V Grade 5 (AMS 4928) | 1 | OD 119.50 / ID 75.50 / L 150.00 | 1.006 | **1.021** | 1.036 | `cad_solid_volume` |
| `BOM-03` | `active_em` | Permanent Magnets (Axially Segmented) | RECOMA 35E | 1200 | t=13.00, L_seg=2.00 (16 circ x 75 axial) | 5.005 | **5.107** | 5.210 | `cad_solid_volume` |
| `BOM-04` | `active_em` | Rotor Containment Sleeve | PAN IM7/T1000G + CYCOM 5250-4 BMI Laminate | 1 | OD 119.50 / t=3.00 / L 150.00 | 0.247 | **0.260** | 0.273 | `cad_solid_volume` |
| `BOM-05` | `active_em` | Stator Winding Copper (Active Slot) | OFHC Cu (compacted_litz) | 48 | k_cu_net=0.506, L_stk=150.00 | 3.554 | **3.702** | 3.961 | `analytical_geometry` |
| `BOM-06` | `active_em` | Stator Winding Copper (DE + NDE End-Turns) | OFHC Cu (compacted_litz) | 2 | Overhang DE=35.0 / NDE=35.0 | 1.867 | **1.987** | 2.195 | `analytical_geometry` |
| `BOM-07` | `winding_insulation` | Slot Liners, Wedges, VPI Resin & Magnet Adhesive | Class 180 C Insulation System | 1 | Liner=0.25, Sep=0.25, Wedge=1.50 | 0.302 | **0.356** | 0.445 | `analytical_geometry` |
| `BOM-08` | `structural_mech` | Rotor Shaft (Hollow/Solid) | 17-4PH Stainless (UNS S17400, Cond. H925) | 1 | OD 48.00 / ID 22.00 / L 315.0 | 3.437 | **3.490** | 3.542 | `cad_solid_volume` |
| `BOM-09` | `structural_mech` | Stator Housing & Cooling Jacket | Al 6061-T6 / 7075-T6 | 1 | Envelope OD 206.0 x L 275.0 | 3.574 | **3.972** | 4.567 | `overhead_estimate` |
| `BOM-10` | `structural_mech` | DE & NDE Endbells, Seals & Fasteners | Al 7075-T6 / Ti fasteners | 1 | Envelope OD 206.0 x L 275.0 | 1.625 | **1.805** | 2.076 | `overhead_estimate` |
| `BOM-11` | `thermal_ancillary` | Hybrid Ceramic Bearings & Oil Jets | Si3N4 / 52100 + PEEK nozzles | 1 | Envelope OD 206.0 x L 275.0 | 0.780 | **0.867** | 0.997 | `overhead_estimate` |
| `BOM-12` | `sensors_hv` | HV Phase Busbars, Resolver & Temp Sensors | Cu busbars + PT1000 + Resolver | 1 | Envelope OD 206.0 x L 275.0 | 0.520 | **0.578** | 0.664 | `overhead_estimate` |
| `BOM-13` | `coolant_wet` | Internal Coolant Holdup (Wet Allowance) | castrol_on_dc15 | 1 | Est. holdup 0.15 L @ 835 kg/m3 | 0.112 | **0.125** | 0.137 | `analytical_geometry` |

### Mass Rollup Tiers (RSS vs. Worst-Case Arithmetic)

| Mass Tier | Min (kg) | Nominal (kg) | Max (kg) | Band | Notes |
| :--- | ---: | ---: | ---: | :---: | :--- |
| Active EM Only (RSS) | 23.094 | **23.446** | 23.893 | ±1.91% | Steel + Rotor Core + Magnets + Sleeve + Cu |
| Active + Insulation (RSS) | 23.446 | **23.801** | 24.257 | ±1.91% | Limit `24.00 kg`, Margin `+0.199 kg` |
| Active + Insulation (Worst-Case) | 23.074 | 23.801 | 24.768 | ±4.06% | WC Margin `-0.768 kg` |
| Total Dry Assembly (RSS) | 33.937 | **34.512** | 35.326 | ±2.36% | Includes shaft, housing, bearings, sensors |
| Total Wet Assembly (RSS) | 34.062 | **34.636** | 35.451 | ±2.35% | Includes internal coolant holdup |
| Vehicle Effective Mass `M_eff` | 54.188 | **54.762** | 55.577 | ±1.49% | Weighted loss eq. `4.00 kg/kW` |

## 11. Prototyping Plan & Next Design Iteration Recommendations

### `REC-01` [P0_CRITICAL] (NEXT_ITERATION) — Increase 2nd-quadrant knee-field (H_k) demagnetization margin prior to tooling release
- **Domain / Owner:** Electromagnetics / Demagnetization | `EM Lead`
- **Trigger:** `worst_hk_margin=-12.31%, flux_drop=0.04%`
- **Rationale:** Localized corner demagnetization margin is below 5% or shows >0.5% irreversible recoil flux loss under worst-case fault current at T_max.
  - Increase magnet radial thickness or chamfer pole corners (0.3-0.5 mm) to relieve tooth-tip slot-opening concentration.
  - Verify nonlinear 2nd-quadrant recoil re-solve across CASE-04/CASE-05 ODE peaks and check higher-HcJ magnet grade option.

### `REC-02` [P1_HIGH] (DFM_PROCUREMENT) — Recover active mass margin under worst-case manufacturing tolerances
- **Domain / Owner:** Mass Budget & BOM | `Chief Engineer / Manufacturing`
- **Trigger:** `active_margin_nom=+0.199 kg, worst_max=-0.768 kg`
- **Rationale:** Upper-bound stacking factor, stack length, and resin pickup tolerances push active mass close to or over the limit.
  - Audit end-winding overhang reduction and lamination stacking-factor guarantee with core stamper.
  - Weigh first-article lamination stack, magnets, and wound stator prior to housing assembly.

### `REC-03` [P1_HIGH] (NEXT_ITERATION) — Assess synchronous PWM / carrier harmonic losses at maximum speed
- **Domain / Owner:** Inverter / PWM Harmonics | `Power Electronics Lead`
- **Trigger:** `f_sw/f_e_max=13.6 (<15)`
- **Rationale:** Low carrier-to-fundamental ratio amplifies PWM ripple currents, rotor sleeve/magnet eddy heating, and sideband NVH.
  - Verify SiC switching loss thermal budget for higher f_sw or implement synchronized space-vector modulation above base speed.

### `REC-04` [P1_HIGH] (PROTOTYPING) — Validate hardware Active Short-Circuit (ASC) latching & cold UCG transition
- **Domain / Owner:** Fault Protection / Inverter | `Power Electronics Lead`
- **Trigger:** `cold_ucg_E_ll_pk=1551 V > V_dc_max=1000 V`
- **Rationale:** Cold overspeed open-circuit back-EMF exceeds DC-bus max, requiring deterministic ASC gate-drive engagement.
  - HIL/bench-verify inverter gate-drive fail-safe ASC latch latency (<10 us) and SiC SOA under cold overspeed fault.

### `REC-05` [P1_HIGH] (PROTOTYPING) — Execute staged prototype risk-reduction coupons before full A-sample build
- **Domain / Owner:** Prototype Build & Sub-Assembly Coupons | `Prototype Build Team`
- **Trigger:** `Standard Gate 7 Prototype Gate`
- **Rationale:** Coupon testing de-risks insulation PDIV, core loss build factor, and rotor containment before committing full A-sample hardware.
  - Build 1x stator motorette for PDIV, surge, thermal potting conductivity, and end-winding L_ew impedance check.
  - Build 1x dummy/live rotor assembly for cold/hot spin-pit overspeed (1.2x N_max) and adhesive/sleeve witness test.
  - Confirm first-article stator and rotor lamination stack k_st and dimensional CMM inspection against exported DXFs.

### `REC-06` [P1_HIGH] (PROTOTYPING) — Qualify filament-wound sleeve burst and radial interlaminar strength on witness rings
- **Domain / Owner:** Rotor Containment | `Mechanical / Composite Supplier`
- **Trigger:** `sleeve_min_sf=1.61 (req=1.50)`
- **Rationale:** Laminate hoop and radial interlaminar stresses require empirical knock-down verification on production winding tension.
  - Perform NOL-ring tensile and short-beam shear tests on filament-wound witness specimens.
  - Specify 100% ultrasonic NDT inspection of cured CFRP sleeve before final OD grind.

### `REC-07` [P1_HIGH] (VALIDATION_TEST) — Validate 2D FEA flux_map_lut.csv and efficiency map on back-to-back dynamometer
- **Domain / Owner:** Dyno Characterization & MCU Calibration | `Dyno Test & Controls Team`
- **Trigger:** `Standard Gate 7 Dyno Gate`
- **Rationale:** Empirical flux-linkage LUT calibration ensures accurate MTPA/MTPV and thermal derating in vehicle deployment.
  - Measure open-circuit back-EMF (amplitude, THD, d-axis alignment) across speed and temperature.
  - Map steady-state (i_d, i_q) flux linkages and losses across full torque-speed envelope to reconcile against docs/flux_map_lut.csv.
  - Execute controlled low-speed and high-speed ASC fault tests with phase current and shaft torque telemetry.

### `REC-08` [P2_MEDIUM] (NEXT_ITERATION) — Replace overhead-estimated housing/ancillary masses with detailed 3D CAD solids
- **Domain / Owner:** 3D CAD / Mass Maturity | `Mechanical CAD Lead`
- **Trigger:** `overhead_estimate_share=20.9% (>15%)`
- **Rationale:** Housing, endbells, bearings, and busbars currently use parametric overhead ratios rather than final 3D CAD BOM weights.
  - Import exported STEP assembly into 3D mechanical CAD, design mounting flanges/cooling ports, and feed exact solid masses back into bom_and_mass.py.

### `REC-09` [P2_MEDIUM] (NEXT_ITERATION) — Close 2D-to-3D fidelity gaps during B-sample / Iteration-2 refinement
- **Domain / Owner:** 3D Multiphysics Handoff (EM / CHT CFD / Structural NVH) | `3D Simulation & Systems Team`
- **Trigger:** `Standard Gate 7 3D Handoff`
- **Rationale:** 2D FEA + 11-node LPTN rely on analytical 3D end-turn L_ew/R_ew, axial magnet segmentation, and lumped HTCs.
  - 3D EM FEA (ElmerFEM): refine end-winding inductance L_ew, end-plate eddy losses, and axial flux fringing.
  - 3D CHT CFD (OpenFOAM): validate oil spray/jacket HTCs, pressure drop, and top-bar slot hotspot gradients.
  - 3D Structural/Modal FEA (CalculiX): verify shrink-fit contact, housing modal frequencies, and radiated acoustic SPL.

### `REC-10` [P2_MEDIUM] (PROTOTYPING) — Incorporate SiC shaft-voltage mitigation and hybrid ceramic bearing validation
- **Domain / Owner:** Bearing / EDM Reliability | `Mechanical / PE Lead`
- **Trigger:** `V_dc_max=1000 V (>=600 V)`
- **Rationale:** High-dV/dt SiC drives induce capacitive shaft voltage capable of fluting steel bearing raceways.
  - Confirm hybrid Si3N4 ceramic bearings and/or conductive shaft grounding ring in prototype BOM.
  - Measure shaft-to-housing common-mode voltage on dyno across PWM frequencies.

## 12. Baseline v3 Freeze Block & Gate 7 Sign-Off

| Gate 7 Item | Criterion | Measured | Status |
| :--- | :--- | :--- | :---: |
| Regulatory & Homologation Audit | Zero FAIL/WAIVER_REQ/NOT_VERIFIED rows & OD/axial <= envelope limits | 23 PASS, 0 FAIL, 2 WAIVER_REQ, 11 NOT_VERIFIED (of 36), OD 206.0/215.0 mm, L 275.0/320.0 mm | **FAIL** |
| Active Mass Budget | <= 24.00 kg | Nom 23.801 kg (WC max 24.768 kg) | **PASS** |
| 2D FEA Accuracy, Torque & Winding Limits | Mesh conv, |Arkkio-Park|<1%, Bertotti fit<=15%, T/k_cu/J_cu/paths ok | Conv=True, diff=0.25%, fit_err=4.4%, T=230.3/449.1 Nm, J=18.3 A/mm2 | **PASS** |
| Core Magnetic Saturation | B_tooth & B_yoke <= B_sat_knee (2.30 T), or explicitly confirmed by user | B_tooth=1.969 T (0.86x), B_yoke=1.668 T (0.73x) <= 2.30 T | **PASS** |
| Inverter SVPWM, UCG/ASC & PDIV Co-Design | SVPWM >= 0%, PDIV >= 0%, PWM ratio/PF/UCG safe state ok | SVPWM +9.3%, PDIV +31.0%, PF 0.85, PWM 13.6, I_ch 306 Arms | **FAIL** |
| Fault Demagnetization & T_sc_pk Survival | All contract cases PASS, recoil drop < 1.0%, mech SF >= 1.25 | min H_k=-12.3%, max drop=0.04%, min SC SF=17.56, missing=0, failed=0 | **PASS** |
| Coupled Thermal LPTN Closure | FEA-to-LPTN closed & required steady/pulse/1-ph stall/soak-back/coolant limits met | Closed=True, Wdg=93.1 C, Mag=97.9 C, Stall=145.7 C, Soak=97.9 C | **PASS** |
| Mechanical Containment, Shaft & Rotordynamics | p_contact > 0 / delam & adh_SF >= 1.5 (required) / bridge >= 1.2, N_cr1 >= 1.3x, L10h >=300h, gap < 35%, NVH >= 15%, tor_trans_SF >= 1.25 | N_cr1=1.51x, shaft_SF=17.56, adh_SF=2.33, L10h=20010h, gap_clos=29.9%, NVH_margin=70.9%, tor_trans=PASS (25.99) | **PASS** |
| CAD Deliverables (STEP AP214 & 2D DXF) | Round-trip OCC STEP & DXF verification pass | STEP=True, DXF=True | **PASS** |
| Upstream Library Provenance | library_lock.json SHA recorded | 99635d1a8fd2e6fb4edba7779e5f92bace5c47bc | **PASS** |

### Assumed Engineering Defaults

| Property | Assumed Value | Unit | Basis / Reason |
| :--- | ---: | :--- | :--- |
| `r_adhesive_k_w` | `0.015` | `K/W` | Default magnet-to-hub adhesive bond thermal resistance |
| `r_bearing_to_shaft_k_w` | `0.12` | `K/W` | Default bearing-to-shaft thermal resistance |
| `r_bearing_to_housing_k_w` | `0.08` | `K/W` | Default bearing-to-housing thermal resistance |
| `coolant_liquid_viscosity_pa_s` | `0.008` | `Pa*s` | Fallback liquid coolant dynamic viscosity when fluid CSV omitted |
| `coolant_water_glycol_k_w_mk` | `0.4` | `W/(m*K)` | Fallback water-glycol thermal conductivity when fluid CSV omitted |
| `k_stator_iron_radial_w_mk` | `33` | `W/(m*K)` | Datasheet value via catalog.yaml (VAC_VACOFLUX-48.pdf) |
| `k_rotor_hub_w_mk` | `7` | `W/(m*K)` | Engineering default (alloy family: Titanium alloy) for rotor_core_and_shaft.core_material_name='Ti-6Al-4V Grade 5 (AMS 4928)' |
| `k_sleeve_radial_w_mk` | `0.65` | `W/(m*K)` | Engineering default — no datasheet value in catalog.yaml for 'toray_t1000g'; name matched catalog_id 'toray_t1000g' |
| `k_housing_w_mk` | `160` | `W/(m*K)` | Default Al-alloy housing radial conductivity (e.g., Al 6061/7075) |
| `k_slot_liner_w_mk` | `0.18` | `W/(m*K)` | Default aramid/polyimide slot liner conductivity (e.g., Nomex 410) |
| `k_magnet_radial_w_mk` | `10` | `W/(m*K)` | Default sintered rare-earth magnet thermal conductivity (SmCo/NdFeB) |
| `airgap_air_k_w_mk` | `0.032` | `W/(m*K)` | Default hot air-gap gas thermal conductivity (~120 C) |
| `windage_air_nu_m2_s` | `2.6e-05` | `m^2/s` | Default hot air-gap gas kinematic viscosity (~120 C) for windage |
| `airgap_air_pr` | `0.71` | `dimensionless` | Default hot air-gap gas Prandtl number (~120 C) |
| `airgap_emissivity_eff` | `0.45` | `dimensionless` | Default effective radiative emissivity across air gap |
| `k_stator_iron_axial_w_mk` | `1.5` | `W/(m*K)` | Default laminated stator core axial through-stack thermal conductivity |
| `k_stator_bore_sleeve_w_mk` | `0.2` | `W/(m*K)` | Default composite/polymer stator-bore oil-containment sleeve thermal conductivity |
| `core_loss_hf_extrapolation` | `1000` | `Hz` | VACOFLUX 48 CSV ends at 1000 Hz; Bertotti fit physically anchors kc above 1000 Hz [Case Study Assumption]. |
| `cold_energized_temp_c` | `0` | `degC` | RECOMA 35E CSV starts at 20 C; racing energized floor set to 0 C (storage remains -20 C) [Case Study Assumption]. |

### 12.1 Engineering Sign-Off & 3D / Test Handoff Checklist

- [ ] **Electrical / Insulation / Inverter:** Confirm 3D FEA / motorette LCR L_ew & R_ew; 2D/3D eddy FEA if high-frequency skin or bundle circulation flagged; IEC 60034-18-41 aged repetitive-impulse PDIV test (exact SiC dV/dt & IVIC), reinforced vs. basic creepage at HV chassis interfaces, oil degassing/bubble control if claiming oil-immersed PDIV credit; SiC SOA/SC desat under cold I_sc,pk & I^2t, <10 us ASC latch, DC-link ripple thermal life, resolver latency calibration, and shaft-voltage / hybrid-bearing EDM test plan.
- [ ] **Electromagnetics & Fault Transients:** Run 3D EM FEA check for axial end-fringing and 3D eddy reaction shielding when L_stk/D_g < 0.5 or is_reaction_limited=True; run nonlinear FEA recoil re-solve whenever demag patch margin < 5%; correlate dyno / ring-core iron loss and core build factor; confirm constant-speed fault assumptions, 6-phase healthy-channel clamping if channel2_diode_rectifying=True, and V- vs. helical-skew thrust.
- [ ] **Thermal & Cooling Hydraulics:** Validate 3D CHT CFD & instrumented thermocouples for end-winding spray shadows, VPI top-bar voids, and local coking/boiling flux (re-run ONB/CHF using Stage 6 FEA losses); sweep bench pressure drop across t_ambient_min_c..T_out_max including minor manifold K-losses and pump-speed flow derating; confirm hot-corner shrink-fit contact pressure, bearing thermal path, and oil-flooded gap properties if unsealed.
- [ ] **Mechanical, Rotordynamics & BOM:** Run 3D elastoplastic structural FEA on IPM bridge fillets / outer-rotor ring overspeed (with magnet centrifugal load) and 3D stator-housing modal FEA; verify 3D rotordynamics (gyroscopic whirl, shrink-fit & spline stiffness), bearing d_m*N, axial endplay, and shaft-vs-ring delta-CTE (halving diametral ISO fits); confirm OD-ground sleeve operational delta growth & CFRP creep witness-ring tests; reconcile final 3D CAD masses.

- **MCU Controls Handoff:** `docs/flux_map_lut.csv` (amplitude-invariant Park peak currents `(i_d_pk, i_q_pk)` -> `psi_d, psi_q, T_e`).
- **3D CAD / Structural / CFD Handoff:** `cad/step/motor_assembly.step`, individual part STEPs, `cad/dxf/*.dxf`, and `cad/cad_manifest.json`.
