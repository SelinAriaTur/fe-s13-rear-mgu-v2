# Prompt 5.2 — Analytical Multi-Physics Screening Results (`FE_S13_Rear_MGU_v2`)

**Status:** `FROZEN_BASE` (Schema `2.3`)  
**Topology:** `radial_inner_rotor` / `spm_halbach` / `distributed` / `6`-ph (`30°`, `star_isolated`)  
**Materials:** Stator `VACOFLUX 48` (`0.10 mm`, `k_st=0.93`), Magnet `RECOMA 35E` (`L_seg=2.0 mm`), Hub `Ti-6Al-4V Grade 5 (AMS 4928)`, Sleeve `PAN IM7/T1000G + CYCOM 5250-4 BMI Laminate`, Coolant `castrol_on_dc15` (`direct_in_slot_oil`)  
**Reproduce:** `.venv/bin/python -m src.sizing.analytical_baseline`

---

## 1. Packaging Bounds & Sweep Statistics

| Bound / Metric | Value (SI / Practical) |
| :--- | :--- |
| Max Active Core OD | `0.195 m` (`195.0 mm`) |
| Max Active Stack Length `L_stk` | `0.195 m` (`195.0 mm`) |
| Max Active Mass | `24.0 kg` (housing overhead `0.45`) |
| Target Peak Drive / Regen Shaft Torque (@ `7500 rpm`) | `425.6 N·m` / `466.6 N·m` |
| Overspeed Test (`1.20×`) | `26400 rpm` |
| Energized Cold / Storage Floor | `0.0 °C` / `-20.0 °C` |
| Core-Loss Fit Source | `data/materials/vac_vacoflux48_core_loss.csv (t=0.10 mm, n=6)` (`k_h=0.00883`, `α=1.888`, `k_e=8.891e-06`) |
| Candidates Evaluated / Passed | **`21604` / `15`** |

**Rejection Breakdown (First Triggered Hard Constraint):**

| Constraint Category | Rejected Count |
| :--- | :---: |
| `dq_voltage_speed_reachability` | `20412` |
| `winding_loading_jcu_kcu` | `867` |
| `geometry_infeasible` | `120` |
| `cfrp_sleeve_4corner` | `114` |
| `active_mass_ceiling` | `57` |
| `other` | `15` |
| `winding_symmetry_or_harmonics` | `2` |
| `pwm_to_fund_ratio` | `2` |

---

## 2. Top 10 Ranked Candidates (by Vehicle Effective Mass `M_eff`)

> `M_eff = M_active * (1 + housing_mass_overhead_ratio) + P_loss_motor_weighted_kW * mass_equivalence_kg_per_kw_loss`  
> Motor losses drive `eta_weighted` and `M_eff`; combined SiC inverter weighted loss `P_inv` is shown alongside.

| Rank | `(p, Qs, y, Nc)` | `D_g / L_stk` (mm) | `h_m / t_sl` (mm) | `B_g1(200°C)` (T) | `N_ph` | `J_cu,cont` (A/mm²) | `k_AC` | `SF_hoop` | `p_hub,min` (MPa) | `N_cr1` (rpm) | `M_active` (kg) | `P_loss,mot / P_inv` (kW) | `η_w` (%) | **`M_eff` (kg)** |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | `(4,48,6,5)` | `122 / 150` | `13.0 / 3.0` | `0.798` | `20` | `22.64` | `1.002` | `1.61` | `5.66` | `39844` | `21.59` | `4.51 / 1.07` | `97.73` | **`49.36`** |
| 2 | `(4,48,6,5)` | `122 / 150` | `13.0 / 3.0` | `0.794` | `20` | `22.50` | `1.002` | `1.61` | `5.66` | `39844` | `21.59` | `4.52 / 1.08` | `97.73` | **`49.38`** |
| 3 | `(4,48,6,5)` | `122 / 150` | `13.0 / 3.0` | `0.798` | `20` | `18.26` | `1.002` | `1.61` | `5.66` | `39844` | `23.65` | `3.87 / 1.07` | `98.05` | **`49.77`** |
| 4 | `(4,48,6,5)` | `122 / 150` | `13.0 / 3.0` | `0.794` | `20` | `18.16` | `1.002` | `1.61` | `5.66` | `39844` | `23.65` | `3.87 / 1.07` | `98.05` | **`49.79`** |
| 5 | `(4,48,6,5)` | `118 / 160` | `12.0 / 2.5` | `0.795` | `20` | `24.53` | `1.002` | `1.55` | `4.68` | `38012` | `21.17` | `4.82 / 1.05` | `97.58` | **`49.96`** |
| 6 | `(4,48,5,5)` | `118 / 160` | `12.0 / 2.5` | `0.795` | `20` | `19.61` | `1.002` | `1.55` | `4.68` | `38012` | `23.12` | `4.15 / 1.07` | `97.91` | **`50.13`** |
| 7 | `(4,48,5,5)` | `118 / 160` | `12.0 / 2.5` | `0.799` | `20` | `24.71` | `1.002` | `1.55` | `4.68` | `38012` | `21.07` | `4.90 / 1.07` | `97.54` | **`50.13`** |
| 8 | `(4,48,5,5)` | `118 / 160` | `12.0 / 2.5` | `0.795` | `20` | `24.53` | `1.002` | `1.55` | `4.68` | `38012` | `21.07` | `4.90 / 1.08` | `97.54` | **`50.14`** |
| 9 | `(4,48,6,5)` | `118 / 160` | `13.0 / 3.0` | `0.803` | `20` | `24.87` | `1.002` | `1.74` | `4.35` | `37389` | `21.48` | `4.84 / 1.04` | `97.57` | **`50.48`** |
| 10 | `(4,48,6,5)` | `118 / 160` | `13.0 / 3.0` | `0.799` | `20` | `24.70` | `1.002` | `1.74` | `4.35` | `37389` | `21.48` | `4.84 / 1.05` | `97.57` | **`50.51`** |

---

## 3. Rank #1 Candidate Multi-Physics Deep-Dive

### 3.1 Geometry, Mass Breakdown & Electromagnetic Parameters
- **Slot/Pole & Winding:** `p=4`, `Q_s=48`, `coil_span=6`, `a=2`, `N_c=5`, `N_ph=20`, `k_w1=1.0000` (`k_p1=1.0000`, `k_d1=1.0000`), `f_e,max=1466.7 Hz`, `v_tip,os=165.2 m/s`.
- **Dimensions (m):** `D_g=0.1220`, `L_stk=0.1500`, `OD_core=0.1800`, `w_tooth=0.00374`, `h_yoke=0.00843`, `h_slot=0.01787`, `w_slot_body=0.00577`, `w_so=0.00240`, `h_m=0.0130`, `t_sleeve=0.0030`, `δ_interf=320 µm`, `g_mech=0.00125`, `t_hub=0.0060`, `d_shaft=0.0480`, `L_bearing=0.2150`.
- **Masses (kg):** Stator iron `9.98`, Copper `5.22`, Magnet `5.11`, Hub `1.02`, Sleeve `0.26` → **`M_active = 21.59 kg`** (`<= 24.0 kg`), Total rotor mass `9.16 kg`, `J_polar = 0.01667 kg·m²`.
- **Flux & Iron Saturation (`k_st=0.93`):** `B_g1(200°C)=0.798 T`, `B_g1(0°C)=0.857 T`, `k_C=1.009`, `B_tooth,steel=1.969 T` (`<= 2.415 T`), `B_yoke,steel=1.668 T` (`<= 2.185 T`).
- **Lumped Parameters:** `ψ_f(200°C)=0.07298 Wb`, `ψ_f(0°C)=0.07843 Wb`, `L_m=65.5 µH`, `L_slot=73.9 µH`, `L_ew=3.9 µH` → **`L_d=L_q=143.3 µH`**; `R_ph(180°C)=26.42 mΩ`, `R_ph(0°C)=14.95 mΩ`, `R_ph(-20°C)=13.67 mΩ`.
- **Harmonics:** `sigma_diff=0.0177`, subharmonics=`()`, `5th/7th` `k_w`=`0.0000 / 0.0000`.

### 3.2 Loading, AC Copper, PWM Ripple, Insulation & Fault Screening
- **Winding Loading:** `k_cu,net=0.493` (`<= 0.54`), `J_cu,cont=22.64 A/mm²`, `J_cu,peak=37.41 A/mm²`, `A_lin=144.0 kA/m`, `A·J=3.26e+12 A²/m³`.
- **AC Copper & PWM:** `k_AC,fund=1.0017`, `k_AC,slot=1.0027`, `PWM ripple=10.31 A_rms` (`ratio=0.045`), `I_cap,DC-link=122.1 A_rms`, `PWM loss frac=0.0032`, `2D FEA eddy trigger=True`, `L_ew/L_slot=0.593`.
- **Insulation & Adiabatic:** PDIV required `2000 V_pk`, margin **`+900 V_pk`** (`passed=True`); HV clearance/creepage `passed=True` (`alt_corr=1.056`); 10 s peak pulse `ΔT=112.1 K` (`T_f=232.1 °C`, `ok=False`); 50 ms 2×pk fault `ΔT=2.3 K` (`T_f=182.3 °C`, `ok=True`).
- **Inverter / d-q / UCG:** Drive@620V `passed=True` (base margin `3.4%`, max-spd power `268.5 kW`); Regen@750V `passed=True` (base margin `22.0%`); Regen@820V `passed=True`; `E_ll,pk,cold=1502 V`, `I_ch=360.1 A_rms`, `I_sc,pk,est=1013 A_pk`, `T_sc,pk,est=1027 N·m`; `MTPV=False`; `6-ph (x,y) ratio=0.019` (`passed=True`); `Sensor err=0.40°`, `BVR=0.1528`, `V_shaft=76.39 V`.
- **10 s Peak-Pulse Adiabatic Heating (Stage 5.2b Transient Check):** `11.2 K/s` (`ΔT=112.1 K` over `10 s`).
- **SiC Inverter SOA (`CAS380M17HM3`, `R_th,jc=0.079 + R_th,cf=0.04 / 0.06 K/W`):** `T_vj(230A cont)=82.5 °C`, `T_vj(380A 10s pk)=118.6 / 131.4 °C`, `T_vj(ASC I_ch=360A)=148.1 / 173.4 °C` (`<= 175.0 °C`!), `P_inv,cont=2084 W`, `V_ll,pk,avail=576.0 V`.

### 3.3 Four-Corner Orthotropic CFRP Sleeve Containment (`radial_inner_rotor + spm_halbach`)

| Corner | `T` (°C) | Speed (rpm) | `p_sleeve-mag` (MPa) | `p_hub-mag` (MPa) | `σ_θ,max` (MPa) | `σ_r,tens` (MPa) | `T_fric,min` (N·m) | `u_out` (mm) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `cold_static` | `-20` | `0` | `28.83` | `37.40` | `601.0` | `0.00` | `10119` | `0.190` |
| `cold_overspeed` | `-20` | `26400` | `41.26` | `5.66` | `888.6` | `0.00` | `1532` | `0.287` |
| `hot_static` | `200` | `0` | `41.99` | `54.47` | `827.0` | `0.00` | `14739` | `0.282` |
| `hot_overspeed` | `200` | `26400` | `54.42` | `22.73` | `1114.6` | `0.00` | `6152` | `0.379` |

**Summary:** `SF_hoop = 1.61` (`>= 1.5`), `SF_radial = >100`, `T_fric,min = 1532 N·m >= 1027 N·m`, `passed=True`.

### 3.4 Adhesive, Shrink-Fit, Air-Gap, Rotordynamics, Windage & NVH
- **Adhesive Joint:** `SF=2.23` (`τ_comb=8.58 MPa`, `τ_allow=19.13 MPa`, `passed=True`).
- **Stator-Housing Shrink Fit:** `p_cold=12.52 MPa`, `p_hot=4.98 MPa`, `T_slip,min=5706 N·m`, `passed=True`.
- **Shaft-to-Hub Shrink Fit (`17-4PH` inside `Ti-6Al-4V`, `60 µm` interf.):** `p_cold=15.44 MPa`, `p_hot=20.87 MPa`, `T_slip,min=3110 N·m`, `passed=True`; **Hot Hub Yield SF (`720 MPa` @ `200 °C`):** `1.69`; **`k_hub` for Stage 5.2b LPTN:** `7.0 W/(m·K)`.
- **Dynamic Air-Gap Budget:** `g_mech=1.25 mm`, `g_run,min=0.376 mm`, `g_mag,eff=4.250 mm`, `passed=True`.
- **Shaft & Rotordynamics:** `N_cr1=39844 rpm` (`1.51×` overspeed), `SF_torsion=7.81`, `SF_fatigue=18.48`, `f_torsion=728.5 Hz`, `L10h=20010 h`, `dm*N=1.28M mm·rpm`, `P_brg(22krpm)=611.8 W`, `passed=True`.
- **Windage @ `22,000 rpm`:** `207.8 W` (gap `157.0 W`, discs `50.8 W`, regime `taylor_vortex`).
- **Stator NVH Mode Frequencies (Hz):** `{0: 6051.0, 2: 881.0, 3: 2409.0, 4: 4420.0, 6: 9415.0, 7: 12213.0, 8: 15121.0, 9: 18096.0}` (`passed=False`).

### 3.5 Mission-Profile Loss Breakdown (`V_dc,nom = 820 V`)

| Point ID | Speed (rpm) | Torque (N·m) | Weight | `i_d / i_q` (A_pk) | `I_rms` (A) | `P_cu` (W) | `P_fe` (W) | `P_wind` (W) | `P_brg` (W) | `P_inv` (W) | `η_motor` (%) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `OP1_LAUNCH_EXIT` | `8000` | `+415.0` | `0.08` | `0.0 / 473.9` | `335.1` | `17864` | `254` | `15` | `156` | `4079` | `95.00` |
| `OP2_RACE_ACCEL` | `13000` | `+190.0` | `0.20` | `0.0 / 217.0` | `153.4` | `3746` | `507` | `50` | `301` | `1195` | `98.25` |
| `OP3_CRUISE_EM` | `16500` | `+65.0` | `0.27` | `-63.5 / 74.2` | `69.1` | `760` | `726` | `91` | `415` | `398` | `98.26` |
| `OP4_TOP_SPEED_FW` | `21000` | `+135.0` | `0.05` | `-192.7 / 154.2` | `174.5` | `4850` | `1061` | `184` | `575` | `1448` | `97.80` |
| `OP5_PEAK_REGEN` | `14500` | `-230.0` | `0.14` | `-55.3 / -262.6` | `189.8` | `5733` | `596` | `66` | `348` | `1645` | `98.07` |
| `OP6_LIFT_REGEN` | `9500` | `-80.0` | `0.26` | `0.0 / -91.4` | `64.6` | `664` | `322` | `23` | `197` | `365` | `98.48` |

**Weighted Totals:** `P_cu=3601 W`, `P_fe=538 W`, `P_wind=60 W`, `P_brg=313 W` → **`P_loss,motor = 4513 W` (`η_w = 97.73%`)**, `P_inv = 1070 W` → **`M_eff = 49.36 kg`**.

### 3.6 Advisory Warnings (Carry to Stage 5b / Stage 6 FEA)
- SiC SOA / ASC precheck: Steady ASC I_ch=360.1 A_rms > i_phase_cont_arms=230.0 A_rms.
- NVH advisory: Spatial mode r=8 (f_struct=15121 Hz) crosses 12*fe sweep [0, 17600 Hz].
- NVH advisory: Spatial mode r=8 (f_struct=15121 Hz) crosses Qs*fm sweep [0, 17600 Hz].
- NVH advisory: Mode r=8 (f_struct=15121 Hz) crosses f_sw +/- 3*fe band [15600, 24400 Hz].
- NVH advisory: Eccentricity sideband r=7 (f_struct=12213 Hz) crosses 12*fe sweep [0, 17600 Hz].
- NVH advisory: Eccentricity sideband r=7 (f_struct=12213 Hz) crosses Qs*fm sweep [0, 17600 Hz].
- NVH advisory: Eccentricity sideband r=9 (f_struct=18096 Hz) crosses 12*fe sweep [0, 17600 Hz].
- NVH advisory: Eccentricity sideband r=9 (f_struct=18096 Hz) crosses Qs*fm sweep [0, 17600 Hz].
- NVH advisory: Mode r=9 (f_struct=18096 Hz) crosses f_sw +/- 3*fe band [15600, 24400 Hz].
- NVH advisory: Breathing mode r=0 (f_0=6051 Hz) crosses cogging/torque-ripple lcm(Qs,2p)*fm sweep [0, 17600 Hz].

### 3.7 Tracked `AssumedProperty` Entries (`[Case Study Assumption]`)
- `core_loss_hf_extrapolation = 1000.0 Hz` — Two-term Steinmetz fit from data/materials/vac_vacoflux48_core_loss.csv (t=0.10 mm, n=6) extrapolated above 1000 Hz [Case Study Assumption].
- `cold_energized_temp_c = 0.0 degC` — RECOMA 35E CSV starts at 20 C; racing energized cold floor set to 0.0 C (storage remains -20.0 C) [Case Study Assumption].
- `adhesive_ht_epoxy_properties = 34500000.0 Pa` — LOCTITE EA 9394C-2 AERO class (t=0.15 mm, G=1.5 GPa, 34.5 MPa @ 20 C, Tg=220 C) [Case Study Assumption].
- `k_rotor_hub_w_mk = 7.0 W/(m*K)` — Engineering default (alloy family: Titanium alloy) for rotor_core_and_shaft.core_material_name='Ti-6Al-4V Grade 5 (AMS 4928)'
- `shaft_balance_grade_g_mm_s = 2.5 mm/s` — Default ISO 21940-11 balance quality grade G2.5 for electric motor rotors (G1 only for special high-speed rotors)
- `shaft_torsion_kt = 1.6 dimensionless` — Default shaft torsional stress concentration factor Kt (keyway/spline/shoulder)
- `shaft_critical_speed_margin_min = 1.3 dimensionless` — Default minimum 1st bending critical speed ratio N_cr1 / N_overspeed
- `bearing_exponent_p = 3.0 dimensionless` — Default ISO 281 life exponent p (3.0 for ball bearings; 10/3 for roller bearings)
- `bearing_friction_coeff = 0.0015 dimensionless` — Default bearing load-dependent Coulomb friction coefficient
- `bearing_axial_preload_n = 400.0 N` — Default bearing axial preload force for ISO 281 equivalent dynamic load
- `bearing_iso281_x_factor = 0.56 dimensionless` — Default ISO 281 radial factor X (deep-groove ball bearing; override for angular-contact/roller bearings)
- `bearing_iso281_y_factor = 1.6 dimensionless` — Default ISO 281 axial factor Y (deep-groove ball bearing; override for angular-contact/roller bearings)
- `bearing_iso281_e_threshold = 0.35 dimensionless` — Default ISO 281 axial/radial threshold e (deep-groove ball bearing; override per bearing catalog)
- `bearing_lubricant_kinematic_viscosity_m2_s = 1.5e-05 m^2/s` — Default bearing lubricant kinematic viscosity at operating temperature (15 cSt)
- `bearing_palmgren_f0 = 2.0 dimensionless` — Default Palmgren viscous drag factor f0 (grease/oil-mist lubricated ball bearing)
- `shaft_poisson = 0.3 dimensionless` — Default shaft alloy steel Poisson ratio
- `shaft_bending_kt = 1.5 dimensionless` — Default shaft bending stress concentration factor Kt (shoulder fillet)
- `shaft_torsional_separation_margin = 0.15 dimensionless` — Default +/-15% torsional Campbell separation margin around steady dwell speeds
- `bearing_sku_7007_hcp4a = 19500.0 N` — Stepped 35 mm bearing seat (7007 CD/HCP4A class, dm=48.5 mm, k_r=4.0e8 N/m preloaded, dm*N<=1.5e6) [Case Study Assumption].
- `windage_roughness_bore_sleeve = 1.05 dimensionless` — Smooth stator-bore sleeve roughness factor for windage
- `windage_air_density_kg_m3 = 0.95 kg/m^3` — Default hot air-gap gas density (~120 C) for windage
- `windage_air_nu_m2_s = 2.6e-05 m^2/s` — Default hot air-gap gas kinematic viscosity (~120 C) for windage

---

## 4. Stage 5.2b — 11-Node Coupled LPTN Thermal Pre-Screening (Promoted: Rank `#3`)

**Reproduce:** `.venv/bin/python -m src.thermal.lptn_prescreening`  
**Overall Status:** **`PASS`** (`k_rotor_hub = 7.0 W/(m·K)` [`Ti-6Al-4V`], `T_inlet = 60.0 °C`, `Q = 20.0 L/min`, `parallel_inlet` end-windings)

### 4.1 Shortlist Thermal Pre-Screening Gate (Top 6 Stage 5.2 Candidates)

| Stage 5.2 Rank | `OD` (mm) | `M_active` (kg) | `η_w` (%) | `J_cu,cont` (A/mm²) | `M_eff` (kg) | `SS 180kW` (°C) | `10s Peak` (°C) | `3s Stall` (°C) | `120s Soak` | `LPTN Gate` |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `#1` | `180` | `21.59` | `97.73` | `22.64` | **`49.36`** | `101.7` | `164.1` | `183.8` | `PASS` | **`FAIL`** |
| `#2` | `180` | `21.59` | `97.73` | `22.50` | **`49.38`** | `101.8` | `163.5` | `182.9` | `PASS` | **`FAIL`** |
| `#3` *(promoted)* | `186` | `23.65` | `98.05` | `18.26` | **`49.77`** | `91.7` | `131.8` | `143.4` | `PASS` | **`PASS`** |
| `#4` | `186` | `23.65` | `98.05` | `18.16` | **`49.79`** | `91.8` | `131.4` | `143.0` | `PASS` | **`PASS`** |
| `#5` | `174` | `21.17` | `97.58` | `24.53` | **`49.96`** | `104.2` | `178.6` | `201.4` | `FAIL` | **`FAIL`** |
| `#6` | `180` | `23.12` | `97.91` | `19.61` | **`50.13`** | `94.9` | `140.1` | `153.6` | `PASS` | **`PASS`** |

> **Promotion Decision:** Stage 5.2 Rank `#1` (`OD=180 mm`, `J_cu=22.6 A/mm²`) tripped the `145.0 °C` `Castrol ON DC 15` wall-film limit (`+2.0 K`) on `10 s` peak pulse and `180.0 °C` Class H limit (`+7.8 K`) on `3 s` single-phase-concentrated stall. **Rank `#3` (`OD=186 mm`, `M_active=23.65 kg`, `η_w=98.05%`, `J_cu=18.26 A/mm²`, `M_eff=49.77 kg`, only `+0.42 kg` `M_eff`)** clears **every** steady-state, transient, hydraulic, and periodic duty-cycle thermal gate with large margin and is **promoted to Stage 5.3 / Stage 6 FEA** (hand-off JSON: `docs/stage_outputs/5.2b_selected_candidate.json`).

### 4.2 Selected Baseline (Rank `#3`) Network Parameters & Hydraulics
- **Homogenized Slot Conductivity:** `k_axial = 194.9 W/(m·K)`, `k_transverse = 1.31 W/(m·K)`
- **In-Slot Direct Oil Channels (`48` parallel):** `A_ch = 9.96 mm²`, `d_h = 3.56 mm`, `Re(60°C) = 517`, `Pr(60°C) = 71.3`, **`h_slot = 573.1 W/(m²·K)`**
- **Taylor-Couette Airgap HTC (@ `14,000 rpm`):** `h_airgap = 6.2 W/(m²·K)` | **Slot Hotspot Offset:** `3.8 K` (`180 kW` cont) / `15.9 K` (`380 A` peak)
- **Cold-Soak Hydraulics (`Castrol ON DC 15`):** `0.0 °C` racing start → `ΔP = 8.0 kPa`, `P_pump = 4.1 W` (`passed=True`); `-20.0 °C` storage floor → `ΔP = 27.1 kPa`, `P_pump = 13.9 W` (`passed=True`)
- **Boiling / Flash Margin (`T_sat = 154 °C` PMCC flash):** Steady `180 kW` → `q'' = 37.2 kW/m²`, `CHF ratio = 0.149`, `passed=True`; 10 s peak `380 A` → `q'' = 156.8 kW/m²`, `CHF ratio = 0.627` *(advisory: conservative 50% CHF flux check; `T_wall = 131.8 °C << 154 °C` flash / ONB)*

### 4.3 Selected Baseline (Rank `#3`) Coupled Steady-State & Transient Results

| Scenario | `T_winding,hs` (°C) *(<=180)* | `T_magnet` (°C) *(<=200)* | `T_sleeve` (°C) *(<=204)* | `T_bearing` (°C) *(<=150)* | `T_cool,out` (°C) *(<=120)* | `EB Err` | Pass |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| SS: Weighted Race Duty (`3.87 kW`) | `85.6` | `98.2` | `96.9` | `97.3` | `65.1` | `1.1e-08` | **`PASS`** |
| SS: `180 kW` Cont @ `7,500 rpm` | `91.7` | `87.1` | `88.4` | `85.0` | `65.8` | `6.8e-09` | **`PASS`** |
| SS: Full `I_cont = 230 A_rms` | `116.0` | `116.3` | `117.4` | `113.4` | `70.5` | `6.5e-09` | **`PASS`** |
| TR: `10 s` Peak `380 A` (from `180 kW` SS) | `131.8` | `87.2` | `89.0` | `85.3` | `70.8` | — | **`PASS`** |
| TR: `10 s` Peak `380 A` (from Race SS) | `129.2` | `98.2` | `96.9` | `97.3` | `70.5` | — | **`PASS`** |
| TR: `3 s` Locked-Rotor Stall (`6`-ph, 1-ph conc.) | `143.4` | `87.1` | `88.4` | `85.0` | `63.9` | — | **`PASS`** |
| TR: `120 s` Post-Peak Heat Soak-Back | `119.2` | `87.2` | `89.0` | `85.3` | `78.3` | — | **`PASS`** |
| TR: Periodic `6`-Point Mission Lap (`90 s`) | `112.2` | `98.2` | `98.1` | `104.2` | `68.2` | — | **`PASS`** |

> **Note on `Castrol ON DC 15` Fluid Properties (`[Case Study Assumption]`):** `nu(60 °C) = 4.8 cSt` is log-interpolated between TDS p. 2 anchors (`40 °C = 7.5 cSt`, `100 °C = 2.2 cSt`); `nu(-20 °C) = 120 cSt` is an Arrhenius projection below `0 °C = 35.9 cSt`. Production build requires a measured `-20..140 °C` supplier table.
> **Thermal Margin Takeaway (Rank `#3`):** Under **380 A_rms** for the full `10 s` peak pulse starting from `180 kW` continuous (`91.7 °C`), winding hotspot peaks at **`131.8 °C`** (`+48.2 K` margin below `180 °C` Class H limit); magnet stays at **`87.2 °C`** (`+112.8 K` margin). Even a `3 s` single-phase-concentrated `6`-phase stall peaks at **`143.4 °C`** (`+36.6 K` margin).
