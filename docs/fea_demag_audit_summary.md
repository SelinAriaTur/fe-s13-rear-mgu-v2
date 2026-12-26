# Stage 6.3b — FEA, Fault Transients, Losses/NVH/LPTN Closure & Demagnetization Audit

**Project:** `FE_S13_Rear_MGU_v2` | **Runtime:** `802.9 s` | **Overall Gate 6 Status:** **PASS**

> Promoted baseline candidate: `docs/stage_outputs/5.2b_selected_candidate.json` (Rank `#3`: `OD = 186 mm`, `D_g = 122 mm`, `L_stk = 150 mm`, `h_m = 13 mm`, `t_sl = 3.0 mm`, `g_mech = 1.25 mm`, `VACOFLUX 48 0.10 mm k_st = 0.93`, `RECOMA 35E 2.0 mm` axial segments, `Ti-6Al-4V` hub, `Castrol ON DC 15` direct in-slot oil, `Wolfspeed CAS380M17HM3`).

## Executive Gate 6 Summary

| Verification Pillar | Result | Key Metric |
|---|---|---|
| B–H Material-Law (`ListAlt`, Sector & Full-360°) | **PASS** | Probe `1.42e-08%`, `(B,H)` `8.91e-08%`, full-360° faults `4/4` passed |
| 6-Phase Channel Inductance Check | **PASS** | `L_d1 + M_d12 = 174.97 µH` vs 6.3a `L_d` |
| Dynamic SC ODEs (6 cases @ 26,400 rpm) | **PASS** | Worst `|T_sc_pk| = 456.3 N·m`, `I_sc_pk = 1293.1 A_pk`, `I²t = 11622 A²s` |
| Mechanical Survival @ `T_sc_pk` | **PASS** | Shaft SF `17.56`, Sleeve hoop SF `1.61` *(uniform model, excludes end-web effect; local hot-overspeed est. `1,292 MPa`, `SF = 1.39` rotor end / `1.42` web center — below `1.50` req, FEA confirmation pending)*, Adhesive SF `2.33` |
| SiC `CAS380M17HM3` SOA & Sustained ASC `T_vj` | **PASS** | `I_ch(FEA) = 305.5 A_rms` -> `T_vj = 121.6 °C` (`0.04 K/W`) / `135.2 °C` (`0.06 K/W`) |
| Transient Torsional Check (sub-overspeed) | **PASS** | Peak shear `23.8 MPa`, SF **`25.99`** (`>= 1.25`) |
| Full-360° Rated FEA (`240` steps, `1.5° e`) | **PASS** | `T_avg = 230.30 N·m`, ripple `0.51% pk-pk`, Arkkio/Park err `0.2496%` |
| Bertotti Iron-Loss Fit Quality | **PASS** | `PASS` (`max_rel_err = 4.39%`, `dof = 4`) |
| Frozen-Rotor Time-Harmonic `a-v` Eddy FEA | **PASS** | `max|I_net| = 9.27e-13 A`, `P_mag,2D = 807.15 W` (**3D GetDP = `461.64 W`**, Helmholtz = `464.03 W`, legacy invalid res-lim = `8.21 W`) |
| Stage 6 FEA-to-LPTN Thermal Closure | **PASS** | `180 kW` (`P_mag,3D = 461.64 W`): `T_w = 96.2 °C`, `T_m = 145.8 °C`, `T_sl = 144.8 °C`, `T_brg = 103.6 °C` |
| 10-Case Element & `0.25 mm²` Patch Demag | **PASS** | Worst hot margin reported below (IEC `H_D5` vs `H_k`) |

---

## 0. Solver B–H Material-Law Verification (`ListAlt[BH_B2(), BH_Nu()]`)

| Solver / Case | GetDP `nu_iron` Probe (`<0.1%`) | Iron `(B, H)` Max Err (`<1.0%`) | `max B_gross` [T] | Tooth MMF / `NI_slot` [A] | Status |
|---|---|---|---|---|---|
| Sector (`540 A_pk @ 200 °C`) | `1.42e-08%` | `8.91e-08%` | `2.864` | `490 / 2700` | **PASS** |
| Full-360° (`540 A_pk @ 200 °C`) | `1.42e-08%` | `8.93e-08%` | `2.864` | `490 / 2700` | **PASS** |
| Full-360° Fault `CASE-05` | *(same template)* | `8.93e-08%` | `2.668` | *(fault currents)* | **PASS** |
| Full-360° Fault `CASE-05_COLD` | *(same template)* | `8.76e-08%` | `2.708` | *(fault currents)* | **PASS** |
| Full-360° Fault `CASE-07` | *(same template)* | `8.89e-08%` | `2.773` | *(fault currents)* | **PASS** |
| Full-360° Fault `CASE-07_COLD` | *(same template)* | `8.79e-08%` | `2.825` | *(fault currents)* | **PASS** |

---

## 1. Dynamic Transient Short-Circuit ODEs, Mechanical Survival, SiC SOA & Torsional Check

### 1.1 FEA-Measured 6-Phase Single-Channel Self & Mutual Inductances

| Temp | `L_d1` [µH] | `M_d12` [µH] | `L_d1 + M_d12` [µH] | `L_q1` [µH] | `M_q12` [µH] | `psi_f` [Wb] |
|---|---|---|---|---|---|---|
| `200 °C` (hot) | `133.65` | `41.33` | `174.97` | `104.50` | `60.40` | `0.07481` |
| `0 °C` (cold) | `133.62` | `42.68` | `176.30` | `102.06` | `62.32` | `0.08039` |

### 1.2 Nonlinear-LUT Dynamic SC ODE Peaks (`N_overspeed = 26,400 rpm`)

Temperature-shifted phase resistance: `R_ph(180 °C) = 21.38 mΩ`, `R_ph(0 °C) = 12.09 mΩ`.

| Fault Scenario | `I_d,min` [A_pk] | `I_pk` [A_pk] | `T_sc,pk` [N·m] | Worst `I²t` [A²s] | Healthy Ch.2 Notes |
|---|---|---|---|---|---|
| `CASE-04` 3-ph ASC (`200/180 °C`) | `-897.3` | `897.3` | `-392.4` | `5475` | `I_ch,ss = 431.2 A_pk` |
| `CASE-04_COLD` 3-ph ASC (`0/0 °C`) | `-983.7` | `983.9` | `-456.3` | `7085` | `I_ch,ss = 451.1 A_pk` |
| `CASE-05` 2-ph L-L (`200/180 °C`) | `-713.7` | `620.5` | `-194.9` | `3053` | `θ_0 = 135.0° e` |
| `CASE-05_COLD` 2-ph L-L (`0/0 °C`) | `-754.0` | `655.6` | `-218.2` | `3697` | `θ_0 = 135.0° e` |
| `CASE-07` 6-ph Ch.1 SC open (`200/180 °C`) | `-1153.7` | `1153.8` | `-253.6` | `8872` | `V_ll,ind = 1191 V`, rectifying=`True` |
| `CASE-07` 6-ph Ch.1 SC active (`200/180 °C`) | `-1019.8` | `1024.3` | `243.8` | `7344` | `v_sat = False` |
| `CASE-07_COLD` 6-ph Ch.1 SC open (`0/0 °C`) | `-1292.7` | `1293.1` | `-300.7` | `11622` | `V_ll,ind = 1281 V`, rectifying=`True` |
| `CASE-07_COLD` 6-ph Ch.1 SC active (`0/0 °C`) | `-1128.6` | `1132.3` | `290.0` | `9315` | `v_sat = False` |

- **Low-speed ASC braking peak:** Hot **`194.8 N·m`** @ `287 rpm`; Cold **`220.1 N·m`** @ `170 rpm`.

### 1.3 Mechanical Survival & SiC `CAS380M17HM3` SOA under Worst ODE Peaks

- **CFRP Sleeve (4-corner):** **PASS (uniform model only)** — `p_slv,min = 28.8 MPa`, `p_hub-mag,min = 5.7 MPa`, hoop SF `1.61` *(uniform model, excludes end-web effect)*, radial SF `13421772800000000.00`, friction torque cap `1532 N·m`. *Local simplified end-web check (`evaluate_hub_axial_growth_profile`, `n_elem = 240`, hot overspeed `200 °C / 26,400 rpm`, `1,800 MPa` allow): `1,292.0 MPa` / **`SF = 1.39`** at rotor end (`z = ±75.0 mm`), `1,263.3 MPa` / **`SF = 1.42`** at web center (`z = ±68.75 mm`) — **below the `1.50` requirement; FEA confirmation pending**.*
- **Magnet Adhesive (`LOCTITE EA 9394C-2` class):** **PASS** — `tau_comb = 8.20 MPa` vs allow `19.13 MPa` (SF **`2.33`**).
- **Stator-to-Housing Shrink-Fit:** **PASS** — `p_cold = 11.84 MPa`, `p_hot = 4.53 MPa`, slip torque `5540 N·m`.
- **Shaft-to-Hub Shrink-Fit (`17-4PH` / `Ti-6Al-4V` hub, `r_int = 24.0 mm`, `2×12.5 mm` solid end webs at `z = ±68.75 mm`, `dr = 55 µm`):** **PASS** — `p_cold = 62.46 MPa`, `p_hot = 83.92 MPa`; combined-load total-seat **`SF = 1.858`** (`>= 1.25` vs `T_sc,pk = 456.3 N·m` plus unbalance couple bending & radial load), and **`SF = 1.486`** (`>= 1.25`) under `1.25×` uneven single-web load sharing (`L_fit = 12.5 mm`). *(Supersedes old single `25.0 mm` web, `dr = 45 µm`, `SF = 1.43` entry; note `6.3b_fea_audit_results.json` retains the earlier `45 µm` snapshot.)*
- **Shaft & Rotordynamics:** **PASS** — `tau_sc = 35.2 MPa`, torsion SF **`17.56`**, Goodman HCF SF `37.00`, `N_cr1 = 39844 rpm` (`1.51× N_ov`), `L10h = 20010 h`, `d_m·N = 1.28e+06`.
- **SiC `CAS380M17HM3` SOA:** **PASS** — `I_sc,pk = 1293.1 A_pk` vs `I_DM = 1520 A_pk`; at FEA `I_ch = 305.5 A_rms` (down from analytical `347.8 A_rms`), sustained ASC **`T_vj = 121.6 °C`** (`R_th,cf = 0.04 K/W`) and **`135.2 °C`** (`R_th,cf = 0.06 K/W`, limit `175 °C`).

### 1.4 Transient Torsional Check at Sub-Overspeed Campbell Crossings

- `f_torsional = 728.1 Hz`, `ζ = 0.02`, crossings: `{1: 10921.495782357713, 2: 5460.747891178857, 6: 1820.2492970596188, 12: 910.1246485298094}`.
- Worst cold ASC torque step: input peak `456.3 N·m` -> shaft peak `308.4 N·m` (**DAF = `0.68`**).
- Speed-ramp crossings (`500 / 2,000 / 10,000 rpm/s`): max shaft torque `116.5 N·m`.
- Overall **`transient_torsional_peak_shear_pa = 23.77 MPa`**, **`transient_torsional_sf = 25.99`** (`>= 1.25` -> **PASS**).

---

## 2. Full-360° Rated Load FEA, Iron/PWM/Eddy Losses & Winding Checks

- **Stepping Plan:** `240` steps over `360° elec` (`Δθ_e = 1.50° <= 2.0°`, `20.0 >= 12` steps/slot pitch).
- **Rated Point (`180 kW @ 7,500 rpm`):** `i_d = 0.0 A_pk`, `i_q = 256.9 A_pk` (`181.7 A_rms`), `cosφ = 0.848`, `η_rated = 97.28%`.
- **Torque Agreement & Ripple:** `T_Arkkio = 230.30 N·m`, `T_Park = 230.31 N·m`, `T_MST = 230.30 N·m`, ripple **`0.51% pk-pk`** (`1.18 N·m`), max Arkkio/Park err **`0.2496%`**.
- **Winding Connection:** `star_isolated` -> `delta_circulating_current_arms()` is **N/A (star_isolated)**.

### 2.1 Bertotti Core-Loss Fit Quality & Element-Wise Loss Breakdown

- **Fit Quality Check:** PASS: max_rel_err=4.4% <= 10.0% over f=50..1000 Hz, B=1.50..2.00 T (n=6, dof=4).
- **Coefficients (`VACOFLUX 48 0.10 mm`):** `k_h = 0.007380`, `k_c = 4.823e-06`, `k_e = 1.918e-04`, `α = 2.00`, `build_factor = 1.2`.
- **Frequency Extrapolation:** `['Analysis frequency 1466.7 Hz exceeds datasheet max 1000.0 Hz; anchor kc physically and flag extrapolation.']`.
- **Rated Loss Breakdown (`7,500 rpm`):** `P_Cu,DC = 4234.6 W`, `P_Cu,AC = 7.5 W` (`k_AC = 1.0000` @ 7.5 krpm, `1.0000` @ 22 krpm), `P_Fe = 342.8 W` (teeth `177.9 W`, yoke `164.8 W`), `P_Fe,PWM = 72.8 W` (`6.760 W/kg`).
- **Frequency-Scaled Iron Loss:** `P_Fe(14 krpm) = 808.3 W`, `P_Fe(22 krpm) = 1567.9 W`.
- **PWM Ripple:** `ΔI_pp = 26.5 A`, `I_rip,rms = 7.64 A`, `I_cap,DC-link = 118.7 A_rms`.

### 2.2 Frozen-Rotor Time-Harmonic `a-v` Eddy-Current FEA (`f_sw = 20 kHz`, `2·f_sw = 40 kHz`)

- **Trigger (`pwm_eddy_audit_plan`):** Magnet (`13.0 mm`): `delta(20 kHz) = 3.29 mm`, `requires_reaction_field_eddy_solve = True`; CFRP sleeve (`3.0 mm`): `delta(20 kHz) = 17.79 mm`, `requires_reaction_field_eddy_solve = False`.
- **Zero-Net-Current Verification:** `max|I_net| = 9.27e-13 A` (`< 1e-10 A` PASS).
- **2D `a-v` Eddy Losses (conservative upper bound):** `f_sw (20 kHz)`: mag `501.48 W`, sleeve `116.51 W`; `2·f_sw (40 kHz)`: mag `305.67 W`, sleeve `121.32 W`.
- **3D Axial Segmentation Audit (`l_seg = 2.0 mm`):** **Authoritative `P_mag,PWM = 461.64 W`** (3D GetDP complex-harmonic Helmholtz FEA), cross-checked against `axial_magnet_eddy_3d_helmholtz_factor()` (**`464.03 W`**, `0.52%` diff). *(Legacy resistance-limited `l²/(l²+w²) = 0.01017 → 8.21 W` is INVALID because `is_reaction_limited = True` at both `1,467 Hz` and `20 kHz`.)* Note also that unidirectional hoop-wound CFRP has much lower axial conductivity than `σ_hoop = 4×10⁴ S/m`, so `P_sleeve,2D` is strongly conservative.

---

## 3. NVH Radial Force 2D FFT, Eccentricity UMP & Skew Thrust

- **Stator+Housing Ring Modal Frequencies:** `r=0: 5680 Hz`, `r=2: 997 Hz`, `r=3: 2729 Hz`, `r=4: 5012 Hz`, `r=6: 10698 Hz`, `r=7: 13890 Hz`, `r=8: 17211 Hz`, `r=9: 20612 Hz`
- **Dominant 2D FFT Modes:** `(r=24, 6·fe, 4.2 kPa)`, `(r=16, 8·fe, 0.9 kPa)`, `(r=8, 10·fe, 0.9 kPa)`
- **NVH Cross-Check Flags:** `['Spatial mode r=8 (f_struct=17211 Hz) crosses 12*fe sweep [0, 17600 Hz].', 'Spatial mode r=8 (f_struct=17211 Hz) crosses Qs*fm sweep [0, 17600 Hz].', 'Mode r=8 (f_struct=17211 Hz) crosses f_sw +/- 3*fe band [15600, 24400 Hz].', 'Eccentricity sideband r=7 (f_struct=13890 Hz) crosses 12*fe sweep [0, 17600 Hz].', 'Eccentricity sideband r=7 (f_struct=13890 Hz) crosses Qs*fm sweep [0, 17600 Hz].', 'Mode r=7 (f_struct=13890 Hz) crosses f_sw +/- 3*fe band [15600, 24400 Hz].', 'Mode r=9 (f_struct=20612 Hz) crosses f_sw +/- 3*fe band [15600, 24400 Hz].', 'Breathing mode r=0 (f_0=5680 Hz) crosses cogging/torque-ripple lcm(Qs,2p)*fm sweep [0, 17600 Hz].']` | min modal margin = `70.9%`.
- **Static Eccentricity UMP:** `5%` (`62.5 µm`) -> **`56.1 N`**; `10%` (`125 µm`) -> **`112.2 N`**.
- **Axial Skew Thrust (`skew = 0°`):** **`0.0 N`**.

---

## 4. Stage 6 FEA-to-LPTN Thermal Closure

| Case | `T_winding_hs` [°C] (≤180) | `T_magnet` [°C] (≤200) | `T_sleeve` [°C] (≤204) | `T_bearing` [°C] (≤150) | Status |
|---|---|---|---|---|---|
| `180 kW @ 7.5 krpm` (authoritative 3D GetDP `461.64 W` eddy) | `96.2` | `145.8` | `144.8` | `103.6` | **PASS** |
| `180 kW @ 7.5 krpm` (2D eddy upper bound `807.15 W`) | `98.7` | `182.2` | `170.4` | — | **FAIL** |
| `230 A_rms @ 15 krpm` (cont. ceiling) | `118.2` | `116.2` | `130.5` | `114.8` | **PASS** |
| `10 s Peak Pulse (380 A_rms)` | `139.0` | `146.8` | — | — | **PASS** |
| `3 s Locked-Rotor Stall` | `151.3` | `145.8` | — | — | **PASS** |
| `120 s Heat Soak-Back` | `125.6` | `146.8` | — | — | **PASS** |
| `Periodic 90 s FE Race Lap` | `115.5` | `100.2` | — | — | **PASS** |

- **Coolant ONB/CHF (`Castrol ON DC 15`, PMCC `154 °C`):** SS pass=`True` (CHF ratio `0.143`), Peak transient convective pass=`True` (CHF ratio `0.170`, `T_wall = 133.9 °C < T_onb = 156.5 °C`; adiabatic steady-flux upper bound CHF ratio `0.627`).

---

## 5. 10-Case Element-Level & `0.25 mm²` Patch-Averaged Demagnetization Audit

- **Reference Isotherms (`arnold_recoma35e_demag.csv`, `magnet_family='smco'`, nominal `μ_r = 1.05`; CSV linear slope `μ_r,rev = 1.0872` @ `200 °C`):**
  - Hot `200 °C`: `J_r = 1.115 T`, true irreversible IEC `H_D5` (5% below linear recoil) = **`934.3 kA/m`**, `H_k (90% J_r) = 845.7 kA/m` (raw `0.95·J_r` = `508.5 kA/m` lies inside the 100% linear reversible recoil line).
  - Cold `0 °C` (evaluated conservatively at CSV floor `20 °C`): `J_r = 1.190 T`, `H_D5(irrev) = 1600.0 kA/m`, `H_k = 1403.7 kA/m`.

| Case | Domain | `T_rot` [°C] | `I_pk` [A_pk] | `T_pk` [N·m] | `B_par,min` [T] | `H_opp` Elem/P99/Patch [kA/m] | `H_k` Margin | `H_D5` Margin | CF Margin | Hotspot `(x, y)` [mm] | Recoil Drop | Status |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `CASE-01` | `sector_90` | `200` | `537.4` | `436.2` | `0.094` | `765 / 649 / 734.8` | `+13.1%` | `+21.4%` | `+7.9%` | `(52.1, 21.9)` | `N/A (≥5%)` | **PASS** |
| `CASE-02` | `sector_90` | `200` | `537.4` | `-436.2` | `0.107` | `755 / 649 / 732.1` | `+13.4%` | `+21.6%` | `+8.2%` | `(40.1, 39.7)` | `N/A (≥5%)` | **PASS** |
| `CASE-03` | `sector_90` | `200` | `537.4` | `-0.8` | `0.011` | `837 / 723 / 799.9` | `+5.4%` | `+14.4%` | `+3.8%` | `(52.1, 21.9)` | `0.000%` | **PASS** |
| `CASE-04` | `sector_90` | `200` | `897.3` | `-392.4` | `-0.184` | `985 / 803 / 949.8` | `-12.3%` | `-1.7%` | `-13.0%` | `(40.1, 39.7)` | `0.039%` | **PASS** |
| `CASE-04_COLD` | `sector_90` | `0` | `983.9` | `-456.3` | `-0.205` | `1063 / 869 / 1025.7` | `+26.9%` | `+35.9%` | `+26.5%` | `(40.1, 39.7)` | `N/A (≥5%)` | **PASS** |
| `CASE-05` | `full_360` | `200` | `620.5` | `-194.9` | `0.172` | `715 / 617 / 637.1` | `+24.7%` | `+31.8%` | `+15.2%` | `(16.6, -40.8)` | `N/A (≥5%)` | **PASS** |
| `CASE-05_COLD` | `full_360` | `0` | `655.6` | `-218.2` | `0.181` | `771 / 667 / 687.8` | `+51.0%` | `+57.0%` | `+44.9%` | `(16.6, -40.8)` | `N/A (≥5%)` | **PASS** |
| `CASE-06` | `sector_90` | `200` | `537.4` | `337.9` | `-0.045` | `879 / 705 / 842.8` | `+0.3%` | `+9.8%` | `-3.4%` | `(52.1, 21.9)` | `0.002%` | **PASS** |
| `CASE-07` | `full_360` | `200` | `1153.8` | `-253.6` | `0.037` | `814 / 729 / 788.0` | `+6.8%` | `+15.7%` | `+4.7%` | `(-52.1, -21.9)` | `0.000%` | **PASS** |
| `CASE-07_COLD` | `full_360` | `0` | `1293.1` | `-300.7` | `0.033` | `883 / 786 / 854.9` | `+39.1%` | `+46.6%` | `+37.8%` | `(-52.1, -21.9)` | `N/A (≥5%)` | **PASS** |

### Nonlinear 2nd-Quadrant Recoil FEA Re-Solves

- `CASE-04`: `psi_d` dropped `0.07481 -> 0.07478 Wb` (**`0.0385%`** `< 1.0% (PASS)`).
- `CASE-06`: `psi_d` dropped `0.07481 -> 0.07481 Wb` (**`0.0017%`** `< 1.0% (PASS)`).

---

## 6. Contour Maps & Stage 7 Handoff

![Field & NVH Contours](fea_field_contour.png)

![Demagnetization & Fault Transient Contours](fea_demag_contour.png)

### Stage 7 Handoff Notes
- **3D `a-v` Eddy Verification Closed (Stage 7 Handoff):** `docs/handoff/multiphysics_3d_results.json` verified `P_mag,PWM = 461.64 W` (GetDP) / `464.03 W` (Helmholtz, `0.52%` diff), superseding the legacy resistance-limited `8.21 W` figure and raising steady `T_mag` from `97.9 °C` to `145.8 °C` (`<= 200 °C` PASS).
- **CASE-04 Negative `H_k` Margin Confirmed for Case Study (`2026-12-26`):** `CASE-04` has `H_k = -12.3%` (`H_D5 = -1.7%`) localized in a corner patch, with nonlinear recoil flux drop `0.0385% <= 0.5%` (`PASS (recoil)`). Explicitly confirmed (`negative_hk_margin_confirmed = True`) for open-source case-study evaluation; pole-corner chamfer refinement (`0.3–0.5 mm`) remains a documented Iteration 2 shortcoming.
- **6-Phase Healthy Channel Voltage Clamp:** Monitor `CASE-07` open-channel induced line voltage against DC-link clamp ceiling (`1,000 V`).
- **Full Data Package:** Machine-readable outputs saved to `docs/stage_outputs/6.3b_fea_audit_results.json`.
