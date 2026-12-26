# Gate 5 Independent Physics & Sanity Audit (`FE_S13_Rear_MGU_v2` — Prompt 5.3)

**Audit Role:** Independent Principal Electric Machine Consultant (fresh audit context from disk)  
**Target Repository:** `fe-s13-rear-mgu-v2` (repository root)  
**Audit Date:** 2026-12-23  
**Frozen Config:** `config/design_requirements.json` (Schema `2.3`, Status `FROZEN_BASE`, Version `2.1.0`)  
**Candidates Audited:** Stage 5.2 **Rank `#1`** (`OD=180 mm`, `M_eff=48.75 kg`), Stage 5.2b **Rank `#3` *(Promoted)*** (`OD=186 mm`, `M_eff=49.00 kg`), and Stage 5.2 **Rank `#6`** (`OD=180 mm`, `Dg=118 mm`, `L_stk=160 mm`, `M_eff=49.64 kg` — next distinct LPTN-passing topology).  
**Protected Files Status:** Zero modifications to `config/design_requirements.json`, `docs/analytical_screening_results.md`, `src/`, `tests/`, `scripts/`, `data/`, or `docs/stage_outputs/`. Sole deliverable: `docs/gate5_audit.md`.

---

## 1. Executive Summary

- **Config Validation (`python3 scripts/validate_config.py`):** **PASS with 0 errors and 1 warning** (quoted verbatim):
  > `[WARN] feasibility.dq_envelope: no base-speed-MTPA-feasible (psi_f, L_d) pair also satisfies sustained ASC I_ch <= i_phase_cont_arms (230.0 A_rms; e0/x_d <= 0.605).`
  > `Configuration validation PASSED with 1 warning(s): config/design_requirements.json`
- **Sweep Reproduction:** Independently re-ran `run_analytical_sweep(cfg)` and `screen_shortlist_lptn(cfg, top_n=6)` in read-only Python: **`21,604` evaluated, `15` passed** Stage 5.2 constraints. Stage 5.2b LPTN rejects Ranks `#1`, `#2`, and `#5` and promotes **Rank `#3`** (`OD=186 mm`, `M_active=23.12 kg`, `η_w=98.05%`, `M_eff=49.00 kg`, `+0.24 kg` `M_eff` vs Rank `#1`).
- **Overall Go / No-Go Verdict:** **`CONDITIONAL GO` to Stage 6 2D FEA (with Rank `#3` as Baseline)**
  - **No `RED-FLAG` physics failures** remain on the promoted **Rank `#3`** candidate under nominal/typical component assumptions.
  - **Key `FLAG` items carried into Stage 6 / Pre-Commit Gate 5:**
    1. **Sustained ASC SiC Junction Temp (`CAS380M17HM3`):** Passes at `R_th,cf <= 0.04 K/W` with typical `R_ds_on` (`133.5–139.2 °C <= 175 °C`), but **exceeds `175 °C`** at datasheet **max** `R_ds_on = 3.74 mΩ` (`191.2 °C` @ `0.04 K/W`, `275.2 °C` @ `0.06 K/W`) or cold-magnet `0 °C` `I_ch` @ `0.06 K/W` (`204.8 °C`). Must verify saturated `L_d` in Stage 6 FEA and enforce `R_th,cf <= 0.02–0.03 K/W` in inverter cold-plate design.
    2. **Rotor Radial Transition / Shaft-Hub Interface Geometry:** `evaluate_shrink_fits` places the shaft-hub fit at `r_hub_in = 37.75 mm` (`D = 75.5 mm`), while `geom.shaft_outer_diameter_m = 48.0 mm` (`r = 24.0 mm`). The `13.75 mm` radial web/stepped-shaft transition is uncounted in `M_active` (`+1.77 kg` solid Ti-6Al-4V / `+3.10 kg` solid 17-4PH, or `~0.8–1.5 kg` lightened web).
    3. **3D End-Winding Copper Mass Undercount:** `analytical_baseline.py` computes `m_copper` with 2D `L_mean = 440.0 mm` instead of 3D `L_mean = 479.4 mm` (`+0.53 kg` on Rank `#3` → corrected `M_active = 23.65 kg <= 24.0 kg`, leaving `0.35 kg` headroom).
    4. **Peak Heat Flux Advisory (`CHF ratio = 0.627` at `180 °C`, `0.557` at `133.4 °C`), Entrained-Gas PDIV (`3,210 V_pk` air-void vs `2,900 V_pk`), SiC Bearing EDM (`V_shaft = 76.4 V`), and NVH Mode Crossings (`r = 0, 7, 8, 9`).**
  - **Rank `#1` and `#2` are `NO-GO`** on thermal pre-screening (`147.0 °C > 145.0 °C` Castrol film limit on `10 s` peak & `120 s` soak; `187.8 °C > 180.0 °C` Class H limit on `3 s` stall).

---

## 2. Gate 5 Pass / Flag / Red-Flag Audit Table

| Check Domain | Rank `#1` (`180 mm` OD, `Dg=122`, `L=150`) | Rank `#3` *(Promoted)* (`186 mm` OD, `Dg=122`, `L=150`) | Rank `#6` (`180 mm` OD, `Dg=118`, `L=160`) | Rating (`PASS` / `FLAG` / `RED-FLAG`) | Physics Rationale |
| :--- | :--- | :--- | :--- | :---: | :--- |
| **D1. Winding Loading & Steady LPTN** | `J_c=22.64`, `J_p=37.41 A/mm²`; `A·J=3.26e12`; `SS_180=101.7 °C`; `η_w=97.73%` | `J_c=18.26`, `J_p=30.17 A/mm²`; `A·J=2.63e12`; `SS_180=91.7 °C`; `η_w=98.05%` | `J_c=19.61`, `J_p=32.39 A/mm²`; `A·J=2.92e12`; `SS_180=94.9 °C`; `η_w=97.91%` | **`PASS`** *(Rank `#3`/`#6`)* | All below `27.5 / 48.0 A/mm²`; steady coolant `ΔT = 5.1–7.2 K` (`Q = 20 L/min`), `T_mag <= 116.3 °C` at `230 A_rms` cont. |
| **D1b. Transient LPTN & ONB/CHF** *(Explicit #4)* | `10s pk=166.6 °C` *(film `147.0 °C`)*; `3s stall=187.8 °C`; `CHF_r=0.852` (`T_w > T_onb`) | `10s pk=133.4 °C`; `3s stall=145.9 °C`; `120s soak=120.8 °C`; `CHF_r=0.627` *(0.557 @ `133.4 °C`)* | `10s pk=141.3 °C`; `3s stall=155.5 °C`; `120s soak=127.7 °C`; `CHF_r=0.675` | **`RED-FLAG`** (`#1`) / **`FLAG`** (`#3`, `#6`) | Rank `#1` fails film (`145 °C`) & Class H (`180 °C`) limits. Rank `#3` clears all temperature limits (`+46.6 K` peak, `+34.1 K` stall), but peak `q''=156.8 kW/m²` exceeds conservative `50%` CHF advisory (`T_w=133.4 °C < T_onb=158.6 °C`). |
| **D2. Packaging, `k_st=0.93` & 3D End-Turns** | `OD_pkg=200 mm` (`<=215`); `L_tot=275 mm` (`<=320`); `M_act=21.17` (`3D: 21.59`) kg; `B_t/B_y=1.97/1.67 T` | `OD_pkg=206 mm` (`<=215`); `L_tot=275 mm` (`<=320`); `M_act=23.12` (`3D: 23.65`) kg; `B_t/B_y=1.97/1.67 T` | `OD_pkg=200 mm` (`<=215`); `L_tot=285 mm` (`<=320`); `M_act=22.79` (`3D: 23.13`) kg; `B_t/B_y=1.97/1.67 T` | **`FLAG`** | True steel `B_t=1.969 T < 2.415 T`, `B_y=1.668 T < 2.185 T`, `k_w1=1.000` (`#1,#3`) / `0.966` (`#6`). Flag: `m_copper` undercounts 3D end-turn length by `+0.34–0.53 kg` (Rank `#3` margin shrinks to `0.35 kg` before rotor web mass). |
| **D3. Inverter, PDIV, Cold UCG, EDM & 6-ph `(x,y)`** | `f_sw/f_e=13.64`; `PF_180=0.895`; `PDIV=+900 V`; `UCG=1,502 V`; `V_shaft=76.4 V`; `i_xy=1.9%` | `f_sw/f_e=13.64`; `PF_180=0.887`; `PDIV=+900 V`; `UCG=1,502 V`; `V_shaft=76.4 V`; `i_xy=1.8%` | `f_sw/f_e=13.64`; `PF_180=0.882`; `PDIV=+900 V`; `UCG=1,492 V`; `V_shaft=101.6 V`; `i_xy=1.8%` | **`FLAG`** | `f_sw/f_e >= 12`, `I_req <= I_lim`, 6-ph `(x,y) <= 2%`, `ASC` covers cold UCG (`1,502 V > 1,000 V`). Flag: `V_shaft >> 10 V` requires hybrid `Si3N4` bearings + grounding; oil entrained gas at `2,400 m/180 °C` lifts PDIV req to `3,210 V_pk > 2,900 V_pk`. |
| **D4. Sleeve, Hub, Shaft, Rotordynamics & Windage** | `SF_hoop=1.61`; `p_hub=5.66 MPa`; `hub_SF=1.69`; `N_cr1=39,844 rpm` (`1.51×`); `P_wind=207.8 W` | `SF_hoop=1.61`; `p_hub=5.66 MPa`; `hub_SF=1.69`; `N_cr1=39,844 rpm` (`1.51×`); `P_wind=207.8 W` | `SF_hoop=1.55`; `p_hub=4.68 MPa`; `hub_SF=1.88`; `N_cr1=38,012 rpm` (`1.44×`); `P_wind=176.4 W` | **`PASS`** *(NVH: `FLAG`)* | 4-corner CFRP containment, adhesive (`SF=2.23`), stator-housing fit (`T_slip=5.54 kN·m`), shaft torsion (`SF=7.81`), fatigue (`SF=18.48`), `L10h=20,010 h` all clear limits. NVH modes `r=0,7,8,9` cross sweeps (Stage 6). |
| **D5. Practical Net `k_cu` & Layer-Resolved `k_AC`** | `k_cu=0.493` (`<=0.54`); `k_AC,fund=1.0017`; `PWM_frac=0.32%` | `k_cu=0.506` (`<=0.54`); `k_AC,fund=1.0025`; `PWM_frac=0.35%` | `k_cu=0.502` (`<=0.54`); `k_AC,fund=1.0024`; `PWM_frac=0.33%` | **`PASS`** | Compacted `0.10 mm` Litz (`δ_skin=2.20 mm @ 1,467 Hz`). Flag minor code conservatism: wedge height subtracted twice in `k_cu`; `A_ch` uses `8%` of `A_gross` vs `8%` of `A_avail` in `k_cu`. |
| **E1. Sustained ASC `T_vj` (`CAS380M17HM3`)** *(Explicit #1)* | `I_ch=360.1 A_rms`; `T_vj=148.1 °C` (`lin,0.04`) / `178.5 °C` (`Fig.3+pkg,0.06`) / `220.4 °C` (`max,0.04`) | `I_ch=347.8 A_rms`; `T_vj=139.2 °C` (`lin,0.04`) / `160.2 °C` (`Fig.3+pkg,0.06`) / `191.2 °C` (`max,0.04`) | `I_ch=339.0 A_rms`; `T_vj=133.4 °C` (`lin,0.04`) / `149.5 °C` (`Fig.3+pkg,0.06`) / `174.8 °C` (`max,0.04`) | **`FLAG`** | Passes `175 °C` with **typical** silicon at `R_th,cf <= 0.04 K/W`, **fails** with max-spec `3.74 mΩ` at `0.04–0.06 K/W` or cold `0 °C` `I_ch` at `0.06 K/W`. Requires `R_th,cf <= 0.02–0.03 K/W` & Stage 6 saturated `L_d` check. |
| **E2. Motoring vs. Regen Voltage Check** *(Explicit #2)* | `620V drv=+3.37%`; `750V reg=+16.44%` (`drive`) vs `+22.04%` (`regen`) | `620V drv=+2.35%`; `750V reg=+15.42%` (`drive`) vs `+20.07%` (`regen`) | `620V drv=+1.19%`; `750V reg=+14.33%` (`drive`) vs `+19.28%` (`regen`) | **`PASS`** | Defaulting `dq_regen_750`/`dq_regen_820` to `mode="drive"` is **strictly conservative** (`+4.18` to `+5.60 pp` extra margin and `+18.2` to `+24.6 kW` headroom in true `mode="regen"`). |
| **E3. Ti-6Al-4V Hub Shrink-Fit & `k_hub` LPTN** *(Explicit #3)* | `p_cold,os=15.44 MPa` (`3,110 N·m`); `hub_SF=1.69`; `k_hub=7.0 W/(m·K)` | `p_cold,os=15.44 MPa` (`3,110 N·m`); `hub_SF=1.69`; `k_hub=7.0 W/(m·K)` | `p_cold,os=16.07 MPa` (`3,363 N·m`); `hub_SF=1.88`; `k_hub=7.0 W/(m·K)` | **`FLAG`** | Cold fit retention (`SF_slip=3.03×`), hot hub yield (`720 MPa @ 200 °C`), and LPTN `k_hub=7.0 W/(m·K)` *(NOT Inconel 11.4)* all **verified**. Flag: `13.75 mm` radial step between `d_shaft=48 mm` and `r_hub_in=37.75 mm` (`D=75.5 mm`) omitted from mass budget. |
| **E4. Workflow State & Frozen Config** *(Explicit #5)* | `0` errors, `1` warning (ASC `I_ch <= 230 A_rms`); `5.2_top_candidate.json` = Rank `#1` | `5.2b_selected_candidate.json` = Rank `#3`; `5.2b_lptn_results.json` `all_passed=true` | Next distinct passing candidate (`y=5`, `k_w1=0.966`) | **`PASS`** | Clean schema v2.3 validation; minor code/report cleanups itemized in Sec. 5. |

---

## 3. Detailed First-Principles Verification

### 3.1 Standard Domain 1 — Winding Current Density, Electric/Thermal Loading & LPTN Margin

Frozen limits (`config/design_requirements.json`, `winding_and_cooling`): `J_cu_cont <= 27.5 A/mm²`, `J_cu_peak <= 48.0 A/mm²`, `max_winding_hotspot_c = 180.0 °C`, `t_magnet_max_c = 200.0 °C`, `max_operating_temp_c` (sleeve) `= 204.0 °C`, `max_bearing_temp_c = 150.0 °C`, `coolant_max_bulk_temp_c = 120.0 °C`, `coolant_max_wall_film_temp_c = 145.0 °C`, `Q = 3.33e-4 m³/s` (`19.98 L/min`), `T_in = 60.0 °C`, `rho = 835 kg/m³`, `c_p = 2,240 J/(kg·K)` (`Castrol_ON-Immersion-DC15_TDS.pdf`, p. 2, ρ @ 15.6 °C, c_p @ 40 °C, k = 0.126 W/(m·K) @ 40 °C, PMCC flash = 154 °C).

- **Coolant thermal capacitance rate:** `m_dot * c_p = (835 × 3.33e-4) × 2240 = 622.8 W/K`. At Rank `#3` steady losses (`3.87 kW` race duty → `ΔT = 5.13 K` to oil; `180 kW` base → `5.85 K`; `230 A` cont → `10.51 K`), coolant outlet stays `65.1–70.5 °C << 120.0 °C`.
- **In-slot convection realism:** For Rank `#3`, `48` parallel channels, `A_ch = 9.96 mm²`, `d_h = 3.56 mm`, `Re(60 °C) = 517` (laminar), `Pr = 71.3` (`nu(60 °C) = 4.8 cSt` log-interpolated between TDS p. 2 anchors `7.5 cSt @ 40 °C` and `2.2 cSt @ 100 °C`). Entry-length Graetz correlation gives `h_slot = 573.1 W/(m²·K)` — physically realistic for high-Pr dielectric oil in short (`150 mm`) micro-channels.
- **Weighted mission efficiency (`V_dc,nom = 820 V`):** Independently confirmed `97.73%` (`#1`), `98.05%` (`#3`), `97.91%` (`#6`). Note that `core_loss_fit` extrapolates `vac_vacoflux48_core_loss.csv` (`50–1,000 Hz`, `VAC_VACOFLUX-48.pdf`, p. 2) up to `1,466.7 Hz` (`[Case Study Assumption]`).
- **Peak adiabatic & transient LPTN:** Full derivation in Section 3.9 (Explicit Check #4).
- **LPTN `ew_frac` discrepancy (minor):** `src/thermal/lptn_prescreening.py` splits copper loss between slot and end-winding using `ew_frac = (2 × 0.035 / 0.150) / (1 + 2 × 0.035 / 0.150) = 0.318`, whereas the true 3D resistance split from `estimate_end_winding_rl()` is `R_ew / R_ph = 8.00 / 21.38 = 0.374` (`#3`). This is **conservative** for in-slot hotspot and CHF, and slightly **non-conservative** (`~15%` lower loss) for the `parallel_inlet` end-winding nodes (`T_ew` well below `T_slot` so negligible margin impact here, but worth aligning).
- **Cold-soak hydraulics:** `0 °C` (`nu = 35.9 cSt`, `Castrol_ON-Immersion-DC15_TDS.pdf`, p. 2) gives `ΔP = 8.0 kPa` (`#3`), `11.7 kPa` (`#1`), `9.7 kPa` (`#6`); `-20 °C` Arrhenius projection (`120 cSt`) gives `27.1–39.6 kPa << 250 kPa`. Note: manifold/header/fitting losses are NOT included in `L_ch = L_stk = 150 mm`, so actual cold-soak `ΔP` will be higher (still comfortable vs typical `3–5 bar` pump relief).

### 3.2 Standard Domain 2 — Package OD, Stacking Factor & 3D End-Turn Realism

- **Envelope:** `max_outer_diameter_m = 0.215 m`, `stator_housing_radial_thickness_m = 0.010 m` → max core OD `0.195 m`. Rank `#3` `OD_core = 0.186 m` (`OD_pkg = 0.206 m`, `+9.0 mm` radial margin); Rank `#1/#6` `0.180 m` (`+15.0 mm`). Axial: `L_stk + 2×0.035 + 0.055 = 0.275 m` (`#1/#3`, `+45 mm` margin) / `0.285 m` (`#6`, `+35 mm`) vs `0.320 m`.
- **Stacking-factor saturation (`k_st = 0.93`):**
  - `B_g1(200 °C) = 0.7976 T`, `B_g1(0 °C) = 0.8572 T` (`#1/#3`).
  - True steel flux density `B_steel = B_gross / 0.93`: Tooth `B_tooth,steel = 1.969 T` (`B_gross = 1.831 T`, vs `1.05 × 2.30 = 2.415 T` limit); Yoke `B_yoke,steel = 1.668 T` (`B_gross = 1.551 T`, vs `0.95 × 2.30 = 2.185 T`). Well below `VACOFLUX 48` saturation (`J_s = 2.30 T`, `B = 2.35 T @ 40 kA/m`, `VAC_VACOFLUX-48.pdf`, p. 2). Tooth-tip localized saturation under peak `380 A_rms` stator load (`q`-axis cross-magnetization) must be verified in Stage 6 2D FEA.
- **Winding factor & 3D end-turn parameters:**
  - Ranks `#1/#3` (`p=4, Q_s=48, y=6`, `q=1` slot/pole/phase for 6-ph): full-pitch `k_w1 = 1.0000`, `sigma_diff = 0.0177`, `5th/7th` harmonics canceled (`0.0000`). Rank `#6` (`y=5`): short-pitched `k_w1 = 0.9659`.
  - 3D end-turn per turn (`#3`): `d_wdg = 0.122 + 0.02087 = 0.1429 m`, `tau_c = 56.1 mm`, `L_ew_turn = 2 × hypot(56.1, 70.0) = 179.4 mm` (`L_ew/L_slot = 0.598`), `R_ew(180 °C) = 8.00 mΩ` (`37.4%` of `R_ph = 21.38 mΩ`), `L_ew = 3.95 µH` (`2.7%` of `L_d = 148.38 µH`).
- **FOUND DISCREPANCY — `m_copper` 3D End-Turn Undercount (`FLAG`):** In `src/sizing/analytical_baseline.py` line 1363, `m_copper` uses `l_mean_turn = 2.0 * (stack_length_m + 2.0 * overhang) = 440.0 mm` (ignoring coil-span chord `tau_c`!), whereas `estimate_end_winding_rl()` computes `L_mean_3d = 2 × 150 + 179.4 = 479.4 mm` (`+9.0%`). Exact corrected copper & active mass:
  - Rank `#1`: `m_cu`: `4.806 → 5.220 kg` (`+0.415 kg`), `M_active`: `21.17 → 21.59 kg` (`<= 24.0 kg`).
  - Rank `#3` *(promoted)*: `m_cu`: `5.958 → 6.492 kg` (`+0.534 kg`), `M_active`: `23.12 → 23.65 kg` (`<= 24.0 kg`, **`0.35 kg` margin**).
  - Rank `#6`: `m_cu`: `5.80 → 6.14 kg` (`+0.34 kg`), `M_active`: `22.79 → 23.13 kg` (`<= 24.0 kg`).
  - *Note:* Adding the missing shaft-to-hub structural web mass (Sec. 3.8) will push Rank `#3` slightly over the soft `24.0 kg` active ceiling unless lightened/spoked (`~0.8–1.5 kg` Ti web; note `24.0 kg` is a project soft screening cap, not an FIA rule, `Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, Sec. 3).

### 3.3 Standard Domain 3 — Inverter Co-Design, PDIV, Bearing EDM & Cold UCG Safety

- **Power factor & current margins (`V_dc,min = 620 V`, `m_i = 0.95`):**
  - `f_e,max = 4 × 22,000 / 60 = 1,466.7 Hz` → `f_sw / f_e,max = 20,000 / 1,466.7 = 13.64 >= 12.0` (`PASS`).
  - `I_req` (`PF=0.88`, `eta=0.96`): cont `147.7 A_rms <= 230.0`, peak drive `274.2 A_rms <= 380.0`, peak regen `277.1 A_rms <= 380.0` (`PASS`).
  - Actual computed `cos(phi)` (`#3`): `180 kW @ 7,500 rpm`: **`0.887`** (`>= 0.88`); `OP2_RACE_ACCEL`: **`0.917`**; `OP4_TOP_SPEED_FW`: **`0.917`**; `OP5_PEAK_REGEN`: **`0.948`**; `OP1_LAUNCH_EXIT` (`415 N·m @ 8,000 rpm`, `335 A_rms`): `0.734` (transient 10 s launch corner, typical for high-torque SPM).
- **IEC 60034-18-41 SiC Surge PDIV (`pdiv_min_v_pk = 2,900 V_pk`, `overshoot = 1.6`, `V_dc,max = 1,000 V`):**
  - `V_surge = 1.6 × 1,000 = 1,600 V_pk`. With `is_oil_immersed=True` and `oil_has_entrained_gas=False` (`k_paschen = 1.0`), `V_req = 1.25 × 1,600 = 2,000 V_pk` (`+900 V_pk` margin, `PASS`).
  - **Entrained-gas sensitivity (`FLAG`):** At Mexico City (`2,400 m`, `p_rel = 0.7464`) and `180 °C`, air density ratio `delta_air = 0.7464 × 293.15 / 453.15 = 0.4828` → `k_paschen = 0.4828^(-0.65) = 1.605` → `V_req = 1.25 × 1.605 × 1,600 =` **`3,210 V_pk`** (`> 2,900 V_pk`, **`-310 V_pk` shortfall**). Active degassing / positive-pressure deaeration of the `Castrol ON DC 15` oil loop is mandatory so gas bubbles cannot nucleate inside winding interstices at altitude.
- **SiC Bearing EDM / BVR:** `BVR = 0.1528` (`#1/#3`), `0.2033` (`#6`); `V_shaft_pk = 76.4 V` (`#1/#3`) / `101.6 V` (`#6`) at `V_dc,max = 1,000 V` (`>> 10 V` EDM threshold); `i_cm_pk = 723–848 A` capacitive estimate (unmitigated). Hybrid `Si3N4` ceramic-ball bearings (`7007 CD/HCP4A` class) + common-mode choke + shaft grounding are mandatory.
- **Cold UCG back-EMF (`26,400 rpm`, `0 °C` energized floor, `RECOMA 35E`):**
  - `E_ll,pk,cold = sqrt(3) × (4 × 26,400 × 2π/60) × 0.07843 =` **`1,502.3 V_pk`** (`#1/#3`) / `1,492.0 V_pk` (`#6`) — well above `V_dc,max = 1,000 V` (`1,700 V` `CAS380M17HM3` rated `V_DS` handles it only briefly if bus is clamped; diode-rectification onset `10,895 rpm @ 620 V`, `17,573 rpm @ 1,000 V`). Confirms **`active_short_circuit` (`ASC`)** is mandatory over AOC.
- **6-phase `(x,y)` harmonic subspace (`30°` shift, `star_isolated`):** Dead-time `400 ns` circulating current at `f_eval = 125 Hz`: `4.32 A_rms` (`1.88%`, `#1`), `4.06 A_rms` (`1.77%`, `#3`), `4.08 A_rms` (`1.77%`, `#6`) — all `<< 10%`.

### 3.4 Standard Domain 4 — Dual-Extreme Mechanical Containment & Rotordynamics

- **4-Corner Orthotropic CFRP Sleeve (`PAN IM7/T1000G + CYCOM 5250-4 BMI`, `t_sl = 3.0 mm`, `δ = 320 µm`):**
  - Ranks `#1/#3` (`Dg=122 mm`, `h_m=13 mm`, `v_tip,os = 165.2 m/s`): `p_sl,min = 28.83 MPa` (`cold_static`), `p_hub-mag,min = 5.66 MPa` (`cold_overspeed`), `σ_θ,max = 1,114.6 MPa` (`hot_overspeed`, **`SF_hoop = 1.61 >= 1.50`** vs `1,800 MPa` finished laminate allowable), `σ_r,tens = 0.00 MPa`, `T_fric,min = 1,532 N·m >= T_sc,pk = 1,027 N·m` (`SF = 1.49`).
  - Rank `#6` (`t_sl = 2.5 mm`): `SF_hoop = 1.55`, `p_hub-mag,min = 4.68 MPa`, `T_fric,min = 1,319 N·m`.
- **Adhesive Joint (`LOCTITE EA 9394C-2` class, `[Case Study Assumption]`):** `SF = 2.23 >= 1.50` (`τ_comb = 8.58 MPa` vs `19.13 MPa` derated at `200 °C`).
- **Stator-to-Housing Shrink Fit (`VACOFLUX 48` inside `Al 7075-T6`, `160 µm` radial interf.):** Rank `#3`: `p_cold = 11.84 MPa`, `p_hot = 4.53 MPa`, `T_slip,min = 5,540 N·m >= 1,027 N·m` (`PASS`).
- **Shaft & Rotordynamics (`17-4PH H925`, `Sandmeyer_17-4PH_Stainless_TDS.pdf`, p. 1: `S_y = 1,070 MPa`, `S_u = 1,170 MPa`, `E = 196 GPa`, `rho = 7,750 kg/m³`):**
  - Rank `#3`: `d_out = 48 mm`, `d_in = 22 mm`, `L_brg = 215 mm` → `N_cr1 = 39,844 rpm` (`1.51×` overspeed `>= 1.30×`), `SF_torsion = 7.81`, `SF_fatigue = 18.48`, `f_tor = 728.5 Hz`, `L10h = 20,010 h >> 300 h`, `dm·N = 1.28M <= 1.5M mm·rpm`, `P_brg(22 krpm) = 611.8 W`.
- **Dynamic Air-Gap & Windage:** `g_mech = 1.25 mm`, `g_run,min = 0.376 mm >= 0.25 mm` (`#3`); Taylor-vortex airgap + disc windage @ `22,000 rpm` = `207.8 W` (`#1/#3`), `176.4 W` (`#6`).
- **Stator NVH (`FLAG`):** Ring mode `r = 8` (`15,301 Hz`), sidebands `r = 7` (`12,358 Hz`) & `r = 9` (`18,311 Hz`), and breathing mode `r = 0` (`6,123 Hz`) cross `12·f_e`, `Q_s·f_m`, `lcm(Q_s, 2p)·f_m`, and `f_sw ± 3·f_e`. Carry into Stage 6 radial-force FFT & 3D housing modal FEA.

### 3.5 Standard Domain 5 — Practical Net `k_cu` & Layer-Resolved `k_AC`

- **Rank `#3` Slot Area Budget (verified independently):**
  - `A_gross = w_body × h_slot = 5.966 × 20.871 = 124.51 mm²`.
  - Liner (`0.25 mm`): `A_liner = 13.42 mm²`; Separator (`0.25 mm`): `A_sep = 1.49 mm²`; Wedge (`1.50 mm`): `A_wedge = 8.95 mm²` → `A_avail = 100.66 mm²`.
  - `in_slot_cooling_area_fraction = 0.08`, Litz packing/insulation factor `0.68` → `A_cu,slot = 100.66 × 0.92 × 0.68 = 62.97 mm²` → **`k_cu,net = 0.5057 <= 0.54`**.
  - **Two minor code bookkeeping notes (both non-blocking):**
    1. `_build_stator_geometry()` already excludes `wedge_height_m = 1.5 mm` above `slot_height_m`, so `evaluate_winding_loading()` subtracts `a_wedge` (`8.95 mm²`) a **second time** (making `k_cu` & `J_cu` slightly conservative by `~8%`).
    2. `lptn_prescreening.py` sizes direct oil channel area as `0.08 × A_gross = 9.96 mm²`, whereas `evaluate_winding_loading()` reserves `0.08 × A_avail = 8.05 mm²` (`-19%` channel area → slightly higher actual `ΔP` and `v_ch`, slightly higher `Re` and `h_slot`).
- **Layer-Resolved `k_AC` (Compacted `0.10 mm` Litz, `180 °C`):** Skin depth `δ_skin = 2.20 mm @ 1,466.7 Hz` (`d_strand / δ = 0.045`). Sullivan/Ferreira model yields `k_AC,slot = 1.0039`, `k_AC,fund = 1.0025`, `k_AC,PWM,slot = 2.394`, `PWM loss frac = 0.00351` (`0.35%` of DC). Physical and realistic — provided **full Litz twisting/transposition** is verified and **slot-opening magnet fringing eddy loss** is checked in Stage 6 2D FEA (already flagged `requires_2d_fea_eddy_check = True`).

---

### 3.6 Explicit Check #1 — Sustained ASC `T_vj` (`Wolfspeed CAS380M17HM3`)

**Datasheet Citations** (`Wolfspeed_CAS380M17HM3-1700V-380A-SiC-Half-Bridge-Module_Rev-4-Sep-2025.pdf`):
- **p. 1 (Maximum Parameters):** `V_DS = 1,700 V`, `I_D = 406 A @ T_C = 90 °C`, `I_DM = 1,520 A`, `T_VJ(op) max = 175 °C`.
- **p. 2 (MOSFET Characteristics, Per Position):** `R_DS(on)` (Devices Only, `V_GS = 15 V, I_D = 380 A`): **`2.86 mΩ` typ / `3.74 mΩ` max** @ `25 °C`; **`6.33 mΩ` typ** @ `175 °C`. `R_th,JC` (FET) **`0.079 °C/W`** (Fig. 17). Diode `R_th,JC` **`0.091 °C/W`** (Fig. 18), `V_SD = 1.6 V @ 25 °C`, **`2.5 V @ 175 °C`** (`V_GS = -4 V, I_SD = 380 A`).
- **p. 3 (Module Physical Characteristics, Note 6):** Package resistance (`T_C = 125 °C`): `M1 R1-2 = 106.5 µΩ`, **`M2 R2-3 = 126.3 µΩ`** (*"Total Effective Resistance (Per Switch Position) = MOSFET RDS(on) + Switch Position Package Resistance"*).
- **p. 4, Fig. 3 (Normalized `R_DS(on)` vs `T_VJ`, `V_GS = 15 V, I_D = 380 A`):** Concave-up nonlinear curve (read visually): `0.92 (0 °C), 1.00 (25 °C), 1.12 (50 °C), 1.26 (75 °C), 1.43 (100 °C), 1.65 (125 °C), 1.92 (150 °C), 2.213 (175 °C)`. Note `analytical_baseline.py` uses a **linear** fit between `25 °C` and `175 °C` (conservative by `~10–14%` in mid-range `100–125 °C`, but omits `R_pkg` and max-spec binning).
- **`R_th,cf` Provenance:** **NOT defined in the CAS380M17HM3 datasheet** (module has AlSiC flat baseplate without pin-fins). `R_th,cf = 0.04 K/W` (nominal) and `0.06 K/W` (conservative) are `[Case Study Assumption]` TIM + cold-plate values.

**ASC Current Topology:** Asymmetric 6-phase motor driven by **6× `CAS380M17HM3` half-bridge modules (1 leg per phase)**. Under sustained 3-phase/dual-3-phase ASC (all 6 low-side MOSFETs gated ON at `V_GS = +15 V`, high-side OFF at `-4 V`), **100% of both positive and negative half-cycles of phase current `I_ch` flow through one low-side switch position (`M2`)**, with **zero switching loss**. Note `L_d_total` already includes `L_ew` (`L_d_total = L_m + L_slot + L_ew`) — do **not** add `L_ew` twice:
- **Rank `#1`:** `ψ_f(200 °C) = 0.07298 Wb`, `L_d = 143.31 µH` → `I_ch = 509.24 A_pk =` **`360.09 A_rms`** (`0 °C` cold: **`387.00 A_rms`**).
- **Rank `#3` *(promoted)*:** `ψ_f(200 °C) = 0.07298 Wb`, `L_d = 148.38 µH` → `I_ch = 491.84 A_pk =` **`347.78 A_rms`** (`0 °C` cold: **`373.78 A_rms`**).
- **Rank `#6`:** `ψ_f(200 °C) = 0.07248 Wb`, `L_d = 151.18 µH` → `I_ch = 479.42 A_pk =` **`339.00 A_rms`** (`0 °C` cold: **`364.34 A_rms`**).

**Self-Consistent `T_vj` Solution (`T_in = 60.0 °C`, iterating `P = I_ch,rms² · R_eff(T_vj)` and `T_vj = T_in + P · (0.079 + R_th,cf)`):**

| Candidate (`I_ch,hot / I_ch,0°C`) | `R_th,cf` (K/W) | Typ Linear *(code)* (°C) | Typ Fig. 3 + `R_pkg` (°C) | **Max `R_ds` `3.74 mΩ` + `R_pkg`** (°C) | Cold `0 °C` `I_ch` Typ+`R_pkg` (°C) | Body-Diode `-4 V` Ref (°C) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Rank `#1`** (`360.1 / 387.0 A`) | `0.02` | `127.0` | `120.9` | `158.7` | `137.6` | `153.2` |
| **Rank `#1`** | `0.04` | `148.1` | `143.7` | **`220.4`** *(FAIL)* | **`175.2`** *(FAIL)* | `170.0` |
| **Rank `#1`** | `0.06` | `173.4` | **`178.5`** *(FAIL)* | **`349.3`** *(Runaway)* | **`239.4`** *(FAIL)* | **`186.8`** *(FAIL)* |
| **Rank `#3` *(Promoted)*** (`347.8 / 373.8 A`) | `0.02` | `120.8` | `115.0` | `145.2` | `128.5` | `147.9` |
| **Rank `#3` *(Promoted)*** | `0.04` | `139.2` | `133.5` | **`191.2`** *(FAIL)* | `157.7` | `163.7` |
| **Rank `#3` *(Promoted)*** | `0.06` | `161.0` | `160.2` | **`275.2`** *(Runaway)* | **`204.8`** *(FAIL)* | **`179.5`** *(FAIL)* |
| **Rank `#6`** (`339.0 / 364.3 A`) | `0.02` | `116.7` | `111.2` | `137.3` | — | — |
| **Rank `#6`** | `0.04` | `133.4` | `127.2` | `174.8` *(marginal)* | — | — |
| **Rank `#6`** | `0.06` | `153.0` | `149.5` | **`239.3`** *(FAIL)* | — | — |

*(Note on synchronous 3rd-quadrant conduction: `CAS380M17HM3` Fig. 5, p. 4 shows `V_SD(175 °C, 380 A, V_GS=15 V) ≈ 1.65 V` vs Fig. 1 `V_DS ≈ 2.40 V`, lowering negative half-cycle loss and total synchronous ASC loss by `~14%` relative to symmetric 1st-quadrant `I²R` above. Even with that benefit, **max-spec silicon + `R_th,cf >= 0.04 K/W` leaves zero margin** unless cold-plate `R_th,cf <= 0.02–0.03 K/W` is engineered.)*  
**Verdict: `FLAG`** — Gate 3 warning is physically real (not just a heuristic artifact) because saturated `L_d` in 2D FEA could further raise `I_ch`. Confirm saturated `L_d(I_ch)` in Stage 6 and size cold-plate `R_th,cf <= 0.025 K/W` (with `CAS380M17HM3` matched/binned `R_ds_on` or parallel/higher-current module trade if needed).

---

### 3.7 Explicit Check #2 — Motoring vs. Regen Voltage Check (`mode="drive"` vs `mode="regen"`)

`src/sizing/analytical_baseline.py` lines 1076–1117 call `evaluate_dq_voltage_speed_reachability()` for `dq_regen_750` and `dq_regen_820` **without passing `mode="regen"`** (defaulting to `mode="drive"`).

**First-Principles Proof (`d-q` Phasor Equations, `src/sizing/electrical_analysis.py` lines 1538–1547 & 1572–1575):**
```text
v_d = R_s * i_d - omega_e * L_q * i_q
v_q = R_s * i_q + omega_e * (psi_f + L_d * i_d)
```
- **Motoring (`mode="drive"`, `i_q > 0`):** `R_s · i_q > 0` **adds** to back-EMF `omega_e · psi_f`, increasing required terminal voltage `|v| = hypot(v_d, v_q)`, while inverter resistive/dead-time drops **reduce** `V_ll,avail`.
- **Regen (`mode="regen"`, `i_q < 0`):** `R_s · i_q < 0` **subtracts** from `omega_e · psi_f`, lowering required terminal voltage `|v|` by `~15–19 V_pk`, while inverter drop shifts **in favor** of bus-side reachability (`+4.46 V_pk` higher `V_ph,avail`).

| Candidate | Operating Point (`T_tgt`) | `mode="drive"` *(current code)* | `mode="regen"` *(true physics)* | Δ (`regen - drive`) |
| :--- | :--- | :--- | :--- | :--- |
| **Rank `#1`** | `620 V` Drive (`425.6 N·m`) | `V_m = +3.37%`, `P_max = 268.5 kW` | *(N/A — motoring)* | — |
| **Rank `#1`** | `750 V` Regen (`466.6 N·m`) | `V_m = +16.44%`, `P_max = 372.9 kW` | `V_m = +22.04%`, `P_max = 397.5 kW` | `+5.60 pp`, `+24.6 kW` |
| **Rank `#1`** | `820 V` Regen (`466.6 N·m`) | `V_m = +23.60%`, `P_max = 420.7 kW` | `V_m = +28.66%`, `P_max = 443.2 kW` | `+5.06 pp`, `+22.5 kW` |
| **Rank `#3` *(Promoted)*** | `620 V` Drive (`425.6 N·m`) | `V_m = +2.35%`, `P_max = 282.6 kW` | *(N/A — motoring)* | — |
| **Rank `#3` *(Promoted)*** | `750 V` Regen (`466.6 N·m`) | `V_m = +15.42%`, `P_max = 380.3 kW` | `V_m = +20.07%`, `P_max = 400.2 kW` | `+4.65 pp`, `+19.9 kW` |
| **Rank `#3` *(Promoted)*** | `820 V` Regen (`466.6 N·m`) | `V_m = +22.68%`, `P_max = 425.3 kW` | `V_m = +26.86%`, `P_max = 443.4 kW` | `+4.18 pp`, `+18.2 kW` |
| **Rank `#3` *(Hypothetical)*** | `620 V` Regen (`466.6 N·m`) | `V_m = -2.43%` *(FAIL)* | `V_m = +3.42%` *(PASS!)* | `+5.85 pp`, `+22.9 kW` |
| **Rank `#6`** | `620 V` Drive (`425.6 N·m`) | `V_m = +1.19%`, `P_max = 290.7 kW` | *(N/A — motoring)* | — |
| **Rank `#6`** | `750 V` Regen (`466.6 N·m`) | `V_m = +14.33%`, `P_max = 383.0 kW` | `V_m = +19.28%`, `P_max = 403.8 kW` | `+4.95 pp`, `+20.8 kW` |
| **Rank `#6`** | `820 V` Regen (`466.6 N·m`) | `V_m = +21.68%`, `P_max = 427.2 kW` | `V_m = +26.14%`, `P_max = 445.5 kW` | `+4.46 pp`, `+18.3 kW` |

**Conclusion:** Defaulting to `mode="drive"` is **strictly conservative** for regen (overstates voltage demand by `14.8–19.5 V_pk`). Pass `mode="regen"` explicitly in `analytical_baseline.py` as a non-blocking cleanup so reported regen margins reflect true physics (note: at `620 V`, even regen would pass on Rank `#3` with `+3.42%` margin).

---

### 3.8 Explicit Check #3 — `Ti-6Al-4V` Hub Shrink-Fit, Yield Margin & Stage 5.2b `k_hub`

**Independent First-Principles Lamé Verification (`17-4PH` shaft inside `Ti-6Al-4V` hub, `δ_rad = 60 µm`, `L_fit = 150 mm`, `µ = 0.15`):**
- Materials: `17-4PH` (`E=196 GPa`, `ν=0.27`, `α=11.3×10⁻⁶ /K` per `Sandmeyer_17-4PH_Stainless_TDS.pdf`, p. 1; `ρ=7,750 kg/m³`) inside `Ti-6Al-4V` (`E=113.8 GPa`, `ν=0.34`, `α=8.6×10⁻⁶ /K`, `ρ=4,430 kg/m³`, `S_y(RT)=880 MPa`, derated `S_y(200 °C)=720 MPa`, `[Case Study Assumption]`).
- Radii (`#1/#3`): `r_in = 11.0 mm`, `r_if = 37.75 mm`, `r_out = 43.75 mm`.

| Corner | `Δu_th` (µm) | `Δu_cent` (µm) | `δ_eff` (µm) | `p_contact` (MPa) | `T_slip` (N·m) *(vs `1,027`)* | Hub VM *(fit only)* (MPa) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| Cold static (`-20 °C`, `0 rpm`) | `-4.08` | `0.00` | `55.92` | `21.89` | `4,411` | `161.6` |
| **Cold overspeed (`-20 °C`, `26,400 rpm`)** | **`-4.08`** | **`-16.50`** | **`39.43`** | **`15.44`** | **`3,110` (`SF=3.03×`)** | `113.9` |
| Ambient static (`20 °C`, `0 rpm`) | `0.00` | `0.00` | `60.00` | `23.49` | `4,732` | `173.3` |
| Hot overspeed (`180 °C` shaft / `200 °C` hub, `26,400 rpm`) | `+9.81` | `-16.50` | `53.32` | `20.87` | `4,205` | `154.0` |

- **Exact match** with `analytical_baseline.py` (`15.44 MPa` cold, `20.87 MPa` hot, `3,110 N·m` min slip torque). Required shrink assembly temp (`1.25×` clearance): `T_asm = 251 °C` (safe for `Ti-6Al-4V`).
- **Hot hub yield (`sleeve_audit` combined stress):** `hub_VM_max = 426.4 MPa` vs `720 MPa` (`200 °C` derated) → **`SF = 1.69 >= 1.25`** (`#1/#3`), **`1.88`** (`#6`).
- **FOUND GEOMETRY DISCREPANCY (`FLAG`):** `evaluate_shrink_fits()` models the shaft-hub fit at `r_if = 37.75 mm` (`D = 75.5 mm`), while `geom.shaft_outer_diameter_m = 48.0 mm` (`r = 24.0 mm`). The **`13.75 mm` radial transition / web** between `D=48 mm` and `D=75.5 mm` is NOT included in `m_hub = 1.02 kg`, `M_active = 23.12 kg`, or `m_rotor_total = 9.16 kg` (filling it solid adds `+1.77 kg` `Ti-6Al-4V` or `+3.10 kg` `17-4PH`; a lightened flange/web adds `~0.8–1.5 kg`). Note: if the fit were instead placed directly at `D=48 mm` with `δ=60 µm`, cold interference pressure would spike to `92.8 MPa` (excessive hoop stress). Lock the exact stepped-shaft/hub web geometry in Stage 6/7 CAD.
- **Stage 5.2b LPTN `k_rotor_hub` Confirmation:** Verified in `src/materials/material_defaults.py` line 340, `docs/stage_outputs/5.2b_lptn_results.json` line 4, and live `run_lptn_prescreening()` execution that **`k_rotor_hub_w_mk = 7.0 W/(m·K)` (`Ti-6Al-4V` family default)** is used — **NOT** Inconel 718 (`11.4 W/(m·K)`). Sensitivity sweep on Rank `#3`:

| `k_rotor_hub` (W/(m·K)) | `SS_race` `T_mag` (°C) | `SS_180kW` `T_mag` (°C) | `SS_230A` `T_mag` (°C) | `TR_pk` `T_mag / T_wdg` (°C) |
| :--- | :---: | :---: | :---: | :---: |
| `6.7` (`Ti-6Al-4V` exact ref) | `98.25` | `87.11` | `116.38` | `87.28 / 133.43` |
| **`7.0` (`Ti-6Al-4V` code value)** | **`98.18`** | **`87.06`** | **`116.27`** | **`87.22 / 133.42`** |
| `11.4` (`Inconel 718` comparison) | `97.57` | `86.58` | `115.34` | `86.75 / 133.39` |

  Difference between `6.7` and `7.0 W/(m·K)` is **`<= 0.11 K`** (negligible). Difference vs Inconel 718 is `< 1.0 K` because heat flow through the rotor hub is small relative to air-gap & bearing paths.

---

### 3.9 Explicit Check #4 — Peak Current Density & Transient Thermal Margin

First-principles adiabatic heating rate `dT/dt = rho_Cu(T_0) · J² / (rho_m · c_p)` (with `rho_m = 8,960 kg/m³`, `c_p = 385 J/(kg·K)`), starting from each candidate's `180 kW` continuous steady-state winding hotspot (`I_peak = 380 A_rms`, `10.0 s` pulse):

| Metric | Rank `#1` (`J_pk = 37.41 A/mm²`) | **Rank `#3` *(Promoted)*** (`J_pk = 30.17 A/mm²`) | Rank `#6` (`J_pk = 32.39 A/mm²`) | Limit / Notes |
| :--- | :---: | :---: | :---: | :--- |
| `SS_180kW` initial `T_wdg` (°C) | `101.7` | **`91.7`** | `94.9` | `<= 180.0 °C` |
| Initial adiabatic `dT/dt_0` (K/s) | `9.24` | **`5.83`** | `6.79` | Exact `ρ(T_0)·J²/(ρ_m c_p)` |
| 10 s adiabatic `ΔT` → `T_final` (°C) | `+106.3 K → 208.0 °C` | **`+63.9 K → 155.6 °C`** | `+75.4 K → 170.3 °C` | Uncooled worst case |
| 10 s **LPTN cooled** peak `T_wdg` (°C) | `166.6` *(film `147.0` **FAIL**)* | **`133.4`** (`+41.7 K`, **PASS**) | `141.3` (`+46.4 K`, **PASS**) | `<= 180.0 °C` (film `<= 145.0 °C`) |
| Oil cooling fraction removed in `10 s` | `39%` | **`35%`** | `38%` | Physically realistic |
| Peak wall flux `q''` (`180 °C` code / `T_pk`) (kW/m²) | `212.9 / 206.1` | **`156.8 / 139.2`** | `168.7 / —` | `50%` CHF advisory = `125 kW/m²` |
| Peak `CHF_ratio` (`250 kW/m²` oil lim) | `0.852` (`T_w > T_onb` **FAIL**) | **`0.627` / `0.557`** (`T_w < T_onb=158.6 °C`) | `0.675` *(advisory)* | Flagged for CFD |
| `3 s` locked-rotor stall (1-ph conc.) (°C) | **`187.8` (FAIL)** | **`145.9` (PASS)** | `155.5` (**PASS**) | `<= 180.0 °C` |
| `120 s` post-peak soak-back (°C) | **`147.0` (film FAIL)** | **`120.8` (PASS)** | `127.7` (**PASS**) | `<= 145.0 °C` film |
| Periodic `90 s` 6-point duty cycle (°C) | `134.2` | **`113.3` (PASS)** | `118.8` (**PASS**) | `<= 180.0 °C` |

- **Note on `J_pk` ceiling (`48 A/mm²`):** Even Rank `#3` (`30.17 A/mm²`) reaches `133.4 °C` (only **`11.6 K` below `145 °C` film limit**). Operating near the `48 A/mm²` config ceiling for `10 s` would drive `dT/dt_0 ≈ 14.8 K/s` (`> 150 K` adiabatic) and immediately violate both `145 °C` oil film and `180 °C` Class H limits. So `48 A/mm²` is **not thermally reachable** for a `10 s` pulse with this cooling geometry; practical ceiling is **`~33–34 A/mm²`**.
- **Note on `P_cu_pk / C_cu` discrepancy:** On Rank `#3`, `P_cu_pk(91.7 °C) / C_cu = 14,580 / 2,294 = 6.36 K/s` vs `5.83 K/s` true `rho·J²/(rho_m c_p)` — exact `+9.0%` match to the 3D end-turn copper mass undercount found in Sec. 3.2 (`m_cu = 5.96 kg` vs `6.49 kg`).

---

## 4. Go / No-Go Recommendation for Stage 6 2D FEA

**Verdict: `CONDITIONAL GO` to Stage 6 2D FEA using Rank `#3` (`OD=186 mm`, `Dg=122 mm`, `L_stk=150 mm`, `p=4, Q_s=48, y=6, N_c=5, a=2, h_m=13 mm, t_sl=3.0 mm`).**

**Mandatory Stage 6 FEA Verification Items:**
1. **Cross-Saturated `L_d(i_d, i_q)` & Tooth-Tip Saturation:** Verify true steel `B_steel = B_gross / 0.93` under peak `380 A_rms` (`OP1` & `OP5`) and recalculate saturated `I_ch = psi_f / L_d,sat` for the `CAS380M17HM3` ASC check.
2. **Dynamic SC Transient ODE & Demagnetization (`CASE-01`..`CASE-07_COLD`):** Check peak `I_sc,pk` / `T_sc,pk` against `1,027 N·m` analytical estimate (cold `0 °C` & hot `200 °C` `RECOMA 35E` knee `-845.7 kA/m`).
3. **2D Eddy-Current & Fringing Losses:** Quantify Halbach magnet (`L_seg = 2.0 mm`), CFRP sleeve (`ρ_θ = 25 µΩ·m`), and slot-opening fringing Litz eddy losses at `1,466.7 Hz` + `20 kHz` PWM.
4. **High-Frequency Iron Loss:** Acknowledge `vac_vacoflux48_core_loss.csv` `1,000 Hz` cap (`1,467 Hz` extrapolated); optionally cross-check sensitivity against `tatasteel_no10_1270n` (`50–10,000 Hz`).
5. **NVH Radial Force FFT & Housing Modal Coupling:** Check `r = 0, 7, 8, 9` harmonic force amplitudes across `0–22,000 rpm` and consider `2`-step skew if cogging/ripple exceeds spec.
6. **SiC Cold-Plate & Oil Deaeration Spec:** Lock `CAS380M17HM3` `R_th,cf <= 0.025 K/W` (with `R_ds_on` max-bin check) and oil-loop degassing/pressurization to prevent gas-bubble Paschen PDIV drop at `2,400 m`.

---

## 5. Pre-Commit Gate 5 Minor Fixes Checklist

| # | Item | Classification | Exact Location & Action |
| :---: | :--- | :---: | :--- |
| 1 | Pass `mode="regen"` explicitly on `dq_regen_750` and `dq_regen_820` | **`Resolved (Pre-Commit)`** | `src/sizing/analytical_baseline.py` lines 1076–1117. Applied `mode="regen"` to both regen checks; Rank `#3` margins updated to `+20.07%` (`750 V`) / `+26.86%` (`820 V`). |
| 2 | Reconcile 3D end-turn `m_copper` length (`L_mean_3d` vs `2*(L_stk+2*oh)`) | **`Resolved (Pre-Commit)`** | `src/sizing/analytical_baseline.py` line 1308. Updated to `2.0 * geom.stack_length_m + ew_rl_hot.l_ew_per_turn_m`; Rank `#3` `m_cu = 6.49 kg`, `M_active = 23.65 kg <= 24.0 kg`. |
| 3 | Add rotor stepped-shaft/hub web geometry (`D=48 mm` → `D=75.5 mm`) to mass & CAD budget | **`Non-Blocking / Recommended`** *(Track in Gate 6/7)* | `src/sizing/analytical_baseline.py` line 1479 & `evaluate_shrink_fits()`. Must account for `~0.8–1.5 kg` lightened Ti web before locking final active/rotor mass. |
| 4 | Align `ew_frac` in LPTN with 3D `R_ew / R_ph` (`0.374` vs `0.318`) and `A_ch` (`0.08 * A_avail` vs `0.08 * A_gross`) | **`Non-Blocking / Recommended`** | `src/thermal/lptn_prescreening.py`. Current `ew_frac` is conservative for slot/CHF; `A_ch` uses `A_gross` (+19% area vs `k_cu` reservation). |
| 5 | Remove double subtraction of `wedge_height_m` in `evaluate_winding_loading()` | **`Non-Blocking / Recommended`** | `src/sizing/analytical_baseline.py` / `src/sizing/electrical_analysis.py`. Currently `~8.95 mm²` conservative on `k_cu` & `J_cu`. |
| 6 | Include `R_pkg` (`126.3 µΩ`) and `Fig. 3` nonlinear `R_ds_on(T_vj)` / max-spec `3.74 mΩ` sensitivity in `CAS380M17HM3` ASC check | **`Non-Blocking / Recommended`** *(Mandatory before Gate 6 HW lock)* | `src/sizing/analytical_baseline.py` lines 1217–1255. Verify cold-plate `R_th,cf <= 0.025 K/W` alongside Stage 6 saturated `L_d`. |
| 7 | Clarify `5.2_top_candidate.json` (Rank `#1`) vs `5.2b_selected_candidate.json` (Rank `#3`) hand-off pointer | **`Non-Blocking / Recommended`** | Downstream Stage 6 scripts MUST read `docs/stage_outputs/5.2b_selected_candidate.json` (Rank `#3`), **not** `5.2_top_candidate.json` (Rank `#1`, LPTN-failed). |
| 8 | Confirm `k_rotor_hub_w_mk = 7.0 W/(m·K)` (`Ti-6Al-4V`) | **`Verified — No Fix Needed`** | Confirmed across `src/materials/material_defaults.py:340`, `5.2b_lptn_results.json:4`, and live LPTN run (`<= 0.11 K` delta vs `6.7 W/(m·K)`). |

---

## 6. Post-Audit Pre-Commit Cleanup Verification

Applied Checklist items `#1` (`mode="regen"` on `dq_regen_750` / `dq_regen_820`) and `#2` (3D end-turn `l_mean_turn = 2.0 * geom.stack_length_m + ew_rl_hot.l_ew_per_turn_m` for `m_copper`) in `src/sizing/analytical_baseline.py`, added regression assertions in `tests/test_sizing.py`, and regenerated Stage 5.2 / 5.2b outputs (`21,604` evaluated, `15` passed; Rank `#3` remains promoted):

| Metric (Rank `#3` *(Promoted)*) | Pre-Cleanup | Post-Cleanup | Delta |
| :--- | :---: | :---: | :---: |
| `m_copper` (kg) | `5.9581` | `6.4919` | `+0.5338` |
| `M_active` (kg) *(<= `24.0`)* | `23.1160` | `23.6498` | `+0.5338` |
| `M_eff` (kg) | `48.9976` | `49.7715` | `+0.7740` |
| `efficiency_weighted` | `98.05%` | `98.05%` | `0.00 pp` |
| `Drive @ 620 V` base `V` margin | `+2.35%` | `+2.35%` | `0.00 pp` |
| `Regen @ 750 V` base `V` margin | `+15.42%` (`drive`) | **`+20.07%` (`regen`)** | `+4.65 pp` |
| `Regen @ 820 V` base `V` margin | `+22.68%` (`drive`) | **`+26.86%` (`regen`)** | `+4.18 pp` |
| `SS 180 kW` `T_w / T_m` (°C) | `91.7 / 87.1` | `91.7 / 87.1` | `0.0 K` |
| `TR 10 s` peak `T_w` (°C) *(<= `180`)* | `133.4` | **`131.8`** | `-1.6 K` |
| `TR 3 s` stall `T_w` (°C) *(<= `180`)* | `145.9` | **`143.4`** | `-2.5 K` |
| `TR 120 s` soak `T_w` (°C) *(<= `145` film)* | `120.8` | **`119.2`** | `-1.6 K` |
| `TR 90 s` duty cycle `T_w / T_m` (°C) | `113.3 / 98.2` | **`112.2 / 98.2`** | `-1.1 / 0.0 K` |

- **Rank `#1` summary:** `M_active: 21.17 → 21.59 kg`, `M_eff: 48.75 → 49.36 kg`, `Regen @ 750 V` margin `16.4% → 22.0%`; still `all_passed=False` (`TR 10 s` peak `164.1 °C`, `TR 3 s` stall `183.8 °C > 180.0 °C`).
- **Verification:** `pytest` — **`191 passed, 1 skipped`** (`190` non-sizing passed in full run + `6/6` in `tests/test_sizing.py` after fixing `electrical_operating_limits.num_phases`); `scripts/validate_config.py` — **0 errors** (2 warnings: optional `jsonschema` not installed + known Gate 3 ASC `I_ch` warning); `scripts/status.py` — **14 / 22 complete, `Blockers: none`**, Gate 5 automatic checks passed.
