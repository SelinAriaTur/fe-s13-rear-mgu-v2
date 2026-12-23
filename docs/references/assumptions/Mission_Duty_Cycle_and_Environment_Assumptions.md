# Mission Duty Cycle, Mass Penalty & Environmental Assumptions (`FE_S13_Rear_MGU_v2`)

**Provenance Tag:** `[Engineering Assumption — Gate 1]`  
**Scope:** Substitutes for confidential FIA Excel reference duty cycles (*Gen4 ITT Art. 7.1.1*), FIA Supplier *RESS Usage Restrictions* (cited in `FIA_FE-Sporting-Regulations_2026-2027.pdf`, Art. 22.3, p. 28), and proprietary chassis sidepod cooling boundary maps.  
**Date:** 2026-12-23  
**Review Status:** Draft baseline for human review and sign-off at **Decision Gate 1**.

---

## Section 1 — Power Targets & Drive/Regen Asymmetry

FIA Technical Regulations police both discharge and regeneration caps at the **RESS DC terminals** (`FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`, Art. 7.4–7.5, pp. 21–22; Art. 8.8.3, p. 25). At a representative combined MGU × SiC MCU efficiency of $\eta_{\text{comb}} \approx 0.97 \times 0.985 \approx 0.955$, mechanical shaft power is asymmetric between drive and regen:

| Schema Field / Parameter | Raw SI Value | Practical Equivalent / Range | Provenance / Notes |
| :--- | :--- | :--- | :--- |
| `peak_active_power_w` | `350,000.0 W` | `350 kW` RESS DC (`~334.4 kW` shaft out) | `[FIA REG]` Tech Regs Art. 7.5 (pp. 21–22) — Attack Mode, Qualifying, Standing Start, FP final 15 min |
| `peak_regen_power_w` | `350,000.0 W` | `350 kW` RESS DC (`~366.3 kW` shaft in) | `[FIA REG]` Tech Regs Art. 7.5 (p. 22) — **governing electromagnetic torque/current sizing corner** |
| `continuous_active_power_w` | `180,000.0 W` | `180 kW` *(range: `160–200 kW`)* | `[Engineering Assumption — Gate 1]` — thermal continuous equivalent for 45-min high-regen race + 10-min Qualifying |
| `peak_pulse_duration_s` | `10.0 s` | `10 s` *(drive: `10–15 s`; regen: `3–5 s`)* | `[Engineering Assumption — Gate 1]` — representative full-power straight / Qualifying burst |

---

## Section 2 — 6-Point Weighted Mission Duty Cycle (Rear MGU Shaft)

Weights sum to exactly **`1.00`** (`0.60` drive / `0.40` regen), anchored to a 45-minute (`2,700 s`) rear-biased E-Prix race profile inside the `51.25 kWh` net traction energy cap (Tech Regs Art. 7.5, p. 22).

| Point ID | Speed (`rad/s`) | Speed (`rpm`) | Torque (`N·m`) | Shaft Power (`W` / `kW`) | Weight | Mode |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `OP1_LAUNCH_EXIT` | `837.8` | `8,000` | `+415.0` | `+347,670 W` (`+347.7 kW`) | `0.08` | `drive` |
| `OP2_RACE_ACCEL` | `1,361.4` | `13,000` | `+190.0` | `+258,658 W` (`+258.7 kW`) | `0.20` | `drive` |
| `OP3_CRUISE_EM` | `1,727.9` | `16,500` | `+65.0` | `+112,312 W` (`+112.3 kW`) | `0.27` | `drive` |
| `OP4_TOP_SPEED_FW` | `2,199.1` | `21,000` | `+135.0` | `+296,881 W` (`+296.9 kW`) | `0.05` | `drive` |
| `OP5_PEAK_REGEN` | `1,518.4` | `14,500` | `-230.0` | `-349,240 W` (`-349.2 kW`) | `0.14` | `regen` |
| `OP6_LIFT_REGEN` | `994.8` | `9,500` | `-80.0` | `-79,587 W` (`-79.6 kW`) | `0.26` | `regen` |
| **Totals / Check** | — | — | — | **Net avg: `+55.1 kW` (`RMS: 222.7 kW`)** | **`1.00`** | `0.60 / 0.40` |

**45-Minute (`0.75 h`) Energy Reconciliation:**
- Weighted mean drive power: **`124.71 kW`** $\rightarrow$ **`93.54 kWh`** rear discharge.
- Weighted mean regen power: **`69.59 kW`** $\rightarrow$ **`52.19 kWh`** rear regen.
- Net rear-axle energy: **`41.35 kWh`** (leaves `9.90 kWh` inside the `51.25 kWh` base race cap, or `13.40 kWh` with `3.50 kWh` Pit Boost, for front AWD, Attack Mode, and DC-DC auxiliary allowance).
- Weighted RMS shaft power: **`222.7 kW`** (active-lap-adjusted including braking/coasting/FCY $\rightarrow$ `~180–195 kW` continuous thermal equivalent).

---

## Section 3 — Vehicle-Level Mass-Loss Penalty

| Schema Field | Raw SI Value | Practical Equivalent / Range | Basis |
| :--- | :--- | :--- | :--- |
| `mass_equivalence_kg_per_kw_loss` | `4.0 × 10^-3 kg/W` *(schema: `4.0`)* | `4.0 kg/kW` *(recommended: `3.0–6.0`; sensitivity: `1.5–10.0 kg/kW`)* | Energy-limited (`51.25 kWh` cap) & minimum-weight-regulated (`1,048 kg` floor) championship: `1 kW` weighted loss costs `0.75 kWh/race` (`1.46%` of race energy, `~0.25–0.45 s/lap`) plus `~0.4–0.6 kg/kW` cooling hardware mass |

---

## Section 4 — Environmental, Altitude & Cooling Medium Restrictions

| Schema Field / Constraint | Raw SI Value | Practical Equivalent / Range | Provenance / Notes |
| :--- | :--- | :--- | :--- |
| `t_ambient_min_c` | `253.15 K` *(schema: `-20.0`)* | `-20.0 °C` cold soak *(cold track start: `0–5 °C`)* | Aligns with mandatory App. J Art. 266-C.4.1k (p. 14) & C.14i (p. 20) `-20 °C` cable/connector air-freight spec; governs cold sleeve preload, adhesive, UCG & cold SC |
| `t_ambient_max_c` *(optional)* | `318.15 K` *(track)* / `353.15 K` *(bay)* | `45.0 °C` track / `80.0 °C` rear bay *(`75–85 °C`)* | ITT Art. 6i `5–45 °C` track ambient; enclosed rear casing around MGU/MCU/GBX runs warmer |
| `operating_altitude_m` | `2,400.0 m` | `2,400 m` (`76,000 Pa` / `760 mbar`) | Covers Mexico City E-Prix (`2,240–2,285 m`); ~22% Paschen PDIV derating & ~24% lower radiator air mass flow |
| **Phase-Change Cooling Ban** | Forbidden | `<= 0.200 kg` (`200 g`) in electronic boxes only | `[FIA REG]` Tech Regs Art. 6.5.1 (p. 20) |
| **PFAS / Fluorinated Dielectric Fluid Ban** | Forbidden | No 3M Novec / Fluorinert / PFPE / HFE | `[Engineering Assumption — Gate 1]` — post-Dec 2025 3M exit & EU REACH / ECHA universal PFAS restriction; favors PFAS-free synthetic ester or PAO |
| **Sidepod Heat-Exchanger Coolant Inlet Boundary** | `333.15–338.15 K` | `60.0–65.0 °C` at `45 °C / 2,400 m` | `[Engineering Assumption — Gate 1]` — sidepod ducted air when moving; external air blowers / conditioners permitted when stationary per Tech Regs Art. 1.73 (p. 9) & Art. 6.1 (p. 20) |

> **OPEN — Parked for Stage 2 / Gate 2 (Appendix A):** Specific `cooling_method` (`direct_in_slot_oil` vs. end-winding spray vs. OD spiral jacket), `coolant_type` / supplier fluid SKU, flow rate, conductor type, and insulation thermal class remain intentionally unlocked pending Stage 2 trade-offs.
