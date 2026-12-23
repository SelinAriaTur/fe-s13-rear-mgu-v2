# FIA Formula E Gen4 (Season 13 / 2026–27) — High-Level RESS & Rear MCU Interface Specification

**Provenance Tag:** `[Engineering Assumption — Gate 1]`  
*(Rows tagged `[FIA REG]` cite the active ingested FIA PDFs in `docs/references/regulations/`. All `[ITT / PUBLIC]` and `[SIZED EST]` parameters, plus Section 9 Rear MCU / Inverter–MGU interface bounds, are `[Engineering Assumption — Gate 1]` baselines pending principal-engineer review and official Podium Advanced Technologies Manufacturer Data Package release.)*

**Document Type:** Stage 1 / Pre-Gate 1 High-Level System Specification (Baseline for Rear Traction MGU / MCU Integration)  
**Target Platform:** FIA Formula E World Championship — Gen4 Single-Seater (Seasons 13–16, starting 2026–27)  
**Designated Single Supplier:** Podium Advanced Technologies (sole Gen4 RESS supplier, appointed Dec 2023; strategic cell collaboration with Molicel announced Jun 2024)  
**Date:** 2026-12-23 *(promoted from inbox draft dated 2026-12-22)*

---

## 1. Document Scope, Sources & Data-Provenance Tags

Because exact Gen4 cell SKU, series/parallel topology, and OCV/DCIR tables reside in Podium Advanced Technologies' confidential **Manufacturer Data Package** (*ITT Art. 19 / Appendix VII*), every quantitative requirement in this specification is explicitly tagged by provenance:

- **`[FIA REG]`** — Hard regulatory requirement verified directly against the official local FIA Season 13 documents in `docs/references/regulations/`:
  - *2026–27 FIA Formula E Technical Regulations, V22 Clean* (`WMSC 12.12.2026`, `FIA_FE-Technical-Regulations_2026-2027-S13-V22.pdf`)
  - *2026–27 FIA Formula E Sporting Regulations, Clean* (`WMSC 30.09.2026`, `FIA_FE-Sporting-Regulations_2026-2027.pdf`)
  - *2027 FIA Appendix J — Article 253 & Article 266-C (Electric Safety)* (`WMSC 19.10.2026 / 10.12.2026`, `FIA_Appendix-J-Art-253-Safety-Equipment_2027.pdf`, `FIA_Appendix-J-Art-266-Energy-Regulations_2027.pdf`)
  - *UN Manual of Tests and Criteria — Sec. 38.3* (`Rev. 8 + Amend. 1`, `UNECE_Manual-of-Tests-and-Criteria-UN-38.3_Rev-8-2023.pdf`, `UNECE_Manual-of-Tests-and-Criteria-UN-38.3_Rev-8-Amend-1-2025.pdf`)
- **`[ITT / PUBLIC]`** — `[Engineering Assumption — Gate 1]` derived from published FIA Gen4 Battery ITT parameters, Podium AT / Molicel disclosures, and sibling Stage 1 assumption specs (`Rear_MGU_Packaging_and_Mechanics_Assumptions.md`, `Mission_Duty_Cycle_and_Environment_Assumptions.md`).
- **`[SIZED EST]`** — `[Engineering Assumption — Gate 1]` derived from first-principles electrical, thermal, and mass sizing anchored to the FIA voltage/power/energy envelope and official Molicel 21700 high-power cell datasheets (`INR-21700-P50B` / `P60C`).

> **Key Reconciliation Notes (V22 Clean vs. Earlier Drafts & Press Figures):**
> 1. **Usable Energy (`51.25 kWh` vs. `55 kWh`):** Tech Regs Art. 7.5 fixes **51.25 kWh** as the maximum *net traction energy* used during a race (plus **1.20 kWh** DC-DC allowance and up to **3.50 kWh** added net energy via Pit Boost). Public Gen4 briefings quote **~55 kWh usable** to encompass the total available race + auxiliary + formation/in-lap terminal window. Accounting for internal $I^2R$ heat losses (~8.5–16 kWh over 45 min) and end-of-season fade across a single-pack season, **gross installed chemical energy must be ~65–74 kWh**.
> 2. **Vehicle Minimum Mass (`1,048 kg` vs. `1,046 kg`):** Official V22 Clean Tech Regs Art. 5.1 specifies **1,048 kg** minimum car mass (including 82 kg driver + seat + gear), superseding the earlier 1,046 kg draft figure.
> 3. **Appendix J Electric Safety Relocation:** In 2027 Appendix J, Art. 253-18 redirects all electric vehicle safety clauses to **Appendix J Article 266-C** (clauses `C.1`–`C.23` map 1-to-1 to legacy `253-18.1`–`18.23`).

---

## 2. Executive System Specification Summary

| Parameter | Value / Design Bound | Provenance | Basis / Reference |
|---|---|---|---|
| **Sole Supplier / Cell Partner** | Podium Advanced Technologies / Molicel (E-One Moli Energy) | `[ITT / PUBLIC]` | Appointed Dec 2023; Molicel partnership Jun 2024 |
| **Cell Format & Chemistry** | Cylindrical **21700**; High-Ni **NCM/NMC** cathode + **Graphite/SiO$_x$** anode (not NCA) | `[ITT / PUBLIC]` | Molicel motorsport family (`P50B` / `P60C` class); 3.6 V nom, 2.5–4.2 V window |
| **Recommended Reference Topology** | **228s14p** (`3,192 cells`, `P60C`-class) *(trade bounds: `228s16p P50B` to `228s15p P60C`)* | `[SIZED EST]` | Satisfies $\le 1000\text{ V}$ ceiling, 620 V low-SOC sag, 51.25 kWh race net + $I^2R$, and ~340 kg mass |
| **Gross Installed Energy (BoL)** | **68.95 kWh** *(range: 65.7–73.9 kWh across candidates)* | `[SIZED EST]` | Covers 51.25 kWh net + 1.2 kWh DC-DC + 8.5–13 kWh $I^2R$ + EoL fade |
| **Usable Race Net Energy Cap** | **51.25 kWh** max traction net (+ **1.20 kWh** DC-DC allowance) | `[FIA REG]` | Tech Regs Art. 7.5 (exact race value set per Event Note) |
| **Pit Boost Fast-Charge Added Energy** | **3.50 kWh** max added net energy during race *(~600 kW / ~30 s window)* | `[FIA REG]` / `[ITT / PUBLIC]` | Tech Regs Art. 7.5; Sporting Regs Art. 27.5–27.7 |
| **Peak Discharge Power (Total)** | **600 kW** (max **350 kW** rear PWT + max **250 kW** front PWT) | `[FIA REG]` | Tech Regs Art. 7.5; Qualifying, Attack Mode, FP final 15 min |
| **Standard Race Discharge Power** | **450 kW** max (Attack Mode = Race Mode + 150 kW, up to 600 kW) | `[FIA REG]` | Sporting Regs Art. 27.3b, 27.3d |
| **Peak Regen Power (Total)** | **700 kW** (max **350 kW** rear PWT + max **350 kW** front PWT) | `[FIA REG]` | Tech Regs Art. 7.5; Sporting Regs Art. 27.3c |
| **DC-DC Auxiliary Feed Power** | **3.0 kW** max subtracted (green flag) / **1.2 kW** (Red Flag / FCY / SC); max 2 units | `[FIA REG]` | Tech Regs Art. 7.5 (dedicated RESS HV connector only) |
| **Voltage Envelope (DC Bus)** | **1,000 V** hard max / **957.6 V** OCV max (`228s`) / **820.8 V** nom / **580–650 V** low-SOC loaded sag / **450 V** abs. floor | `[FIA REG]` / `[ITT / PUBLIC]` / `[SIZED EST]` | Tech Regs Art. 7.6; ITT Art. 6a/b; App. J Art. 266-C.12 |
| **Pack DCIR (45–50 °C Warm)** | **~146 mΩ** BoL / **~175 mΩ** EoL *(~234 mΩ cold @ 25 °C BoL)* | `[SIZED EST]` | `228s14p P60C`-class ($R_{\text{cell,warm}} \approx 8.0\text{ m}\Omega$, +12% busbar/BDU) |
| **Peak Pack Current** | **~1,010 A** discharge (600 kW @ 15% SOC) / **~752 A** regen (700 kW @ 50% SOC) | `[SIZED EST]` | 600 kW @ 50% SOC = 864 A (695 V); 600 kW Pit Boost @ 50% SOC = 655 A (916 V) |
| **Race RMS Current & Heat Load** | **278–344 A RMS** $\rightarrow$ **11.3–17.3 kW** BoL (**14.1–21.3 kW** EoL) continuous heat rejection | `[SIZED EST]` | Spans 42% regen baseline to 53.5% high-regen street circuit (45-min race) |
| **Pack Mass Target** | **~340 kg** (~239 kg cells = 70.4% CTP mass ratio; ~101 kg structure/cooling/BDU/BMS) | `[ITT / PUBLIC]` / `[SIZED EST]` | Vehicle min mass **1,048 kg** incl. 82 kg driver (Art. 5.1); 44–46% front split (Art. 5.2) |
| **Pack Volume Estimate** | **~175–195 L** external envelope (~82 L bare cell volume @ ~45% volumetric CTP) | `[SIZED EST]` | Housed rearward of survival cell bulkhead `a-b-c-d` (Art. 7.1) |
| **External Capacitance Cap** | **$\le 1\text{ mF}$** per front PWT, per rear PWT, and per DC-DC function | `[FIA REG]` | Tech Regs Art. 7.1 |
| **Season Allocation & Durability** | **1 RESS per race car number per full season** (FIA-sealed; ~50–60 full EFCs/season) | `[FIA REG]` / `[SIZED EST]` | Sporting Regs Art. 18.2, 18.6; Tech Regs Art. 3.4 |
| **Environmental Envelope** | **5–45 °C** FIA op (RH $\le 98\%$), **0 °C** cold track, **-10 °C** soak; **$\ge 760\text{ mbar}$** (~2,400 m) | `[ITT / PUBLIC]` | ITT Art. 6i, 6k; Mexico City opener (2,240–2,285 m) |
| **Enclosure, Fire & Flooding** | **UL 94 V-0** fluid-tight compartment; zero propagation; **Stäubli N00916298 Male Dash 12** water flooding | `[FIA REG]` | Tech Regs Art. 7.1, 16.1 |
| **Ingress & Isolation Safety** | **$\ge$ IP55** equipment (**IP65** mated / **IP2X** unmated HV connectors); **$\ge 100\ \Omega/\text{V}$** DC / **$\ge 500\ \Omega/\text{V}$** AC; Bender IMD | `[FIA REG]` / `[ITT / PUBLIC]` | Tech Regs Art. 8.17–8.23, 16.4; App. J Art. 266-C.3, C.9–C.15; ITT Art. 11g |
| **Transport & Abuse Cert.** | **UN 38.3** (Rev. 8 + Amend. 1) RESS cert + **UN 3480** transport case; **LV 124** vibration/shock; FIA Safety Tests | `[FIA REG]` / `[ITT / PUBLIC]` | Tech Regs Art. 7.3, 18.1; ITT Art. 10i |

---

## 3. FIA Regulatory Envelope & Session Operating Modes

### 3.1 Session Power, Energy & Charging Rules (`[FIA REG]`)

| Session / Mode | Max Discharge Power | Max Regen Power | Energy / Charging Rules | Reference |
|---|---|---|---|---|
| **Shakedown** | 350 kW | 700 kW | Max 10 min, max 3 laps | Sporting Regs Art. 22.1b |
| **Free Practice (FP1/FP2, 45 min)** | 450 kW (first 30 min) / **600 kW** (final 15 min) | 700 kW | 600 kW subject to FIA Supplier *RESS Usage Restrictions* | Sporting Regs Art. 22.2–22.3 |
| **Qualifying Groups (10 min)** | **600 kW** (all laps) | 700 kW | Parc Fermé RESS temperature conditioning permitted; cars advancing to Duels get **5-min charge window** (5–10 min post-chequered flag) | Sporting Regs Art. 23.2, 23.5 |
| **Qualifying Duels (QF/SF/F)** | **600 kW** | 700 kW | Single-lap knockouts | Sporting Regs Art. 23.6 |
| **Race — Standard Race Mode** | **450 kW** max *(Event Bulletin may apply speed/power schedule)* | **700 kW** (350 F + 350 R) | **51.25 kWh** max net traction energy (per Event Note); zero power cut + blinking Rain/RTM lights on limit | Tech Regs Art. 7.5; Sporting Regs Art. 27.3b–c, 27.8 |
| **Race — Attack Mode & Standing Start** | Race Mode + 150 kW (**up to 600 kW**: 350 R + 250 F) | **700 kW** | Mandatory activations per Event Bulletin; authorised at standing starts/restarts | Tech Regs Art. 7.5; Sporting Regs Art. 27.3d, 27.4 |
| **Race — Mandatory Pit Boost** | 0 kW (vehicle stationary, traction inhibited) | Off-board DC fast charge (~600 kW) | **3.50 kWh** max added net energy (selectable energy/stop-time table per Bulletin); strictly inside published **Pit Boost SOC Window**; Class-0 HV gloves + 8856-2018 overgloves | Tech Regs Art. 7.5; Sporting Regs Art. 27.5–27.7 |
| **Promotional Events** | 350 kW | 700 kW | Max 40 kWh total discharge energy throughput | Sporting Regs Art. 10.6 |

### 3.2 Formula E-Specific Appendix J Carve-Outs (`[FIA REG]`)

Formula E Technical Regulations explicitly tailor generic FIA Appendix J electric safety clauses (2027 **Art. 266-C**, formerly **Art. 253-18**):

- **Art. 7.1 (RESS Design & Installation):** Appendix J `C.4.3`, `C.4.4`, `C.4.4.1`, and `C.4.1 a, b, c, f` are **not applicable** (superseded directly by Formula E Tech Regs Art. 7.1, 7.3, 7.5, 7.7, and FIA Safety Test Requirements). Sub-clauses **`C.4.1 d, e, g, h, i, j, k` DO apply** (FIA TL n°4 test centre approval, fluid-tight fire-resistant enclosure, $\ge 2$ independent isolation systems [$\ge 1$ manual + $\ge 1$ automatic], $\ge 2$ independent overcurrent devices, double isolation on all accessible conductive parts, ISO 7010 HV markings $\ge 12\text{ cm}$, cable insulation rated $-20\ ^\circ\text{C}$ to $+150\ ^\circ\text{C}$).
- **Art. 7.8 (BMS):** Appendix J `C.4.4.2` applies **except** `g)` (single FIA-homologated supplier replaces ASN pack verification).
- **Art. 8.1, 8.4, 8.7, 8.15, 8.26, 8.30:** Exempts national road-car clause (`C.1f`), DMS auto-creep (`C.16`), generic GCB/indicator clauses superseded by Formula E Art. 8.4/8.6/8.26–8.29, and off-board charger national clause (`C.20a`).

---

## 4. Cell Chemistry & Analytical Pack Sizing

### 4.1 Molicel 21700 High-Power Cell Benchmark (`[ITT / PUBLIC]`)

Podium Advanced Technologies' prior carbon-structural motorsport pack (`192s6p` = `1,152 × 21700` cells, 18.66 kWh gross, 110 kg pack = **73.3%** cell-to-pack mass ratio) and its June 2024 partnership with Molicel point to Molicel's high-nickel **NCM + Graphite/SiO$_x$** cylindrical 21700 power cells (nominal **3.6 V**, operating window **2.5–4.2 V** — *not* NCA):

| Cell Metric | Molicel INR-21700-P45B | Molicel INR-21700-P50B | Molicel INR-21700-P60C *(ex-P60B)* |
|---|---|---|---|
| **Form Factor** | 21700 ($\varnothing 21.55 \times 70.15\text{ mm}$) | 21700 ($\varnothing 21.55 \times 70.15\text{ mm}$) | 21700 ($\varnothing 21.55 \times 70.21\text{ mm}$) |
| **Chemistry** | High-Ni NCM / Graphite-SiO$_x$ | High-Ni NCM / Graphite-SiO$_x$ | High-Ni NCM / Enhanced SiO$_x$-Graphite |
| **Capacity (Typ / Min)** | 4.50 / 4.30 Ah | 5.00 / 4.85 Ah | **6.00 / 5.85 Ah** |
| **Nominal Energy / Gravimetric** | 16.2 Wh (231 Wh/kg) | 18.0 Wh (254 Wh/kg) | **21.6 Wh (288 Wh/kg)** |
| **Mass (Max)** | 70 g | 71 g | **75 g** |
| **ACIR (1 kHz, 30% SOC) / DCIR (25 °C, 50% SOC)** | 7.0 / 15.0 mΩ | 6.5 / 12.8 mΩ | **6.5 / 12.8 mΩ** *(~7–8 mΩ warm @ 45–50 °C)* |
| **Max Cont. Discharge (80 °C cut-off)** | 45 A (10 C) | 60 A (12 C) | **100 A (16.7 C)** |
| **Max Cont. Charge** | 13.5 A (3 C) | 25 A (5 C) | **30 A (5 C)** *(higher for 3–5 s braking pulses)* |
| **Temp Range (Dis / Chg)** | -40..60 °C / -20..60 °C | -40..60 °C / -20..60 °C | -40..60 °C / -20..60 °C (360 cyc @ -10 °C) |
| **Gen4 Feasibility** | **Infeasible** (excess mass & voltage collapse at 600 kW) | **Borderline** (tight EoL energy margin at 340 kg cap) | **Best Fit** (meets energy, 600/700 kW power & 340 kg mass) |

### 4.2 Analytical Pack Topology Trade Space (`[SIZED EST]`)

Sizing assumptions: warm race operating cell temperature **45–50 °C** ($R_{\text{cell,warm}} \approx 8.0\text{ m}\Omega$ for `P60C`, $8.5\text{ m}\Omega$ for `P50B`), **+12%** interconnect/busbar/fuse/contactor overhead ($R_{\text{pack,BoL}}$), **+20%** end-of-season impedance growth ($R_{\text{pack,EoL}}$), and **8%** single-season capacity fade (EoL @ 92% SOH). Series count **228s** ($12 \times 19\text{s}$ or $6 \times 38\text{s}$ modular bricks) provides **42.4 V** of hard headroom below the strict 1,000 V FIA cap while keeping low-SOC full-power sag in the 580–650 V MGU sizing band.

| Candidate Topology | Cells ($N_{\text{tot}}$) | Gross Energy BoL / EoL (92%) | Cell Mass (% of 340 kg) | $V_{\text{max}}$ / $V_{\text{nom}}$ (OCV) | $R_{\text{pack}}$ Warm BoL / EoL | 600 kW Dis @ 50% SOC | 600 kW Dis @ 15% SOC (BoL / EoL) | 700 kW Reg @ 50% SOC | Full 700 kW Regen OCV Ceiling | Assessment |
|---|---|---|---|---|---|---|---|---|---|---|
| **P50B `228s16p`** | 3,648 | 65.7 / 60.4 kWh | 259.0 kg (76.2%) | 957.6 / 820.8 V | 135.7 / 162.8 mΩ | 705 V, 851 A (53 A/c) | 607 / 569 V | 924 V, 758 A (47 A/c) | $\le 905\text{ V}$ (3.97 V/c) | Tight structural mass budget (81 kg) & tight EoL energy |
| **P60C `228s14p` (Recommended Baseline)** | **3,192** | **68.95 / 63.4 kWh** | **239.4 kg (70.4%)** | **957.6 / 820.8 V** | **145.9 / 175.1 mΩ** | **695 V, 864 A (62 A/c)** | **593 / 550 V** | **931 V, 752 A (54 A/c)** | **$\le 898\text{ V}$ (3.94 V/c)** | **Optimal balance: 100.6 kg non-cell budget, meets energy & 620 V sag target** |
| **P60C `228s15p` (High-EoL Margin)** | 3,420 | 73.9 / 68.0 kWh | 256.5 kg (75.4%) | 957.6 / 820.8 V | 136.2 / 163.4 mΩ | 705 V, 851 A (57 A/c) | 606 / 569 V | 924 V, 758 A (51 A/c) | $\le 905\text{ V}$ (3.97 V/c) | Highest EoL margin on high-regen street circuits; tighter structural budget (83.5 kg) |
| **P60C `232s14p` (High-V Variant)** | 3,248 | 70.2 / 64.5 kWh | 243.6 kg (71.6%) | 974.4 / 835.2 V | 148.5 / 178.2 mΩ | 710 V, 845 A (60 A/c) | 607 / 565 V | 945 V, 741 A (53 A/c) | $\le 896\text{ V}$ (3.86 V/c) | Higher drive voltage but clips 700 kW regen earlier (~78% SOC) |

### 4.3 Operating Voltage & Current Envelope (Baseline `228s14p P60C`-Class)

| Operating State | SOC / OCV | Pack Power | Terminal Voltage (BoL / EoL) | Pack Current | Cell Current (C-Rate) | Key Constraint / MGU Impact |
|---|---|---|---|---|---|---|
| **Absolute Regulatory Ceiling** | 100% / 957.6 V | 0 kW | **$\le 1,000\text{ V}$** (hard cap) | 0 A | 0 A | Tech Regs Art. 7.6; 42.4 V static margin |
| **High-SOC Regen Taper** | 95% / 939 V | ~416 kW capped | **1,000 V** (BMS limit) | -416 A | -29.7 A (-5.0 C) | BMS derates regen above ~82–85% SOC to prevent 1,000 V trip |
| **Full Peak Regen** | 50% / 820.8 V | **-700 kW** | **931 V** / 951 V | -752 A | -53.7 A (-9.0 C pulse) | Brief 3–5 s braking pulse; $I^2R \approx 82.6\text{ kW}$ peak |
| **Pit Boost Fast Charge** | 50% / 820.8 V | **-600 kW** | **916 V** / 933 V | -655 A | -46.8 A (-7.8 C) | ~21–30 s burst (3.50 kWh net); $I^2R \approx 62.6\text{ kW}$, $\Delta T_{\text{adiab}} \approx 7.8\ ^\circ\text{C}$ |
| **Nominal Peak Discharge (Attack/Qualy)** | 50% / 820.8 V | **+600 kW** | **695 V** / 661 V | +864 A | +61.7 A (10.3 C) | $I^2R \approx 108.8\text{ kW}$ transient |
| **Low-SOC Full-Power Sag Sizing** | 15% / 741.0 V | **+600 kW** | **593 V** / 550 V | +1,011 A | +72.2 A (12.0 C) | Aligns with Rear MGU **580–650 V** sag floor (620 V nominal SVPWM sizing) |
| **End-of-Race Standard Mode** | 10% / 706.8 V | **+450 kW** | **595 V** / 568 V | +756 / 792 A | +54–57 A (9.0–9.5 C) | SiO$_x$ low-SOC knee; remains >115 V above hard floor |
| **Absolute Under-Voltage Cut-Off** | <5% / ~570 V | Derated | **450 V** (hard floor) | Derated | $\le 2.5\text{ V/cell}$ | ITT Art. 6b hard cut-off; BMS protects cells from <2.5 V over-discharge |

### 4.4 Pack Mass & Volumetric Budget (`[ITT / PUBLIC]` / `[SIZED EST]`)

| Subsystem | Allocated Mass (kg) | Mass Share (%) | Design Notes |
|---|---|---|---|
| **Active Cells (`3,192 × 75 g`)** | 239.4 | 70.4% | `228s14p` `P60C`-class (bare cell volume = 81.7 L) |
| **Structural Carbon/Composite Enclosure & Crash Mounts** | 38.0 | 11.2% | UL 94 V-0 fire-resistant, fluid-tight, FIA impact/static load rated |
| **Module Frames, Thermal Barriers & Flooding Manifold** | 22.0 | 6.5% | Cell-to-cell thermal propagation barriers (Art. 7.1) + Stäubli Dash-12 flood manifold (Art. 16.1) |
| **Internal Cooling Hardware & Dielectric/Coolant Fill** | 18.0 | 5.3% | Direct dielectric oil immersion or cold-plate manifolds + fluid inventory |
| **Busbars, Cell Interconnects & HV Harnessing** | 10.6 | 3.1% | Low-inductance laminated busbars, cell-level wire bonds/fuses |
| **BDU (Contactors, Precharge, Pyro/Fast Fuses, Shunts)** | 8.5 | 2.5% | Dual-pole `+Ue`/`-Ue` GCB contactors inside pack (App. J 266-C.17e) + FIA current shunts |
| **BMS Master, CMUs (Slave Boards), IMD Interface & LV Loom** | 3.5 | 1.0% | ~12–19 modular cell-monitoring slaves + master BMS |
| **Total RESS Pack Assembly** | **340.0 kg** | **100.0%** | **Est. external volume ~180–190 L** (~180–203 Wh/kg pack gravimetric gross; ~162 Wh/kg usable) |

---

## 5. Mission Energy Balance & Thermal Management Specification

### 5.1 Full-Car 45-Minute E-Prix Energy & Heat Balance (`[SIZED EST]`)

Because FIA Tech Regs Art. 7.4–7.5 measure the **51.25 kWh** race energy cap at the **RESS DC terminals**, internal pack $I^2R$ losses consume chemical capacity *on top of* the 51.25 kWh terminal budget and 1.20 kWh DC-DC allowance. Below are two bounding 45-minute (0.75 h) full-car AWD duty cycles for the `228s14p P60C` baseline:

| Duty-Cycle Metric | 42% Regen Baseline (FIA ">40%" Nominal) | 53.5% Regen Bounding Case (High-Regen Street Circuit) |
|---|---|---|
| **Net Traction Terminal Energy ($E_{\text{net}}$)** | **51.25 kWh** (68.3 kW net avg) | **51.25 kWh** (68.3 kW net avg) |
| **Discharge / Regen Terminal Energy** | 87.8 kWh dis / 36.6 kWh reg (41.7%) | 110.3 kWh dis / 59.0 kWh reg (53.5%) |
| **Total Electrical Throughput** | 124.4 kWh | 169.3 kWh |
| **Pack RMS Current ($I_{\text{rms}}$, BoL / EoL)** | **278 A** / 281 A (19.9 A/cell BoL) | **344 A** / 349 A (24.6 A/cell BoL) |
| **Continuous Heat Rejection ($Q_{\text{avg}}$, BoL / EoL)** | **11.3 kW** / **14.1 kW** *(9.7 / 12.0 kW @ 7 mΩ)* | **17.3 kW** / **21.3 kW** |
| **Internal $I^2R$ Energy Lost to Heat (45 min)** | **8.5 kWh** BoL / **10.6 kWh** EoL | **12.9 kWh** BoL / **16.0 kWh** EoL |
| **Total Chemical Energy Required ($51.25 + 1.2 + I^2R$)** | **60.9 kWh** BoL (88.3% gross) / **63.0 kWh** EoL (99.4% of 92% EoL) | **65.4 kWh** BoL (94.9% gross) / **68.4 kWh** EoL *(requires Pit Boost or `15p`)* |

> **Design Takeaway:** On high-regen street circuits, internal $I^2R$ dissipation reaches **17–21 kW continuous**, and chemical energy demand approaches ~65–68 kWh — confirming why cell-level warm DCIR ($\le 7\text{–}8\text{ m}\Omega$), pre-race thermal conditioning, and **$\ge 68\text{–}74\text{ kWh}$ gross capacity** (or Pit Boost 3.50 kWh top-up) are essential for single-battery full-season durability (~50–60 full EFCs across ~17 race weekends including FP/Qualy).

### 5.2 Thermal Management Architecture & Environmental Limits

- **Common FIA Cooling Loop (`[FIA REG]`):** Per Tech Regs Art. 3.1.1, the **RESS and FPK (Front Powertrain Kit) cooling system** — including radiator, pump, pipes, duct, and DC charging socket — is supplied as part of the FIA single-supplier package (taping permitted only between RESS Radiator and FE RESS Radiator Duct per Sporting Regs Art. 17.11b).
- **Internal Heat-Transfer Architecture (`[ITT / PUBLIC]` / `[SIZED EST]`):**
  - Target cell core temperature window: **35–55 °C** optimal race window (lowers DCIR ~30–35% vs. 25 °C); BMS derating onset **~60–65 °C**; hard thermal cut-off **$\le 70\ ^\circ\text{C}$ charge / $\le 80\ ^\circ\text{C}$ discharge** (per Molicel datasheet & Art. 7.8).
  - Recommended internal heat removal: **direct dielectric fluid immersion cooling** using a **PFAS-free synthetic ester or PAO dielectric fluid** (post-2025 3M Novec phase-out and EU REACH/ECHA Dec 2026 PFAS RAC/SEAC opinions) or high-conductance dual-surface liquid cold plates, sized for **$\ge 18\text{–}22\text{ kW}$ continuous rejection** at **45 °C ambient / 760 mbar (Mexico City)** where air-side radiator mass flow drops **~24%**.
  - **Dielectric Fluid Isolation Requirement:** Bulk/end-of-season contaminated fluid must maintain **$>10\text{ M}\Omega$** isolation resistance across HV busbars so the Bender IMD never false-trips.
  - **Phase-Change Material (PCM) Note:** Tech Regs Art. 6.5.1 bans PCM strictly inside the *Manufacturer Perimeter* (except $\le 200\text{ g}$ in electronic boxes); the RESS is inside the *FIA Single-Supplier Perimeter*, though active liquid/dielectric cooling remains primary for sustained 45-min race loads + 600 kW Pit Boost.
- **Pre-Conditioning & Dry Ice Rules (`[FIA REG]`):** External RESS temperature conditioning systems are explicitly permitted in Parc Fermé during Qualifying and on the grid (Sporting Regs Art. 23.2, 26.4). Dry ice is allowed only when stationary and strictly inside a basket container (Art. 17.11a).
- **Ambient & Storage Envelope (`[ITT / PUBLIC]`):** FIA operational range **5–45 °C**, RH $\le 98\%$ (ITT Art. 6i); **0 °C** cold track / morning FP2 cold-fluid viscosity check; **-10 °C** storage/air-freight cold soak; **760 mbar** (~2,400 m) minimum barometric pressure (ITT Art. 6k).

---

## 6. Electrical Architecture, HV Safety, BMS & Telemetry Interfaces

### 6.1 Power Bus, GCB, Capacitance & Auxiliary Interfaces (`[FIA REG]`)

| Requirement | Mandatory Specification | Reference |
|---|---|---|
| **Exclusive Energy Store** | RESS is the sole propulsion energy storage device (except MCU/converter capacitors and <60 V auxiliary battery) | Tech Regs Art. 7.1 |
| **External Capacitance Cap** | $\le 1\text{ mF}$ external to RESS per front PWT, per rear PWT, and per DC-DC function | Tech Regs Art. 7.1 |
| **Non-MGU Bus Resistance** | Equivalent resistance of all non-MGU devices on DC bus $\ge 255\ \Omega$ at all times (prohibits low-ohm braking choppers) | Tech Regs Art. 6.3.2 |
| **General Circuit Breaker (GCB)** | Isolates **both `+Ue` and `-Ue` poles inside the RESS pack**; disables motor torque; activates active discharge; isolates auxiliary battery. Must have $\ge 2$ independent isolation systems ($\ge 1$ manual + $\ge 1$ automatic). Control electronics stay alive **$\ge 15\text{ min}$** after GCB open. | Tech Regs Art. 8.4, 8.27; App. J Art. 266-C.4.1g, C.17 |
| **Emergency & Crash Cut-Off** | Automatic crash isolation of entire RESS validated by FMEA. Recessed upward-facing **Neutral/Marshal switch** on top of survival cell ($\le 150\text{ mm}$ from centerline & cockpit opening; red spark in white-edged blue triangle $\ge 12\text{ cm}$); isolates RESS in **$<30\text{ s}$** hard timeout (temporised delay permitted while moving); cannot be accidentally re-energised. DMS acts on GCB. | Tech Regs Art. 8.4, 8.6, 8.7; App. J Art. 266-C.18 |
| **Active Bus Discharge** | Power Bus capacitor voltage must fall **$<60\text{ V}$ within 2 s** after disconnection of all sources (disabled while vehicle is moving with active regen) | App. J Art. 266-C.12, C.14a, C.18 Table 2 |
| **Overcurrent Protection** | **$\ge 2$ independent overcurrent systems** inside RESS (e.g., pyro-fuse + ultra-fast/fast HV cartridge fuse) plus fuses in each power branch; never substitutes for GCB | Tech Regs Art. 8.25; App. J Art. 266-C.4.1h, C.19 |
| **Dedicated DC-DC Interface** | HV bus of DC-DC converter(s) (max 2 units) connects **exclusively to a dedicated RESS connector** (never to rear/front traction bus); up to 3.0 kW green / 1.2 kW FCY-SC subtracted; 1.2 kWh race energy budget | Tech Regs Art. 7.5 |
| **Off-Board / Pit Boost Charging** | Galvanically isolated charger; grid earth bonded to vehicle ground; polarized non-reversible DC connector with snatch-free breakaway; mandatory pre-charge ground-fault check; traction inhibited while plugged in; supervised continuously by BMS | Tech Regs Art. 8.30; App. J Art. 266-C.20 |

### 6.2 Isolation, Clearance/Creepage, Cabling & Connector Standards (`[FIA REG]` / `[ITT / PUBLIC]`)

- **Isolation Resistance (`App. J Art. 266-C.9, C.15`):** Minimum **$\ge 100\ \Omega/\text{V}$** for DC circuits (**$\ge 100\text{ k}\Omega$** at 1,000 V) and **$\ge 500\ \Omega/\text{V}$** for AC/combined circuits (**$\ge 500\text{ k}\Omega$** at 1,000 V; measured at $\ge 100\text{ V DC}$, validated in wet conditions).
- **Continuous Isolation Surveillance (`Tech Regs Art. 8.19; App. J Art. 266-C.10; ITT Art. 11g`):** On-board **Bender IMD** (e.g., `A-ISOMETER iso-F1` class) continuously monitors `R_iso` between Voltage Class B bus and electric chassis (both whole-car connected and RESS-disconnected states per ISO 6469-1) and transmits `R_iso` over CAN to the FIA datalogger (Art. 8.8.4).
- **Capacitive Coupling & Equipotential Bonding (`App. J Art. 266-C.6.1, C.7, C.8`):** Total DC capacitive energy to chassis **$<0.2\text{ J}$** at max working voltage; AC body current **$<5\text{ mA}$**; chassis touch voltage **$<60\text{ V DC}$ / $<30\text{ V AC rms}$**; bonding resistance between any two simultaneously touchable conductive parts **$\le 0.1\ \Omega$**.
- **Clearance & Creepage (`Tech Regs Art. 7.2; App. J Art. 266-C.4.2; IEC 60664-1`):**
  - Sealed/no-leakage compartments: design per **IEC 60664-1:2020+AMD1:2025** with **~1.08× altitude clearance factor** and **~22% Paschen PDIV derating** for **2,400 m / 760 mbar** operation.
  - Where electrolyte/dielectric leakage could occur: terminal-to-terminal creepage $d > 0.25\,U + 5\text{ mm}$ (**$>255\text{ mm}$** at 1,000 V), live-to-chassis creepage $d \ge 0.125\,U + 5\text{ mm}$ (**$\ge 130\text{ mm}$** at 1,000 V), minimum air clearance **$2.5\text{ mm}$**.
- **HV Cabling & Connectors (`Tech Regs Art. 8.13, 8.22–8.24; App. J Art. 266-C.13–C.15`):**
  - Orange outer jacket (Munsell 8.75R5.75/12.5); rated **$-20\ ^\circ\text{C}$ to $+150\ ^\circ\text{C}$**; built-in sense wire or coaxial conductive shield grounded to chassis for any cable >30 mA; routed above survival cell reference plane / rear casing X/Y plane and below 100 mm vertical offset of survival cell side contour.
  - HV Connectors: mechanically keyed, **HVIL** leading alarm contacts (<2 s discharge on de-mate), **IP65** mated / **IP2X** unmated minimum (Tech Regs Art. 8.23) and **IP67** mated / **IP66** contact-face-to-cable de-mated (App. J Art. 266-C.14b–c), dielectric withstand **1.5 kV @ 98% RH** and **5.0 kV @ 40% RH**, snatch-free breakaway outside survival cell.

### 6.3 BMS, FIA Datalogging & Visual Safety Indicators (`[FIA REG]`)

- **BMS Mandatory Functions (`Tech Regs Art. 7.8; App. J Art. 266-C.4.4.2 a–f`):** Permanently connected to cells except shipping/rest; enforces cell-manufacturer voltage, current, and temperature limits without exception; active thermal-runaway temperature control whenever car is powered; first-failure heat prevention; automatic power derating or contactor open on internal fault.
- **FIA Datalogger Hardwired & CAN Signals (`Tech Regs Art. 8.8.3, 8.8.4`):**
  - *Hardwired to FIA Logger:* DC voltage on each power bus; DC current on each power bus branch; DC current on RESS DC-DC connector output (internal to RESS HV line).
  - *CAN (per FIA `.dbc`):* RESS DC voltage and output current, insulation resistance (`R_iso`), and fault/status telemetry. All external telemetry outside FIA datalogger is prohibited (Art. 8.9).
- **Mandatory Safety Lights (`Tech Regs Art. 8.26, 8.27, 8.29`; $\ge 120^\circ$ viewing angle, $\ge 8\text{ lm}$):**
  - **RESS Status Light:** Recessed upward on top of survival cell ($\le 200\text{ mm}$ from centerline & cockpit opening), marked with "HIGH VOLTAGE" symbol, powered **$\ge 15\text{ min}$** post-GCB: **GREEN = SAFE**, **RED = DANGER (System Defective)**.
  - **Ready-to-Move (White, roll-hoop) & Rain Light (Red, rear) Priority Table:**
    1. *HV OFF (<60 V):* Both OFF.
    2. *RESS Charging (off-board charger connected, >60 V):* **50 ms ON / 2,000 ms OFF**.
    3. *Regen >15 kW, brake >5 bar, end-of-race energy cut, or sudden power loss (gear engaged):* **125 ms ON / 125 ms OFF** ($\ge 1\text{ s}$ min hold).
    4. *Car on lift (battery <5 kW, speed >0 kph):* **250 ms ON / 250 ms OFF**.
    5. *Car ready-to-move (>60 V + gear engaged):* **Always ON** (strictly forbidden to touch car or connect charger).
    6. *HV ON / Neutral (>60 V):* **1,000 ms ON / 1,000 ms OFF**.

---

## 7. Mechanical Packaging, Crashworthiness, Fire & Transport Compliance

- **Packaging Location & Survival Cell Protection (`Tech Regs Art. 1.55, 7.1, 8.14, 15.2, 15.3`):**
  - Located **rearward of the survival cell rear bulkhead** (line `a-b-c-d`, where `d` is foremost point), fully enclosed within the continuous closed survival cell.
  - Separated from the cockpit by a solid **UL 94 V-0** fire-resistant partitioning bulkhead eliminating fluid or gas ingress into the cockpit (Art. 7.1, 8.14).
  - Protected laterally and underneath by **FIA Side Panel Test Procedure 01/21** anti-intrusion laminates (`Main Integrated/Secondary` and `Forward Integrated/Secondary` panels, Art. 15.3.1–15.3.3); a laminate junction is permitted specifically for the **RESS access hatch** (Art. 15.3.3).
- **Single-Cell Thermal Runaway & Containment (`Tech Regs Art. 7.1`):** Upon any cell or module failure, the RESS must automatically disconnect from the power circuit and **prevent fire/thermal propagation from the ignited cell**. Compartment must be UL 94 V-0 fire-resistant, mechanically robust, and RESS fluid-tight.
- **External Battery Flooding System (`Tech Regs Art. 16.1`):** Mandatory external dry-break water injection port (**Stäubli N00916298 Male Dash 12** or equivalent) enabling rescue crews to flood and circulate water across all cells from outside the car, with bottom drain exit and pressure-rated housing.
- **Ingress, Vibration & Crash Tests (`Tech Regs Art. 16.4, 17.1, 18.1; ITT Art. 10i`):**
  - Electrical equipment minimum **IP55** per ISO 20653 / App. J Art. 266-C.3 (connectors IP65–IP67 mated).
  - Mechanical vibration & shock per **LV 124 (VW 80000)** (M-04 random/sine vibration & M-05 mechanical shock; public-domain reference alternatives `MIL-STD-810H` and `NASA GSFC-STD-7000B` archived in `docs/references/rejected/`).
  - Structural crash & static load validation at an FIA-recognized test centre (Technical List n°4) per **FIA Formula E Safety Test Requirements** (non-public; request via `fe_fiatechnical@fia.com`).
  - Materials (`Art. 17.1`): Internal RESS elements are **exempt** from permitted-material limits; external chassis/structural mounts must respect $E/\rho \le 40\text{ GPa}/(\text{g/cm}^3)$ and permitted material rules.
- **Transport Certification & Contingency (`Tech Regs Art. 7.3, 7.7`):**
  - Minimum **UN 38.3** certification (*UN Manual of Tests and Criteria Rev. 8 + Amend. 1*, T1–T8 altitude, thermal, vibration, shock, external short, impact/crush, overcharge, forced discharge — active copies in `docs/references/regulations/`).
  - Transportation casing certified to **UN 3480** for international air/sea/road freight across all Championship countries.
  - Supplier must submit full electrochemistry details, $U\text{–}W\text{–}T\text{–}\text{SOC}$ safe operating characteristic diagram, safety certificate, and fire/crash contingency plan to the FIA (Art. 7.7).

---

## 8. Rear Powertrain (MGU / MCU) Interface Dependencies & Pre-Gate 1 Open Items

This specification directly governs rear MGU/MCU design bounds in [Rear_MGU_Packaging_and_Mechanics_Assumptions.md](file://docs/references/assumptions/Rear_MGU_Packaging_and_Mechanics_Assumptions.md) and [Mission_Duty_Cycle_and_Environment_Assumptions.md](file://docs/references/assumptions/Mission_Duty_Cycle_and_Environment_Assumptions.md):

1. **SiC Inverter & MGU Corner-Speed Sizing:** Keep **620.0 V** nominal low-SOC full-power sag sizing (**580–650 V** band; `340.1 V` ph-peak at SVPWM $m_i = 0.95$) until exact Podium $V_{\min}(\text{SOC}, T, I)$ curves arrive. Verify `1,200 V` vs. `1,700 V` SiC MOSFET $V_{\text{DS}}$ voltage margin against **958–1,000 V** bus regen ceilings plus switching overshoot (decision parked for Gate 2).
2. **UCG / Load-Dump Protection under 1 mF Cap:** With rear external DC-link capacitance capped at **$\le 1\text{ mF}$** (Art. 7.1) and RESS OCV reaching **~958 V** at full charge, an uncontrolled regen load-dump at `26,400 rpm` will rapidly exceed the `1,000 V` ceiling unless Active Short Circuit (ASC) or low-back-EMF ($E_{\text{LL,peak}} < 1{,}000\text{ V}$) safe-state strategy is locked at Gate 2.
3. **Confidential Inputs Required from Podium AT Manufacturer Data Package (*ITT Art. 19 / Appendix VII*):**
   - Exact cell SKU, `Ns × Np` topology, and BoL/EoL OCV & DCIR lookup tables vs. SOC and temperature ($5\text{–}65\ ^\circ\text{C}$).
   - Maximum allowable DC-bus switching ripple current ($I_{\text{ripple,rms}}$ vs. frequency at 20+ kHz SiC PWM) and impedance profile across the `1 mF` cap interface.
   - Exact HV traction and DC-DC connector part numbers, HVIL pinout, and CAN `.dbc` signal definitions.
   - Official FIA Excel reference duty cycles (*ITT Art. 7.1.1*) and *RESS Usage Restrictions* document (600 kW thermal/SOC derating envelope).

---

## 9. Rear MCU / Inverter–MGU Electrical Interface Bounds (`[Engineering Assumption — Gate 1]`)

Locked conventions: amplitude-invariant Park peak currents ($\sqrt{i_{d,\text{pk}}^2 + i_{q,\text{pk}}^2} = \sqrt{2}\,I_{\text{phase,rms}}$) and SVPWM-normalized modulation index ($V_{\text{ll,pk}} = m_i V_{\text{dc}}$, $V_{\text{ph,pk}} = m_i V_{\text{dc}}/\sqrt{3}$, linear max `1.0`, six-step ceiling `1.1027`).

| Schema Field (v2.3) | Raw SI Value | Practical Equivalent / Range | Provenance | Basis / Notes |
| :--- | :--- | :--- | :--- | :--- |
| `v_dc_bus_max_v` | `1,000.0 V` | `1,000 V DC` hard ceiling | `[FIA REG]` | Tech Regs Art. 7.6 (p. 22); App. J 266-C.12 (p. 19); **MGU phase terminals exempt** |
| `v_dc_bus_nominal_v` | `820.0 V` | `820 V DC` *(range: `750–820 V`)* | `[Engineering Assumption — Gate 1]` | `228s × 3.6 V = 820.8 V` OCV @ 50% SOC |
| `v_dc_bus_min_v` | `620.0 V` | `620 V DC` *(sag band: `580–650 V`)* | `[Engineering Assumption — Gate 1]` | Loaded low-SOC (~15% SOC) sag floor under 600 kW total draw; BMS hard cut-off `450 V` |
| `inverter_modulation_index_max` | `0.95` | `V_ll_pk = 589.0 V`, `V_ph_pk = 340.1 V`, `V_ph_rms = 240.5 V` @ `620 V` | `[Engineering Assumption — Gate 1]` | Linear SVPWM max `1.0` (six-step `1.1027`); 5% margin for dead-time, SiC $R_{\text{DS,on}}$, cable drop |
| `f_switching_pwm_hz` | `20,000.0 Hz` | `20 kHz` *(trade band: `20–24 kHz`)* | `[Engineering Assumption — Gate 1]` | SiC PWM switching target; yields `f_sw/f_e,max = 18.2` (`p=3`) / `13.6` (`p=4`) at `22,000 rpm` |
| `min_pwm_to_fund_ratio` | `12.0` | `>= 12×` carrier-to-fundamental | `[Engineering Assumption — Gate 1]` | Current-loop stability and PWM ripple harmonic control ceiling |
| `i_phase_max_arms` | `340.0 A` *(6-ph)* | `340 A_rms` (`480.8 A_pk`) *(3-ph equiv.: `680.0 A_rms`)* | `[Engineering Assumption — Gate 1]` | Covers `~282 A_rms` req. at `366.3 kW` shaft regen, `620 V` DC bus, `PF = 0.90` |
| `i_phase_cont_arms` | `195.0 A` *(6-ph)* | `195 A_rms` (`275.8 A_pk`) *(3-ph equiv.: `390.0 A_rms`)* | `[Engineering Assumption — Gate 1]` | Aligns with `~180–200 kW` continuous race thermal loading |
| `pdiv_min_v_pk` | `2,900.0 V` | `2.9 kV_pk` *(range: `2,500–3,200 V_pk`)* | `[Engineering Assumption — Gate 1]` | Sized for `1,000 V` DC bus $\times$ `max_voltage_overshoot_factor = 1.6` + `2,400 m` Paschen derating (~22%) + thermal-aged IEC 60034-18-41 IVIC C/D margins *(pending licensed IEC full-text verification)* |
| `min_power_factor_rated` | `0.88` | `PF >= 0.88` at rated continuous point | `[Engineering Assumption — Gate 1]` | Keeps SiC inverter kVA rating & conduction losses balanced inside `<= 1 mF` DC-link cap |

> **OPEN — Parked for Stage 2 / Gate 2 (Appendix A):** `ucg_safe_state` (`active_short_circuit` vs. `active_open_circuit`), `num_phases` (asymmetric 6-phase vs. 3-phase), `winding_connection` (`star_isolated` vs. `star_grounded` vs. `delta`), SiC power-module voltage class (`1,700 V` vs. `1,200 V`), and optional `inverter_loss_model` parameters remain intentionally unlocked pending Stage 2 trade-off analysis.
