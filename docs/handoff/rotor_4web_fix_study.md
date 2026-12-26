# Stage A Study: 4-Web Rotor-to-Shaft Hub Fix Evaluation

**Project:** `FE_S13_Rear_MGU_v2` | **Stage:** A (Study Only — no config/deliverable/Gate 7 changes) | **Date:** `2026-12-26`

## Executive Summary & Go/No-Go Recommendation

> **Verdict — 4-Web Primary (`4 × 6.25 mm`, solid, `45 µm` fit): CONDITIONAL NO-GO as-is.**  
> Splitting the single central `25.0 mm` web into 4 equally spaced `6.25 mm` webs delivers a **16.5× increase in tilting stiffness** (`5.14 → 84.92 MN·m/rad`) and raises the lowest 1X critical speed from **`39,750` to `59,297 rpm` (`2.25× N_os` at 215 mm; `1.71×` at 265 mm)** with **zero active mass penalty** (`Δm = 0.000 kg`). However, **4 issues limit the monolithic 4-web 6.25 mm candidate** compared to a **2-end-web (`2 × 12.5 mm`) alternative**:
> 1. **Air-gap closure (`FAIL` on all configs):** Frozen `0.85 mm` net static clearance (`1.25 mm` gap − `0.40 mm` bore sleeve) exhibits **`63.2%` raw dynamic closure (`> 35%` limit)** on 4-web (vs `55.9%` baseline) because restraining the ends shifts peak sleeve OD growth up from `379.8 µm` to **`441.8 µm` (`+62 µm`)** — see Air-Gap Diagnostic below (post-OD-grind datum reduces operational growth substantially, **but raw model still exceeds 35%**).
> 2. **Peak hub axial bending stress (`2.5×` worse than 2-web):** Narrow `6.25 mm` interior webs induce sharp axial shell curvature (`503.6 MPa` at `hot_0`, `208.6 MPa` at `hot_overspeed`, Ti-6Al-4V `Sy = 880 MPa`), vs `203.3 MPa` (`hot_0`) / `84.2 MPa` (`hot_overspeed`) for `2 × 12.5 mm`.
> 3. **Short-seat shrink-fit & uneven load sharing:** Total-seat (`4 × 6.25 = 25 mm`) cold `T_sc,pk = 456.34 N·m` gives **`SF = 1.441 ≥ 1.25`**, **but** each individual `6.25 mm` web has `L/D = 0.130` (severe edge-bending/fretting geometry) and drops to **`SF = 1.153 < 1.25`** under a conservative `1.25×` uneven torque share at `45 µm` interference. Raising interference to **`55 µm`** restores **`SF = 1.409 ≥ 1.25`**.
> 4. **Manufacturing & thermal-lock assembly risk:** Machining 3 deep internal bays between 4 coaxial `6.25 mm` webs (`150 mm` bore reach) and shrink-fitting 4 thin rings (`73.8 g` each) over a `150 mm` shaft creates high galling/premature thermal-lock risk with dissimilar Ti-6Al-4V / 17-4PH alloys.

**Recommended Path Forward for Stage B:**  
Prefer **`2 end webs (2 × 12.5 mm, Δm = 0.000 kg)`** over `4 × 6.25 mm`: it yields **higher `K_θ` (`140.0` vs `84.9 MN·m/rad`)**, **slightly higher `N_cr,min` (`59,383` vs `59,297 rpm`)**, **`2.5×` lower hub axial bending stress (`203` vs `504 MPa`)**, **`2×` better seat `L/D` (`0.260` vs `0.130`)**, and dramatically simpler CNC access & stepped-seat (`48.0 / 48.2 mm`) or end-cap assembly. Pair with **`55 µm` radial interference** (raises `1.25×` uneven single-seat SF from `1.15 → 1.41`) and anti-fretting coating (or positive key/spline torque lock). Address the frozen `0.85 mm` net gap / REG-33 separately before Gate 7 closure.

### Top-Level Limit Check & Candidate Matrix

| Candidate | `m_web` (kg) | Active+Insul nom (kg) | `Δm` vs base (kg) | `K_θ` (MN·m/rad) | `N_cr,min` 215/265 mm (×`N_os`) | Hub `σ_bend` max (MPa) | Fit SF tot / 1.25× single | Raw Gap Clos. (%) | Min `p_hm` (MPa) | Overall Status |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `1web_25p0mm` | 0.2954 | 23.9361 | +0.0000 | 5.14 | 1.51× / 1.16× | 256.6 | 1.441 / 1.153 | 55.9% | 5.52 | FAIL (multi) |
| `4web_6p00mm` | 0.2836 | 23.9243 | -0.0118 | 81.69 | 2.24× / 1.71× | 496.1 | 1.383 / 1.106 | 63.2% | 5.63 | FAIL (multi) |
| `4web_6p25mm` | 0.2954 | 23.9361 | +0.0000 | 84.92 | 2.25× / 1.71× | 503.6 | 1.441 / 1.153 | 63.2% | 5.62 | FAIL (multi) |
| `4web_6p50mm` | 0.3072 | 23.9479 | +0.0118 | 88.13 | 2.25× / 1.71× | 503.6 | 1.499 / 1.199 | 63.2% | 5.62 | FAIL (multi) |
| `4web_6p25mm_lightened` | 0.2351 | 23.8758 | -0.0603 | 67.46 | 2.23× / 1.69× | 482.4 | 1.441 / 1.153 | 63.2% | 5.61 | FAIL (multi) |
| `2web_12p5mm` | 0.2954 | 23.9361 | +0.0000 | 140.01 | 2.25× / 1.72× | 203.3 | 1.441 / 1.153 | 63.1% | 5.53 | FAIL (multi) |
| `3web_8p33mm` | 0.2954 | 23.9361 | +0.0000 | 99.35 | 2.26× / 1.73× | 480.9 | 1.441 / 1.153 | 63.3% | 5.37 | FAIL (multi) |
| `4web_6p25mm_55um` | 0.2954 | 23.9361 | +0.0000 | 84.92 | 2.25× / 1.71× | 523.0 | 1.858 / 1.486 | 63.8% | 5.61 | FAIL (gap) |
| `2web_12p5mm_55um` | 0.2954 | 23.9361 | +0.0000 | 140.01 | 2.25× / 1.72× | 211.2 | 1.858 / 1.486 | 63.8% | 5.49 | FAIL (gap) |

### Direct Answers to Principal-Engineer Questions

1. **Does the 4-web design (`2` end + `2` inner, `~25 mm` total) pass all limits, and what limits it?**  
   **No** — it passes rotordynamics (`2.25×` at 215 mm; `1.71×` at 265 mm), sleeve containment (`SF = 1.615 ≥ 1.5`, positive pressure everywhere including inner bays `min p_hm = 5.62 MPa`), nominal active mass (`23.936 kg ≤ 24.0 kg`), and total-seat shrink-fit (`SF = 1.441 ≥ 1.25`, zero edge gapping). It **FAILS** raw dynamic air-gap closure (`63.2% > 35%` on the frozen `0.85 mm` net gap), **FAILS** active mass on RSS-max/worst-case (`24.42 / 24.98 kg > 24.0 kg`), **FAILS** single-web shrink-fit under `1.25×` uneven torque sharing (`SF = 1.153 < 1.25` at `45 µm`), flags **fretting risk** (dissimilar Ti/steel, `L/D = 0.130`), and incurs **`503.6 MPa` peak hub axial bending stress** at `hot_0`.
2. **What is the exact mass delta vs. the `24.0 kg` active mass cap?**  
   - Baseline `1 × 25.0 mm`: Active+Insul nom **`23.9361 kg`** (`+0.0639 kg` margin; RSS max `24.4195 kg`, WC max `24.9752 kg`).  
   - `4 × 6.25 mm` (solid): **`Δm = +0.0000 kg`** (`+0.0639 kg` nominal margin; zero net change).  
   - `4 × 6.00 mm` (solid): **`Δm = -0.0118 kg`** (but total-seat shrink-fit SF drops to `1.383`).  
   - `4 × 6.50 mm` (solid): **`Δm = +0.0118 kg`** (nominal margin narrows to `+0.0521 kg`).  
   - `4 × 6.25 mm` lightened (`lighten=0.2042`, 6×`r=5.38 mm` holes): **`Δm = -0.0603 kg`** (active+insul nom `23.8758 kg`, NOT recommended without 3D FEA because holes disrupt Lamé bore hoop continuity).  
   - Web thickness sensitivity: **`11.815 g/mm`** of total Ti-6Al-4V web thickness (`ρ = 4,430 kg/m³`).
3. **Is 4-web assembly on the shaft practically manufacturable, or do you recommend 2 end webs / 3 webs / stepped seats / anti-fretting features instead?**  
   **Recommend `2 end webs (2 × 12.5 mm)` + `55 µm` interference (or stepped `48.0 / 48.2 mm` seats) + anti-fretting coating (MoS₂/DLC/TiN or Cu-Ni-In) or positive key/spline backup.** Monolithic 4-web requires blind internal grooving to `r_ri = 37.75 mm` through a `150 mm` bore with only `41.7 mm` bay pitch, followed by sliding 4 coaxial `6.25 mm` (`73.8 g`) Ti webs over `150 mm` of cold steel — high risk of premature thermal-lock or Ti/steel galling before the inner webs reach final axial seats.
4. **Which assumptions govern the answer most?**  
   (i) **Sleeve OD growth datum** (`u_sleeve_out` raw from stress-free cure/interference vs. post-OD-grind operational delta — shifts gap closure by `~20–30%`), (ii) **Bearing span discrepancy** (`215 mm` in `5.2b`/3D CAD vs. `265 mm` in `config/design_requirements.json` — flips 1-web from PASS `1.51×` to FAIL `1.16×`), (iii) **Coefficient of friction `µ = 0.15`** and **edge concentration factor `k_edge = 1.5`**, (iv) **Torque-sharing maldistribution (`1.25×/N`)** across independent seats, and (v) **Assumed bearing stiffness (`250 MN/m`)** & modal damping (`ζ = 0.02`).

---

## Baseline Parity Check

- Active + Insulation nominal mass: Study **`23.9361 kg`** vs frozen `design_package_summary.json` **`23.9361 kg`** (`Δ = +0.00000 kg`).
- Axisymmetric shaft-hub shrink-fit (`L=25 mm, δ=45 µm`): uniform-`T` study (`-20/200 °C`, `α_sh=11.5e-6`, `ν_sh=0.28`, `ν_hub=0.30`) gives cold **`48.45 MPa`** / hot **`69.91 MPa`** / slip torque **`657.53 N·m`**; exact `6.3b` parity reproduction (`α_sh=11.3e-6`, `ν_sh=0.27`, `ν_hub=0.34`, `T_shaft,hot=180 °C` vs `T_hub,hot=200 °C`) gives cold **`47.99 MPa`** / hot **`60.21 MPa`** / slip torque **`651.37 N·m`** (vs `6.3b_fea_audit_results.json`: `47.99 / 60.21 MPa`, `651.37 N·m`). Note: a `20 °C` hotter hub relative to shaft drops hot contact pressure by `~9.7 MPa`.
- CFRP sleeve 4-corner (`build_cfrp_sleeve_kwargs`): hoop SF = **`1.6150`** (`≥ 1.50`), min sleeve contact = **`28.83 MPa`**, min hub–magnet = **`5.66 MPa`**, radial stress compressive = **`True`**.
- Lightening hole geometric ceiling (`compute_hub_web_max_lighten_fraction`): **`0.2042`** (6 holes × `r_max = 5.38 mm`, min wall `1.5 mm`).

---

## Analysis 1 — Hub-Web Elastic Stiffness

| Config | `K_r` (GN/m) | `K_θ` total (MN·m/rad) | `K_θ` vs 1-web | `K_θ` bend / shear (1 web, MN·m/rad) | `K_z` (MN/m) | `K_tor` (MN·m/rad) |
|---|---:|---:|---:|---:|---:|---:|
| `1web_25p0mm` | 28.727 | 5.141 | 1.0× | 71.48 / 5.54 | 11646.0 | 13.293 |
| `4web_6p00mm` | 27.578 | 81.691 | 15.9× | 0.99 / 1.33 | 4865.3 | 12.762 |
| `4web_6p25mm` | 28.727 | 84.919 | 16.5× | 1.12 / 1.38 | 5317.9 | 13.293 |
| `4web_6p50mm` | 29.876 | 88.130 | 17.1× | 1.26 / 1.44 | 5783.5 | 13.825 |
| `4web_6p25mm_lightened` | 22.862 | 67.458 | 13.1× | 0.79 / 1.10 | 3954.9 | 10.579 |
| `2web_12p5mm` | 28.727 | 140.007 | 27.2× | 8.94 / 2.77 | 9407.2 | 13.293 |
| `3web_8p33mm` | 28.727 | 99.352 | 19.3× | 2.65 / 1.85 | 7124.5 | 13.293 |
| `4web_asym_8p5_4p0mm` | 28.727 | 105.587 | 20.5× | *(sum outer+inner)* | 5855.4 | 13.293 |

Because the parallel-axis term `K_r1 · Σ z_w²` dominates over individual web plate bending (`K_θ1`), spreading webs to the hub ends increases `K_θ` by **16.5× (4-web)**, **19.3× (3-web)**, and **27.2× (2-web)**. Note that `2 × 12.5 mm` beats `4 × 6.25 mm` in `K_θ` because 100% of the web mass sits at the maximum lever arm `±68.75 mm`, whereas half of the 4-web material sits near `±24.0 mm`.

---

## Analysis 2 — Coupled Gyroscopic Rotordynamics & 3D Cross-Check

![Campbell Diagram and Bearing Stiffness Sensitivity](rotor_4web_campbell.png)

### Stepped-Shaft Coupled Results (`215 mm` CAD/5.2b span vs `265 mm` config span)

| Config | Span (mm) | Trans BW/FW (rpm) | Tilt BW/FW (rpm) | Min / `N_os` | `0.5× k_b` (`125 MN/m`) | `1.0× k_b` (`250 MN/m`) | `2.0× k_b` (`500 MN/m`) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `1web_25p0mm` | 215 | 39750 / 39882 | 55106 / 148867 | **1.51×** | 34813 (1.32×) | 39750 (1.51×) | 43112 (1.63×) |
| `1web_25p0mm` | 265 | 30702 / 30784 | 53310 / 138717 | **1.16×** | 28199 (1.07×) | 30702 (1.16×) | 32219 (1.22×) |
| `4web_6p25mm` | 215 | 59297 / 59338 | 90317 / 179067 | **2.25×** | 45605 (1.73×) | 59297 (2.25×) | 73233 (2.77×) |
| `4web_6p25mm` | 265 | 45107 / 45159 | 84421 / 161535 | **1.71×** | 38012 (1.44×) | 45107 (1.71×) | 50533 (1.91×) |
| `2web_12p5mm` | 215 | 59383 / 59423 | 90980 / 176649 | **2.25×** | 45648 (1.73×) | 59383 (2.25×) | 73373 (2.78×) |
| `2web_12p5mm` | 265 | 45415 / 45466 | 85833 / 160900 | **1.72×** | 38197 (1.45×) | 45415 (1.72×) | 50964 (1.93×) |
| `3web_8p33mm` | 215 | 59708 / 59744 | 90785 / 178324 | **2.26×** | 45790 (1.73×) | 59708 (2.26×) | 74018 (2.80×) |
| `3web_8p33mm` | 265 | 45573 / 45623 | 85137 / 161364 | **1.73×** | 38288 (1.45×) | 45573 (1.73×) | 51194 (1.94×) |

> **Important Discrepancy Flagged:** `config/design_requirements.json` lists `bearing_span_m = 0.265 m`, whereas `5.2b_selected_candidate.json` and `detailed_3d_cad_bom.py` place bearing centers at `±107.5 mm` (`0.215 m` span). At `265 mm`, the **1-web baseline FAILS (`1.16× < 1.30×`)**, while **2/3/4-web all PASS (`1.71–1.73×`)**. Reconciling this span value is a required Stage B/config hygiene item.

### Cross-Check vs. `src/handoff/multiphysics_3d_fea.py` (4-DOF/Node Shaft + Flexible Web Springs)

Original `multiphysics_3d_results.json` (uniform `48 mm` shaft, **lumped** rotor on shaft nodes 2,3,4, `215 mm` span): `N_cr1,BW = 43613 rpm` (`1.65×`).

| Config | 3D Uniform `48 mm` + Flex Webs `BW1 / FW1` (rpm) | 3D Stepped `48/35 mm` + Flex Webs `BW1 / FW1` (rpm) | Timoshenko `evaluate_coupled_rotor_rotordynamics` `BW1 / FW1` (rpm) | Stepped Diff (%) |
|---|---:|---:|---:|---:|
| `1web_25p0mm` | 42292 / 42292 | 42334 / 42334 | 39750 / 39882 | +6.50% |
| `4web_6p25mm` | 62918 / 62932 | 63554 / 63556 | 59297 / 59338 | +7.18% |
| `2web_12p5mm` | 62652 / 62666 | 63265 / 63267 | 59383 / 59423 | +6.54% |
| `3web_8p33mm` | 63346 / 63361 | 64011 / 64013 | 59708 / 59744 | +7.21% |

Replacing lumped coupling with flexible web springs confirms the exact physics trend: Timoshenko shear + stepped `35 mm` journals + flexible 4-web/2-web springs agree within a few percent (Euler-Bernoulli 3D shaft omits shear flexibility, so it reads slightly stiffer as expected).

---

## Analysis 3 — Static / Couple / Combined Unbalance & Balancing

![Unbalance Response Curves](rotor_4web_unbalance_response.png)

| Config | Max `F_brg` (N) | End Runout (µm) | Web VM Stress (MPa) | Web SF | Max Couple `M` (N·m) | Amp. Ratio | 2-Plane Low-Speed Valid? |
|---|---:|---:|---:|---:|---:|---:|---|
| `1web_25p0mm` | 50.2 | 0.70 | 21.14 | 41.6 | 3.98 | 1.210 | `True` |
| `4web_6p00mm` | 35.7 | 0.20 | 35.73 | 24.6 | 0.39 | 1.090 | `True` |
| `4web_6p25mm` | 35.8 | 0.20 | 34.97 | 25.2 | 0.41 | 1.090 | `True` |
| `4web_6p25mm_lightened` | 35.5 | 0.21 | 40.87 | 21.5 | 0.34 | 1.092 | `True` |
| `2web_12p5mm` | 35.7 | 0.20 | 21.58 | 40.8 | 1.02 | 1.090 | `True` |
| `3web_8p33mm` | 35.7 | 0.20 | 29.12 | 30.2 | 0.61 | 1.089 | `True` |

- **Balance correction planes:** `z = ±70.0 mm` (`140 mm` span = `93.3%` of hub length, excellent couple leverage).
- **Estimated as-built initial unbalance (`estimate_initial_unbalance_budget`, 1,200 magnet segments, assumed tolerances):**  
  - Static: RSS `108.98 g·mm` / WC `164.45 g·mm` (equiv. ISO **`G37.5` RSS / `G56.7` WC** at `22,000 rpm`).  
  - Couple: RSS `2.41 g·mm²` / WC `4.37 g·mm²`.  
  - Required correction mass per plane at mid-web `r = 30.88 mm`: RSS **`2.32 g`** / WC **`3.67 g`** (at hub ID `r = 37.75 mm`: `1.90 g` RSS / `3.01 g` WC).
- **Low-speed two-plane balancing holds at `N_max`** for all configurations (dynamic amplification `1.09–1.21 ≤ 1.25`, `N_max = 22,000 rpm < 0.70 · N_cr,min`).

---

## Analysis 4 — Axial Hub Radial Growth ("Belling") & Full-Z Interface Audit

![Axial Hub Radial Growth and Contact Pressures](rotor_4web_axial_hub_growth.png)

*Mesh convergence check (`4web_6p25mm`, `n_elem = 80` vs `240`):* belling changed `37.64 → 30.00 µm`, max `u_slv_out` `440.7 → 441.8 µm`, `σ_bend` `492.4 → 503.6 MPa` (reported results use **`n_elem = 240`**).

| Config | Corner | `u_hub` web / bay / end (µm) | `p_hm` web / bay / end (MPa) | `p_slv` web / bay / end (MPa) | `u_slv_out` end (µm) | `σ_bend` (MPa) | Raw Gap Clos. (%) |
|---|---|---:|---:|---:|---:|---:|---:|
| `1web_25p0mm` | `cold_overspeed` | 14.3 / -10.6 / -9.5 | 10.15 / 5.53 / 5.73 | 44.7 / 41.2 / 41.3 | 287.0 | 41.7 | 44.9% |
| `1web_25p0mm` | `hot_0` | 78.3 / -74.6 / -68.0 | 81.87 / 53.48 / 54.71 | 63.1 / 41.2 / 42.2 | 283.6 | 256.6 | 44.5% |
| `1web_25p0mm` | `hot_overspeed` | 91.2 / 27.9 / 30.7 | 34.11 / 22.36 / 22.87 | 63.2 / 54.1 / 54.5 | 379.7 | 106.3 | 55.9% |
| `4web_6p25mm` | `cold_overspeed` | 9.3 / -9.9 / 16.2 | 8.83 / 5.65 / 10.51 | 43.7 / 41.3 / 45.0 | 311.4 | 81.9 | 47.8% |
| `4web_6p25mm` | `hot_0` | 47.4 / -70.7 / 90.1 | 73.76 / 54.21 / 84.07 | 56.9 / 41.8 / 64.8 | 433.5 | 503.6 | 62.2% |
| `4web_6p25mm` | `hot_overspeed` | 78.4 / 29.6 / 96.1 | 30.75 / 22.66 / 35.02 | 60.6 / 54.4 / 63.9 | 441.8 | 208.6 | 63.2% |
| `2web_12p5mm` | `cold_overspeed` | 12.5 / -9.6 / 16.1 | 9.81 / 5.71 / 10.49 | 44.5 / 41.3 / 45.0 | 311.4 | 33.1 | 47.8% |
| `2web_12p5mm` | `hot_0` | 67.2 / -68.6 / 89.7 | 79.81 / 54.60 / 83.98 | 61.5 / 42.1 / 64.7 | 433.0 | 203.3 | 62.1% |
| `2web_12p5mm` | `hot_overspeed` | 86.6 / 30.4 / 95.9 | 33.26 / 22.82 / 34.99 | 62.5 / 54.5 / 63.9 | 441.6 | 84.2 | 63.1% |
| `3web_8p33mm` | `cold_overspeed` | 10.8 / -11.4 / 16.8 | 9.26 / 5.38 / 10.62 | 44.0 / 41.0 / 45.1 | 312.0 | 78.2 | 47.9% |
| `3web_8p33mm` | `hot_0` | 56.6 / -79.7 / 93.8 | 76.38 / 52.54 / 84.75 | 58.9 / 40.5 / 65.3 | 436.9 | 480.9 | 62.6% |
| `3web_8p33mm` | `hot_overspeed` | 82.3 / 25.8 / 97.7 | 31.84 / 21.97 / 35.31 | 61.4 / 53.8 / 64.1 | 443.2 | 199.1 | 63.3% |

### Air-Gap Closure Diagnostic (Strict Frozen vs. REG-33 `1.00 mm` vs. Post-Grind Datum)

> **Note:** Only `strict_frozen_0p85mm_raw` governs project compliance. Post-OD-grind delta rows are diagnostic only (showing how much of `u_sleeve_out` is static assembly/interference expansion removed if the CFRP sleeve OD is final-ground after mounting onto the hub). Notice also that `1web_25p0mm` peaks at the **center web plane (`z=0`, `437.2 µm` → `62.6%`)** rather than the free end (`379.7 µm` → `55.9%` in Table 1), whereas 2/3/4-web peak directly at the **end webs (`z=±75 mm`, `441.6–443.2 µm` → `63.1–63.3%`)**.

| Config | Case | Net Gap (mm) | `u_growth` used (µm) | `g_running,min` (mm) | Closure (%) | `< 35%`? |
|---|---|---:|---:|---:|---:|---|
| `1web_25p0mm` | `strict_frozen_0p85mm_raw` | 0.85 | 437.2 | 0.318 | 62.6% | `False` |
| `1web_25p0mm` | `reg33_1p00mm_raw` | 1.00 | 437.2 | 0.468 | 53.2% | `False` |
| `1web_25p0mm` | `diag_frozen_0p85mm_post_grind_delta` | 0.85 | 119.3 | 0.636 | 25.2% | `True` |
| `1web_25p0mm` | `diag_reg33_1p00mm_post_grind_delta` | 1.00 | 119.3 | 0.786 | 21.4% | `True` |
| `4web_6p25mm` | `strict_frozen_0p85mm_raw` | 0.85 | 441.8 | 0.313 | 63.2% | `False` |
| `4web_6p25mm` | `reg33_1p00mm_raw` | 1.00 | 441.8 | 0.463 | 53.7% | `False` |
| `4web_6p25mm` | `diag_frozen_0p85mm_post_grind_delta` | 0.85 | 115.0 | 0.640 | 24.7% | `True` |
| `4web_6p25mm` | `diag_reg33_1p00mm_post_grind_delta` | 1.00 | 115.0 | 0.790 | 21.0% | `True` |
| `2web_12p5mm` | `strict_frozen_0p85mm_raw` | 0.85 | 441.6 | 0.313 | 63.1% | `False` |
| `2web_12p5mm` | `reg33_1p00mm_raw` | 1.00 | 441.6 | 0.463 | 53.7% | `False` |
| `2web_12p5mm` | `diag_frozen_0p85mm_post_grind_delta` | 0.85 | 115.2 | 0.640 | 24.7% | `True` |
| `2web_12p5mm` | `diag_reg33_1p00mm_post_grind_delta` | 1.00 | 115.2 | 0.790 | 21.0% | `True` |

---

## Analysis 5 — Shrink-Fit (Combined Torque + Bending) & Manufacturing Feasibility

| Config | Seat Case | `L_fit` (mm) | `p_cold / p_hot` (MPa) | `p_edge,min / max` (MPa) | Slip SF | Edge Gap? | Fretting? | Yield SF (sh/hub) |
|---|---|---:|---:|---:|---:|---|---|---:|
| `1web_25p0mm` | total | 25.00 | 48.4 / 69.9 | 47.9 / 105.4 | **1.441** | `False` | `True` | 5.24 / 3.51 |
| `1web_25p0mm` | 1-web eq | 25.00 | 48.4 / 69.9 | 47.9 / 105.4 | **1.441** | `False` | `True` | 5.24 / 3.51 |
| `1web_25p0mm` | 1-web 1.25× | 25.00 | 48.4 / 69.9 | 47.9 / 105.4 | **1.153** | `False` | `True` | 5.24 / 3.51 |
| `4web_6p25mm` | total | 25.00 | 48.4 / 69.9 | 48.4 / 104.9 | **1.441** | `False` | `True` | 5.24 / 3.51 |
| `4web_6p25mm` | 1-web eq | 6.25 | 48.4 / 69.9 | 47.6 / 105.7 | **1.441** | `False` | `True` | 5.24 / 3.51 |
| `4web_6p25mm` | 1-web 1.25× | 6.25 | 48.4 / 69.9 | 47.6 / 105.7 | **1.153** | `False` | `True` | 5.24 / 3.51 |
| `4web_6p25mm_55um` | total | 25.00 | 62.5 / 83.9 | 62.4 / 125.9 | **1.858** | `False` | `True` | 4.47 / 3.01 |
| `4web_6p25mm_55um` | 1-web eq | 6.25 | 62.5 / 83.9 | 61.6 / 126.7 | **1.857** | `False` | `True` | 4.47 / 3.01 |
| `4web_6p25mm_55um` | 1-web 1.25× | 6.25 | 62.5 / 83.9 | 61.6 / 126.7 | **1.486** | `False` | `True` | 4.47 / 3.01 |
| `4web_6p25mm_60um` | total | 25.00 | 69.5 / 90.9 | 69.4 / 136.4 | **2.066** | `False` | `False` | 4.16 / 2.81 |
| `4web_6p25mm_60um` | 1-web eq | 6.25 | 69.5 / 90.9 | 68.6 / 137.2 | **2.066** | `False` | `False` | 4.16 / 2.81 |
| `4web_6p25mm_60um` | 1-web 1.25× | 6.25 | 69.5 / 90.9 | 68.6 / 137.2 | **1.653** | `False` | `True` | 4.16 / 2.81 |
| `2web_12p5mm` | total | 25.00 | 48.4 / 69.9 | 48.3 / 105.0 | **1.441** | `False` | `True` | 5.24 / 3.51 |
| `2web_12p5mm` | 1-web eq | 12.50 | 48.4 / 69.9 | 47.9 / 105.4 | **1.441** | `False` | `True` | 5.24 / 3.51 |
| `2web_12p5mm` | 1-web 1.25× | 12.50 | 48.4 / 69.9 | 47.9 / 105.4 | **1.153** | `False` | `True` | 5.24 / 3.51 |
| `2web_12p5mm_55um` | total | 25.00 | 62.5 / 83.9 | 62.3 / 126.0 | **1.858** | `False` | `True` | 4.47 / 3.01 |
| `2web_12p5mm_55um` | 1-web eq | 12.50 | 62.5 / 83.9 | 61.9 / 126.4 | **1.858** | `False` | `True` | 4.47 / 3.01 |
| `2web_12p5mm_55um` | 1-web 1.25× | 12.50 | 62.5 / 83.9 | 61.9 / 126.4 | **1.486** | `False` | `True` | 4.47 / 3.01 |
| `3web_8p33mm` | total | 25.00 | 48.4 / 69.9 | 48.4 / 104.9 | **1.441** | `False` | `True` | 5.24 / 3.51 |
| `3web_8p33mm` | 1-web eq | 8.33 | 48.4 / 69.9 | 47.8 / 105.6 | **1.441** | `False` | `True` | 5.24 / 3.51 |
| `3web_8p33mm` | 1-web 1.25× | 8.33 | 48.4 / 69.9 | 47.8 / 105.6 | **1.153** | `False` | `True` | 5.24 / 3.51 |

### Stepped-Seat & Asymmetric 4-Web Tweak Quantification

- **Asymmetric 4-web (`2 × 8.5 mm` outer + `2 × 4.0 mm` inner, total `25.0 mm`):** `Δm = +0.0000 kg`, `K_θ = 105.59 MN·m/rad`, `N_cr,min = 59875 rpm` (`2.27×`), outer-web `L/D = 0.177`, proportional end-web SF = `1.441`, `1.25×` uneven = `1.153` *(requires `RadialMotorCadGeometry` schema extension if adopted)*.
- **Stepped 2-web (`48.0 / 48.2 mm` seats):** Active `Δm_hub = -0.8 g`, non-active `Δm_shaft = +8.8 g`, radial clearance over first seat = **`100 µm`**.
- **Stepped 4-web (`48.0 / 48.2 / 48.4 / 48.6 mm` seats):** Active `Δm_hub = -2.5 g`, non-active `Δm_shaft = +26.4 g`, radial step = **`100 µm`**.

### Thermal Shrink-Fit Assembly & Manufacturing Assessment

| Config | `δ_r` (µm) | Hub-Only Temp (°C) | LN2-Only Clear. (µm) | LN2 + 150°C Hub Clear. (µm) | LN2 + 180°C Hub Clear. (µm) | Single Web Mass (g) | Single `L/D` |
|---|---:|---:|---:|---:|---:|---:|---:|
| `1web_25p0mm` | 45 | 432 | +14.6 | +41.4 | +47.6 | 295.4 | 0.521 |
| `4web_6p25mm` | 45 | 432 | +14.6 | +41.4 | +47.6 | 73.9 | 0.130 |
| `4web_6p25mm_55um` | 55 | 480 | +4.6 | +31.4 | +37.6 | 73.9 | 0.130 |
| `2web_12p5mm` | 45 | 432 | +14.6 | +41.4 | +47.6 | 147.7 | 0.260 |
| `2web_12p5mm_55um` | 55 | 480 | +4.6 | +31.4 | +37.6 | 147.7 | 0.260 |

- **Hub-only heating is impractical** (`432–480 °C` risks Ti-6Al-4V alpha-case oxidation, distortion, and hot-fixture alignment errors). **LN2 shaft immersion (`-196 °C`) + modest `150–180 °C` hub preheat** gives `+41` to `+54 µm` radial slip clearance.
- **4-web vs. 2-web CNC & insertion feasibility:** Monolithic 4-web requires deep internal grooving/EDM of 3 narrow cavities (`35.4 mm` axial bay gap, `13.75 mm` radial pocket depth). Each `6.25 mm` web holds only **`38.8 J/K`** of thermal mass — during a `150 mm` axial push over an LN2-cold shaft, frost/conduction can lock web #1/#2 mid-stroke. **2 end webs** cut bore passes in half, double web thermal mass (`77.7 J/K`), double seat `L/D` (`0.260`), and naturally pair with a `48.0 / 48.2 mm` stepped shaft (or bolt-on/pinned end-cap hub).
- **Anti-fretting recommendations:** Apply DLC/TiN/MoS₂ or Cu-Ni-In anti-fretting coating on the 17-4PH / Ti-6Al-4V seats (re-verify `µ` by torque-slip coupon test), add lead-in chamfers (`1.0 mm × 15°`) and stress-relief edge grooves (`1.5 mm`), and consider a **keyway or involute spline backup** if `µ < 0.12` cannot be ruled out.

![Multi-Metric Comparison Dashboard](rotor_4web_comparison_summary.png)

---

## Governing Assumptions & `NOT_VERIFIED` Register

### Key `AssumedProperty` Inputs

| Parameter | Value | Unit | Basis / Impact |
|---|---:|---|---|
| `shaft_poisson` | `0.3` | `dimensionless` | Default shaft alloy steel Poisson ratio |
| `rotor_modal_damping_ratio` | `0.02` | `dimensionless` | Default structural/bearing modal damping ratio zeta for synchronous unbalance response |
| `unbalance_magnet_mass_scatter_frac` | `0.005` | `dimensionless` | Default magnet segment mass scatter fraction (+/-0.5%) for initial unbalance budget |
| `unbalance_magnet_radial_tol_m` | `5e-05` | `m` | Default radial/positional magnet seating tolerance (50 um) for initial unbalance budget |
| `unbalance_hub_tir_m` | `2.5e-05` | `m` | Default rotor hub total indicator runout TIR (25 um) for initial unbalance budget |
| `unbalance_shrink_fit_ecc_m` | `1.5e-05` | `m` | Default shrink-fit radial seating eccentricity (15 um) for initial unbalance budget |
| `unbalance_shrink_fit_tilt_rad` | `0.0002` | `rad` | Default shrink-fit angular cocking/squareness error (0.2 mrad) for couple unbalance budget |
| `shrink_fit_edge_concentration_factor` | `1.5` | `dimensionless` | Default elastic edge contact-pressure concentration factor at finite shrink-fit hub seat ends |

### `NOT_VERIFIED` Items (Require External Data / 3D FEA / Rig Testing)

- **`NOT_VERIFIED — Actual bearing radial stiffness k_b & damping vs. speed/preload`** — Bearing vendor stiffness map (SKF 7007 CD/HCP4A preload curve) and housing bore elasticity.
- **`NOT_VERIFIED — Measured Ti-6Al-4V / 17-4PH dry & coated shrink-fit µ_friction & fretting fatigue life`** — Torque-slip coupon tests and fretting-fatigue S-N data at -20..200 °C across coating candidates.
- **`NOT_VERIFIED — 3D cyclic-symmetry nonlinear contact FEA of hub-web fillets & lightening holes`** — 3D elastoplastic contact FEA (CalculiX/Ansys) to resolve fillet Kt, axial shear lag, and torque sharing.
- **`NOT_VERIFIED — Measured as-built sleeve OD datum (post-grind vs. cure state) & spin-pit growth`** — Manufacturing routing specifying final OD grind state + hot overspeed spin-pit radial growth measurement.
- **`NOT_VERIFIED — True bearing span reconciliation (215 mm CAD/5.2b vs. 265 mm config/design_requirements.json)`** — Principal-engineer sign-off updating config/design_requirements.json or detailed 3D CAD endbells.
- **`NOT_VERIFIED — Magnet segment mass scatter, hub TIR, and shrink-fit cocking tolerances`** — Production drawing GD&T callouts and incoming magnet lot mass inspection data.
