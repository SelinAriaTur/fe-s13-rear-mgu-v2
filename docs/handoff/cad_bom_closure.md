# Detailed 3D CAD & Solid-Mass BOM Closure — `FE_S13_Rear_MGU_v2`

## 1. `REC-08` Closure — Overhead Estimates Replaced with Verified 3D STEP Solids

- **Overhead Estimate Share:** **`0.00%`** (down from `20.92%` — **`REC-08` CLOSED**)
- **Total Dry Assembly (RSS):** **`32.479 kg`** (`[32.114, 32.970] kg`, **`±1.51%` `<= ±3.0%` FIA Art. 3.3**)
- **Total Wet Assembly (RSS):** **`32.632 kg`** | **Vehicle `M_eff`:** **`54.543 kg`**
- **Active + Insulation:** `23.936 kg` nom (WC max `24.975 kg`)
- **Non-Active CAD (`BOM-09..12`):** **`5.809 kg`** vs. previous parametric allocation `7.221 kg`
- **Full 10-Part 3D Interference Check (`tol = 1e-9 m^3`):** **`PASS`** (`45` pairs checked, `0` clashes)

| BOM ID | Component | Nominal Mass (kg) | Basis | Notes |
| :--- | :--- | ---: | :--- | :--- |
| `BOM-08` | Rotor Shaft (Hollow) | **2.734** | `cad_solid_volume` | Exact STEP solid volume x 7750 kg/m3 |
| `BOM-09` | Stator Housing & Oil Gallery (Detailed 3D CAD) | **2.635** | `cad_solid_volume` | Exact housing_detailed.step volume x 2810 kg/m3 |
| `BOM-10` | DE & NDE Endbells + 12x M6 Stainless Bolts | **2.045** | `cad_solid_volume` | REG-21 compliant: zero titanium on <15 mm male fasteners (all M6 are stainless) |
| `BOM-11` | 2x Hybrid Ceramic Bearings (7007) & PEEK Oil Jets | **0.422** | `cad_solid_volume` | Exact bearings_and_oil_jets_detailed.step volume; replace with supplier SKU mass |
| `BOM-12` | 6-Phase Cu Busbars, Potted HV Block, 2x RTDs & Dual Resolver | **0.707** | `cad_solid_volume` | REG-24: 1x dual-redundant angular resolver (<=2 max) + contact PT1000 temp sensors |

## 2. Verified Detailed 3D STEP AP214 Exports (`mm`)

| File | Solids | Volume (cm^3) | BBox (mm) | Verified | SHA-256 (12) |
| :--- | :---: | ---: | :--- | :---: | :--- |
| `housing_detailed.step` | 1 | 937.68 | `[-107..107, -107..107, -110..110]` | **PASS** | `c739656b3d60` |
| `endbells_detailed.step` | 14 | 711.26 | `[-108..108, -107..107, -138..138]` | **PASS** | `c033a5c3714e` |
| `bearings_and_oil_jets_detailed.step` | 4 | 124.32 | `[-92..92, -92..92, -114..114]` | **PASS** | `ee4cfabca61b` |
| `hv_busbar_sensors_detailed.step` | 5 | 91.11 | `[-82..82, -82..82, -128..129]` | **PASS** | `77129081b203` |
| `non_active_assembly_detailed.step` | 24 | 1864.36 | `[-108..108, -107..107, -138..138]` | **PASS** | `face55187760` |

## 3. `REG-33` Net Bore-Sleeve Running-Clearance Trade (`0.85 mm` vs. `1.00 mm`)

- Current iron-to-sleeve gap: **`1.25 mm`** minus **`0.40 mm`** bore sleeve = **`0.85 mm`** net fluid running clearance.
- Estimated dynamic radial closure (`0.474 mm`): **`37.9%`** of `1.25 mm` vs. **`55.8%`** of `0.85 mm` (`> 35%` guideline!).
- **Option A (Recommended for Iteration 2):** Widen stator bore `D_g: 122.00 → 122.30 mm` (`+0.15 mm` radial) → `1.00 mm` net gap (`47.4%` closure, `~-1.2%` torque, preserves rotor tooling).
- **Option B:** Reduce rotor OD `D_ro: 119.50 → 119.20 mm` (`-0.15 mm` radial) → `1.00 mm` net gap (`~-1.6%` torque, preserves stator laminations).
- **Option C:** Retain `0.85 mm` net fluid gap; requires tight runout/concentricity tolerance and spin-pit clearance check.

## 4. `REG-21` & `REG-24` Quick Closures
- **`REG-21`:** All `12× M6×28 mm` endbell fasteners specified as `17-4PH` / `A2-80` stainless (zero titanium `< 15 mm` male fasteners).
- **`REG-24`:** `1×` dual-redundant angular resolver (`<= 2` position sensors max) + `2×` contact PT1000 RTDs modeled; vehicle hydraulic sensors (`VariOhm EPT1200-K-25000-B5E`, `MOOG E242/E245`) remain external to the MGU casing.
