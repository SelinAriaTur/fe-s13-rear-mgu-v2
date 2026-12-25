# Detailed 3D CAD & Solid-Mass BOM Closure — `FE_S13_Rear_MGU_v2`

## 1. `REC-08` Closure — Overhead Estimates Replaced with Verified 3D STEP Solids

- **Overhead Estimate Share:** **`0.00%`** (down from `20.92%` — **`REC-08` CLOSED**)
- **Total Dry Assembly (RSS):** **`33.106 kg`** (`[32.739, 33.570] kg`, **`±1.40%` `<= ±3.0%` FIA Art. 3.3**)
- **Total Wet Assembly (RSS):** **`33.253 kg`** | **Vehicle `M_eff`:** **`55.170 kg`**
- **Active + Insulation:** `23.801 kg` nom (WC max `24.768 kg`)
- **Non-Active CAD (`BOM-09..12`):** **`5.815 kg`** vs. previous parametric allocation `7.221 kg`

| BOM ID | Component | Nominal Mass (kg) | Basis | Notes |
| :--- | :--- | ---: | :--- | :--- |
| `BOM-08` | Rotor Shaft (Hollow) | **3.490** | `cad_solid_volume` | Exact STEP solid volume x 7750 kg/m3 |
| `BOM-09` | Stator Housing & Oil Gallery (Detailed 3D CAD) | **2.559** | `cad_solid_volume` | Exact housing_detailed.step volume x 2810 kg/m3 |
| `BOM-10` | DE & NDE Endbells + 12x M6 Stainless Bolts | **1.921** | `cad_solid_volume` | REG-21 compliant: zero titanium on <15 mm male fasteners (all M6 are stainless) |
| `BOM-11` | 2x Hybrid Ceramic Bearings (7007) & PEEK Oil Jets | **0.530** | `cad_solid_volume` | Exact bearings_and_oil_jets_detailed.step volume; replace with supplier SKU mass |
| `BOM-12` | 6-Phase Cu Busbars, Potted HV Block, 2x RTDs & Dual Resolver | **0.805** | `cad_solid_volume` | REG-24: 1x dual-redundant angular resolver (<=2 max) + contact PT1000 temp sensors |

## 2. Verified Detailed 3D STEP AP214 Exports (`mm`)

| File | Solids | Volume (cm^3) | BBox (mm) | Verified | SHA-256 (12) |
| :--- | :---: | ---: | :--- | :---: | :--- |
| `housing_detailed.step` | 1 | 910.59 | `[-107..107, -107..107, -110..110]` | **PASS** | `77aa329fb1eb` |
| `endbells_detailed.step` | 14 | 656.89 | `[-104..104, -103..103, -138..138]` | **PASS** | `c2514cc18a55` |
| `bearings_and_oil_jets_detailed.step` | 4 | 206.38 | `[-84..84, -84..84, -114..114]` | **PASS** | `0fbc865b7ed1` |
| `hv_busbar_sensors_detailed.step` | 5 | 129.75 | `[-80..80, -80..100, -134..119]` | **PASS** | `09466df98d0d` |
| `non_active_assembly_detailed.step` | 24 | 1903.61 | `[-107..107, -107..107, -138..138]` | **PASS** | `9d0521a9edc6` |

## 3. `REG-33` Net Bore-Sleeve Running-Clearance Trade (`0.85 mm` vs. `1.00 mm`)

- Current iron-to-sleeve gap: **`1.25 mm`** minus **`0.40 mm`** bore sleeve = **`0.85 mm`** net fluid running clearance.
- Estimated dynamic radial closure (`0.374 mm`): **`29.9%`** of `1.25 mm` vs. **`44.0%`** of `0.85 mm` (`> 35%` guideline!).
- **Option A (Recommended for Iteration 2):** Widen stator bore `D_g: 122.00 → 122.30 mm` (`+0.15 mm` radial) → `1.00 mm` net gap (`37.4%` closure, `~-1.2%` torque, preserves rotor tooling).
- **Option B:** Reduce rotor OD `D_ro: 119.50 → 119.20 mm` (`-0.15 mm` radial) → `1.00 mm` net gap (`~-1.6%` torque, preserves stator laminations).
- **Option C:** Retain `0.85 mm` net fluid gap; requires tight runout/concentricity tolerance and spin-pit clearance check.

## 4. `REG-21` & `REG-24` Quick Closures
- **`REG-21`:** All `12× M6×28 mm` endbell fasteners specified as `17-4PH` / `A2-80` stainless (zero titanium `< 15 mm` male fasteners).
- **`REG-24`:** `1×` dual-redundant angular resolver (`<= 2` position sensors max) + `2×` contact PT1000 RTDs modeled; vehicle hydraulic sensors (`VariOhm EPT1200-K-25000-B5E`, `MOOG E242/E245`) remain external to the MGU casing.
