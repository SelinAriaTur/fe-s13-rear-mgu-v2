# 3D Multiphysics Verification Report — `FE_S13_Rear_MGU_v2`

**Runtime:** `2.8 s` | **Tools:** `Gmsh 5.0` + `GetDP 4.0` + `SciPy` (local open-source; **OpenFOAM spray CHT CFD not installed locally**)

## 1. 3D Magnet Eddy-Current Reaction-Shielding Audit (`is_reaction_limited = True`)
- Magnet slice: `w_m = 19.73 mm`, `h_m = 13.00 mm`, `L_seg = 2.00 mm` (`1866` nodes)

| Freq | `δ` (mm) | `L_seg / δ` | `k_3D` GetDP FEA | `k_3D` Exact Series | Err (%) | Stage 6 Res-Lim |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `1466.7 Hz` | 12.167 | 0.164 | **0.01223** | 0.01230 | 0.51% | 0.01017 |
| `20000.0 Hz` | 3.295 | 0.607 | **0.34189** | 0.34364 | 0.51% | 0.01017 |
| `40000.0 Hz` | 2.330 | 0.858 | **0.94936** | 0.95411 | 0.50% | 0.01017 |

- Verified 3D GetDP `P_mag,PWM` = **`461.64 W`** vs. Helmholtz `axial_magnet_eddy_3d_helmholtz_factor()` **`464.03 W`** (`0.52%` diff; legacy resistance-limited `8.21 W` is invalid).

## 2. 3D End-Winding Inductance & Resistance (Exact Neumann Filaments)
- Single DE crown filament length: `98.40 mm` (`128` sub-segments)
- **`L_ew,3D` = `5.796 µH`** vs. Stage 6 analytical `3.946 µH` (`+46.9%`)
- **`R_ew,3D (20 °C)` = `5.388 mΩ`** vs. Stage 5 analytical `4.912 mΩ` (`+9.7%`)

## 3. 3D Thermal Conduction FEA & Manifold Hydraulics (`OpenFOAM` Spray CFD External)
- Mesh: `407` nodes / `1447` tets | Stage 6 losses: `P_Cu = 4242 W`, `P_Fe = 416 W`
- Bottom Cu: `90.3` mean / `95.8` max °C | Top Cu: `87.7` / `94.2` °C | End-winding: `75.4` / `81.7` °C
- **LPTN vs 3D Conduction Check (shared convective BCs — NOT independent CFD validation of HTCs):** LPTN `T_w = 94.7 °C` (`T_mag = 145.3 °C`) vs. 3D FEA `T_w,mean = 84.5 °C` (`-10.2 K`), `T_w,max = 95.8 °C` (`+1.1 K`)
- Stage 6 FEA-loss ONB/CHF (`Castrol ON DC 15`): **`PASS`** (`CHF ratio = 0.0843`, `T_onb = 155.8 °C`)
- **Note:** Full 3D two-phase spray CHT CFD (OpenFOAM) is not installed locally; remains an external CFD validation item.

## 4. 3D Stator+Housing Modal FEA
- Solver: `Gmsh 3D P2 TET10 Mesh + SciPy Direct 3D Elasticity FEM (shift-invert eigsh, 2-level)` (`4279` nodes, `2041` tets)
- Lowest 3D elastic modes (Hz): `[907.4, 907.5, 1279.9, 1280.1, 2506.7, 2507.0, 3123.6, 3124.5, 4656.6, 4656.8, 4907.8, 4907.9]`
- 2-Level Mesh Convergence: coarse `942` tets (`[909.6, 909.6, 1287.5, 1288.0, 2519.9, 2521.2]`) vs. fine `2041` tets (`[907.4, 907.5, 1279.9, 1280.1, 2506.7, 2507.0]`) → max shift **`0.62%`** (`PASS` `<= 5.0%`)
- Stage 6 2D thick-ring modes (Hz): `{'0': 5680.4, '2': 997.4, '3': 2729.0, '4': 5012.4, '6': 10698.4, '7': 13889.7, '8': 17211.2, '9': 20612.5}`
- **BC/Geometry Comparison:** Stage 6 2D thick-ring model (r=2: 997 Hz, r=3: 2,729 Hz, r=4: 5,012 Hz, r=0: 5,680 Hz) is a free-free bare stator yoke in plane stress. The 3D P2 TET10 model adds the 10 mm shrink-fitted Al 7075-T6 housing ring (r_in=84.571 mm, r_so=93.0 mm, r_ho=103.0 mm, L=150 mm) and folded teeth+copper mass, yielding r=2 ovaling at 907.4 Hz (vs 892.4 Hz analytical compound thin-ring) plus axial-twist/conical doublets (e.g. 1279.9 Hz) absent in 2D. Quadratic TET10 elements eliminate linear-TET4 shear locking (2-level shift 0.62% <= 5.0%).

## 5. 3D Gyroscopic Campbell Rotordynamics & Bearing `ΔCTE`
- Hub-web coupling: `2x12.5mm end webs, spacing=137.5mm, dr=55um` (`K_r = 28.727 GN/m`, `K_θ = 140.01 MN·m/rad`)
- 1st Translational BW / FW: **`59383` / `59423 rpm`** (`2.25×` / `2.25× N_ov`)
- 1st Tilting (Conical) BW / FW: **`90980` / `176649 rpm`** (`3.45× N_ov`)
- `>= 1.30× N_overspeed` (`34,320 rpm`): **`PASS`**
- Bearing axial thermal fit (`ΔCTE`): **`PASS`** (`ΔL = 0.069 mm`, `S_0 = 7.61`)

![3D Multiphysics & Handoff Summary](handoff_3d_summary.png)
