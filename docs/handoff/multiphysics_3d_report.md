# 3D Multiphysics Verification Report — `FE_S13_Rear_MGU_v2`

**Runtime:** `0.4 s` | **Tools:** `Gmsh 5.0` + `GetDP 4.0` + `SciPy` (local open-source; **OpenFOAM spray CHT CFD not installed locally**)

## 1. 3D Magnet Eddy-Current Reaction-Shielding Audit (`is_reaction_limited = True`)
- Magnet slice: `w_m = 19.73 mm`, `h_m = 13.00 mm`, `L_seg = 2.00 mm` (`1866` nodes)

| Freq | `δ` (mm) | `L_seg / δ` | `k_3D` GetDP FEA | `k_3D` Exact Series | Err (%) | Stage 6 Res-Lim |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `1466.7 Hz` | 12.167 | 0.164 | **0.01223** | 0.01230 | 0.51% | 0.01017 |
| `20000.0 Hz` | 3.295 | 0.607 | **0.34189** | 0.34364 | 0.51% | 0.01017 |
| `40000.0 Hz` | 2.330 | 0.858 | **0.94936** | 0.95411 | 0.50% | 0.01017 |

- Verified 3D `P_mag,PWM` = **`461.64 W`** vs. Stage 6.3b `8.21 W`.

## 2. 3D End-Winding Inductance & Resistance (Exact Neumann Filaments)
- Single DE crown filament length: `98.40 mm` (`128` sub-segments)
- **`L_ew,3D` = `5.796 µH`** vs. Stage 6 analytical `3.946 µH` (`+46.9%`)
- **`R_ew,3D (20 °C)` = `5.388 mΩ`** vs. Stage 5 analytical `4.912 mΩ` (`+9.7%`)

## 3. 3D Thermal Conduction FEA & Manifold Hydraulics (`OpenFOAM` Spray CFD External)
- Mesh: `407` nodes / `1447` tets | Stage 6 losses: `P_Cu = 4242 W`, `P_Fe = 416 W`
- Bottom Cu: `129.2` mean / `146.3` max °C | Top Cu: `119.5` / `140.0` °C | End-winding: `75.1` / `98.0` °C
- Stage 6 FEA-loss ONB/CHF (`Castrol ON DC 15`): **`PASS`** (`CHF ratio = 0.0843`, `T_onb = 155.8 °C`)
- **Note:** Full 3D two-phase spray CHT CFD (OpenFOAM) is not installed locally; remains an external CFD validation item.

## 4. 3D Stator+Housing Modal FEA
- Solver: `Gmsh 3D Tet Mesh + SciPy Direct 3D Elasticity FEM (shift-invert eigsh)` (`456` nodes, `1276` tets)
- Lowest 3D elastic modes (Hz): `[4461.2, 4534.7, 5119.1, 5161.2, 8479.3, 8516.1, 9574.0, 9607.3, 10748.8, 10833.9, 10867.5, 11443.5]`
- Stage 6 2D thick-ring modes (Hz): `{'0': 5680.4, '2': 997.4, '3': 2729.0, '4': 5012.4, '6': 10698.4, '7': 13889.7, '8': 17211.2, '9': 20612.5}`

## 5. 3D Gyroscopic Campbell Rotordynamics & Bearing `ΔCTE`
- 1st Backward Whirl `N_cr1,BW`: **`43613 rpm`** (`1.65× N_ov`)
- 1st Forward Whirl `N_cr1,FW`: **`45233 rpm`** (`1.71× N_ov`)
- `>= 1.30× N_overspeed` (`34,320 rpm`): **`PASS`**
- Bearing axial thermal fit (`ΔCTE`): **`PASS`** (`ΔL = 0.069 mm`, `S_0 = 7.61`)

![3D Multiphysics & Handoff Summary](handoff_3d_summary.png)
