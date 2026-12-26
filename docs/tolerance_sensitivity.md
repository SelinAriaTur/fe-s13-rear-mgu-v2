# Prompt 7.1 — Pareto Sensitivity, Flux-Map Efficiency & DFM Tolerance Audit

> **Superseded Notice (Sections 1 & 2):** The NSGA-II Pareto sweep (Section 1) and Efficiency Map summary (Section 2: `97.70%` mission `η_motor`, `95–100 °C` magnet temps) in this snapshot were generated with the **pre-remediation `8.21 W` resistance-limited magnet eddy loss** and are **superseded**. Authoritative post-remediation results using `P_mag,3D = 461.64 W` (`97.39%` mission `η_motor`, `96.80%` `η_system`, `145.8 °C` steady magnet temp) live in `docs/stage_outputs/7.1_pareto_efficiency_dfm.json`, `docs/efficiency_map.png`, `docs/deliverables/design_package_summary.json`, and `docs/deliverables/design_report_v1.md`. Section 3's electromagnetic DFM sensitivities (`Br -3%`, `±2°`, eggshell UMP FEA, `a = 2` unbalance) remain valid.

**Project:** `FE_S13_Rear_MGU_v2` | **Design Decision:** **`RETAIN_STAGE6_BASELINE`**

## 1. Stage-6-Calibrated NSGA-II Pareto Sweep & Knee FEA Confirmation

- **Sweep:** `pymoo` NSGA-II (`1400` evals, **`40`** feasible Pareto points) over `(alpha_p, w_so, split_ratio, d_strand)`.
- **Baseline (Rank `#3`):** `M_eff = 48.89 kg`, `η_sys = 97.42%`, `T_w = 92.7 °C`.
- **Pareto Knee:** `alpha_p=0.881`, `w_so=1.80 mm`, `split=0.6547` (`D_g=121.77 mm`), `d_str=0.144 mm` → `M_eff = 47.41 kg` (`Δ=+1.48 kg`), `η_sys = 97.43%` (`Δ=+0.01%`).
- **Direct 2D FEA + LPTN Knee Confirmation:** `99,748` tris (`minSICN=0.397`), `ψ_d=0.07370 Wb`, `T_rated=225.2 N·m`, `T_peak=407.3 N·m`, `(B,H)` pass=`True`, `CASE-04 H_k margin=-7.5%`, LPTN `T_w=96.1 °C` / `T_m=95.0 °C` (pass=`True`).
- **Plot:** `docs/pareto_front.png`

## 2. Full-Envelope Efficiency Map Summary

- **Feasible Map Points (`docs/efficiency_map_data.csv`):** `2153` | Peak `η_motor = 98.40%`, Peak `η_system = 98.01%`.
- **Mission-Weighted @ `V_dc_min = 620 V`:** `all_feasible = True`, `η_motor = 97.12%`, `η_system = 96.42%`.
- **Mission-Weighted @ `V_dc_nom = 820 V`:** `all_feasible = True`, `η_motor = 97.70%`, `η_system = 97.11%`.
- **Plot:** `docs/efficiency_map.png`

## 3. DFM Tolerance Stack-Up & Eccentricity Sensitivity

| Corner / Metric | Measured Result | Notes |
|---|---|---|
| Magnet `Br_min` (`-3.0%`: `1.0816 T` vs `1.1150 T`) | Rated drop **`2.96%`**, Peak drop **`2.37%`** | Live GetDP sector FEA (5 steps) |
| Magnet orientation `±2.0°` | Rated `ΔT = 0.10%`, Peak `ΔT = 1.07%` | Ripple rated `+2°/-2°`: `0.51% / 0.45%` |
| `+10% g_mech` (`0.125 mm`) Static Ecc. UMP (Eggshell FEA) | **`Fx=+77.7 N`**, `Fy=+0.03 N`, `|F|=77.7 N` | `0` inverted tris, `min_q=0.785`, `(B,H)` err `1.01e-08%` |
| `+10% g_mech` Analytical UMP Cross-Check | **`54.7 N`** (`+5%`: `27.3 N`) | FEA/analytical ratio=1.42 (within order-of-magnitude band [0.5, 2.0]; reported separately — no max(FEA, analytical) substitution). |
| Parallel-path unbalance (`a = 2`, effective magnetic `ε = 0.75%`) | EMF unbalance **`1.50%`**, `I_circ = 1.15 A_rms` (`1.00%` of branch `I_cont`) | Opposite-pole series pairing (0°+180° in branch 1, 90°+270° in branch 2) cancels 1st-order static eccentricity EMF unbalance. |
| Upper-bound `core_loss_build_factor` (`1.50` vs `1.20`) | `η_motor` drop **`0.108%` pts** (`97.70% → 97.59%`) | LPTN `180 kW`: `T_w=97.3 °C`, `T_m=99.6 °C` (pass=`True`) |

### Full-360° Eggshell UMP Cross-Check (No-Load, 200 °C Rotor, Signed `Fx` / `Fy`)

| Shift (`µm`) | Rotor Airgap `Fx / Fy` (N) | Moving Band `Fx / Fy` (N) | Stator Airgap `Fx / Fy` (N) | Layer Spread (%) |
| :--- | :---: | :---: | :---: | :---: |
| `0%` (`+0.0` µm) | `-0.03 / +0.03` | `-0.03 / +0.03` | `-0.03 / +0.03` | `0.00%` |
| `+5%` (`+62.5` µm) | `+39.13 / +0.03` | `+39.13 / +0.03` | `+38.83 / +0.03` | `0.76%` |
| `+10%` (`+125.0` µm) | `+78.29 / +0.03` | `+78.30 / +0.03` | `+77.70 / +0.03` | `0.76%` |
| `-10%` (`-125.0` µm) | `-78.35 / +0.03` | `-78.36 / +0.03` | `-77.77 / +0.03` | `0.76%` |

- **Eggshell Checks:** `all_passed=True` (zero-shift=`True`, pull-towards-gap=`True`, sign-flip=`True`, linearity ratio=`2.001`, layer spread=`0.76%`).

### Report-Ready `DfmToleranceSummary` Fields

```json
{
  "br_min_torque_drop_pct": 2.9552,
  "magnet_angle_2deg_torque_var_pct": 1.072,
  "eccentricity_10pct_ump_n": 77.7,
  "parallel_path_emf_unbalance_pct": 1.5032,
  "upper_build_factor_efficiency_drop_pct": 0.1082,
  "pareto_candidate_count": 1400,
  "pareto_notes": "NSGA-II (40 feasible); decision=RETAIN_STAGE6_BASELINE"
}
```

![Pareto Front](pareto_front.png)

![Efficiency Map](efficiency_map.png)
