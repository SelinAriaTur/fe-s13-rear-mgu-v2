# Prompt 7.1 — Pareto Sensitivity, Flux-Map Efficiency & DFM Tolerance Audit

**Project:** `FE_S13_Rear_MGU_v2` | **Design Decision:** **`RETAIN_STAGE6_BASELINE`**

## 1. Stage-6-Calibrated NSGA-II Pareto Sweep & Knee FEA Confirmation

- **Sweep:** `pymoo` NSGA-II (`1400` evals, **`40`** feasible Pareto points) over `(alpha_p, w_so, split_ratio, d_strand)`.
- **Baseline (Rank `#3`):** `M_eff = 51.41 kg`, `η_sys = 97.11%`, `T_w = 95.9 °C`.
- **Pareto Knee:** `alpha_p=0.899`, `w_so=1.80 mm`, `split=0.6573` (`D_g=122.25 mm`), `d_str=0.110 mm` → `M_eff = 49.54 kg` (`Δ=+1.87 kg`), `η_sys = 97.20%` (`Δ=+0.09%`).
- **Direct 2D FEA + LPTN Knee Confirmation:** `96,066` tris (`minSICN=0.541`), `ψ_d=0.07409 Wb`, `T_rated=226.7 N·m`, `T_peak=413.9 N·m`, `(B,H)` pass=`True`, `CASE-04 H_k margin=-7.5%`, LPTN `T_w=98.7 °C` / `T_m=133.8 °C` (pass=`True`).
- **Plot:** `docs/pareto_front.png`

## 2. Full-Envelope Efficiency Map Summary

- **Feasible Map Points (`docs/efficiency_map_data.csv`):** `2153` | Peak `η_motor = 98.21%`, Peak `η_system = 97.80%`.
- **Mission-Weighted @ `V_dc_min = 620 V`:** `all_feasible = True`, `η_motor = 97.02%`, `η_system = 96.33%`.
- **Mission-Weighted @ `V_dc_nom = 820 V`:** `all_feasible = True`, `η_motor = 97.51%`, `η_system = 96.92%`.
- **Plot:** `docs/efficiency_map.png`

## 3. DFM Tolerance Stack-Up & Eccentricity Sensitivity

| Corner / Metric | Measured Result | Notes |
|---|---|---|
| Magnet `Br_min` (`-3.0%`: `1.0816 T` vs `1.1150 T`) | Rated drop **`2.96%`**, Peak drop **`2.37%`** | Live GetDP sector FEA (5 steps) |
| Magnet orientation `±2.0°` | Rated `ΔT = 0.10%`, Peak `ΔT = 1.07%` | Ripple rated `+2°/-2°`: `0.51% / 0.45%` |
| `+10% g_mech` (`0.125 mm`) Static Ecc. UMP (Eggshell FEA) | **`Fx=+77.7 N`**, `Fy=+0.03 N`, `|F|=77.7 N` | `0` inverted tris, `min_q=0.785`, `(B,H)` err `1.01e-08%` |
| `+10% g_mech` Analytical UMP Cross-Check | **`54.7 N`** (`+5%`: `27.3 N`) | FEA/analytical ratio=1.42 (within order-of-magnitude band [0.5, 2.0]; reported separately — no max(FEA, analytical) substitution). |
| Parallel-path unbalance (`a = 2`, effective magnetic `ε = 0.75%`) | EMF unbalance **`1.50%`**, `I_circ = 1.15 A_rms` (`1.00%` of branch `I_cont`) | Opposite-pole series pairing (0°+180° in branch 1, 90°+270° in branch 2) cancels 1st-order static eccentricity EMF unbalance. |
| Upper-bound `core_loss_build_factor` (`1.50` vs `1.20`) | `η_motor` drop **`0.078%` pts** (`97.51% → 97.43%`) | LPTN `180 kW`: `T_w=100.6 °C`, `T_m=147.9 °C` (pass=`True`) |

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
  "upper_build_factor_efficiency_drop_pct": 0.0777,
  "pareto_candidate_count": 1400,
  "pareto_notes": "NSGA-II (40 feasible); decision=RETAIN_STAGE6_BASELINE"
}
```

![Pareto Front](pareto_front.png)

![Efficiency Map](efficiency_map.png)
