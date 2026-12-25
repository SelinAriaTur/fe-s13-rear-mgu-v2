---
name: fea-fluxmap-and-fault-sweep
description: "Nonlinear 2D GetDP magnetostatic flux-map LUT extraction, B-H ListAlt material-law verification, torque/power-speed envelopes, and dynamic SC ODE transient solvers."
---

# fea-fluxmap-and-fault-sweep

## Skill Name & Purpose
**`fea-fluxmap-and-fault-sweep`** — Runs nonlinear 2D GetDP magnetostatic solves with homogenized `B_gross(H)` core reluctivity passed as interleaved `ListAlt[BH_B2(), BH_Nu()]`, verifies GetDP `nu_iron` table probing + solver-exported iron `(B, H)` (`h_nl[{d a}]`) + Ampère MMF, executes no-load alignment and `1.5×` mesh convergence, extracts the 3-temperature 240-row `(i_d_pk, i_q_pk)` flux-linkage LUT, plots motor/regen torque-speed & power-speed envelopes, and solves dynamic Radau SC transient ODEs (`CASE-04/05/07`, hot & cold).

## Trigger Conditions
- Prompt 6.3a: generating or refining `docs/flux_map_lut.csv` and `docs/torque_power_speed_fea.png`.
- After any upstream B–H curve update, GetDP `.pro` template change, or geometry change.
- When generating Stage 5 analytical envelope PNG (`docs/torque_power_speed_analytical.png`).

## Input Dependencies
- `config/design_requirements.json` (Schema v2.3, `FROZEN_BASE`).
- `library_lock.json` and locked material CSVs under `data/materials/` (`*_bh.csv`, `*_core_loss.csv`, `*_demag.csv`).
- `docs/stage_outputs/5.2b_selected_candidate.json`.
- `docs/stage_outputs/6.2_mesh_sector.msh`, `docs/stage_outputs/6.2_mesh_full.msh`, `docs/stage_outputs/6.2_mesh_metadata.json`.
- Modules: `src/fea/solver_runner.py`, `src/fea/fault_transient.py`, `src/fea/em_analysis.py`, `src/postproc/envelope_plots.py`, `src/materials/curve_validator.py`.

## Deterministic Execution Command
```bash
# Backfill Stage 5 analytical envelope PNG:
MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python -c "from src.fea.solver_runner import generate_stage5_analytical_envelope_png; generate_stage5_analytical_envelope_png()"

# Run full Prompt 6.3a (Stage 0 B-H audit, no-load, 1.5x convergence, 20-step torque audit, 3-T 240-row LUT, FEA envelope PNG):
MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python -u -m src.fea.solver_runner
```

## Output Artifacts
- `docs/torque_power_speed_analytical.png` (Stage 5 motor + regen envelope across `V_dc_min..V_dc_max`).
- `docs/flux_map_lut.csv` (`240` rows: `10 × 8 × 3` grid across `-20, 100, 200 °C`, amplitude-invariant Park peak A).
- `docs/torque_power_speed_fea.png` (Stage 6 FEA LUT envelope overlaying Stage 5 curves and mission points).
- `docs/stage_outputs/6.3a_checkpoint_summary.json` (Stage 0 material-law probe/`(B,H)`/MMF, alignment, convergence, 20-step Park/Arkkio, reciprocity, `I_ch`).
- `docs/stage_outputs/6.3a_noload_waveforms.csv` (48-point `360° elec` flux & back-EMF waveforms).

## Automated Quality Assertions (`pytest`)
```bash
.venv/bin/python -m pytest tests/test_solver_runner.py tests/test_fault_transient.py tests/test_envelope_plots.py tests/test_fea_smoke.py -v
```
- Zero `{BH_B2(), BH_Nu()}` occurrences in generated `.pro` files; `ListAlt[BH_B2(), BH_Nu()]` probe error `< 0.1%` vs `numpy.interp`.
- Solver-exported iron `(B, H)` passes `check_bh_material_law()` (`< 1.0%` max rel. err.) on both sector and full-360° solvers.
- Saturated-case tooth Ampère MMF drop `< NI_slot_max`.
- No-load d-axis alignment `|err| < 0.25 deg_e`; `1.5×` mesh convergence passes; Arkkio vs Park `< 1.0%`; Stokes co-energy circulation `<= 4.0%` and positive `L_dd, L_qq > 0`.
