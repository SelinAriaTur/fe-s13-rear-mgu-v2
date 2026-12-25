---
name: postproc-demag-nvh-audit
description: "Post-processing for Prompt 6.3b & 7.1: SC ODE transients, full-360° fault FEA, Bertotti/PWM/a-v eddy losses, NVH FFT, FEA-to-LPTN closure, demagnetization, Pareto optimization, efficiency maps, and DFM tolerance audit."
---

# postproc-demag-nvh-audit

## Skill Name & Purpose
**`postproc-demag-nvh-audit`** — Executes Gate 6 multi-physics post-processing (`results_analyzer.py`) and Stage 7.1 Pareto optimization, full-envelope efficiency mapping, and DFM tolerance/eccentricity auditing (`stage7_pareto_dfm.py`).

## Trigger Conditions
- Prompt 6.3b: after regenerating `docs/flux_map_lut.csv`.
- Prompt 7.1: after Gate 6 passes, to map Pareto trade-offs, full-envelope efficiency contours, and DFM stack-up sensitivities (`Br_min`, `±2°` magnet angle, `+10% g_mech` eccentricity UMP, `build_factor = 1.50`).

## Input Dependencies
- `config/design_requirements.json` (Schema v2.3, `FROZEN_BASE`).
- `library_lock.json` and locked CSVs under `data/materials/`.
- `docs/flux_map_lut.csv`, `docs/stage_outputs/6.3a_checkpoint_summary.json`.
- `docs/stage_outputs/5.2b_selected_candidate.json`, `docs/stage_outputs/6.2_mesh_sector.msh`, `docs/stage_outputs/6.2_mesh_full.msh`, `docs/stage_outputs/6.2_mesh_metadata.json`.
- Modules: `src/postproc/results_analyzer.py`, `src/postproc/stage7_pareto_dfm.py`, `src/fea/em_analysis.py`, `src/thermal/lptn_model.py`, `src/mechanics/rotor_mechanics.py`.

## Deterministic Execution Command
```bash
# Prompt 6.3b (SC ODEs, full-360° rated/fault FEA, Bertotti, a-v eddy, NVH, LPTN closure, 10-case demag):
MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python -u -m src.postproc.results_analyzer

# Prompt 7.1 (NSGA-II Pareto + knee FEA confirm, efficiency map, DFM tolerance & +10% ecc FEA):
MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python -u -m src.postproc.stage7_pareto_dfm
```

## Output Artifacts
- **6.3b:** `docs/fea_demag_audit_summary.md`, `docs/stage_outputs/6.3b_fea_audit_results.json`, `docs/fea_field_contour.png`, `docs/fea_demag_contour.png`.
- **7.1:** `docs/efficiency_map_data.csv`, `docs/efficiency_map.png`, `docs/pareto_front.png`, `docs/tolerance_sensitivity.md`, `docs/stage_outputs/7.1_pareto_efficiency_dfm.json`.

## Automated Quality Assertions (`pytest`)
```bash
.venv/bin/python -m pytest tests/test_results_analyzer.py tests/test_stage7_pareto_dfm.py tests/test_em_analysis.py tests/test_thermal_lptn.py -v
```
- All full-360° fault solves pass `check_bh_material_law()` (`< 1.0%` max err).
- `bertotti_quality_check.status == "PASS"` (`<= 15%` max rel. err., `dof >= 2`); frozen-rotor `a-v` `max|I_net| < 1e-10 A`.
- 10/10 demag cases pass (nonlinear recoil permanent flux drop `< 1.0%` whenever margin `< 5%`).
- `fea_to_lptn_closed is True`; `transient_torsional_sf >= 1.25`; `0 < eta_system <= eta_motor < 1.0` across efficiency map; valid Pydantic `DfmToleranceSummary`.
