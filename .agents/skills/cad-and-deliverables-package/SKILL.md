---
name: cad-and-deliverables-package
description: "Parametric STEP AP214 & 2D DXF CAD export, tolerance-propagated BOM weight-range rollup, prioritized recommendations, and consolidated 12-section Engineering Design Report packaging."
---

# cad-and-deliverables-package

## Skill Name & Purpose
**`cad-and-deliverables-package`** — Compiles the complete Stage 7.3 Gate 7 deliverables package under `docs/deliverables/`: verified 3D `STEP` AP214 solids, 2D manufacturing `DXF` drawings, `cad_manifest.json` (SHA-256 + OCC volumes), tolerance-propagated `bom_and_mass_rollup.csv`, prioritized `P0/P1/P2` recommendations, and consolidated 12-section `design_report_v1.{md,pdf}` + `design_package_summary.json`.

## Trigger Conditions
- Prompt 7.3: after Gate 6 passes and Prompt 7.1 outputs are verified.
- Whenever any frozen dimension, mass tolerance, or compliance record changes before Baseline v3 freeze.

## Input Dependencies
- `config/design_requirements.json` (Schema v2.3, `FROZEN_BASE`).
- `library_lock.json` (Git commit SHA & SHA-256 checksums for provenance).
- `docs/Baseline_Requirements_Master.md` (Stage 1 `REG-01..REG-36` matrix).
- `docs/stage_outputs/{5.2b_selected_candidate,5.2b_lptn_results,6.3a_checkpoint_summary,6.3b_fea_audit_results,7.1_pareto_efficiency_dfm}.json`.
- Modules: `src/postproc/build_stage7_deliverables.py`, `src/cad/{geometry_model,dxf_exporter,step_exporter}.py`, `src/postproc/{bom_and_mass,recommendations,design_report}.py`.

## Deterministic Execution Command
```bash
MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python -u -m src.postproc.build_stage7_deliverables
```

## Output Artifacts
- `docs/deliverables/cad/step/*.step` (incl. `motor_assembly.step`) and `docs/deliverables/cad/dxf/*.dxf`.
- `docs/deliverables/cad/cad_manifest.json` (SHA-256 checksums, OCC volumes, round-trip checks).
- `docs/deliverables/bom_and_mass_rollup.csv` (RSS & worst-case arithmetic min/nom/max masses).
- `docs/deliverables/design_report_v1.md`, `docs/deliverables/design_report_v1.pdf` (when `reportlab` installed), `docs/deliverables/design_package_summary.json`.

## Automated Quality Assertions (`pytest`)
```bash
.venv/bin/python -m pytest tests/test_cad_export.py tests/test_deliverables_report.py tests/test_stage7_deliverables.py -v
```
- `step_verified is True` (`verify_step_file` OD/axial-length round-trip) and `dxf_verified is True` (`verify_dxf_file`).
- `gate7_status == "READY_FOR_FREEZE"` (strict quantitative recomputation; fail-closed on missing fields).
- Active mass nominal `<= max_active_mass_kg`; positive finite BOM masses and valid Pydantic `DesignDeliverablePackage`.
