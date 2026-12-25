---
name: gmsh-radial-pm-mesh
description: "Parameterized 2D Gmsh geometry and quality-verified mesh generation for radial-flux PM motors (sector and full-360°)."
---

# gmsh-radial-pm-mesh

## Skill Name & Purpose
**`gmsh-radial-pm-mesh`** — Builds conformal, periodic 2D Gmsh MSH v2.2 meshes for radial-flux PM machines (`sector` and `full_360`) with `MovingBand2D`-ready 3-band fluid air gaps, tooth-tip / magnet-corner chamfer refinement, `2*f_sw` skin-depth sizing, and automated `minSICN` quality verification.

## Trigger Conditions
- After Gate 5 candidate selection (Prompt 6.2) or whenever frozen dimensions, slot/pole counts, or air-gap/sleeve thicknesses change.
- When a `1.5×–2.0×` refined sector mesh is needed for Gate 6 mesh independence (`6.3a`).
- When a full-360° mesh is required for asymmetrical faults (`CASE-05`, `CASE-07`) or static eccentricity UMP FEA (`7.1`).

## Input Dependencies
- `config/design_requirements.json` (Schema v2.3, `status: FROZEN_BASE`, loaded via `src/config_loader.py`).
- `library_lock.json` (pinned upstream commit SHA + SHA-256 material CSV checksums verified by `verify_library_lock()`).
- Selected candidate JSON: `docs/stage_outputs/5.2b_selected_candidate.json`.
- Modules: `src/fea/mesh_sizing.py`, `src/fea/mesh_generator.py`, `src/config_adapters.py`.

## Deterministic Execution Command
```bash
MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python -u -m src.fea.mesh_generator
```

## Output Artifacts
- `docs/stage_outputs/6.2_mesh_sector.msh` (periodic 2-pole sector MSH v2.2, gitignored binary).
- `docs/stage_outputs/6.2_mesh_full.msh` (full-360° MSH v2.2, gitignored binary).
- `docs/stage_outputs/6.2_mesh_metadata.json` (radii, physical tags, magnet angles, `MovingBand2D` segment counts, `minSICN`).
- `docs/mesh_inspection.png` (multi-panel mesh zoom inspection PNG).

## Automated Quality Assertions (`pytest`)
```bash
.venv/bin/python -m pytest tests/test_mesh_sizing.py tests/test_mesh_generator.py -v
```
- Global `minSICN >= 0.45`, air-gap `minSICN >= 0.65`, zero inverted/sliver elements.
- `MovingBand2D` 3-band air gap with `>= 5` total radial layers inside `effective_fluid_airgap_m`.
- `sector_boundary_condition(..., for_moving_band=True)` periodic 2-pole symmetry sign verified.
