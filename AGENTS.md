# AGENTS.md — Operational Guardrails for Radial-Flux PM Motor Design

Follow these rules strictly in every Antigravity session inside this project repository.

## 1. Strict SI Units & Dynamic Configuration
- All internal calculations, schemas, and CSV files **must use raw SI units** (`m`, `kg`, `s`, `A`, `T`, `A/m`, `Pa`, `K`/`degC`, `W`, `W/kg`, `Hz`, `Ohm·m`).
- **Never hardcode** dimensions, operating bounds, or material properties. Load everything dynamically from `config/design_requirements.json` via `src/config_loader.py` (schema v2.3, `extra="forbid"`).
- **Locked Physics Conventions:**
  - Amplitude-invariant Park peak phase currents (`i_d_pk_a`, `i_q_pk_a`): `sqrt(i_d_pk^2 + i_q_pk^2) = sqrt(2) * I_phase_rms`, `T_e = (m/2) * p * (psi_d * i_q_pk - psi_q * i_d_pk)`.
  - SVPWM-normalized modulation index: `V_ll_pk = m_i * V_dc` (linear max `1.0`, six-step ceiling `1.1027`).
  - Magnet `%/K` temperature coefficients MUST divide by `100.0`.
  - 2D FEA core B-H input MUST use `B_gross(H) = k_st * B_steel(H) + (1 - k_st) * mu_0 * H` (recovering `B_steel` in post-processing).

## 2. Zero Fabricated Material Curves & Provenance Lock
- **Never invent, interpolate beyond datasheet bounds, or synthesize B-H, core loss, or 2nd-quadrant demagnetization curves.**
- Missing curve data must raise an explicit error requiring a verified SI CSV from `EM-Design-Workflow` (snapshotted via `library_lock.json` and verified by `verify_library_lock()`).

## 3. Reference Corpus Hygiene, Local Execution & macOS ARM64 Toolchain
- **Reference Corpus Hygiene & Citations:** Read active project sources exclusively from `docs/references/regulations/`, `docs/references/datasheets/`, and `docs/references/assumptions/`. Ignore `docs/references/rejected/` during extraction and audits, and cite exact `filename + article/section + page` for every extracted regulatory or datasheet parameter. Tag agent-drafted interface assumptions explicitly as `[Engineering Assumption — Gate 1]`. Third-party PDFs stay local (gitignored), while folders (`.gitkeep`), assumption specs, and `docs/references/references_links.yaml` are Git-tracked. Put any new PDF in `docs/references/inbox/` and run `python3 scripts/ingest_references.py`; use `--reject` to retire one.
- **Deterministic Local Execution (Stages 4–7):** During sizing, FEA, thermal, mechanics, optimization, and test runs, rely strictly on local version-controlled files (`config/`, `data/materials/`, `docs/references/`, `library_lock.json`)—never fetch or scrape external URLs during execution runs. Web discovery is permitted only in Stages 1–2 research passes.
- Target macOS Apple Silicon (ARM64) native open-source tooling (`python3`, `pydantic` v2, `numpy`, `scipy`, `gmsh`, `getdp`/`ElmerFEM`, `pymoo`, `pytest`). **Never introduce Windows-only dependencies** (e.g., FEMM / `pyfemm`).

## 4. Mandatory Physical Assertions & Verification
- Every analytical, thermal, mechanical, and FEA module must have automated `pytest` tests asserting fundamental physical invariants (`0 < efficiency < 1.0`, positive differential permeability `dB/dH > 0`, positive cold/hot sleeve contact pressure `p_contact > 0`, energy balance).

## 5. Local Workflow Execution & Status
- Workflow playbook and individual prompts live locally in `docs/workflow/EM_Design_Workflow_Master.md` and `docs/workflow/prompts/` (indexed in `docs/workflow/prompts/README.md`). When the user says `"Run Prompt N.M"` (or invokes `/prompt-N-M`), read and execute the matching file under `docs/workflow/prompts/` directly — no upstream repo lookup is needed.
- After completing any prompt, save its named output artifact (if applicable) and run `python3 scripts/status.py --complete N.M [--output <path>]` (or `python3 scripts/status.py --run-smoke --complete 4.2` for Prompt 4.2).
- Run `python3 scripts/status.py` to check current stage, next prompt, gate readiness, and blockers.
- Use `python3 scripts/lock_materials.py {list,add,remove,set}` to manage locked materials, `python3 scripts/validate_config.py` to inspect `config/design_requirements.json` by JSON path, `python3 scripts/render_cad.py {--draft,--final,--check}` for verified 2D/3D CAD image generation (requires Blender Cycles `bpy` in gitignored `.venv-render/`; regenerate every affected image whenever CAD changes), and `python3 scripts/ingest_references.py` (`--fetch`, `--reject`) to manage PDFs.

## 6. Scope & Company-Name Hygiene
- Target strictly **radial-flux PM machines** (`radial_inner_rotor` or `radial_outer_rotor`).
- Company names are restricted strictly to component/material suppliers and software tools. Never include employer, client, or competitor company names.
