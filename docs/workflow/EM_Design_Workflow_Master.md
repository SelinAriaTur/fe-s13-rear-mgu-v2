# End-to-End Radial-Flux Permanent Magnet Machine Design Workflow

**Version:** 2.3 (Git Source of Truth — `EM-Design-Workflow`)  
**Machine Scope:** Strictly **Radial-Flux Permanent Magnet Synchronous Machines (PMSM)** (`radial_inner_rotor` or `radial_outer_rotor`; Surface SPM / Halbach or Interior V/Delta/Flat IPM)  
**Target Environment:** macOS (Apple Silicon / ARM64) with Open-Source Python-Native Tooling  
**Reference Case:** High-Specific-Power Traction & Motorsport PMSM (e.g., 350 kW-class Traction / Motorsport Rear-Axle MGU)

---

## Section 1: Architecture — Role of Each Tool & Source-of-Truth Flow

Modern high-power-density radial-flux PM machine engineering balances regulatory mandates, nonlinear magnetic saturation, dual-extreme thermal/containment mechanics, inverter co-design, and transient fault survival. Achieving rapid cycle times without compromising hardware rigor requires assigning distinct computational and reasoning roles to specialized tools.

### Tool Boundary Definitions

- **Upstream Reference Library (`EM-Design-Workflow` Git Repo):** Canonical Git source of truth containing this workflow playbook, modular prompt library, Decision Gate checklists, curated supplier datasheets, and SI-unit validated material CSVs (`data/materials/catalog.yaml`). Downstream motor projects consume **read-only pinned snapshots** (`library_lock.json` recording Git commit SHA + SHA-256 checksums) rather than mutating upstream assets.
- **Antigravity + Open-Source Python Toolchain (Unified Local Workspace, Stages 1–7):** Single end-to-end engineering environment on macOS ARM64 (`agy` / Antigravity client). Handles live web discovery and datasheet sourcing (Stages 1–2), direct PDF reading with strict `filename + article/section + page` citations, agent-drafted baseline assumption specs (when proprietary specs are unavailable), direct in-place authoring of `docs/Baseline_Requirements_Master.md` and `config/design_requirements.json`, deterministic Python execution (`Pydantic v2`, `numpy`/`scipy`, `pymoo`, `gmsh`, `getdp`/`ElmerFEM`), and **fresh-context audit subagents** for independent Stage 5 physics (Prompt 5.3) and Stage 7 regulatory compliance (Prompt 7.4) reviews. Windows-only dependencies (e.g., FEMM / `pyfemm`) are strictly excluded. *(External tools such as NotebookLM remain purely optional for ad-hoc Q&A over very large regulatory PDFs and are never required in this workflow.)*

| Tool Layer | Core Capabilities | Primary Operating Artifacts | Access / Execution Boundaries |
| :--- | :--- | :--- | :--- |
| **`EM-Design-Workflow` (Git)** | Versioned workflow, validated SI material curves, templates, supplier PDFs. | `workflow/`, `data/materials/`, `datasheets/`, `templates/` | Read-only upstream catalog; pinned/synced via `library_lock.json`. |
| **Antigravity — Research & Spec (Stages 1–3)** | Live web discovery, PDF reading with citations, baseline assumption drafting, direct JSON authoring & validation. | `docs/references/{regulations,datasheets,assumptions,rejected}/`, `docs/Baseline_Requirements_Master.md`, `config/design_requirements.json`. | Web search permitted in Stages 1–2; active corpus isolated from `rejected/`. |
| **Antigravity — Execution & Optimization (Stages 4–7)** | Local Python env (`uv`/`venv`), multi-physics sizing, ODE fault solver, unit tests, CAD/BOM/report export. | `AGENTS.md`, `SKILL.md`, `src/`, `tests/`, `docs/deliverables/`. | Local workspace files only during execution; governed by Plan Review policy. |
| **Antigravity — Fresh Audit Subagents (Prompts 5.3 & 7.4)** | Independent physics Go/No-Go and full Stage 1 Constraint ID compliance audits. | Gate 5 Audit Table, Gate 7 Constraint Reconciliation Table. | Fresh context (no implementation chat history); reads active corpus & outputs only. |
| **Gmsh + GetDP / ElmerFEM** | Native ARM64 2D meshing, nonlinear magnetostatic/stepped-rotor FEA, flux-map extraction. | `.geo`, `.msh`, `.pro`, `.sif`, `flux_map_lut.csv`, field contour maps. | Local execution via Python API / subprocess (No FEMM). |

### Source-of-Truth Handoff Rule

1. **Upstream Library Check:** Always check `EM-Design-Workflow/data/materials/catalog.yaml` and `datasheets/` first before running external datasheet searches.
- **Day-1 Project Bootstrap:** Bootstrap the downstream project Git repo at **Stage 1, Step 1** via `scripts/init_project.py --target ../<project-repo> --project-name <Project_Name> --init-git` (optionally `--create-venv`). This copies the playbook and individual prompts into `docs/workflow/`, creates `docs/mission_brief.md` and `docs/workflow/catalog_summary.md`, and registers Antigravity workspace skills (`.agents/skills/prompt-*/SKILL.md`). Run Stages 1–7 inside that single Antigravity workspace (`python3 scripts/status.py` reports the current stage, next prompt, and blockers). Drop every new PDF into `docs/references/inbox/` and run `python3 scripts/ingest_references.py` to place it and update `docs/references/references_links.yaml` (use `--reject` to retire one).
3. **Structured Reference Corpus & Baseline Docs (Stages 1–2):** Active regulatory PDFs live in `docs/references/regulations/`, candidate supplier PDFs in `docs/references/datasheets/`, agent-drafted/human-approved baseline assumptions in `docs/references/assumptions/`, superseded/discarded docs in `docs/references/rejected/`, and incoming PDFs in `docs/references/inbox/`. Folders (`.gitkeep`), assumption specs, and the provenance manifest `docs/references/references_links.yaml` are Git-tracked, while third-party PDFs stay local (gitignored) and are managed via `scripts/ingest_references.py`. `docs/Baseline_Requirements_Master.md` is edited directly in place.
4. **Material Lock, Frozen Contract & Initial Commit (Stages 2–3 / Gates 2–3):** Lock selected materials (and standards, if registered in `catalog.yaml`) via `scripts/init_project.py --target ../<project-repo> --update-materials --materials <ids...> [--standards <ids...>]` (carrying over prior selections for any omitted flag, updating `library_lock.json`, moving locked PDFs within `docs/references/` to `datasheets/`, `regulations/`, or `rejected/`, and syncing `docs/references/references_links.yaml` without overwriting `docs/Baseline_Requirements_Master.md`, `config/design_requirements.json`, `src/`, or `tests/`; see [Migrating projects bootstrapped before v2.3](../../README.md#migrating-projects-bootstrapped-before-v23) for older repos), write and validate `config/design_requirements.json` (Schema v2.3, raw SI units, 12 required top-level keys) directly against `config/design_requirements.schema.json` and `src/config_loader.py`, and commit the **Gate 3** baseline.
5. **Local Deterministic Execution (Stages 4–7):** Continue in the same Antigravity workspace using strictly local version-controlled files (`config/design_requirements.json`, `docs/references/`, `data/materials/`, `library_lock.json`). Any requirement change enters via an updated JSON, re-validated tests, and a Git commit.

### Physics Sign & Unit Conventions (Locked)

- **Amplitude-Invariant Park Transform:** All `d-q` currents (`i_d_pk_a`, `i_q_pk_a`) are **peak phase Amperes**: $\sqrt{i_{d,\text{pk}}^2 + i_{q,\text{pk}}^2} = \sqrt{2} \cdot I_{\text{phase,rms}}$ and electromagnetic torque is $T_e = \frac{m}{2} p (\psi_d i_{q,\text{pk}} - \psi_q i_{d,\text{pk}})$.
- **SVPWM-Normalized Modulation Index:** $V_{\text{ph,pk}} = m_i \frac{V_{\text{dc}}}{\sqrt{3}}$ and $V_{\text{ll,pk}} = m_i V_{\text{dc}}$ (linear SVPWM max $m_i = 1.0$, six-step ceiling $2\sqrt{3}/\pi \approx 1.1027$). For winding-to-terminal conversion: Star ($V_{\text{winding,pk}} = V_{\text{ll,pk}} / \sqrt{3}$, $I_{\text{winding,rms}} = I_{\text{line,rms}}$) vs. Delta ($V_{\text{winding,pk}} = V_{\text{ll,pk}}$, $I_{\text{winding,rms}} = I_{\text{line,rms}} / \sqrt{3}$).
- **Magnet Temperature Coefficients:** `temp_coef_*_pct_per_k` values are in `%/K`, so linear shifts MUST divide by `100.0`: $B_r(T) = B_{r,20} \left[1 + \frac{\alpha_{B_r}}{100}(T - 20)\right]$.

---

## Section 2: Master Workflow Summary Table

| Stage | Primary Tool(s) | Core Deliverable | External Search Trigger? | Human Decision Gate |
| :--- | :--- | :--- | :--- | :--- |
| **Stage 1: Mission, Regulations & Reference Corpus Setup** | Antigravity (Web Search + Local PDFs) | `docs/references/{regulations,assumptions}/` + Compliance Matrix + Mission Duty Cycle + `Baseline_Requirements_Master` v1 | Yes (Regs, standards, duty cycle) | **Gate 1:** Freeze Regulatory, Mission, Assumptions & Operating Envelope |
| **Stage 2: Material Selection & Radial-Flux Topology Trade-Offs** | Antigravity + `EM-Design-Workflow` (`catalog.yaml` + `init_project.py`) | `docs/references/datasheets/` + Material & Topology Brief + Baseline v2 + Locked Materials | Conditional (if missing from `catalog.yaml`) | **Gate 2:** Lock Core Alloy, Rotor Hub/Shaft, Magnet Grade, Phase/Connection, Cooling/PDIV & Radial-Flux Rotor Type |
| **Stage 3: Fault Envelope & Spec Freeze** | Antigravity + `init_project.py` | Demag Test Matrix + validated `config/design_requirements.json` (v2.3) + `library_lock.json` | Conditional (Inverter fault / UCG limits) | **Gate 3:** Approve Frozen SI JSON, Material Snapshot & Sweep Ranges |
| **Stage 4: Antigravity Toolchain & Environment Verification** | Antigravity (macOS) | Verified `uv`/`venv`, `AGENTS.md`, `SKILL.md`, `src/` scaffold (`thermal/`, `mechanics/`, `fea/`), FEA smoke test | No (Local env audit) | **Gate 4:** Approve Local Toolchain & Install Plan |
| **Stage 5: Analytical Sizing, LPTN Thermal & Dual-Extreme Mechanics** | Antigravity + Fresh Audit Subagent | Vehicle-Objective Ranked Table (Package OD vs. Core OD, 3D $L_{\text{ew}}/R_{\text{ew}}$, Cold/Hot Sleeve or Bridge, Shaft Torsion, $N_{cr1}$, LPTN, Opt. MCU Loss) + Prompt 5.3 Audit | Conditional (Convection `h`, sleeve laminate props) | **Gate 5:** Select Top 2–3 Candidate Geometries for 2D FEA |
| **Stage 6: 2D Nonlinear FEA, Flux Map LUT, Dynamic SC ODE & Demag/Torque Audit** | Antigravity (Gmsh + GetDP/ElmerFEM + SciPy) | `(i_d, i_q)` Flux-Linkage LUT, Dynamic SC Peak Currents & $T_{\text{sc,pk}}$ Structural Check, Build-Factor Losses, NVH FFT & Demag Audit | Conditional (Digitized curves in `data/materials/`) | **Gate 6:** Pass/Fail Audit on Demag Margin, $T_{\text{sc,pk}}$ Survival, Saturation, Losses & NVH |
| **Stage 7: Pareto Optimization, CAD Export, BOM & Design Freeze** | Antigravity (`pymoo`, `gmsh`, `reportlab`) + Fresh Audit Subagent | Pareto Front, Cycle Efficiency Map (MGU + opt. MCU), DFM Tolerance Audit, `STEP` AP214 & `DXF` CAD Package, BOM Weight-Range Rollup, Recommendations, Consolidated Design Report (MD/PDF/JSON), Baseline v3 + Prompt 7.4 Audit | Conditional (Manufacturing tolerances, supplier quotes) | **Gate 7:** Design Freeze, CAD/BOM Verification & Controls/3D Handoff |

---

## Section 3: Step-by-Step Playbook (Stages 1 to 7)

### Stage 1: Mission, Regulations & Reference Corpus Setup

#### Objective & Tools
Define the operating domain, synthesize homologation constraints, capture the weighted mission duty cycle, cooling jacket radial allowance, cold/hot ambient extremes, and inverter DC-bus envelope, and organize the reference corpus under `docs/references/` (Git-tracked folders, assumption specs, and `references_links.yaml`; local gitignored PDFs).  
*Primary Tools:* Antigravity (Web Search + Local PDF Reading), `EM-Design-Workflow/standards_and_regs/`, `scripts/init_project.py`.  
*Workspace Note:* Bootstrap the project repo on Day 1 (`scripts/init_project.py --target ../<project-repo> --project-name <Project_Name> --init-git`, with no `--materials` yet or `--all-materials`) and run Stages 1–7 in one Antigravity workspace. Drop new PDFs into `docs/references/inbox/` and run `python3 scripts/ingest_references.py` (use `--reject` to retire one).

#### Step-by-Step Actions
1. **[Human or AI-agent-assisted]** Bootstrap the project repo on Day 1 using `scripts/init_project.py`, then fill in `docs/mission_brief.md` (and check progress anytime with `python3 scripts/status.py`).
2. **[Prompt 1.1]** Run `docs/workflow/prompts/1.1_mission_discovery.md` (say `"Run Prompt 1.1"` or `/prompt-1-1`) to identify applicable regulatory bodies, chassis packaging constraints (package OD vs. housing/jacket wall), cold ambient floor (`t_ambient_min_c`), inverter DC-link voltage bounds (`V_dc_min` sag, `V_dc_nom`, `V_dc_max`), base/peak speeds, duty-cycle thermal boundaries, and the *Pre-Gate 1 Open-Decisions & Missing-Inputs Table*.
3. **[Human or AI-agent-assisted]** Gather primary, authoritative PDFs (checking `EM-Design-Workflow/standards_and_regs/` first) via `docs/references/inbox/`, and handle missing proprietary inputs:
   - Agent downloads publicly available PDFs on the Prompt 1.1 list into `docs/references/inbox/`; the user drops paywalled standards (e.g., licensed IEC/ISO), proprietary OEM specs, or customer duty-cycle profiles into `docs/references/inbox/` too.
   - Agent runs `python3 scripts/ingest_references.py` to verify, rename, file each PDF into `docs/references/regulations/` or `docs/references/datasheets/`, update `docs/references/references_links.yaml`, and verify `tests/test_references_links.py`.
   - When proprietary subsystem specs (e.g., RESS/battery pack, inverter interface, or duty cycle) are unavailable, instruct the agent to **draft a structured baseline interface specification** in `docs/references/assumptions/` (explicitly tagged `[Engineering Assumption — Gate 1]`) for human review and sign-off.
4. **[Prompt 1.2]** Instruct Antigravity to read active files in `docs/references/regulations/` and `docs/references/assumptions/` directly (ignoring `docs/references/rejected/`) and compile the citation-backed Regulatory Compliance Matrix (`filename + article/section + page`).
5. **[Prompt 1.3]** Instruct Antigravity to write `docs/Baseline_Requirements_Master.md` (v1) directly in place (using the pre-scaffolded `docs/Baseline_Requirements_Master.md` structure).
6. **[Human action]** Gate 1 gap closure & corpus hygiene: verify every `NOT DEFINED IN SOURCES` item in Sections 2–4 is resolved (either by adding the missing PDF and refreshing Prompts 1.2–1.3, or via a signed-off `[Engineering Assumption — Gate 1]` file in `docs/references/assumptions/`). Leave **internal engineering decisions** (`ucg_safe_state`, phase count, cooling architecture, topology, sensor) unresolved in **Appendix A** for Stage 2 / Gate 2. Move any superseded drafts into `docs/references/rejected/`.

**SEARCH TRIGGER:** Pause when specific metrics are missing from local libraries: official regulatory PDF updates, RESS/battery voltage vs. SOC sag limits, base/peak/overspeed targets, cold ambient floor `t_ambient_min_c`, weighted drive/regen duty-cycle operating points, vehicle mass-loss equivalence (`kg/kW`), package OD vs. housing thickness, and banned-material clauses.

#### Exact Copy-Paste Prompts

```text
# Prompt 1.1: Antigravity - Mission & Boundary Discovery
Act as a principal electric powertrain engineer supporting an experienced machine-design peer. We are initiating the specification of a radial-flux permanent magnet synchronous machine (PMSM). Skip textbook explanations and focus strictly on project-specific discovery for the mission defined in docs/mission_brief.md.

Read docs/mission_brief.md first. If docs/mission_brief.md is missing or still contains unfilled <...> / ___ placeholders on required (non-optional) fields, pause and ask the user to fill in those mission details before running web discovery (ignore lines marked Optional).

Use live web search to deliver three concise, actionable outputs:
1. Primary Standards & Regulatory PDF Acquisition List (for Stage 1 Step 3 collection into docs/references/inbox/):
   - Table of exact official document titles, standard/regulation IDs, latest editions, public download links where available, and search queries covering: (a) sector/homologation rules, (b) HV insulation & SiC/PWM PDIV (e.g., IEC 60034-18-41, IEC 60664-1), (c) cooling/hazardous-material restrictions, and (d) overspeed containment & mechanical safety. Flag paywalled/licensed docs requiring manual download.
2. Application-Specific Quantitative Boundary Estimates (raw SI units alongside practical equivalents):
   - Realistic mission-specific bounds and benchmarks for: speed envelope (base, max, overspeed factor), low-SOC DC-bus sag floor (v_dc_bus_min_v) vs. SVPWM modulation ceiling, cold-soak floor (t_ambient_min_c), operating_altitude_m, housing/cooling-jacket radial allowance (stator_housing_radial_thickness_m) inside package OD, non_active_axial_allowance_m, mechanical_airgap_min_m, representative weighted mission duty-cycle operating points (drive & regen summing to 1.0), and vehicle-level mass_equivalence_kg_per_kw_loss & housing_mass_overhead_ratio.
3. Pre-Gate 1 Open-Decisions & Missing-Inputs Table:
   - Separate external/regulatory PDF-sourced hard limits from internal engineering decisions (UCG safe-state strategy, phase count, cooling architecture, sensor/position feedback) and flag any missing customer/vehicle inputs to resolve before Gate 1 (noting which can be drafted as [Engineering Assumption — Gate 1] baseline specs under docs/references/assumptions/).
   - Put any new PDF in docs/references/inbox/ and run `python3 scripts/ingest_references.py`; use `--reject` to retire one.
Save these three outputs to docs/stage_outputs/1.1_mission_discovery.md.
```

```text
# Prompt 1.2: Antigravity - Grounded Regulatory Compliance Matrix Extraction
Read strictly the active source files inside docs/references/regulations/ and docs/references/assumptions/ (ignore docs/references/rejected/ completely). Use targeted PDF/text reading so large standards are cited accurately without guessing.

Extract a comprehensive Regulatory and Operating Compliance Matrix as a Markdown table with the following columns:
- Constraint ID
- System Parameter / Domain
- Regulatory / Engineering Limit (Exact Value and Units)
- Permissible Exceptions or Conditions
- Document Source & Article/Page Citation (exact filename + article/section + page)

You must explicitly verify and extract requirements regarding:
1. Base speed, maximum operating rotational speed (RPM), overspeed test factor, and rotor tip speed limits.
2. Inverter DC-link operating voltage ceiling, nominal voltage, low-SOC minimum voltage under load, phase/HV isolation/PDIV floor, operating_altitude_m (Paschen derating), and UCG safe-state rules.
3. Minimum lamination thickness floor for electrical steels (e.g., anti-exotic material clauses) and magnet lamination/segmentation rules.
4. Permanent magnet and composite material restrictions (e.g., banned heavy rare earths, modulus/density caps, cost-cap rules).
5. Phase-count limits, rotor position sensor rules, and non-variable-inertia / rotational inertia rules (if applicable).
6. Thermal cooling medium bans (e.g., phase-change cooling, fluorinated fluids), maximum inlet fluid temperatures, and cold-soak minimum ambient temperature (t_ambient_min_c).
7. Maximum active/total mass, mass declaration tolerance (±%), maximum axial length, non_active_axial_allowance_m, package outer diameter (and cooling jacket/housing radial allowance), mechanical_airgap_min_m, continuous/peak drive & regen power, power measurement plane (power_measurement_plane: shaft, dc_bus, or ress + efficiency_est), peak regen bus voltage (v_dc_bus_regen_v), mission duty-cycle points, mass_equivalence_kg_per_kw_loss, and housing_mass_overhead_ratio.

Do not extrapolate or invent values. Tag items sourced from baseline assumption files as [Engineering Assumption — Gate 1]. If a parameter is unspecified in the active sources, mark it explicitly as "NOT DEFINED IN SOURCES". Put any new PDF in docs/references/inbox/ and run `python3 scripts/ingest_references.py`; use `--reject` to retire one.
```

```text
# Prompt 1.3: Antigravity - Draft Initial Baseline_Requirements_Master (v1)
Based strictly on the verified Regulatory Compliance Matrix and the active files in docs/references/regulations/ and docs/references/assumptions/ (ignoring docs/references/rejected/), write or update docs/Baseline_Requirements_Master.md directly in place using the exact section structure below (preserving the pre-scaffolded docs/Baseline_Requirements_Master.md section structure; reserve Sections 5-7 as placeholder headings for Stages 2, 3, and 7).

Structure the document as follows:
1. Governance & Source Precedence (reproduce these fixed workflow rules verbatim — they are project governance, not extracted from regulatory PDFs):
   - Document Status: Baseline v1 (Stage 1 Complete)
   - Living Specification: Records qualitative requirements, trade-off rationale, and citations.
   - Source Precedence: 1. Baseline_Requirements_Master -> 2. Official Technical Regulations & Customer Specs -> 3. Verified Supplier Datasheets.
   - Frozen Execution Contract: Local Python sizing, LPTN, and FEA tools read strictly from config/design_requirements.json (Schema v2.3, raw SI units) and data/materials/.
2. Operating Domain, Mission Duty Cycle & Inverter Interface (strictly from active docs/references/; mark unspecified items "NOT DEFINED IN SOURCES" and tag assumption-backed items [Engineering Assumption — Gate 1]): Homologation limits, base speed, maximum rotational speed (RPM), overspeed factor, cold-soak ambient floor (t_ambient_min_c), operating_altitude_m, continuous/peak drive & regen power targets, power_measurement_plane (shaft | dc_bus | ress) and efficiency_est, peak pulse duration, weighted operating points table (| Point ID | Speed (RPM) | Torque (Nm) | Weight | Mode |, weights summing to 1.0), mass_equivalence_kg_per_kw_loss, inverter DC-bus window (min under load, nominal, v_dc_bus_regen_v, max), UCG safe-state strategy, PDIV floor, optional inverter loss parameters, cooling medium restrictions, and the `yaml feasibility-screen` fenced block in raw SI units (read by scripts/feasibility_screen.py).
3. Physical Packaging Envelope: Maximum package outer diameter, housing/jacket radial thickness allowance, maximum active core OD, maximum axial package length, non_active_axial_allowance_m, mechanical_airgap_min_m, maximum active mass, housing_mass_overhead_ratio, and mass declaration tolerance (±%).
4. Regulatory Compliance Matrix (Stage 1): Complete Markdown table with columns | Constraint ID | System Parameter / Domain | Exact Limit & Units | Exceptions / Conditions | Source & Citation |.
5. Locked Materials & Radial-Flux Topology (Stage 2 - Baseline v2): Placeholder heading only — "[Reserved for Stage 2 / Gate 2 lock]".
6. Worst-Case Fault & Demagnetization Matrix (Stage 3): Placeholder heading only — "[Reserved for Stage 3 fault matrix]".
7. Design Freeze Summary (Stage 7 - Baseline v3): Placeholder heading only — "[Reserved for Stage 7 / Gate 7 freeze]".
Appendix A. Open Design Parameters for Stage 2: Explicitly list all unconstrained radial-flux parameters requiring topology trade-offs and material selection at Gate 2.

Do not extrapolate values. Ensure every quantitative constraint contains its exact filename + article/section + page citation. After writing Baseline v1, run `python3 scripts/feasibility_screen.py --mode gate1 --write-default` to generate docs/stage_outputs/feasibility_screen_gate1.md before Gate 1 freeze. Put any new PDF in docs/references/inbox/ and run `python3 scripts/ingest_references.py`; use `--reject` to retire one.
```

**DECISION GATE 1:** Review the Regulatory Compliance Matrix and `docs/Baseline_Requirements_Master.md` (v1). Confirm all non-negotiable regulatory constraints and Gate 1 mission/packaging/DC-bus inputs are resolved (either citation-backed from `docs/references/regulations/` or explicitly signed off as `[Engineering Assumption — Gate 1]` in `docs/references/assumptions/`, with zero unresolved Gate 1 `NOT DEFINED IN SOURCES` blanks). Confirm internal engineering choices (`ucg_safe_state`, phase count, cooling architecture, topology, sensor) are parked in Appendix A for Stage 2, and superseded drafts are moved to `docs/references/rejected/`. Sign off before material assignment.

---

### Stage 2: Material Selection & Radial-Flux Topology Trade-Offs

#### Objective & Tools
Select the stator electrical steel, rotor core/hub & shaft geometry/materials, permanent magnet grade (and axial segmentation), stator phase count & winding connection (`star_isolated` vs. `star_grounded` vs. `delta`, parallel paths), radial-flux rotor type (`radial_inner_rotor` vs. `radial_outer_rotor`; Surface SPM vs. IPM), containment sleeve (only for inner-rotor SPM), conductor technology, insulation/PDIV system, and cooling architecture.  
*Primary Tools:* Antigravity (Web Search + Local PDF Reading), `EM-Design-Workflow` (`data/materials/catalog.yaml`, `datasheets/`, `scripts/init_project.py`).

#### Step-by-Step Actions
1. **[Local Check / AI agent]** Inspect `docs/workflow/catalog_summary.md` (the project's pinned catalog listing; run `python3 scripts/lock_materials.py list` to refresh from upstream) to identify already-curated PDFs and digitized SI CSVs.
2. **[Prompt 2.1]** Run `docs/workflow/prompts/2.1_material_discovery.md` (`"Run Prompt 2.1"` or `/prompt-2-1`) only for candidate materials, rotor shaft/hub alloys, sleeve composites, or conductor/insulation datasheets not yet listed as covered in `docs/workflow/catalog_summary.md`.
3. **[Human or AI-agent-assisted]** Acquire any missing official manufacturer engineering PDFs into `docs/references/inbox/` and run `python3 scripts/ingest_references.py` (and log reusable public supplier PDFs upstream by dropping them into `EM-Design-Workflow/datasheets/inbox/` and running `python3 scripts/add_datasheet.py`), flagging only portal-gated/NDA datasheets for manual download:
   - Stator Steels: Thin-gauge Si-Fe (0.05–0.20 mm, e.g., JFE Super Core, NO10/NO20) vs. Co-Fe (`VACODUR 49`, `VACOFLUX 48`, `Hiperco 50`).
   - Rotor Core & Shaft: High-yield electrical steel (`VACODUR 49` / high-strength Si-Fe) vs. non-magnetic Ti/steel hub + solid or hollow cooling-bore shaft (`shaft_inner_diameter_m`, `shaft_outer_diameter_min_m`).
   - Permanent Magnets: High-temp GBD NdFeB (`VACODYM`, `N42EH`/`N48UH`) vs. Sm2Co17 (`Arnold RECOMA 35E`, `VACOMAX`).
   - Rotor Sleeve (inner-rotor SPM only; `null` for IPM or outer-rotor): Filament-wound CFRP (`Torayca T1000G/T1100G` laminate properties + matrix `T_g` + hoop CTE) vs. `Ti-6Al-4V` or `Inconel 718`.
   - Conductors & Insulation: Compacted/profiled Litz (`Pack RUPALIT Profile`, `Elektrisola`) vs. PEEK/PAI rectangular hairpin (`Essex HVWW`), plus `Nomex 410` / `Kapton CR` PDIV under SiC `dV/dt`, `winding_connection`, and `parallel_paths_max`.
4. **[Prompt 2.2]** Execute the Antigravity Material & Radial-Flux Topology Trade-Off Brief over active files in `docs/references/{regulations,assumptions,datasheets}/`.
5. **[Prompt 2.3]** Patch `docs/Baseline_Requirements_Master.md` Section 5 directly in place to Baseline v2 (raw SI units + `catalog_id`).
6. **[Human or AI-agent-assisted]** Retire rejected candidate datasheets with `python3 scripts/ingest_references.py --reject <path>` and lock final selected materials into `library_lock.json` via:
   `python3 scripts/lock_materials.py set <ids...>` (or upstream `python3 scripts/init_project.py --target ../<project-repo> --update-materials --materials <ids...> [--standards <ids...>]`).
   *(Optional `--standards` applies only when standards are registered in `catalog.yaml`; omitting it carries over any previously locked standards. For older projects, see [Migrating projects bootstrapped before v2.3](../../README.md#migrating-projects-bootstrapped-before-v23).)*

**SEARCH TRIGGER:** Pause if candidate materials lack datasheet coverage in `EM-Design-Workflow/datasheets/`: (1) B-H saturation profiles beyond 1.8 T and core loss build/edge-effect factors, (2) rotor core/hub yield strength, Young's modulus, and CTE, (3) 2nd-quadrant demag curves across `t_ambient_min_c` to `t_magnet_max_c`, (4) **composite laminate** hoop allowable stress, modulus, and hoop CTE for inner-rotor SPM sleeves (never substitute bare fiber strand tensile strength), or (5) PDIV / corona endurance under SiC PWM `dV/dt`.

#### Exact Copy-Paste Prompts

```text
# Prompt 2.1: Antigravity - Gap-Filling Material & Datasheet Discovery
Act as a senior materials and electric machine engineer. We already maintain a curated, digitized library of supplier PDFs and SI CSVs cataloged in docs/workflow/catalog_summary.md (pinned from EM-Design-Workflow). Query ONLY for candidate materials, missing curve regimes, or ancillary components NOT yet covered by our curated library for this specific project.

Before searching, read these two local project files directly:
- Locked Stage 1 Constraints: docs/Baseline_Requirements_Master.md (Sections 2–4 and Appendix A: banned materials, min lamination thickness, t_ambient_min_c..T_max, V_dc_max/PDIV, cooling restrictions, speed/tip-speed class)
- Already Covered Material Set: docs/workflow/catalog_summary.md (treat every entry listed there as already covered; optionally check live upstream additions with `python3 scripts/lock_materials.py list`)

Using live web search, provide gap-filling candidate options, missing technical parameters, and exact official PDF datasheet search queries across all 6 subsystem categories (omitting textbook comparisons of grades already listed as covered above):
1. Stator & Rotor Electrical Steel: Missing high-frequency core-loss (>1 kHz), stacking factor (k_st), electrical resistivity, yield/modulus/CTE, or thin-gauge (<min_steel_lamination_thickness_m compliant) grades.
2. Rotor Hub, Shaft, Housing Alloys & Hybrid Bearings: Non-magnetic/magnetic hub yield/modulus/CTE, hollow-bore shaft alloys (ultimate/yield strength, density, modulus), housing alloy (CTE, yield strength), and ceramic-ball hybrid bearing DN, radial stiffness, and L10h data.
3. Permanent Magnets: Missing Br/HcJ/H_k (90% J_r) & IEC H_D5 (95% J_r) across t_ambient_min_c..T_max, recoil permeability mu_r, resistivity, and anisotropic CTE/strength properties.
4. Rotor Containment Sleeve (if radial_inner_rotor + spm_*; skip if IPM or outer-rotor): Finished composite laminate (NEVER bare fiber) hoop & radial allowable stress, hoop/radial modulus, hoop/radial CTE, cure_temp_c, max T_g, and electrical resistivity.
5. Conductors, Insulation (PDIV) & Magnet Bonding Adhesives: Strand/bar sizing, net k_cu, corona/PDIV endurance under dV/dt, and high-Tg adhesive lap-shear retention at t_ambient_min_c and T_max.
6. Coolants & Power Electronics (SiC/IGBT): Temperature-tabulated fluid properties (density, cp, dynamic viscosity, thermal conductivity) + bulk boiling & wall-film coking limits, plus candidate inverter module R_DS,on(Tj), E_sw(V,I), R_th_jc/R_th_cf, and short-circuit SOA.

Save the gap-filling discovery output to docs/stage_outputs/2.1_material_discovery.md. Put any new PDF in docs/references/inbox/ and run `python3 scripts/ingest_references.py`; use `--reject` to retire one.
```

```text
# Prompt 2.2: Antigravity - Material & Radial-Flux Topology Trade-Off Brief
Based exclusively on active source files in docs/references/regulations/, docs/references/assumptions/, and docs/references/datasheets/ (ignoring docs/references/rejected/), generate a formal Material Selection and Radial-Flux Rotor Topology Trade-Off Brief structured into the following six sections:

1. Regulatory & Homologation Gate
Confirm whether any candidate material (Co-Fe alloys, Sm2Co17, CFRP modulus/density, cooling fluids) violates explicit material bans, minimum lamination thickness floors, or cost-cap clauses. Cite exact articles.

2. Stator Core, Rotor Hub/Shaft, Housing & Bearings Trade-Off
Evaluate stator thin-gauge Si-Fe vs. Cobalt-Iron (B_sat, reference loss W/kg, stacking factor B_steel = B_gross / k_st, punching/EDM build factor, resistivity, brittleness, cost), verify digitized curve availability (`status: csv_digitized` `*_bh.csv` and `*_core_loss.csv` covering `f_e,max = p * N_max / 60`; PWM-carrier loss is handled in Stage 6 — flag any missing/out-of-range curve to digitize upstream before Gate 2 sign-off), select candidate rotor core/hub & shaft materials (magnetic vs. non-magnetic, yield/ultimate strength, Young's modulus, CTE, solid vs. hollow shaft geometry), and identify candidate housing alloy (CTE, yield strength) and bearing constraints (L10h, DN, stiffness).

3. Rotor Magnet Alloy & Adhesive Trade-Off: High-Temp NdFeB vs. Sm2Co17 (RECOMA 35E)
Evaluate Br, HcJ, and H_k / H_D5 across cold (t_ambient_min_c) and hot (180-250 °C) extremes, cold UCG back-EMF spike vs. hot irreversible demagnetization knee margin, verify `status: csv_digitized` 2nd-quadrant `*_demag.csv` covers both `t_ambient_min_c` and `t_magnet_max_c` (flag any gap to digitize upstream before Gate 2 sign-off), recoil_permeability_mu_r, electrical resistivity, axial lamination / circumferential segmentation for eddy-current control, differential CTE, and magnet adhesive Tg / hot-cold shear retention.

4. Radial-Flux Topology Recommendation: Inner-Rotor vs. Outer-Rotor; Surface Halbach/Radial SPM vs. Interior V/Delta/Flat IPM
Run `python3 scripts/feasibility_screen.py --mode gate2 --write-default` first and explicitly cite its `m in {3, 6} x {ASC, AOC/policy} x {SPM, IPM xi=1.4/1.8/2.5}` feasibility table and `p_max` / `f_e,max` output (checking core-loss CSV coverage up to `f_e,max`). Compare air-gap shear stress / torque density, rotor eddy-current management, saliency/field-weakening CPSR, UCG back-EMF vs. cold ASC fault current, axial step-skew (axial_skew_steps), and structural containment (CFRP sleeve dual-extreme cold/hot preload & cure_temp_c for inner-rotor SPM vs. outer-rotor steel ring vs. IPM steel bridges) at overspeed.

5. Phase-Count, Winding Connection & Inverter Architecture Trade-Off: 3-Phase vs. Asymmetric 6-Phase (Dual 3-Phase, 30° Shift)
Cite the `scripts/feasibility_screen.py` matrix from §4 to justify phase count (`m = 3` vs. `6`), safe-state, and rotor saliency. Lock the Gate 2 **ASC policy** (`asc_policy`: `sustained` requiring coldest `I_ch <= i_phase_cont_arms`, OR `time_limited` with `asc_current_limit_arms` and `asc_duration_s` = deceleration time until cold `E_ll_pk <= v_dc_bus_max_v`, after which AOC is safe). Evaluate regulatory legality, DC-link capacitor mass savings via interleaved PWM, 5th/7th MMF harmonic cancellation, SiC current splitting, winding_connection (star_isolated to block zero-sequence currents vs. delta), parallel_paths_max symmetry, and added busbar/sensor/control complexity. Reconcile Gate 1 `[Engineering Assumption — Gate 1]` `i_phase_max_arms` / `i_phase_cont_arms` against the locked power-module datasheet's actual AC/switching thermal SOA (`R_DS,on(Tj)`, `E_sw`, `f_sw`, `R_th,jf`, `T_j,max` — never equating static DC `I_D` to `A_rms` or comparing to `i_ref_a`) and sanity-check two-point `(base_speed_rpm, peak_active_power_w, I_max)` ↔ `(max_operating_speed_rpm, continuous_active_power_w, I_cont)` reachability at `V_dc_min` (and regen at `v_dc_bus_regen_v`).

6. Winding, Conductor, Insulation (PDIV) & Cooling Trade-Off: Compacted Litz vs. Hairpin vs. Stranded
Evaluate coils_per_slot_layers (1 vs. 2), net k_cu (after slot liner, separator, wedge, cooling channel), high-frequency k_AC = R_AC / R_DC, end-winding overhang vs. stack length budget, SiC dV/dt PDIV margin, stator bore oil-containment sleeve (if direct oil), and cooling architecture (jacket vs. end-winding spray vs. direct in-slot oil) allowable current density, bulk/wall-film temperature limits, and hotspot margin.

Conclude with a clear Primary Recommendation and Fallback Recommendation. Support every claim with an explicit citation. Save the Trade-Off Brief to docs/stage_outputs/2.2_material_topology_brief.md. Put any new PDF in docs/references/inbox/ and run `python3 scripts/ingest_references.py`; use `--reject` to retire one.
```

```text
# Prompt 2.3: Antigravity - Update Baseline_Requirements_Master (v2) Section 5
Based on the decisions in the Material Selection and Radial-Flux Topology Trade-Off Brief and the active manufacturer datasheets in docs/references/datasheets/, update Section 5 of docs/Baseline_Requirements_Master.md directly in place to Baseline v2. Convert EVERY numerical value to raw SI units (m, kg, s, A, T, Pa, K/degC, W, Hz, Ohm*m) and record the matching EM-Design-Workflow catalog_id (or null if externally sourced).

Include:
1. Locked Radial-Flux Machine Topology: flux_direction (radial_inner_rotor or radial_outer_rotor), rotor_type (spm_halbach | spm_radial | ipm_v | ipm_delta | ipm_flat), winding_type (distributed | fractional_slot_concentrated), axial_skew_steps (1 if unskewed), and total_skew_angle_mech_deg.
2. Selected Stator Core Alloy: catalog_id, grade_name, lamination_thickness_m, stacking_factor_kst, mass_density_kg_m3, electrical_resistivity_ohm_m, b_saturation_knee_t (lamination B-H saturation knee where incremental permeability rolls off steeply — NOT full saturation polarization J_s at 16-40 kA/m), reference_core_loss (b_peak_t, frequency_hz, loss_w_kg), core_loss_build_factor, and confirmed `status: csv_digitized` B-H & core-loss CSV coverage through `f_e,max = p * N_max / 60` (PWM-carrier loss handled in Stage 6; digitize upstream before Gate 2 sign-off if missing).
3. Selected Rotor Core/Hub, Shaft, Housing & Bearings: catalog_id, core_material_name, is_magnetic, mass_density_kg_m3, yield_strength_pa, youngs_modulus_pa, cte_per_k; shaft_material_name, shaft_mass_density_kg_m3, shaft_youngs_modulus_pa, shaft_yield_strength_pa, shaft_ultimate_strength_pa, shaft_inner_diameter_m, shaft_outer_diameter_min_m, overhang_length_m, bearing_span_m, bearing_radial_stiffness_n_m, bearing_min_l10h_hours, housing_material_name, housing_cte_per_k, housing_yield_strength_pa, and sc_mech_safety_factor_min.
4. Selected Rotor Magnet Alloy: catalog_id, grade_name, mass_density_kg_m3, remanence_br_20c_t, coercivity_hcj_20c_a_m, t_magnet_max_c, remanence_br_tmax_t, coercivity_hcj_tmax_a_m, knee_field_hk_tmax_a_m, recoil_permeability_mu_r, temp_coef_br_pct_per_k, temp_coef_hcj_pct_per_k, electrical_resistivity_ohm_m, max_continuous_temp_c, axial_segment_length_m, youngs_modulus_pa, cte_parallel_per_k, cte_perp_per_k, compressive_strength_pa, flexural_strength_pa, and confirmed `status: csv_digitized` demag CSV coverage across `t_ambient_min_c` and `t_magnet_max_c` (digitize upstream before Gate 2 sign-off if missing).
5. Selected Rotor Sleeve Material (required for radial_inner_rotor + spm_*; null for IPM or radial_outer_rotor): catalog_id, material_type, mass_density_kg_m3, allowable_hoop_stress_pa (laminate allowable, NOT bare fiber), youngs_modulus_hoop_pa, cte_hoop_per_k, youngs_modulus_radial_pa, cte_radial_per_k, allowable_radial_tensile_stress_pa, electrical_resistivity_hoop_ohm_m, cure_temp_c, max_operating_temp_c (>= t_magnet_max_c), safety_factor_min, and radial_thickness_m (or null if swept in Stage 5).
6. Locked Phase-Count & Inverter Interface: num_phases (3 or 6), winding_set_shift_deg (0 or 30), DC-bus window (incl. v_dc_bus_regen_v), SVPWM inverter_modulation_index_max, min_pwm_to_fund_ratio, base_speed_control_mode (mtpa or early_fw_waiver with explicit rationale), ucg_safe_state (active_short_circuit vs. active_open_circuit), asc_policy (sustained vs. time_limited), asc_current_limit_arms, asc_duration_s, pdiv_min_v_pk, max_voltage_overshoot_factor, min_power_factor_rated, and optional inverter_loss_model (incl. r_th_jf_per_switch_k_w, t_j_max_c).
7. Locked Winding, Conductor, Insulation & Cooling Architecture: conductor_type, winding_connection, coils_per_slot_layers (1 or 2), parallel_paths_max, strand_or_bar_height_m, slot_liner_thickness_m, phase_separator_thickness_m, wedge_height_m, packing_efficiency_max, end_winding_overhang_est_m, max_current_density_a_m2, max_peak_current_density_a_m2, in_slot_cooling_area_fraction, stator_bore_sleeve_thickness_m, cooling_method, coolant_type, coolant_inlet_temp_c, coolant_flow_rate_m3_s, coolant_specific_heat_j_kgk, coolant_density_kg_m3, coolant_max_bulk_temp_c, coolant_max_wall_film_temp_c, insulation_temp_class_c, max_winding_hotspot_c, max_bearing_temp_c, and max_adhesive_tg_c.
8. Traceable Citations: Exact datasheet page/table citations for every value.

Every number must be citation-backed and in raw SI units. Put any new PDF in docs/references/inbox/ and run `python3 scripts/ingest_references.py`; use `--reject` to retire one. Do not output conversational filler.
```

**DECISION GATE 2:** Lock radial-flux topology (`flux_direction`, `rotor_type`, `winding_type`), stator steel, rotor core & hollow/solid shaft, magnet grade, sleeve (if inner-rotor SPM; `null` for IPM or outer-rotor), phase count & `winding_connection`, UCG safe-state, conductor/PDIV insulation, and cooling architecture. Verify `status: csv_digitized` curve coverage upstream before sign-off: core alloy B-H & core-loss CSVs covering `f_e,max = p * N_max / 60` (PWM-carrier loss handled in Stage 6), and magnet 2nd-quadrant demag CSV covering both `t_ambient_min_c` and `t_magnet_max_c`. Update `Baseline_Requirements_Master` to v2.

---

### Stage 3: Fault Envelope & Spec Freeze

#### Objective & Tools
Define worst-case electromagnetic and thermal fault load cases (distinguishing `fixed_vector` corners from `solve_transient_ode` short-circuit faults whose true peak currents and peak transient torques `T_sc_pk` depend on Stage 6 FEA `ψ_d, ψ_q`), verify `docs/references/` corpus hygiene, write and validate frozen v2.3 `config/design_requirements.json` in raw SI units, and verify the pinned material lock (`library_lock.json`) from `EM-Design-Workflow`.  
*Primary Tools:* Antigravity, `EM-Design-Workflow` (`scripts/init_project.py`), Terminal / Python.

#### Step-by-Step Actions
1. **[Prompt 3.1]** Instruct Antigravity to construct the Demagnetization and Fault Test Matrix in `docs/Baseline_Requirements_Master.md` Section 6 using **amplitude-invariant Park peak currents** (`i_d_pk_a`, `i_q_pk_a`) seeded from the inverter peak ceiling for operational corners (`CASE-01` to `CASE-03`, `CASE-06`) and tagging dynamic transient short circuits (`CASE-04`, `CASE-04_COLD`, `CASE-05`, `CASE-05_COLD`, plus `CASE-07` and `CASE-07_COLD` if 6-phase) as `solve_transient_ode`.
2. **[Human or AI-agent-assisted]** Verify reference corpus hygiene: confirm only active specs and selected datasheets remain in `docs/references/{regulations,datasheets,assumptions}/`, with all superseded notes and discarded candidates in `docs/references/rejected/`.
3. **[Prompt 3.2]** Instruct Antigravity to write `config/design_requirements.json` (Schema v2.3, raw SI units) directly on disk and immediately validate it against `config/design_requirements.schema.json` and `src/config_loader.py`.
4. **[Human or AI-agent-assisted]** Finalize the pinned material snapshot and Gate 3 Git commit:
   - If materials or standards changed since Stage 2, run `python3 scripts/init_project.py --target ../<project-repo> --update-materials --materials <ids...> [--standards <ids...>]` (omitting either flag carries over the prior selection).
   - Run `python3 -m pytest` (validating `config/design_requirements.json`, `library_lock.json`, and `docs/references/references_links.yaml`) and create the initial **Gate 3** Git commit.

**SEARCH TRIGGER:** Pause if inverter drive fault behavior, mission duty-cycle operating weights, housing radial thickness, cold ambient floor, or sleeve/hub material CTEs are uncharacterized.

#### Exact Copy-Paste Prompts

```text
# Prompt 3.1: Antigravity - Worst-Case Fault & Demagnetization Test Matrix
Based strictly on docs/Baseline_Requirements_Master.md and active files in docs/references/{regulations,assumptions,datasheets}/ (ignoring docs/references/rejected/), define the complete Demagnetization and Fault Test Matrix and update Section 6 of docs/Baseline_Requirements_Master.md.

Important Stage 3 Boundary: Motor sizing (L_d, L_q, psi_f) has NOT been executed yet; do NOT invent unsized FEA MTPA/FW angles. For "fixed_vector" cases, derive provisional screening vectors strictly from the inverter peak current ceiling I_pk_max = sqrt(2) * i_phase_max_arms so that hypot(i_d_pk_a, i_q_pk_a) <= I_pk_max (and flag them in Notes to be re-anchored from the actual Stage 6 FEA MTPA/FW trajectory). For "solve_transient_ode" cases, set i_d_pk_a and i_q_pk_a to null.

1. Output the Operational Fault Corners in this exact Markdown table format (for Baseline_Requirements_Master Section 6):
   | Case ID | Current Source | i_d_pk_a | i_q_pk_a | T_rotor (°C) | T_stator (°C) | Notes |
   Include ALL mandatory cases:
   - CASE-01 (fixed_vector): Peak Transient Motoring at low-SOC V_dc_min / I_pk_max (seed [0, +I_pk_max] for SPM, or [-I_pk_max*sin(beta), +I_pk_max*cos(beta)] with provisional beta = 25-35 deg for IPM; rotor at t_magnet_max_c).
   - CASE-02 (fixed_vector): Maximum Regeneration / Dynamic Braking at I_pk_max (seed [0, -I_pk_max] for SPM, or [-I_pk_max*sin(beta), -I_pk_max*cos(beta)] for IPM; rotor at t_magnet_max_c).
   - CASE-03 (fixed_vector): Deep Field-Weakening / Maximum Overspeed at N_max * overspeed_factor (pure opposing d-axis ceiling [-I_pk_max, 0]; rotor at t_magnet_max_c).
   - CASE-04 / CASE-04_COLD (solve_transient_ode, null / null): Symmetrical 3-Phase Short Circuit / ASC Transient from overspeed at BOTH t_magnet_max_c (worst demag) AND t_ambient_min_c (worst cold I_sc_pk and T_sc_pk via lower R_Cu and higher Br).
   - CASE-05 / CASE-05_COLD (solve_transient_ode, null / null): Asymmetrical 2-Phase / Line-to-Line Short Circuit from overspeed at BOTH t_magnet_max_c AND t_ambient_min_c (worst-case inception angle solved in Stage 6).
   - CASE-06 (fixed_vector): Combined Tooth-Tip Saturation Harmonic (with k_st correction) + High-Temperature Opposing Peak Current (e.g., [-I_pk_max*sin(45 deg), +I_pk_max*cos(45 deg)] or [-I_pk_max, 0]; rotor at t_magnet_max_c).
   - CASE-07 / CASE-07_COLD (Mandatory if num_phases == 6, solve_transient_ode, null / null): Single-Channel 3-Phase Short Circuit (one star shorted while second star remains open or active) at BOTH t_magnet_max_c AND t_ambient_min_c.
2. Segment Stress Rules:
   - Identify localized corner monitoring zones (Halbach radial vs. azimuthal transitions, or IPM pole tips/bridges) where armature demagnetizing fields concentrate.
3. Element-Level FEA Pass/Fail Criteria:
   - State minimum allowable local B_parallel and maximum opposing H_opposing relative to IEC H_D5 (95% J_r) / knee_field_hk_tmax_a_m (90% J_r) at t_magnet_max_c from the ingested magnet datasheet.
```

````text
# Prompt 3.2: Antigravity - Write & Validate Frozen SI Config (Schema v2.3)
Strict Source Precedence: 1. docs/Baseline_Requirements_Master.md 2. Active docs/references/{regulations,assumptions}/ 3. Active docs/references/datasheets/ (ignore docs/references/rejected/).

Write config/design_requirements.json directly on disk following the Schema v2.3 contract below (additionalProperties: false) and immediately validate it with `python3 scripts/validate_config.py` (which enforces Schema v2.3, SI unit plausibility, and zero-geometry Gate 3 physics feasibility pre-checks) and `python3 -m pytest`. All numeric values MUST be raw SI units (m, kg, s, A, T, Pa, K/degC, W, Hz, Ohm*m).
Use amplitude-invariant Park peak currents (i_d_pk_a, i_q_pk_a) and SVPWM-normalized modulation index (V_ll_pk = m_i * V_dc, linear max 1.0, six-step ceiling 1.1027).

Include these 12 required top-level keys (plus optional "library_provenance" and optional v2.3 multi-physics fields):
0. Optional "library_provenance": upstream_repo ("EM-Design-Workflow"), upstream_commit_sha, library_lock_file ("library_lock.json").
1. "project_metadata": project_name, version, schema_version ("2.3"), status ("FROZEN_BASE"), timestamp_utc.
2. "machine_topology": flux_direction ("radial_inner_rotor" | "radial_outer_rotor"), rotor_type ("spm_halbach" | "spm_radial" | "ipm_v" | "ipm_delta" | "ipm_flat"), winding_type ("distributed" | "fractional_slot_concentrated"), optional axial_skew_steps (>= 1), optional total_skew_angle_mech_deg.
3. "regulatory_envelope": max_outer_diameter_m, stator_housing_radial_thickness_m, max_axial_length_m, max_active_mass_kg, base_speed_rpm, max_operating_speed_rpm, overspeed_factor, t_ambient_min_c, optional t_ambient_max_c, min_steel_lamination_thickness_m, mechanical_airgap_min_m, banned_materials, optional non_active_axial_allowance_m, optional operating_altitude_m.
4. "duty_cycle_and_objectives": continuous_active_power_w, peak_regen_power_w, peak_pulse_duration_s, operating_points (array of {point_id, speed_rpm, torque_nm, weight, mode} with weights summing to 1.0), mass_equivalence_kg_per_kw_loss, housing_mass_overhead_ratio, optional power_measurement_plane ("shaft" | "dc_bus" | "ress"), optional efficiency_est, optional inverter_efficiency_est.
5. "electrical_operating_limits": v_dc_bus_nominal_v, v_dc_bus_max_v, v_dc_bus_min_v, optional v_dc_bus_regen_v, i_phase_max_arms, i_phase_cont_arms, f_switching_pwm_hz, inverter_modulation_index_max (<= 1.103), min_pwm_to_fund_ratio, ucg_safe_state ("active_short_circuit" | "active_open_circuit"), optional base_speed_control_mode ("mtpa" | "early_fw_waiver"), optional asc_policy ("sustained" | "time_limited"), optional asc_current_limit_arms, optional asc_duration_s, pdiv_min_v_pk, peak_active_power_w, num_phases (3 | 6), winding_set_shift_deg, optional max_voltage_overshoot_factor, optional min_power_factor_rated, inverter_loss_model (null or {r_ds_on_ohm, e_sw_total_j_at_ref, v_ref_v, i_ref_a, optional r_th_jf_per_switch_k_w, optional t_j_max_c}).
6. "stator_steel": catalog_id (optional/null), grade_name, lamination_thickness_m, stacking_factor_kst, mass_density_kg_m3, optional electrical_resistivity_ohm_m, b_saturation_knee_t (lamination B-H saturation knee where incremental permeability rolls off steeply, NOT full saturation polarization J_s), reference_core_loss ({b_peak_t, frequency_hz, loss_w_kg}), core_loss_build_factor.
7. "rotor_core_and_shaft": catalog_id (optional/null), core_material_name, is_magnetic (bool), mass_density_kg_m3, yield_strength_pa, youngs_modulus_pa, cte_per_k, shaft_material_name, shaft_youngs_modulus_pa, shaft_yield_strength_pa, shaft_inner_diameter_m, shaft_outer_diameter_min_m, optional bearing_span_m, optional bearing_radial_stiffness_n_m, optional housing_material_name, optional housing_cte_per_k, optional housing_yield_strength_pa, optional shaft_ultimate_strength_pa, optional shaft_mass_density_kg_m3, optional overhang_length_m, optional bearing_min_l10h_hours, optional sc_mech_safety_factor_min.
8. "permanent_magnet": catalog_id (optional/null), grade_name, mass_density_kg_m3, remanence_br_20c_t, coercivity_hcj_20c_a_m, t_magnet_max_c, remanence_br_tmax_t, coercivity_hcj_tmax_a_m, optional knee_field_hk_tmax_a_m, optional recoil_permeability_mu_r, temp_coef_br_pct_per_k, temp_coef_hcj_pct_per_k, electrical_resistivity_ohm_m, max_continuous_temp_c, axial_segment_length_m (number or null), optional youngs_modulus_pa, optional cte_parallel_per_k, optional cte_perp_per_k, optional compressive_strength_pa, optional flexural_strength_pa.
9. "rotor_sleeve": null (if IPM or radial_outer_rotor) OR object with catalog_id (optional/null), material_type, mass_density_kg_m3, allowable_hoop_stress_pa (laminate allowable, NOT bare fiber), youngs_modulus_hoop_pa, cte_hoop_per_k, max_operating_temp_c (>= t_magnet_max_c), safety_factor_min, radial_thickness_m, optional youngs_modulus_radial_pa, optional cte_radial_per_k, optional allowable_radial_tensile_stress_pa, optional electrical_resistivity_hoop_ohm_m, optional cure_temp_c.
10. "winding_and_cooling": conductor_type ("compacted_litz" | "hairpin" | "stranded"), winding_connection ("star_isolated" | "star_grounded" | "delta"), parallel_paths_max (integer or null), strand_or_bar_height_m, slot_liner_thickness_m, phase_separator_thickness_m, wedge_height_m, packing_efficiency_max, end_winding_overhang_est_m, cooling_method, coolant_type, coolant_inlet_temp_c, insulation_temp_class_c, max_winding_hotspot_c, max_current_density_a_m2, optional max_peak_current_density_a_m2, optional in_slot_cooling_area_fraction, optional stator_bore_sleeve_thickness_m (iron-to-rotor gap minus stator_bore_sleeve_thickness_m >= mechanical_airgap_min_m), optional coolant_flow_rate_m3_s, optional coolant_specific_heat_j_kgk, optional coolant_density_kg_m3, optional max_bearing_temp_c, optional max_adhesive_tg_c, optional coolant_max_bulk_temp_c, optional coolant_max_wall_film_temp_c, optional coils_per_slot_layers (1 | 2 | null).
11. "demagnetization_fault_cases": Array of objects (case_id, current_source ["fixed_vector"|"solve_transient_ode"], i_d_pk_a [number|null], i_q_pk_a [number|null], rotor_temp_c, stator_temp_c) for cases 1-6 (or >=7 incl. CASE-07 & CASE-07_COLD if num_phases is 6).
12. "open_parameters_for_sweep": Array of exact dotted variable key strings (e.g., "rotor_sleeve.radial_thickness_m") whose value is null (excluding solve_transient_ode fault currents).

Mandatory config_loader.py Invariant Checklist before emitting JSON:
- Output null ONLY for intentional sweep variables and list their exact dotted keys in "open_parameters_for_sweep".
- operating_points: "drive" requires torque_nm >= 0, "regen" requires torque_nm <= 0, speed_rpm <= max_operating_speed_rpm, and weights sum to 1.0.
- permanent_magnet & faults: remanence_br_tmax_t and coercivity_hcj_tmax_a_m must agree with linear %/100 shifts from 20 °C within 15% / 25% (knee_field_hk_tmax_a_m <= coercivity_hcj_tmax_a_m), and every fixed_vector fault case must obey hypot(i_d_pk_a, i_q_pk_a) <= sqrt(2) * i_phase_max_arms.
- Gate 3 unified physics feasibility checks (`python3 scripts/validate_config.py` and `python3 scripts/feasibility_screen.py --mode gate3`): resolve ALL errors — 0 base-speed MTPA pairs is a hard error unless `base_speed_control_mode: "early_fw_waiver"` has a filled-in `APPROVED` `Early Field-Weakening Waiver Record` (approver, date, rationale) in `docs/Baseline_Requirements_Master.md`; coldest `I_ch(t_ambient_min_c)` / AOC policy violation is a hard error against the locked Gate 2 policy; and every operating point must be simultaneously reachable on the same `(psi_f, L_d, xi)` pair as the corners (using `efficiency_est` and `power_measurement_plane`). Review the reduced-order `M_active` vs. `J_cu,cont` front and every `[WARN]` before Gate 3 freeze. If proven infeasible, follow the Gate-Reopen protocol (`python3 scripts/feasibility_screen.py --mode gate3 --write-conflict`).
````

**DECISION GATE 3:** Verify `config/design_requirements.json` against `design_requirements.schema.json` (v2.3) in raw SI units, confirm every `null` in `open_parameters_for_sweep` is intentional, verify `library_lock.json` matches `EM-Design-Workflow`, confirm Gate 3 feasibility passes (zero errors, reduced-order `M_active` vs. `J_cu,cont` front reviewed), and commit to Git.

> **Gate-Reopen Protocol:** If Gate 3 feasibility proves infeasible: (1) stop at proven infeasibility, (2) run `python3 scripts/feasibility_screen.py --mode gate3 --write-conflict` to write `docs/stage_outputs/feasibility_conflict_<YYYY-MM-DD>.md` with binding constraints and single-parameter relaxations, (3) human chooses the relaxation/waiver/topology change, (4) bump Baseline and config `project_metadata.version`, (5) re-run the screen (`--mode gate2` and `--mode gate3`), (6) verify `scripts/status.py` tracks the reopened gates until marked `**Status:** RESOLVED`, and (7) log the decision in `context/DECISIONS.md`.

> **Gate 1–3 `[Engineering Assumption]` Screening Thresholds:** Canonical values live in `FEASIBILITY_SCREENING_ASSUMPTIONS` (`src/sizing/feasibility.py`) and are emitted at the bottom of every `scripts/feasibility_screen.py` report: `shear_stress_error_pa=200 kPa`, `shear_stress_warn_pa=110 kPa`, `specific_torque_extreme_nm_per_kg=22 N·m/kg`, `specific_torque_high_nm_per_kg=18 N·m/kg`, `spm_xd_pu_warn=0.65 pu`, `split_ratio_inner_rotor_max=0.72`, `split_ratio_outer_rotor_max=0.85`, `heavy_hub_density_kg_m3=6500 kg/m³`, `j_cu_in_slot_oil_upper_a_mm2=38 A/mm²`, `j_cu_spray_oil_upper_a_mm2=28 A/mm²`, `j_cu_water_jacket_upper_a_mm2=22 A/mm²`, `j_cu_forced_air_upper_a_mm2=12 A/mm²`, `j_cu_in_slot_mass_trade_a_mm2=24 A/mm²`, and Ti-6Al-4V hub density via `lookup_titanium_density_kg_m3()` (`catalog.yaml` when ingested, tracked fallback while `status: wanted`).

---

### Stage 4: Antigravity Toolchain & Environment Verification

#### Objective & Tools
Set up an Apple Silicon-native Python engineering environment in the target design repository, enforce local guardrails (`AGENTS.md`, `SKILL.md`), verify the pinned material library, and pass a 2D FEA solver smoke test.  
*Primary Tools:* Antigravity (`agy`), Homebrew, `uv` / `venv`, Python 3.11+, Gmsh, GetDP / ElmerFEM.

#### Step-by-Step Actions
1. **[Human action]** Confirm the project repository (bootstrapped in Stage 1 or finalized in Stage 3 via `scripts/init_project.py`, with Gate 3 commit in place) is open inside Antigravity on macOS with **Agent-Assisted / Plan Review** policy active.
2. **[Prompt 4.1]** Run **Step A (Environment & Asset Audit)** to inspect the macOS ARM64 toolchain, verify `config/design_requirements.json` and `library_lock.json`, and produce the Setup Plan Artifact.
3. **[Human action]** Review and approve the Setup Plan Artifact before any environment installation or file modifications.
4. **[Prompt 4.2]** Execute **Step B (Environment Setup & Smoke Test)** to initialize the local Python virtual environment (`uv`/`venv`), verify/tailor the scaffolded `AGENTS.md`, `SKILL.md`, and `src/` layout (including `src/cad/`), confirm baseline `pytest` passes, and run the shipped Gate 4 smoke suite `pytest tests/test_fea_smoke.py` (`src/fea/toolchain_smoke.py`).

**SEARCH TRIGGER:** Pause only if native Apple Silicon ARM64 binaries for `gmsh`, `getdp`, or `ElmerFEM` encounter dynamic library linking issues. Never introduce Windows-only `FEMM` or `pyfemm`.

#### Exact Copy-Paste Prompts

```text
# Prompt 4.1: Antigravity - Two-Step Environment Audit & Toolchain Initialization
You are configuring a native Apple Silicon (macOS ARM64) radial-flux PM electric machine design repository.
Follow this two-step execution protocol:

========================================
STEP A: ENVIRONMENT & ASSET AUDIT (Generate Plan Only)
========================================
1. Inspect host architecture (verify macOS ARM64 / Apple Silicon).
2. Check availability of CLI and pyproject.toml dependencies:
   - Python 3.11+, uv, pip, pytest, pydantic, numpy, scipy, pyyaml, matplotlib
   - Optional/Stage 6-7 extras: pymoo, meshio, ezdxf, reportlab
   - Homebrew (brew)
   - Open-source FEA tooling: gmsh, getdp, and/or elmerfem (FEMM/pyfemm strictly excluded).
3. Verify config/design_requirements.json (schema v2.3), data/materials/*.csv, and library_lock.json.
4. Output a concise Setup Plan Artifact describing toolchain status, venv manager (uv/venv), chosen 2D FEA solver (Gmsh + GetDP or ElmerFEM), and proposed directory layout.
STOP HERE and await explicit human approval. Saving the plan to docs/stage_outputs/4.1_env_audit_plan.md and recording completion are allowed; make no environment, dependency, or source changes until approval.
```

```text
# Prompt 4.2: Antigravity - Setup Plan Approval & Step B Execution
Setup Plan Approved. Proceed with Step B Execution:
1. Initialize/sync the local Python environment (uv/venv) with all approved dependencies (including extras: fea, opt, cad, report) and verify library_lock.json integrity against data/materials/ and docs/references/.
2. Verify and tailor the bootstrapped repository directory layout: config/, docs/references/, data/materials/, src/ (config_loader.py, config_adapters.py, materials/, sizing/, thermal/, mechanics/, fea/, cad/, postproc/), tests/, and .agents/skills/.
3. Verify/tailor AGENTS.md enforcing strict SI units, dynamic config loading via src/config_loader.py, zero fabricated material curves, active corpus hygiene (docs/references/{regulations,datasheets,assumptions}/, ignoring rejected/) with file+page citations, local-files-only execution during Stages 4-7, and mandatory physical assertion unit tests.
4. Verify/tailor starter SKILL.md defining Gmsh 2D meshing, nonlinear GetDP/ElmerFEM execution, dynamic SC ODE solving, demagnetization/NVH post-processing, and CAD/deliverables export.
5. Run baseline pytest checks and explicitly execute the shipped Gate 4 smoke suite: pytest tests/test_fea_smoke.py (backed by src/fea/toolchain_smoke.py: native Gmsh + nonlinear GetDP MovingBand2D smoke solve and pymoo NSGA-II smoke check); do NOT write a redundant throwaway smoke script.
6. Report execution results and test status.
```

**DECISION GATE 4:** Verify ARM64 native Gmsh + GetDP/ElmerFEM smoke test passes and Agent-Assisted Plan Review policy is active.

---

### Stage 5: Analytical Sizing, LPTN Thermal & Dual-Extreme Mechanical Screening

#### Objective & Tools
Execute coupled electromagnetic (including analytical 3D end-turn $L_{\text{ew}}$ & $R_{\text{ew}}$), dual-extreme cold/hot rotor containment or IPM bridge stress, hollow/solid shaft torsion, rotordynamics, windage, inverter co-design (plus optional MCU loss), and LPTN thermal screening sweeps evaluated against the mission duty cycle and vehicle-level mass/loss objective.  
*Primary Tools:* Antigravity (local Python), Antigravity Fresh-Context Audit Subagent (Independent Physics Audit).

#### Step-by-Step Actions
1. **[Prompt 5.1]** Verify/implement the strict Pydantic v2 configuration loader, material temperature-coefficient and stacking-factor helpers, and unit tests.
2. **[Prompt 5.2]** Run the coupled analytical sizing sweep—covering electromagnetic loading, winding layout/AC copper loss, 3D end-turn corrections, inverter/PDIV co-design, and dual-extreme cold/hot rotor mechanics and rotordynamics—rank passing candidates by vehicle-level effective mass penalty (`M_eff`) into `docs/analytical_screening_results.md`, and generate `docs/torque_power_speed_analytical.png` (motor & regen envelopes across `V_dc_min..V_dc_max`).
3. **[Prompt 5.2b]** Run steady-state continuous and transient (peak pulse, locked-rotor stall, heat soak-back, and repeating duty-cycle) LPTN thermal screening on top candidates to confirm winding and magnet hotspot margins.
4. **[Human action]** Review `docs/analytical_screening_results.md` and inspect/confirm `docs/torque_power_speed_analytical.png` (motor & regen torque-speed and power-speed envelopes across the full DC-bus voltage range) before proceeding to Stage 6.
5. **[Prompt 5.3]** Dispatch a **fresh-context Antigravity audit subagent** (zero implementation chat history) reading `config/design_requirements.json` and `docs/analytical_screening_results.md` directly to run the independent first-principles physics audit before locking candidates at Gate 5.

**SEARCH TRIGGER:** Pause if convective heat transfer coefficients (`h` in W/m²·K), sleeve laminate properties, or bearing `DN` limits lack empirical grounding.

#### Exact Copy-Paste Prompts

```text
# Prompt 5.1: Antigravity - Verify & Extend Shipped Config Loader and Material Helpers
Verify, run, and extend the shipped, audited configuration and material modules (never regenerate or overwrite them):
1. Verify and run the shipped src/config_loader.py (Pydantic v2, extra="forbid", schema v2.3 with all cross-field invariants) and run `python3 scripts/feasibility_screen.py --mode gate3` against config/design_requirements.json (note: `run_electrical_spec_precheck()` requires candidate `psi_f` and `L_d` and runs in Prompt 5.2 once sized). Extend only if project-specific checks are required; never replace them with minimal stubs.
2. Verify and run the shipped src/materials/helpers.py (including Br(T)/HcJ(T) %/100 temperature scaling, stacking-factor B_gross/B_steel helpers, and library_lock.json verification) and src/materials/material_defaults.py.
3. Run pytest on the shipped tests/test_config_loader.py and add project-specific regression tests validating your frozen config/design_requirements.json without deleting existing tests. Confirm all tests pass.
```

```text
# Prompt 5.2: Antigravity - Analytical Sizing, 3D End-Turn Corrections & Dual-Extreme Mechanics
Implement analytical multi-physics sizing in src/sizing/analytical_baseline.py using src/sizing/electrical_analysis.py and src/mechanics/rotor_mechanics.py:

A. Config, Packaging & Winding Topology Sweep:
1. Load all boundaries, topology, mission operating points, and material properties dynamically via src/config_loader.py and src/config_adapters.py (zero hardcoded values).
2. Respect package housing wall and axial non-active allowance: active core OD <= max_outer_diameter_m - 2 * stator_housing_radial_thickness_m, and active stack length L_stk <= max_axial_length_m - 2 * end_winding_overhang_est_m - non_active_axial_allowance_m.
3. Sweep pole pairs, stator slots, rotor/stator diameters, shaft_outer_diameter_m, slot_opening_m, stack length, magnet thickness, mechanical air gap (passing candidate_mechanical_airgap_m when widened above mechanical_airgap_min_m), and sleeve thickness (if inner-rotor SPM), verifying winding symmetry, single-layer slot parity, k_w1 = k_p1 * k_d1, multi-phase star-of-slots MMF harmonic spectrum (cancelling triplens / 6-ph 5th/7th, extending past slot harmonics) / hairpin transposition (evaluate_winding_harmonics_and_transposition()), and balanced parallel paths <= parallel_paths_max via evaluate_winding_layout() ((Qs // gcd(Qs, p)) % 12 == 0 and star_isolated for 30° asymmetric 6-phase).

B. Electromagnetic Loading, AC Copper Loss, 3D End-Turns & Insulation/PDIV:
4. Check true steel flux density B_steel = B_gross / k_st against the lamination B-H saturation knee b_saturation_knee_t (1.05x tooth, 0.95x yoke; b_saturation_knee_t is the knee where permeability rolls off steeply, NOT full saturation polarization J_s).
5. Winding Loading & Current Density (evaluate_winding_loading()): match insulation_fill_ratio to conductor_type (e.g., compacted Litz strand packing ~0.65-0.75 vs. rectangular hairpin ~0.85-0.92) so net k_cu <= packing_efficiency_max stays physically realistic after subtracting liner, separator, wedge, and in_slot_cooling_area_fraction without artificially inflating packing_efficiency_max; enforce bare-copper J_cu_cont <= max_current_density_a_m2 and J_cu_peak <= max_peak_current_density_a_m2 (when set); record A_lin and thermal loading product A_lin * J_cu.
6. Dual-Temp Resistivity, Layer-Resolved k_AC, PWM Ripple & 3D End-Winding Corrections: evaluate copper_resistivity_ohm_m() at both max_winding_hotspot_c and t_ambient_min_c; compute end-turn R_ew and q-bundled L_ew via estimate_end_winding_rl(..., flux_direction); estimate SVPWM current ripple & Kolar-Round DC-link cap RMS via estimate_pwm_and_dclink_ripple(); and evaluate evaluate_ac_copper_loss() (Dowell per-layer top-bar hotspot for hairpins, Sullivan strand/proximity for Litz, f_sw + 2*f_sw PWM ripple copper loss, slot-opening magnet-fringing eddy ratio, and 2D FEA eddy trigger when d > delta).
7. Insulation PDIV, HV Creepage/Clearance, Inter-Turn & Adiabatic Heating: verify IEC 60034-18-41 + Paschen/oil + cable-reflection SiC PDIV via evaluate_insulation_pdiv(), IEC 60664-1 clearance/creepage via evaluate_hv_creepage_clearance(), single-turn SC fault screening via evaluate_inter_turn_short_circuit(), and adiabatic_copper_temp_rise_k() across peak_pulse_duration_s and fault clearing time.

C. Dual-Extreme Rotor Mechanics, Rotordynamics, NVH & Windage (src/mechanics/rotor_mechanics.py):
8. Containment / Bridge Stress:
   - If inner-rotor spm_*: Run evaluate_cfrp_sleeve_4corner(..., magnet_is_segmented=True) solving coupled 3-layer Lekhnitskii orthotropic containment with zero-hoop-tension segmented magnets across ALL 4 corners (Cold Static, Cold Overspeed, Hot Static, Hot Overspeed) at t_ambient_min_c and t_magnet_max_c; enforce BOTH sleeve-magnet p_contact > 0 AND hub-magnet p_hub_magnet > 0 (inner lift-off), hoop SF >= safety_factor_min, radial interlaminar SF >= safety_factor_min, and min(sleeve, hub) friction torque >= |T_sc_pk|; plus evaluate_magnet_adhesive_joint() for hot/cold Volkersen shear and Tg margin. If rotor_shaft_interface_type == "hub_web", also run evaluate_hub_axial_growth_profile() (cold/hot 0, N_max, N_overspeed unsupported hub-end "belling" vs. web plane, interface pressures, and end running air-gap clearance).
   - If outer-rotor spm_* or ipm_*: Run evaluate_ipm_bridge_and_outer_ring() (including bridge_span_m bending + center-rib split + fillet Kt + edge finish ka + Goodman fatigue for IPM bridges, or thick-ring hoop stress + radial growth for outer-rotor rings).
9. Shrink-Fits, Air-Gap Budget, NVH, Shaft/Rotordynamics & Windage:
   - Run evaluate_shrink_fits() (differential hot/cold housing-stator corners and assembly temper ceiling), evaluate_dynamic_airgap_budget(..., flux_direction), evaluate_stator_nvh_modes(..., check_eccentricity_sidebands=True, check_pwm_sidebands=True), evaluate_shaft_and_rotordynamics() via build_shaft_rotordynamics_kwargs() in src/config_adapters.py (hollow/solid shaft SC torsion + cyclic HCF requiring explicit t_rated_nm whenever shaft_ultimate_strength_pa is set + Timoshenko N_cr1 >= 1.3 * N_overspeed + torsional Campbell interference check on torsional_crossings_rpm for orders {1, 2, 6, 12} (both 3-ph and 6-ph; optional informational slot_ripple_order = LCM(Qs, 2p)/p) failing within +/-15% of steady dwell_speeds_rpm from duty_cycle_and_objectives.operating_points and reporting other below-overspeed crossings as informational for Stage 6 transient torsional verification + ISO 281 X/Y L10h + Palmgren viscous drag, tracking defaulted ISO 21940 G2.5 balance grade, Kt, ISO 281 X/Y/e, preload, and viscous drag assumptions), and evaluate_windage_loss(..., flux_direction) via build_windage_kwargs() (passing candidate shaft_outer_diameter_m once sized and candidate_mechanical_airgap_m when widened above mechanical_airgap_min_m; until shaft_outer_diameter_m is sized, the shaft_outer_diameter_min_m fallback is recorded as the windage_r_shaft_m assumption). When rotor_shaft_interface_type == "hub_web", also run evaluate_hub_web_stiffness(), evaluate_coupled_rotor_rotordynamics() (stepped Timoshenko shaft + gyroscopic rotor body, BW/FW translational & tilting/conical modes >= 1.3 * N_overspeed, bearing-stiffness sweep), evaluate_unbalance_and_balancing() + estimate_initial_unbalance_budget() (static/couple/combined G2.5 & G1.0, low-speed 2-plane balance validity, tracked tolerance assumptions), and evaluate_shrink_fit_combined_load() (peak torque + couple bending, edge pressure peaks/gapping, micro-slip/fretting).

D. Inverter Co-Design, Cold UCG & SiC SOA:
10. Verify V_ll_pk <= inverter_modulation_index_max * v_dc_bus_min_v at base/peak speed (Star vs. Delta per winding_connection), call shared compute_electrical_operating_targets(cfg) / build_dq_reachability_kwargs(cfg, ...) to split evaluate_dq_voltage_speed_reachability() into low-SOC motoring (mode="drive" at v_dc_bus_min_v) AND peak regen (mode="regen" at v_dc_bus_regen_v, defaulting to v_dc_bus_nominal_v — respecting power_measurement_plane and efficiency_est, and never applying the low-SOC discharge sag floor to peak regen), pass allow_early_fw_at_base_speed=(base_speed_control_mode == "early_fw_waiver"), validate power_factor >= min_power_factor_rated and required phase current <= i_phase_cont_arms / i_phase_max_arms (drive & regen) via evaluate_inverter_electrical_fit(), check f_sw / f_e_max >= min_pwm_to_fund_ratio, check evaluate_ucg_and_mtpv_envelope() (cold UCG back-EMF, diode rectification onset RPM, coldest-flux I_ch(t_ambient_min_c), and MTPV reachability) — **HARD-REJECT any candidate violating the locked Gate 2 ASC policy** (cold I_ch <= asc_current_limit_arms, default i_phase_cont_arms), evaluate_six_phase_xy_subspace() at low-speed f_e_min if num_phases == 6, evaluate_sensor_angle_and_bvr() (incl. shaft_twist_elec_deg, circulating bearing risk & estimate_motor_parasitic_capacitances()), and evaluate_inverter_loss_and_soa() (Tj-scaled R_DS,on, full-wave body-diode dead-time loss, and iterated sustained-ASC R_th_jc+R_th_cf Tj check when inverter_loss_model is non-null).

E. Mission Ranking & Verification Deliverables:
11. Evaluate weighted mission-profile losses across duty_cycle_and_objectives.operating_points by solving analytical MTPA / field-weakening (i_d, i_q) at EACH point's own speed, signed torque, and v_dc_bus_min_v (never assuming i_d = 0 above base speed) and evaluating speed-dependent losses (core, magnet/sleeve eddy, AC copper, windage, bearing drag) at each point's own speed, then rank passing candidates by vehicle-level effective mass penalty:
    M_eff = M_active * (1 + housing_mass_overhead_ratio) + P_loss_weighted_kw * mass_equivalence_kg_per_kw_loss.
    Export top 10 to docs/analytical_screening_results.md AND generate docs/torque_power_speed_analytical.png for the top-ranked candidate via dc_bus_voltage_sweep_from_config() + compute_analytical_torque_power_envelope() + plot_torque_power_speed_curves() in src/postproc/envelope_plots.py (showing signed motor and regen torque-speed and power-speed envelopes across V_dc_min..V_dc_max for peak and continuous ratings, with target power/torque specs and mission operating points overlaid) for human review and confirmation before advancing to Stage 6.
12. Add unit tests in tests/test_sizing.py asserting physical invariants, 6-phase symmetry filtering, J_cu / PDIV / k_AC bounds, SVPWM headroom, and cold lift-off / hot stress rejection.
```

```text
# Prompt 5.2b: Antigravity - Lumped-Parameter Thermal Network (LPTN) Pre-Screening
Configure and execute the 11-node coupled steady-state and transient Lumped-Parameter Thermal Network using src/thermal/lptn_model.py:
1. Parameterize LptnParameters via build_lptn_parameters() in src/config_adapters.py from candidate geometry (explicitly passing candidate `rotor_sleeve_thickness_m` when `cfg.rotor_sleeve` is configured and `cfg.rotor_sleeve.radial_thickness_m` is null, `candidate_mechanical_airgap_m` when widened above `mechanical_airgap_min_m`, and passing candidate `shaft_outer_diameter_m` to `build_lptn_parameters()` and `build_windage_kwargs()` once the shaft is sized—until then the `shaft_outer_diameter_min_m` fallback is recorded as the `rotor_hub_thickness_m` / `windage_r_shaft_m` assumptions), homogenized_slot_conductivity_w_mk(), estimate_lptn_capacitances_j_k(), verified *_fluid_props.csv (load_fluid_props_csv() + convective_htc_channel_w_m2k() + evaluate_cold_soak_hydraulics() at t_ambient_min_c), Taylor-Couette airgap_htc_taylor_couette_w_m2k(), stator_bore_sleeve_thickness_m barrier, and separate nodes for housing, stator_yoke, stator_teeth, slot_cu_bottom, slot_cu_top (plus slot_hotspot_offset_k()), end_winding_de/nde (series or parallel), rotor_sleeve, rotor_magnet, rotor_hub_shaft, and bearings.
2. Run solve_lptn_steady_state() (coupled R_Cu(T), inverse-T AC copper loss, and Br(T) EM-thermal feedback) at continuous_active_power_w AND solve_lptn_transient() / solve_lptn_duty_cycle() across peak_pulse_duration_s ("peak_pulse"), "locked_rotor_stall" (with zero_speed_stall & single_phase_stall_concentration=True), post-peak "heat_soak_back", and repeating mission drive/regen cycles (evaluating each duty point with analytical MTPA/FW (i_d, i_q) at v_dc_bus_min_v — never i_d = 0 above base speed — and speed-dependent core/eddy/AC-Cu/windage/bearing losses at each point's own speed). When ASC current exceeds i_phase_cont_arms (asc_policy == "time_limited"), run solve_lptn_transient(..., scenario="sustained_asc", duration_s=asc_duration_s) verifying winding hotspot margin over the ASC deceleration duration (never rely on switch T_vj alone).
3. Verify T_winding_hotspot <= max_winding_hotspot_c, T_magnet <= t_magnet_max_c, coolant bulk boiling / wall-film coking limits, and optional sleeve/bearing/adhesive temperature limits.
4. Append/update the thermal margin summary section in docs/analytical_screening_results.md (preserving the Stage 5.2 candidate ranking table) and run pytest on tests/test_thermal_lptn.py.
```

```text
# Prompt 5.3: Antigravity (Fresh Audit Subagent) - Independent Physics & Sanity Audit
Act as an independent principal electric machine consultant in a FRESH audit context (do not rely on prior implementation chat history). Audit analytical sizing, mechanical containment, and LPTN thermal screening results for this radial-flux PMSM directly against the frozen requirements limits on disk.

Read these local files directly:
- config/design_requirements.json (topology, max_outer_diameter_m, stator_housing_radial_thickness_m, max_axial_length_m, max_active_mass_kg, base/max/overspeed RPM, t_ambient_min_c, t_magnet_max_c, V_dc_min/nom/max, i_phase_cont/max_arms, f_sw, m_i_max, ucg_safe_state, pdiv_min_v_pk, max_voltage_overshoot_factor, max_winding_hotspot_c, max_current_density_a_m2, max_peak_current_density_a_m2, in_slot_cooling_area_fraction, sleeve/bearing/adhesive limits)
- docs/analytical_screening_results.md (top 2-3 candidate rows and Stage 5.2b LPTN thermal margin summary: steady-state, peak_pulse, locked_rotor_stall, heat_soak_back, duty_cycle, coolant delta-T & ONB/CHF margins)
- docs/torque_power_speed_analytical.png (motor & regen torque-speed and power-speed envelopes across V_dc_min..V_dc_max for peak & continuous ratings with mission operating points)

Audit against first-principles physics and the frozen limits above:
1. Winding Current Density, Electric/Thermal Loading & LPTN Margin: Are J_cu_cont (<= max_current_density_a_m2), J_cu_peak (<= max_peak_current_density_a_m2), A_lin, A_lin * J_cu, adiabatic overload Delta T_cu, coolant convection assumptions, weighted mission efficiency, and predicted winding/magnet hotspots realistic?
2. Package OD, Stacking Factor & 3D End-Turn Realism: Does active OD fit inside max_outer_diameter_m - 2*stator_housing_radial_thickness_m, does B_steel = B_gross / k_st reveal tooth-tip saturation, and are L_ew/R_ew plus winding factor k_w1 realistic?
3. Inverter Co-Design, PDIV & Cold UCG Safety: Evaluate cos(phi), kVA/current margin at V_dc_min (and regen at v_dc_bus_regen_v), f_sw / f_e_max at N_max, IEC 60034-18-41 SiC surge PDIV (pdiv_min_v_pk vs. max_voltage_overshoot_factor), SiC bearing EDM mitigation, ASC I_ch computed from the coldest energized magnet flux psi_f(t_ambient_min_c) / (L_d + L_ew) against the locked Gate 2 ASC policy (plus sustained-ASC LPTN winding-hotspot margin if asc_current_limit_arms > i_phase_cont_arms), and cold UCG back-EMF E_ll_pk(t_ambient_min_c) at overspeed.
4. Dual-Extreme Mechanical & Rotordynamics: Audit cold overspeed lift-off & hot hoop stress (inner-rotor SPM) or ring/bridge stress (outer-rotor/IPM), shaft torsional shear, N_cr1 margin, air-gap windage drag, and (when rotor_shaft_interface_type == "hub_web") flexible web tilting/conical BW/FW critical speeds, static/couple unbalance & 2-plane balance validity, unsupported hub-end belling, and combined torque+bending shrink-fit fretting.
5. Practical Net k_cu & Layer-Resolved k_AC: Audit net k_cu (accounting for liner, separator, wedge, in_slot_cooling_area_fraction) and top-layer hairpin Dowell or Litz + PWM ripple k_AC.

Output a structured Gate 5 Pass / Flag / Red-Flag Audit Table:
| Check Domain | Candidate 1 | Candidate 2 | Rating (PASS / FLAG / RED-FLAG) | Physics Rationale |
Follow with a concise `Open Audit Flags` bullet list carrying every unresolved `FLAG` / `RED-FLAG` forward to Gates 6 and 7 (NEVER mark missing physical load-path connectivity, such as an unbridged radial shaft-to-hub gap, as non-blocking).
Conclude with an explicit Go / No-Go recommendation for advancing to Stage 6 2D FEA and save the audit table and recommendation to docs/gate5_audit.md.
```

**DECISION GATE 5:** Select 2–3 candidate geometries that pass EM loading, package-OD clearance, 3D end-turn sizing, dual-extreme cold/hot sleeve/bridge & shaft mechanics, rotordynamics, SVPWM/cold-UCG inverter headroom, mission-weighted objective, LPTN thermal checks, and human-confirmed motor/regen torque-speed & power-speed envelopes (`docs/torque_power_speed_analytical.png` across `V_dc_min..V_dc_max`) for 2D nonlinear FEA.

---

### Stage 6: 2D Nonlinear FEA, Flux Map LUT, Dynamic SC ODE & Demag/Torque Audit

#### Objective & Tools
Build parameterized 2D Gmsh models, extract the full cross-saturated `(i_d_pk, i_q_pk)` flux-linkage LUT (`ψ_d, ψ_q, T`), solve true dynamic transient short-circuit fault currents AND peak fault torque (`T_sc_pk`) via `scipy.integrate.solve_ivp`, apply 2D-to-3D analytical corrections, and audit element-level demagnetization margins, mechanical `T_sc_pk` survival, build-factor iron losses, and radial-force NVH harmonics.  
*Primary Tools:* Antigravity (Gmsh, GetDP / ElmerFEM, Python / SciPy).

#### Step-by-Step Actions
1. **[Prompt 6.1]** Validate all pinned SI material curves in `data/materials/` (B-H monotonicity, core-loss frequency coverage, 2nd-quadrant demag consistency, and `*_fluid_props.csv` thermophysical bounds) and verify stacking-factor homogenization (`bh_steel_to_gross()` into FEA, `bh_gross_to_steel()` in post-processing).
2. **[Prompt 6.2]** Build and verify the parameterized 2D periodic 2-pole Gmsh sector model (`for_moving_band=True`, plus `full_domain=True` full-360° mesh support for asymmetrical faults) with a 3-band `MovingBand2D` air gap and export `docs/mesh_inspection.png`.
3. **[Human action]** Visually inspect `docs/mesh_inspection.png` to confirm air-gap layering, thin bridge/tooth-tip refinement, and magnet corner chamfers/fillets before launching nonlinear FEA solves.
4. **[Prompt 6.3a]** Execute the B–H material-law audit (GetDP `ListAlt` `nu_iron` table probe, solver-exported iron `(B, H)` check via `check_bh_material_law()`, and saturated Ampère MMF sanity check), no-load `I = 0` d-axis alignment, `1.5×–2×` mesh-independence verification, cross-saturated `(i_d_pk, i_q_pk)` flux-linkage LUT extraction (`docs/flux_map_lut.csv`, Arkkio cross-check `< 1%`, Maxwell reciprocity), and FEA-backed motor/regen envelope plot (`docs/torque_power_speed_fea.png`).
5. **[Human action]** Inspect the material-law / Ampère check, no-load back-EMF, mesh convergence, `docs/flux_map_lut.csv` checkpoint summary, and confirm `docs/torque_power_speed_fea.png` (vs. Stage 5 analytical overlay) before launching full-360° fault sweeps.
6. **[Prompt 6.3b]** Execute dynamic transient short-circuit ODE solves (`CASE-04/04_COLD`, `CASE-05/05_COLD`, and `CASE-07/07_COLD` if 6-phase) with mechanical `T_sc_pk` survival checks, full-360° stepped-rotor load/fault FEA (repeating the `ListAlt` `nu_iron` probe and iron `(B, H)` material-law verification on separate fault solvers), iron/PWM-eddy loss and NVH FFT analysis, FEA-to-LPTN thermal closure, and element/patch demagnetization audit at `t_magnet_max_c`.
7. **[Human action]** Review `docs/fea_demag_audit_summary.md` and field/demag contour maps against Gate 6 pass/fail criteria before proceeding to optimization.

**SEARCH TRIGGER:** Pause if any material curve in `data/materials/` is flagged as incomplete in `catalog.yaml` (e.g., missing `< 300 A/m` knee or `> 1 kHz` loss points) rather than extrapolating.

#### Exact Copy-Paste Prompts

```text
# Prompt 6.1: Antigravity - Material Curve Schema, Stacking-Factor B-H & Validation
Validate all local material curves in data/materials/ prior to 2D FEA and LPTN closure:
1. Create src/materials/curve_validator.py (consistent with EM-Design-Workflow/scripts/validate_materials.py), reusing shipped bh_steel_to_gross() and bh_gross_to_steel() in src/materials/helpers.py:
   - Ingest *_bh.csv (columns: h_a_m, b_t [+ optional heat_treatment]), *_core_loss.csv (thickness_m, b_peak_t, frequency_hz, loss_w_kg), *_demag.csv (temp_c, h_a_m, b_t, j_t), and *_fluid_props.csv (temp_c, density_kg_m3, specific_heat_j_kgk, dynamic_viscosity_pa_s, thermal_conductivity_w_mk).
   - Verify raw SI units, positive fluid properties, strict B-H/demag monotonicity, H>=0 -> B>=0, dB/dH > 0, and B = J + mu_0 * H consistency.
   - CRITICAL STACKING FACTOR CONVENTION: Feed the homogenized gross B-H curve into the 2D FEA solver using bh_steel_to_gross():
     B_gross(H) = k_st * B_steel(H) + (1 - k_st) * mu_0 * H
     And in post-processing/core-loss evaluation recover true steel flux density via bh_gross_to_steel():
     B_steel = (B_gross - (1 - k_st) * mu_0 * H) / k_st
     (NEVER divide B_steel by k_st before feeding it into the FEA solver).
2. Add tests in tests/test_material_curves.py verifying B_gross <= B_steel for H > 0 when k_st < 1.0, round-trip bh_steel_to_gross()/bh_gross_to_steel() consistency, *_fluid_props.csv validation, and strict positive differential permeability.
3. Generate validation check plots to docs/materials_validation_check.png.
```

```text
# Prompt 6.2: Antigravity - Parameterized 2D Gmsh Geometry & Mesh Verification
Build and verify the parameterized 2D FEA mesh generator in src/fea/mesh_generator.py using the Gmsh Python API, src/fea/mesh_sizing.py, and src/fea/em_analysis.py:
1. Load dimensions and machine_topology via src/config_loader.py and build_mesh_geometry_inputs() in src/config_adapters.py (explicitly passing candidate `rotor_sleeve_thickness_m` when `cfg.rotor_sleeve` is configured and `cfg.rotor_sleeve.radial_thickness_m` is null, and `candidate_mechanical_airgap_m` when widened above `mechanical_airgap_min_m`), determine MovingBand2D periodic 2-pole sector symmetry strictly via sector_boundary_condition(..., for_moving_band=True) (MovingBand2D's sliding annulus requires periodic 2-pole boundaries; anti-periodic sectors apply only to static meshes with for_moving_band=False), and compute region target sizes via compute_mesh_sizing() (2*f_sw eddy skin depth, stator bore sleeve fluid airgap, CFRP sleeve sizing).
2. Build a 2D periodic 2-pole sector model for MovingBand2D sweeps (matching for_moving_band=True; reserve anti-periodic sectors strictly for static for_moving_band=False checks) AND expose a `full_domain: bool = False` option to generate a full 360-deg mechanical mesh for asymmetrical L-L (CASE-05), 6-phase single-channel (CASE-07), and eccentricity studies. Cover the locked radial-flux topology (radial_inner_rotor or radial_outer_rotor; stator yoke, teeth, shoe tips, slots sized for conductor_type + liner/wedge, rotor core, magnets with 0.2-0.5 mm corner chamfers/fillets to prevent artificial field singularities, and sleeve if inner-rotor SPM).
3. Enforce a 3-band MovingBand2D air-gap layout (>= 2 structured stator air-gap layers containing the Maxwell Stress Tensor contour and Arkkio air-gap integration annulus, 1 unmeshed MovingBand2D sliding annulus, >= 2 structured rotor air-gap layers -> >= 5 total layers), align circumferential node pitch h_theta <= min(1.5*h_r, b_s0/6, pi*D_g/(20*n_harm_max)) to an integer sector divisor matching compute_stepping_plan(), enforce >= 3-4 elements across thin bridges/tooth tips (lc <= min(t_bridge/3.5, t_tip/3, 0.25 mm)), and cap eddy-current regions at <= delta/2.5 (evaluating both fundamental and f_sw/2*f_sw PWM skin depths).
4. Export MSH v2.2 (.msh), assert minSICN >= 0.45 globally (>= 0.65 in air gap) with zero inverted/sliver elements, and save docs/mesh_inspection.png. For PM rotors, explicitly set `halbach_pole_axis_alignment` ("joint_centered" or "block_centered") identically in FEA and CAD (even segments/pole differ otherwise), and emit per-magnet metadata in the mesh metadata JSON under `magnet_segments`: `index`, `theta_center_deg`, `m_angle_from_radial_deg`, and `m_global_angle_deg` for Stage 7 CAD/FEA angle parity. Any pytest test consuming gitignored *.msh/*.res files must generate them in a tmp_path fixture or skip cleanly when absent so a fresh git clone passes pytest.
```

```text
# Prompt 6.3a: Antigravity - No-Load Alignment, Mesh Convergence & Cross-Saturated Flux-Map LUT
Build the nonlinear 2D FEA runner (src/fea/solver_runner.py) with GetDP or ElmerFEM + src/fea/em_analysis.py, and complete no-load calibration, mesh independence, and flux-map LUT extraction before launching fault sweeps:
1. Open-Circuit d-Axis Alignment, Material-Law Audit & Mesh-Independence Gate (Pre-Sweep):
   - B-H Material-Law & Saturation Audit: Pass GetDP's reluctivity lookup as interleaved pairs (`BH_B2Nu = ListAlt[BH_B2(), BH_Nu()];`, NEVER `{BH_B2(), BH_Nu()}`). Probe `nu_iron` in GetDP at multiple B_gross values between table knots (linear, knee, and above-knee saturation) against `numpy.interp` (`< 0.1%` error). On a saturated load step, export BOTH `B` (`{d a}`) and solver-evaluated `H` (`h_nl[{d a}]` — never recompute `H` from `B` in Python) on iron elements and verify against `B_gross(H)` via `check_bh_material_law()` (`< 1%` max relative error). Run an Ampère MMF sanity check confirming the MMF drop implied by `B` and the source `B_gross(H)` curve is consistent with supplied slot ampere-turns (do not rely on a simplistic hard `B_steel` cap such as 2.4 T, since local corner elements can legitimately exceed it under high load). Run `check_magnetic_saturation_limits()` on recovered bulk stator tooth and yoke `B_steel` from `compute_bulk_tooth_yoke_b_steel()` against the lamination B-H saturation knee `stator_steel.b_saturation_knee_t` (NOT full saturation polarization J_s) and the digitized B-H table ceiling, escalating any exceedance to the user to confirm whether they are happy to proceed or prefer to revise geometry/alloy.
   - Execute mandatory I = 0 open-circuit stepped-rotor baseline with check_d_axis_alignment() (|err| < 0.25 deg_e), record open-circuit phase/line back-EMF THD & 3rd-harmonic amplitude, and verify baseline cogging torque.
   - Run a 1.5x-2x refined verification pass at peak torque and worst-case demagnetization step and verify via check_mesh_convergence(): |dT_avg| < 0.5%, |dT_ripple| < 2% (or < 0.2% T_rated), |dpsi_d| & |dpsi_q| < 0.5%, and |dH_demag_patch| < 2%.
2. Flux-Linkage LUT Extraction & Arkkio Torque Cross-Check (Amplitude-Invariant Park Peak Amperes):
   - Use compute_stepping_plan() ("lut_periodic" 60/30 deg_e window; multi-slice averaging when axial_skew_steps > 1) and plan_multi_temp_flux_maps() across (t_ambient_min_c, nominal, t_magnet_max_c); sweep (i_d_pk, i_q_pk) across the inverter current circle (and 2x-4x I_max LUT extensions for SC ODEs) using B_gross(H) core interpolation (with check_bh_saturation_extrapolation() vacuum-slope >H_max guard) to extract cross-saturated psi_d(i_d_pk, i_q_pk), psi_q(i_d_pk, i_q_pk) (including analytical 3D end-turn L_ew), and T_e = (m/2) * p * (psi_d * i_q_pk - psi_q * i_d_pk).
   - Cross-check Park torque against volume-averaged air-gap torque via arkkio_torque_nm() and check_torque_consistency() (|T_Arkkio - T_Park| < 1.0%) and verify differential-inductance Maxwell reciprocity via check_flux_map_reciprocity().
3. Export docs/flux_map_lut.csv, generate docs/torque_power_speed_fea.png via dc_bus_voltage_sweep_from_config() + compute_lut_torque_power_envelope() + plot_torque_power_speed_curves() in src/postproc/envelope_plots.py (motor and regen torque-speed and power-speed envelopes across V_dc_min..V_dc_max for peak and continuous ratings, overlaying Stage 5 analytical curves and mission operating points), and print a concise B-H material-law probe / iron (B, H) / Ampère MMF, no-load back-EMF, mesh-convergence, and LUT reciprocity checkpoint summary for human confirmation prior to Prompt 6.3b. Keep solver pytest suites fresh-clone safe (generate gitignored *.msh files in tmp_path fixtures or pytest.skip when absent).
```

```text
# Prompt 6.3b: Antigravity - Dynamic SC ODE, Full-360 Load/Fault FEA, Losses/NVH/LPTN Closure & Demag Audit
Using the verified docs/flux_map_lut.csv from Prompt 6.3a, build the post-processor (src/postproc/results_analyzer.py) and execute fault transients, full-360 deg_e load/fault FEA, thermal closure, and demagnetization verification (extending shipped src/fea/fault_transient.py; never overwrite it):
1. Dynamic Transient Short-Circuit ODE Solver (src/fea/fault_transient.py):
   - For every fault case with current_source == "solve_transient_ode" (CASE-04/CASE-04_COLD via solve_3phase_asc_transient(), CASE-05/CASE-05_COLD via nonlinear-LUT + pre-fault solve_2phase_ll_sc_transient(), CASE-07/CASE-07_COLD via solve_6phase_single_channel_sc_transient() if 6-phase), integrate the nonlinear d-q / a-b-c transient ODE (Radau) using docs/flux_map_lut.csv, temperature-shifted R_dc(T) + R_ew(T), and rotor overspeed to capture peak demagnetizing current vectors (hot), peak transient fault torque T_sc_pk / I_sc_pk / worst-phase I^2*t (cold), and low-speed ASC braking torque peak via evaluate_asc_braking_speed_curve().
   - Verify mechanical survival under worst-case T_sc_pk via src/mechanics/rotor_mechanics.py (shaft torsion, shrink-fits, sleeve friction, and evaluate_magnet_adhesive_joint(); and when rotor_shaft_interface_type == "hub_web", re-check evaluate_coupled_rotor_rotordynamics(), evaluate_unbalance_and_balancing(), evaluate_hub_axial_growth_profile(), and evaluate_shrink_fit_combined_load() with final rotor inertias and peak T_sc_pk) AND SiC switch peak SC SOA / I^2*t via evaluate_inverter_loss_and_soa().
   - Transient Torsional Check at Sub-Overspeed Crossings: For every crossing in Stage 5's torsional_crossings_rpm (orders 1*fe, 2*fe, 6*fe, 12*fe) below N_overspeed, run a transient torsional response check covering both run-up/run-down speed ramp rate and worst-case ASC / short-circuit torque step (T_sc_pk), recording `transient_torsional_peak_shear_pa` and minimum `transient_torsional_sf` (requiring `transient_torsional_sf >= sc_mech_safety_factor_min`, or `1.25` default when unset) alongside `torsional_crossings_rpm` on Stage 7's `MechanicalNvhSummary`.
2. Full-360 deg_e Fault/Load FEA, PWM Eddy, Iron-Loss, NVH & LPTN Closure:
   - Run stepped-rotor nonlinear 2D FEA over full 360 deg_e ("full_360" in compute_stepping_plan(), >= 12 steps/slot pitch and <= 2.0 deg_e/step, MovingBand2D-aligned) for rated load, the **highest-torque (peak-torque) operating point** (plus any other operating point with higher flux), and all mandatory fault cases (fixed_vector + ODE-computed peaks, enabling full_domain=True in mesh_generator.py for asymmetrical L-L or 6-ph single-channel slot currents). Compute bulk stator tooth and yoke `B_steel` via `compute_bulk_tooth_yoke_b_steel()` (converting `B_gross` -> `B_steel` per element, area-averaging radial `B_r` in each tooth body away from tips/roots and tangential `B_theta` across yoke depth in narrow angular bins, taking the max over sections/bins and rotor steps — NEVER single-element maxima and NEVER analytical Stage 5 estimates) and check against the lamination B-H saturation knee `stator_steel.b_saturation_knee_t` (NOT full saturation polarization J_s). Verify that every separate `.pro` solver (including full-360° fault models) uses interleaved `ListAlt[BH_B2(), BH_Nu()]` (never `{BH_B2(), BH_Nu()}`), passes the GetDP `nu_iron` table probe (`< 0.1%` vs. `numpy.interp`), and passes `check_bh_material_law()` on solver-exported iron `(B, H)` (`h_nl[{d a}]`, `< 1%` max error) on a saturated step, plus the Ampère MMF sanity check; record the results in docs/fea_demag_audit_summary.md.
   - Compute Arkkio & MST torque ripple (%) on the fixed stator air-gap contour, cross-slot leakage proximity k_AC (+ R_ew), and full-360 deg_e complex-phasor rotationally invariant (Bx, By) harmonic Bertotti iron loss via fit_bertotti_coefficients(..., use_relative_weighting=True, apply_skin_attenuation=True) + orthogonal_bertotti_loss_w_kg() (with shrink-fit compressive stress multiplier, classical_eddy_coeff_kc(), lamination skin/ellipticity/DC-bias adjustments, estimate_pwm_carrier_core_loss_w_kg(), check_core_loss_freq_extrapolation(), and core_loss_build_factor). Audit the fitted curve via evaluate_bertotti_fit_quality() (requiring <= 15.0% max relative error and residual_dof >= 2; never passing INSUFFICIENT_DATA) and retain the resulting check (`core_loss_fit_max_rel_err_pct`, `core_loss_fit_status`, `core_loss_fit_range_note` via `core_loss_fit_fields_from_check()`) for Stage 7 reporting.
   - If winding_connection == "delta", compute 3rd-harmonic circulating current via delta_circulating_current_arms().
   - Evaluate pwm_eddy_audit_plan(): when rotor magnet or sleeve thickness t >= 0.5 * delta(f_sw), run frozen-rotor time-harmonic a-v eddy-current FEA at f_sw and 2*f_sw enforcing zero net current per magnet segment and verify reaction-limited regimes with axial_magnet_eddy_3d_audit_detailed() / axial_magnet_eddy_3d_helmholtz_factor() (NEVER multiply a reaction-shielded 2D a-v loss by resistance-limited l^2/(l^2+w^2) when is_reaction_limited=True).
   - NVH Radial Force, UMP & Skew Thrust Screening: Compute radial air-gap Maxwell pressure p_r(theta, t) = (B_r^2 - B_t^2)/(2*mu_0), run 2D FFT, extract eccentricity UMP via maxwell_stress_eggshell_force_n() with eggshell_nodal_weights_from_radius() on deformed shifted rings (maxwell_stress_ump_force_n() is valid ONLY on concentric uniform rings) alongside analytical_eccentricity_ump_n(), and skew thrust via estimate_skew_axial_thrust_n(), and cross-check dominant + eccentricity + PWM-sideband modes against evaluate_stator_nvh_modes().
   - Stage 6 FEA-to-LPTN Thermal Closure: Compute each duty-cycle operating point's current via `compute_duty_cycle_lut_currents()` (`solve_lut_mtpa_fw_trajectory()` on docs/flux_map_lut.csv at that point's speed, signed torque, and `v_dc_bus_min_v` — NEVER `i_d = 0` torque scaling; any infeasible point is a hard failure, never skipped), evaluate speed-dependent losses (iron, magnet eddy, sleeve eddy, AC copper, windage, bearing drag) at each point's own speed, and re-run solve_lptn_steady_state() and solve_lptn_transient() / solve_lptn_duty_cycle() in src/thermal/lptn_model.py using FEA-derived losses (P_Fe * build_factor, P_mag_eddy, P_sleeve_eddy, P_Cu_AC, windage, bearing drag) to confirm T_magnet <= t_magnet_max_c and T_winding_hotspot <= max_winding_hotspot_c.
3. Element-Level & Patch-Averaged Demagnetization Audit (recoil_permeability_mu_r & H_D5 / H_k):
   - Model magnet recoil using permanent_magnet.recoil_permeability_mu_r, project local B onto assigned remanence unit vector via project_magnet_local_field(), and evaluate H_opposing + cross-field H_perp at every magnet element and rotor step (and every axial slice via evaluate_skewed_slice_demag() if skewed) against tabulated *_demag.csv (noting IEC H_D5 at 95% J_r vs. H_k at 90% J_r; knee_field_hk_tmax_a_m) at t_magnet_max_c via evaluate_demag_margin() and material-aware evaluate_cross_field_demag_margin(..., magnet_family=...) (using physical corner chamfer/fillet and 0.25 mm^2 patch averaging / 99th-percentile audit). If patch margin < 5%, run evaluate_irreversible_recoil_drop(..., demag_csv_path=...) and nonlinear 2nd-quadrant recoil re-solve and verify < 1% permanent open-circuit flux drop. Log worst-case hotspot coordinates and safety margin.
4. Export field/demag contour maps (multi-panel `|B|` contour plots MUST use one shared colour scale across all panels, and any quoted maximum MUST be explicitly labelled as a single-element value) and docs/fea_demag_audit_summary.md.
```

**DECISION GATE 6:** Solver B–H material-law verification (`ListAlt[BH_B2(), BH_Nu()]` GetDP `nu_iron` probe, solver-exported iron `(B, H)` check via `check_bh_material_law()`, and saturated Ampère MMF consistency) must pass across both sector and full-360° solvers before accepting any flux map; FEA-backed motor/regen torque-speed & power-speed envelopes (`docs/torque_power_speed_fea.png` across `V_dc_min..V_dc_max`) must be confirmed by the human; all magnet elements must pass demagnetization at `t_magnet_max_c` across all mandatory fault cases (including ODE-computed SC peaks) with positive margin; shaft/adhesive/sleeve must survive peak `T_sc_pk`; any sub-overspeed crossings in `torsional_crossings_rpm` must pass the transient torsional sweep/SC-step check with recorded `transient_torsional_peak_shear_pa` and `transient_torsional_sf >= sc_mech_safety_factor_min` (`1.25` default); total 2D+3D-corrected losses must fit the LPTN thermal budget; and radial-force NVH modes must show no severe unmitigated resonance.

---

### Stage 7: Pareto Optimization, CAD Export, BOM Rollup & Design Freeze

#### Objective & Tools
Run multi-objective Pareto optimization, construct the full torque-speed-efficiency map & mission-profile score from `docs/flux_map_lut.csv` (including optional MCU loss), run DFM tolerance stack-up sensitivity, export verified parametric 3D `STEP` AP214 & 2D `DXF` CAD packages (`src/cad/`), roll up the component BOM & tolerance-propagated weight range (`src/postproc/bom_and_mass.py`), generate rule-based prototyping/next-iteration recommendations (`src/postproc/recommendations.py`), consolidate modular Antigravity skills, compile the Design Report (`src/postproc/design_report.py`), and run the final fresh-context regulatory compliance audit.  
*Primary Tools:* Antigravity (`pymoo`, `gmsh` OCC, `ezdxf`/R12, `reportlab`, Python, Fresh-Context Audit Subagent).

#### Step-by-Step Actions
1. **[Prompt 7.1]** Run multi-objective Pareto optimization around the passing Stage 6 baseline, generate the full torque-speed-efficiency map from `docs/flux_map_lut.csv`, and perform DFM tolerance and eccentricity sensitivity screening.
2. **[Human action]** Review the Pareto trade-offs, efficiency map (`docs/efficiency_map.png`), and tolerance sensitivity (`docs/tolerance_sensitivity.md`) to select the single design point for freeze.
3. **[Prompt 7.2]** Consolidate verified Stage 5–7 scripts into reusable, modular Antigravity skills under `.agents/skills/`.
4. **[Prompt 7.3]** Export the complete design deliverables package: verified 3D `STEP` and 2D `DXF` CAD files, tolerance-propagated BOM weight-range rollup, prioritized prototyping/next-iteration recommendations, the consolidated Engineering Design Report (MD/PDF/JSON), and the Baseline v3 Design Freeze block.
5. **[Human or AI-agent-assisted]** Inspect the exported `STEP`/`DXF` geometry, BOM mass rollup, and Design Report, then update `docs/Baseline_Requirements_Master.md` directly to Baseline v3.
6. **[Prompt 7.4]** Dispatch a **fresh-context Antigravity audit subagent** to execute the Final Regulatory & Homologation Compliance Audit against active `docs/references/{regulations,assumptions}/` and sign off Gate 7.

**SEARCH TRIGGER:** Pause if DFM tolerances require supplier confirmation (laser vs. wire-EDM tooth-tip minimum width, 200+ °C magnet adhesive shear retention, ISO 1940 G0.4 balancing, or sleeve interference machining tolerances).

#### Exact Copy-Paste Prompts

```text
# Prompt 7.1: Antigravity - Pareto Sensitivity, Flux-Map Efficiency & DFM Tolerance Audit
Run local optimization, flux-map efficiency mapping, and manufacturing tolerance screening around the Stage 6 passing baseline:
1. Multi-Objective Pareto Sweep (Stage-6-Calibrated Surrogate + Final 2D FEA Confirmation):
   - Vary magnet pole arc ratio, slot opening width, split ratio, and conductor strand/layer geometry in a pymoo NSGA-II sweep (or bounded DoE) using the Stage-6-calibrated analytical/LPTN surrogate (NOT direct 2D nonlinear FEA inside every population evaluation) to map Pareto trade-offs across vehicle effective mass penalty M_eff, weighted mission-profile cycle efficiency, and demagnetization/thermal margin; then run a direct 2D nonlinear FEA + LPTN confirmation solve on the selected Pareto knee point.
2. Full-Envelope Efficiency Map (0 to max_operating_speed_rpm, 0 to peak torque):
   - Solve exact MTPA / MTPV / field-weakening trajectories from docs/flux_map_lut.csv via solve_lut_mtpa_fw_trajectory() in src/fea/em_analysis.py (supplemented analytically by evaluate_dq_voltage_speed_reachability() in src/sizing/electrical_analysis.py) bounded by SVPWM V_ll_pk <= inverter_modulation_index_max * v_dc_bus_min_v, including DC+AC copper loss (with R_ew), Bertotti iron loss * core_loss_build_factor varying with BOTH speed AND `(i_d, i_q)` from multiple loaded FEA solutions (NEVER pure speed scaling such as `(N/N_rated)^k`; flag any map point exceeding the digitized core-loss CSV flux-density or frequency range), segmented magnet eddy loss, air-gap windage loss, and inverter_loss_model (if non-null). Cross-check Stage 6 duty-cycle/lap currents from `compute_duty_cycle_lut_currents()` against the efficiency map at matching speed, torque, and `v_dc_bus_min_v`.
   - Score weighted efficiency across duty_cycle_and_objectives.operating_points and export docs/efficiency_map_data.csv and docs/efficiency_map.png (and refresh docs/torque_power_speed_fea.png via src/postproc/envelope_plots.py if final Pareto confirmation updates docs/flux_map_lut.csv).
3. DFM Tolerance Stack-Up & Eccentricity Sensitivity:
   - Evaluate worst-case corners: magnet Br_min vs. Br_nom, magnet orientation +/- 2 deg, full-machine (+/- 10% g_mech) static/dynamic air-gap eccentricity UMP radial force and parallel-path back-EMF/current unbalance (when parallel_paths > 1), and upper-bound core_loss_build_factor.
   - For eccentricity FEA on a shifted air-gap ring, use maxwell_stress_eggshell_force_n() with eggshell_nodal_weights_from_radius() (NEVER maxwell_stress_ump_force_n(), which assumes a concentric uniform ring), retain signed (Fx, Fy), and verify: (a) zero force at zero shift, (b) pull towards the narrowed gap, (c) sign flip when the shift is reversed, (d) near-linear scaling at small shifts, and (e) agreement between at least two air layers. Report both FEA and analytical_eccentricity_ump_n() values separately (never silently take max(FEA, analytical)) and flag large discrepancies. Summarize in docs/tolerance_sensitivity.md.
```

```text
# Prompt 7.2: Antigravity - Consolidate Reusable Agent Skills (SKILL.md)
Distill verified Stage 5-7 scripts into modular Antigravity skills under .agents/skills/:
1. .agents/skills/gmsh-radial-pm-mesh/SKILL.md
2. .agents/skills/fea-fluxmap-and-fault-sweep/SKILL.md
3. .agents/skills/postproc-demag-nvh-audit/SKILL.md
4. .agents/skills/cad-and-deliverables-package/SKILL.md
Each SKILL.md must specify: Skill Name & Purpose, Trigger Conditions, Input Dependencies (including library_lock.json), Deterministic Execution Command, Output Artifacts, and Automated Quality Assertions (pytest). Update root SKILL.md index.
```

```text
# Prompt 7.3: Antigravity - Generate CAD (STEP/DXF), BOM Weight Range, Recommendations & Design Report
Execute export_design_deliverables_package() in src/postproc/design_report.py (backed by src/cad/, src/postproc/bom_and_mass.py, and src/postproc/recommendations.py) to compile docs/deliverables/ and the Baseline v3 Design Freeze block:
1. Parametric CAD Deliverables & Verified Image Pipeline (mm, exact order: (a) export CAD, (b) pass CAD/FEA geometry + magnet-angle parity, (c) `python3 scripts/render_cad.py --draft`, (d) review drafts, (e) `python3 scripts/render_cad.py --final`, (f) `python3 scripts/render_cad.py --check`; build `RadialMotorCadGeometry` via `build_cad_geometry_from_config()`, passing `halbach_pole_axis_alignment` matching FEA, `slot_body_height_m` [or full `slot_depth_m` incl. tooth tip + wedge], explicit rotor-to-shaft coupling via `direct_shrink_fit` or `hub_web`, stepped `bearing_journal_diameter_m` / `bearing_span_m` when applicable, and the same candidate `shaft_outer_diameter_m`, `sleeve_thickness_m`, and widened air-gap geometry matching `candidate_mechanical_airgap_m` used in `build_lptn_parameters()`, `build_windage_kwargs()`, and `build_mesh_geometry_inputs()` so thermal, windage, FEA, and CAD geometry agree—especially when `cfg.rotor_sleeve.radial_thickness_m` is null or the shaft/air gap is upsized):
   - Export 3D STEP AP214 solids (stator_core.step, rotor_core.step incl. hub web if any, rotor_magnets.step incl. skew/axial segments, rotor_sleeve.step if inner-rotor SPM, rotor_shaft.step, winding_envelope.step, housing_envelope.step, motor_assembly.step) and 2D manufacturing DXFs (stator_lamination_2d.dxf, rotor_lamination_2d.dxf, magnet_segment_2d.dxf, motor_cross_section_2d.dxf) plus cad_manifest.json with SHA-256, OCC-measured volumes, `assembly_interference_passed`, and `interference_pairs`. Run `verify_cad_matches_fea_geometry(..., fea_magnet_segments=...)` (matching per-magnet `m_global_angle_deg` mod 360 deg within `0.1 deg`), setting BOTH `ElectromagneticSummary.cad_vs_fea_parity_passed` and `ElectromagneticSummary.cad_vs_fea_magnet_angles_verified`; leaving either unset holds Gate 7 at PENDING.
   - Render all 2D (DXF-backed, uniform arrow lengths, zero label overlaps) and 3D (Gmsh/OCC + Blender Cycles `.venv-render`, no fallback renderer) CAD images via `python3 scripts/render_cad.py --draft`, visually inspect drafts, run `--final`, and run `--check` (writing `image_manifest.json` with canonical geometry-only CAD hashes). Open and visually inspect EVERY final image and record explicit pass/fail notes confirming: (i) magnet colours and arrows match the FEA metadata, (ii) rotor-to-shaft joint, webs, sleeve and air gap are visible and match the CAD, (iii) axial segment joints are visible on outer and cut faces, and (iv) no missing parts, clipped arrows, overlapping text, or stale dimensions. If the CAD changes, regenerate every affected image in the same iteration.
2. BOM & Tolerance-Propagated Weight-Range Rollup (bom_and_mass_rollup.csv):
   - Populate component BOM using CAD solid volumes, explicit 3D `l_ew_per_turn_m` / `a_cu_slot_m2` (reconciled against `expected_copper_mass_kg` from `compute_expected_copper_mass_from_winding()` within `<= 3%`), and manufacturing tolerances, rolling up RSS and worst-case arithmetic min/nom/max masses across Active EM, Active+Insulation, Dry Assembly, Wet Assembly, and Vehicle Effective Mass M_eff, plus specific power and torque density.
3. Consolidated 12-Section Engineering Design Report (design_report_v1.md, design_report_v1.pdf if reportlab installed, design_package_summary.json):
   - Document Control, Provenance (library_lock.json SHA + `input_artifact_hashes` via `compute_input_artifact_hashes()`) & Executive KPI Scorecard (Gate 7 Readiness Status). Single-Source Cascade Rule: if optional 3D handoff FEM supersedes Stage 6 losses, LPTN, or rotordynamics, require mesh convergence (`|d_f| < 2%` quadratic elements / `|d_T| < 2 K`), fluid-property-derived HTCs (never hardcoded constants), explicit reconciliation against Stage 6 2D/LPTN results, and regenerate `efficiency_map`, `fea_demag_audit_summary` (or dated addendum), `design_report`, and `gate7_audit` together.
   - Key Design Requirements & Regulatory Compliance Matrix: Every ComplianceCheckItem marked PASS must compare a sourced achieved value against the limit or cite a verified document; otherwise mark NOT_VERIFIED (never default to PASS and never restate the limit as evidence). Accepted waivers use `WAIVER_ACCEPTED` strictly for `source_category="engineering_assumption"` (never statutory/homologation limits) with a `WaiverRecord` (`approver`, `date` YYYY-MM-DD, `rationale`), counted separately and never as PASS. Report counts for all 5 statuses (PASS, FAIL, WAIVER_REQ, WAIVER_ACCEPTED, NOT_VERIFIED) via summarize_compliance_statuses(); any FAIL/WAIVER_REQ holds Gate 7 at FAIL, any NOT_VERIFIED holds it at PENDING, and valid WAIVER_ACCEPTED sets the row to WAIVER_ACCEPTED.
   - Final Frozen Geometry & CAD Deliverables Manifest (mm and raw SI m, incl. net mechanical air-gap clearance = iron-to-rotor gap minus stator bore sleeve >= mechanical_airgap_min_m).
   - Electromagnetic Performance, Winding & Loss Breakdown + Gate 6 Mesh Convergence & Bertotti Core-Loss Fit Quality (populate `core_loss_fit_max_rel_err_pct`, `core_loss_fit_status`, and `core_loss_fit_range_note` on `ElectromagneticSummary` from Stage 6's `evaluate_bertotti_fit_quality()` via `core_loss_fit_fields_from_check()`; populate peak-load FEA bulk flux-density provenance `flux_density_source="fea"`, `flux_density_operating_point` `"peak_torque"` or `"worst_case_flux"`, `flux_density_torque_nm`, `flux_density_current_arms`, `flux_density_speed_rpm`, and `flux_density_magnet_temp_c` from `compute_bulk_tooth_yoke_b_steel()`; note `evaluate_gate_7_readiness()` holds `Core Magnetic Saturation` at `PENDING` on analytical/rated-only/unsourced values OR when bulk `B_steel` exceeds the lamination B-H saturation knee `stator_steel.b_saturation_knee_t` — NOT full saturation polarization J_s — until `saturation_exceedance_confirmed=True` is set following explicit human confirmation).
   - Inverter Co-Design, IEC PDIV & MCU Controls Handoff (docs/flux_map_lut.csv). SVPWM, PDIV, PWM ratio, and AOC overvoltage cannot be waived; engineering-assumption rated power-factor or ASC current breaches may use `InverterInsulationSummary.power_factor_waiver` / `asc_current_waiver` (`WaiverRecord` with approver, date, rationale), which sets the Inverter Gate 7 row to `WAIVER_ACCEPTED` (never PASS).
   - Worst-Case Fault & Demagnetization Safety Audit (CASE-01..CASE-07, Hot & Cold, incl. `Irrev. Drop (%)` column; any `hk_margin_pct <= 0.0` passing on recoil `< 1.0%` holds Gate 7 `PENDING` until `negative_hk_margin_confirmed=True`).
   - Coupled Thermal LPTN & Hydraulics Summary.
   - Mechanical Integrity, Dual-Extreme Containment/Bridge, Rotordynamics & NVH Summary (populate `torsional_crossings_rpm`, `transient_torsional_peak_shear_pa`, and `transient_torsional_sf` >= `sc_mech_safety_factor_min` / `1.25` default from Stage 6 whenever any crossing lies below `N_overspeed`; when `geom.has_hub_web` is True, also populate `ncr_tilting_rpm`, `ncr_tilting_to_overspeed_ratio` >= 1.3, `hub_end_belling_growth_m`, `shrink_fit_combined_sf` >= `sc_mech_safety_factor_min` / `1.25` default, and `low_speed_two_plane_balance_valid` — omitting them holds Gate 7 at `PENDING`).
   - DFM Tolerance Stack-Up & Pareto Optimization Summary.
   - BOM & Weight-Range Rollup Summary.
   - Prioritized Prototyping Plan, Coupon/Dyno Validation & Next Design Iteration Recommendations (P0/P1/P2).
   - Baseline v3 Design Freeze Block, Assumed Engineering Defaults table (populated by passing `assumptions=collect_report_assumptions(lptn_params.assumptions, windage_assumptions, shaft_assumptions, bom.assumptions)` into `DesignDeliverablePackage`), & Gate 7 Sign-Off.
4. Output a clean Markdown Baseline v3 Update Block ready for Baseline_Requirements_Master.
```

```text
# Prompt 7.4: Antigravity (Fresh Audit Subagent) - Final Regulatory & Baseline Compliance Audit
Act as a strict regulatory and homologation auditor in a FRESH audit context (do not rely on prior implementation chat history). Evaluate Baseline v3 (docs/Baseline_Requirements_Master.md and docs/deliverables/) directly against the active official technical regulations and approved assumptions in docs/references/regulations/ and docs/references/assumptions/ (ignore docs/references/rejected/):
1. Reconcile 100% of the Constraint IDs in Baseline_Requirements_Master Section 4 (Stage 1 Regulatory Compliance Matrix) against Baseline v3 with zero omitted clauses, explicitly checking:
   - Active mass and mass declaration band (±% RSS and worst-case arithmetic max),
   - Package envelope dimensions (outer diameter, housing wall, active/total axial length, mechanical air gap),
   - Minimum electrical steel lamination thickness floor and magnet segmentation rules,
   - Phase-count, rotor position sensor, and non-variable-inertia rules (if applicable),
   - Overspeed test factor and rotor containment / tip-speed rules,
   - Cooling medium bans, inlet/bulk/wall-film temperatures, and cold-soak ambient floor,
   - UCG safe-state, DC-link voltage ceiling, HV isolation, and PDIV limits,
   - Material composition, heavy rare-earth, modulus/density, and cost-cap rules.
2. Output a structured table covering EVERY Stage 1 Constraint ID:
   Constraint ID | Parameter Name | Achieved Value | Regulatory Limit | Status (PASS/FAIL/WAIVER_REQ/WAIVER_ACCEPTED/NOT_VERIFIED) | Article Citation
   Every PASS requires a sourced achieved value compared against the limit or a cited verified document; otherwise mark NOT_VERIFIED (never default to PASS, and never restate the limit as evidence). Use `WAIVER_ACCEPTED` ONLY for engineering assumptions (never statutory/homologation limits), recording `approver`, `date` (YYYY-MM-DD), and `rationale`, and count it separately from PASS.
3. Confirm explicitly at the bottom: "Stage 1 Constraint IDs Reconciled: X / X (0 omitted)", record the exact audited `Summary SHA-256: <sha256>` of `docs/deliverables/design_package_summary.json` (plus confirm every open Gate 5 `FLAG` in `docs/gate5_audit.md` is closed or explicitly carried forward, and verify net mechanical air-gap clearance `net_mechanical_airgap_m >= mechanical_airgap_min_m` and net-gap dynamic closure `< 35%`), report the count of each status (PASS, FAIL, WAIVER_REQ, WAIVER_ACCEPTED, NOT_VERIFIED), hold Gate 7 if any FAIL, WAIVER_REQ, or NOT_VERIFIED row remains (or any invalid/statutory WAIVER_ACCEPTED), and flag any ambiguity immediately with "HOMOLOGATION ATTENTION REQUIRED". Save the reconciliation table to docs/gate7_audit.md.
```

**DECISION GATE 7:** Verify zero compliance `FAIL`, `WAIVER_REQ`, or `NOT_VERIFIED` rows in the fresh-context Prompt 7.4 audit (every `PASS` backed by a sourced value compared with the limit or a cited verified document, with all 5 per-status counts reported and any `WAIVER_ACCEPTED` limited to engineering assumptions with approver/date/rationale and counted separately from `PASS`), verified net mechanical air-gap clearance (`iron-to-rotor gap - bore sleeve >= mechanical_airgap_min_m`), verified eccentricity UMP FEA checks (using `maxwell_stress_eggshell_force_n()` with zero force at zero shift, pull towards narrowed gap, sign flip on reversed shift, near-linear small-shift scaling, and `>= 2`-layer agreement), positive demag margin across all fault cases (including ODE-computed SC peaks) at `t_magnet_max_c`, positive cold/hot sleeve contact pressure (or outer-rotor/IPM bridge safety factor), `T_sc_pk` mechanical survival, critical speed margin, LPTN continuous/pulse hotspot compliance, verified STEP/DXF CAD exports (`cad_manifest.json`), tolerance-propagated BOM weight-range compliance (`bom_and_mass_rollup.csv`), prioritized prototyping/next-iteration recommendations, consolidated Design Report (`design_report_v1.md`/`.pdf`), and complete `library_lock.json` provenance. Freeze the design repo and hand off `docs/flux_map_lut.csv` to controls and verified `STEP`/`DXF` CAD packages to 3D CAD, structural, and CHT CFD teams.

---

## Section 4: Operational Guardrails & Best Practices

1. **Physics Verification Over Blind Trust:** Treat all LLM-generated FEA scripts and equations as drafts; inspect periodic boundaries, air-gap sliding interfaces, mesh density, and assert physical invariants (`efficiency < 1.0`, energy balance) with `pytest`.
2. **Never Fabricate Material Curves:** Only use digitized SI CSVs from verified manufacturer PDFs/lab tests registered in `data/materials/catalog.yaml`. Never extrapolate missing B-H > 1.8 T, >1 kHz loss, or `T_max` demag curves.
3. **Antigravity Surface & Cost Control:** Keep **Agent-Assisted / Plan Review** active. Scope prompts to explicit files/directories and checkpoint long sessions into markdown summaries.
4. **Reference Corpus Hygiene & PDF Provenance:** Keep active specs exclusively in `docs/references/{regulations,datasheets,assumptions}/`, move superseded drafts and discarded candidates to `docs/references/rejected/` (folders, assumption specs, and `docs/references/references_links.yaml` are Git-tracked; third-party PDFs stay local, gitignored, and recorded with SHA-256 in `references_links.yaml`), cite exact `filename + article/section + page` on every extracted limit, and run Prompts **5.3** & **7.4** in fresh-context review subagents.
5. **Deterministic Local Execution (Stages 4–7):** Live web discovery is permitted in Stages 1–2 research passes; during Stages 4–7 sizing, FEA, thermal, mechanics, optimization, and test runs, Antigravity operates strictly on version-controlled local files (`config/design_requirements.json`, `data/materials/`, `docs/references/`, `library_lock.json`).
6. **Hardware & 3D Thermal Reality Check:** 2D FEA omits end-turn leakage inductance, axial fringing, 3D magnet eddy paths, and conjugate coolant flow; include analytical $L_{\text{ew}}, R_{\text{ew}}$ and axial segmentation corrections in Stages 5–7 and treat 2D + LPTN as screening before 3D FEA and CHT CFD sign-off.
7. **Coupled Inverter–Machine–Thermal Boundaries:** Never size an electric machine in isolation from low-SOC `V_dc_min` SVPWM headroom, `f_sw / f_e,max`, ASC `I_ch` / cold UCG `E_ll_pk`, `dV/dt` PDIV, dual-extreme cold/hot sleeve `ΔCTE` lift-off, `T_sc_pk` shaft torsion, and LPTN hotspot temperatures.
8. **Upstream Library Provenance (`library_lock.json`):** Downstream design repositories pull frozen snapshots from `EM-Design-Workflow` pinned by exact Git commit SHA and file SHA-256 checksums, keeping upstream read-only and downstream reproducible.
9. **3-Tier Exception-Driven Gate Policy (`[auto]` / `[agent]` / `[human]`):** Automated scripts (`scripts/status.py`) and AI agents execute and verify routine checks directly; human sign-off at each gate is reserved for engineering judgment, trade-off locks, envelope/Pareto selection, and **exception confirmations** whenever an automated check or AI agent flags a critical breach (such as bulk magnetic saturation exceeding `stator_steel.b_saturation_knee_t`, curve frequency/temperature shortfall, demag margin `< 5%`, or Bertotti fit `WARN`).
