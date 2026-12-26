# FE_S13_Rear_MGU_v2

*Formula E Gen4-Class Rear MGU — End-to-End AI-Assisted, Physics-Grounded Electric Machine Design Case Study*

> **Design Status:** `HOLD_OPEN_ISSUES` — Open-Source Engineering Case Study (**Not Released for Production Tooling**). Every unresolved limit breach, waiver request, assumption, and validation gap is documented transparently below, in [docs/gate7_audit.md](docs/gate7_audit.md), and in [docs/deliverables/design_report_v1.md](docs/deliverables/design_report_v1.md).

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/deliverables/cad/render/motor_cutaway_isometric.png" alt="3D Cutaway Isometric Render of FE_S13_Rear_MGU_v2" width="100%" /><br />
      <sub><em>3D Cutaway Isometric — 48-Slot Stator, 8-Pole Halbach Rotor, CFRP Sleeve &amp; Stepped Hollow Shaft</em></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/deliverables/cad/render/motor_exploded_isometric.png" alt="Exploded Assembly Render of FE_S13_Rear_MGU_v2" width="100%" /><br />
      <sub><em>Exploded Assembly — Clash-Free 10-Part Parametric CAD</em></sub>
    </td>
  </tr>
</table>

## Project Purpose

This repository is an open-source demonstration of an end-to-end **AI-assisted, physics-grounded electric machine design workflow** — built from [`EM-Design-Workflow`](https://github.com/SelinAriaTur/EM-Design-Workflow) (`library_lock.json` scaffold SHA `fcf401fc7407aa880994e406ae89b2126fbd596f`; `config/design_requirements.json` preserves its original Stage 3 frozen `library_provenance` SHA `4716233ffe2e5a12589a76589e8c1ea45ed35dd3`).

Rather than targeting manufacturing release, the goal is to showcase how an AI-assisted engineering process can carry a Formula E Gen4-class rear MGU concept deterministically from **raw regulatory bounds → locked material provenance → analytical sizing → coupled 11-node LPTN thermal screening → nonlinear 2D GetDP FEA & flux-map LUT → dynamic short-circuit ODEs → 3D multiphysics checks → clash-free 10-part STEP/DXF CAD & tolerance-propagated BOM**, while enforcing automated `pytest` invariants and honest, AI-agent-run (fresh-context) decision-gate audits that surface shortcomings instead of hiding them.

## Frozen Baseline Snapshot (`Rank #3` — Stage 7 Remediated)

| Domain | Specification / Verified Metric |
| :--- | :--- |
| **Topology** | `radial_inner_rotor`, `spm_halbach` (`2`-seg/pole, block-centered `0°/−90°/−180°/−270°` relative pattern matching FEA), distributed double-layer, `p = 4` (`8`-pole), `Q_s = 48`, asymmetric `6`-phase (`30°` shift, `star_isolated`, `a = 2`), `k_w1 = 1.000`, `N_s = 20` turns/phase |
| **Active & Structural Materials** | `VACOFLUX 48` (`0.10 mm`, `k_st = 0.93`), `RECOMA 35E` (`Sm2Co17`, `L_seg = 2.0 mm`), `Ti-6Al-4V` hub + `2×12.5 mm` solid end webs (`z = ±68.75 mm`, `48 mm` shaft fit, `dr = 55 µm`, `p_cold/hot = 62.5 / 83.9 MPa`, `SF_comb = 1.86` total / `1.49` uneven `>= 1.25`), `17-4PH H925` stepped hollow shaft (`48 mm` center / `35 mm` journals), `IM7/T1000G + CYCOM 5250-4 BMI` CFRP sleeve (`3.0 mm`), `Al 7075-T6` housing, `Castrol ON DC 15` direct in-slot oil |
| **Envelope** | `OD = 206.0 mm` (`<= 215.0 mm`), `L_tot = 275.0 mm` housing/endbell envelope (`315.0 mm` overall incl. stepped shaft journals; both `<= 320.0 mm`), `L_stk = 150.0 mm`, `g_mech = 1.25 mm` iron-to-sleeve (`0.85 mm` net clear gap with `0.40 mm` bore sleeve → **`REG-33: FAIL`**) |
| **3D CAD Mass Rollup** | 10-part clash-free CAD (`0` clashes / `45` pairs, `0.00%` overhead estimate): Active+Insul nom **`23.94 kg`** (RSS `23.58–24.42 kg`, WC max `24.98 kg`), Dry RSS **`32.48 kg`** (`±1.51% <= ±3.0%` FIA Art. 3.3), Copper parity `6.492 kg` (`0.00%` diff vs EM model), peak specific power `14.62 kW/kg` active / `10.78 kW/kg` dry |
| **Electromagnetics & Efficiency** | `T_rated = 230.3 N·m` (`180 kW @ 7,500 rpm`), `T_peak = 449.1 N·m` (`352.7 kW` unthrottled shaft), torque ripple `0.51% pk-pk`, peak `η_mot = 98.11%`, 6-pt mission `820 V` `η_mot = 97.39%` (`η_sys = 96.80%`), authoritative `P_mag,3D = 461.64 W` GetDP / `464.03 W` Helmholtz (`0.52%` diff) |
| **Thermal Closure** | 11-node LPTN steady `T_w = 96.2 °C`, `T_mag = 145.8 °C <= 200 °C`, `T_sl = 144.8 °C <= 204 °C`, `10 s` peak `T_w = 139.0 °C`, `3 s` stall `T_w = 151.3 °C`; 3D FEA `T_w,max = 95.8 °C` under *shared* LPTN convective BCs (checks 3D conduction/gradients, not independent CFD confirmation) |
| **Mechanics, 3D Modal & Rotordynamics** | CFRP sleeve hoop `SF = 1.61 >= 1.50` *(uniform model, excludes end-web effect; local hot-overspeed est. `1,292 MPa`, `SF = 1.39` rotor end / `1.42` web center — below `1.50` req, FEA confirmation pending)*, `p_slv >= 28.8 MPa`, `p_hub_mag >= 5.66 MPa`; shaft SC torsion `SF = 17.56` (`48 mm` center span) / `~6.0` scaled to stepped `35 mm` journals (`>= 1.25`); `P2 TET10` stator yoke+housing `r=2` ovaling `907.4 Hz` (`0.62%` 2-level mesh convergence); coupled stepped-shaft + `2×12.5 mm` end-web `N_cr1,BW = 59,383 rpm` (`2.25× N_ov`), tilting `N_cr,tilt,BW = 90,980 rpm` (`3.45× N_ov`), end-vs-web belling `0.023 mm` *(hot-standstill full hub variation `0.171 mm`: `+95.8 µm` end to `-75.0 µm` mid-bay)*, 2-plane balance valid (`True`) |
| **Gate 7 Status & Compliance** | Automated checklist `7 / 10 PASS \| 3 FAIL \| 0 PENDING` (**`HOLD_OPEN_ISSUES`**); `36` Stage 1 clauses: `22 PASS \| 1 FAIL (REG-33) \| 2 WAIVER_REQ (REG-09, REG-17) \| 0 WAIVER_ACCEPTED \| 11 NOT_VERIFIED` — see [docs/gate7_audit.md](docs/gate7_audit.md) |

## Visual Highlights (Cross-Sections, FEA & 3D Multiphysics)

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/deliverables/cad/render/motor_cross_section_2d_coloured.png" alt="2D Radial Cross-Section" width="100%" /><br />
      <sub><em>2D Radial Cross-Section (48 Slots / 8 Halbach Poles / CFRP Sleeve)</em></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/deliverables/cad/png/motor_axial_section_2d.png" alt="2D Axial R-Z Cutaway" width="100%" /><br />
      <sub><em>2D Axial (R–Z) Section — 2×12.5 mm End Webs &amp; Stepped 35 mm Journals</em></sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/torque_power_speed_fea.png" alt="FEA Torque-Speed and Power-Speed Envelopes" width="100%" /><br />
      <sub><em>Stage 6 FEA LUT Torque-Speed &amp; Power-Speed Envelopes vs. Stage 5</em></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/efficiency_map.png" alt="Efficiency Maps" width="100%" /><br />
      <sub><em>Motor &amp; System Efficiency Maps (Authoritative P_mag,3D = 461.6 W)</em></sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/fea_field_contour.png" alt="2D FEA Field Contour and NVH FFT" width="100%" /><br />
      <sub><em>2D Nonlinear FEA |B| Field, Full-360° Fault Audit &amp; NVH Radial Pressure FFT</em></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/handoff/handoff_3d_summary.png" alt="3D Multiphysics Handoff Summary" width="100%" /><br />
      <sub><em>3D Multiphysics: REG-34 DC Limiter, Eddy Shielding, Oil ΔP &amp; Gyroscopic Campbell</em></sub>
    </td>
  </tr>
</table>

The full 12-render CAD gallery lives in [docs/deliverables/cad/render/](docs/deliverables/cad/render/) and manufacturing 2D DXF drawings in [docs/deliverables/cad/dxf/](docs/deliverables/cad/dxf/).

## Known Design-Stage Shortcomings & Open Gate 7 Holds

These items are intentionally kept visible rather than masked or tuned away:

| ID / Area | Status | Observed vs. Target | Notes for Iteration 2 / Production |
| :--- | :---: | :--- | :--- |
| **`REG-33` Net Clear Airgap** | `FAIL` | `0.85 mm` net fluid gap vs. `1.00 mm` floor (`63.8%` dynamic closure on net gap `> 35%` guideline; `2×12.5 mm` end webs) | `0.40 mm` bore sleeve sits inside the `1.25 mm` iron-to-sleeve gap; frozen `0.85 mm` retained |
| **`CASE-04` Corner Demag** | `PASS` *(confirmed on recoil)* | Localized pole-corner `H_k = -12.31%` (`H_D5 = -1.7%`), bulk nonlinear recoil drop **`0.0385% <= 0.5%`** (`PASS (recoil)`) | Confirmed by project owner `2026-12-26` for case-study evaluation (`negative_hk_margin_confirmed = True`); add `0.3–0.5 mm` pole-corner chamfers before tooling |
| **Magnetic Saturation at Peak Torque** | Open | Design report check uses sizing-stage values (tooth `1.97 T`, back iron `1.67 T`). A later finite element run at about `350 kW` and `7,500 rpm` gave `2.23 T` and `2.27 T`, against a limit of `2.30 T` | Repeat the check with finite element results. The same iteration will review peak regeneration, because `366 kW` at the shaft needs about `466 N·m` at `7,500 rpm`, above the `449 N·m` peak torque |
| **`REG-09` Rated Power Factor** | `WAIVER_REQ` | `PF_rated = 0.848` @ `180 kW / 7,500 rpm` vs. `0.88` engineering assumption (`-0.032`) | Open waiver request (`WAIVER_ACCEPTED = 0`); assumption-level target, not a statutory FIA cap |
| **`REG-17` Sustained ASC Current** | `WAIVER_REQ` | Hot `I_ch = 305.5 A_rms` (cold ODE `319.0 A_rms`) vs. `230.0 A_rms` cont. rating | Open waiver request (`WAIVER_ACCEPTED = 0`); `CAS380M17HM3` thermal SOA passes (`T_vj = 121.6 / 135.2 °C <= 175 °C` typ `R_ds,on`); enforce `R_th,cf <= 0.03 K/W` |
| **3D Thermal FEA HTC Basis** | Disclosed | 3D FEA `T_w,max = 95.8 °C` vs. LPTN `96.2 °C` | Both models **share the same LPTN convective HTCs**, so agreement checks 3D conduction/gradients — not independent CFD validation of the HTCs (`OpenFOAM` external) |
| **Active + Insulation WC Mass (`REC-02`)** | Watch | Nominal `23.94 kg <= 24.0 kg`, RSS max `24.42 kg`, WC max `24.98 kg` | `2×12.5 mm` solid end webs (`55 µm` fit, `SF = 1.86` total / `1.49` uneven); dry RSS band is `±1.51% <= ±3.0%` (FIA Art. 3.3) |
| **System / Vehicle Clauses (`11`)** | `NOT_VERIFIED` | `REG-10`–`14`, `22`, `24`–`26`, `34`, `36` | Out-of-scope vehicle/HV test dossiers, costed BOM pricing, TL 112 SKUs, MCU `350 kW` DC limiter spec, UN 38.3 certs |
| **Material Curve & Snapshot Gaps** | Open | `7` `[Case Study Assumption]` supplier datasets + superseded Stage 7.1 MD | `VACOFLUX 48` CSV ends at `1,000 Hz`, `RECOMA 35E` CSV starts at `20 °C`; `docs/tolerance_sensitivity.md` Sec. 1–2 marked superseded (`8.21 W` pre-remediation) |

## Workflow Traceability (Stages 1–7 & 3D Handoff)

| Stage | Scope | Primary Artifacts |
| :--- | :--- | :--- |
| **Stage 1** | Mission discovery, regulatory extraction & Baseline v1 | [docs/mission_brief.md](docs/mission_brief.md), [docs/Baseline_Requirements_Master.md](docs/Baseline_Requirements_Master.md) |
| **Stage 2** | Material discovery, topology trade-off & Baseline v2 | [docs/stage_outputs/2.1_material_discovery.md](docs/stage_outputs/2.1_material_discovery.md), [docs/stage_outputs/2.2_material_topology_brief.md](docs/stage_outputs/2.2_material_topology_brief.md) |
| **Stage 3** | Fault/demag matrix & frozen SI contract (Schema v2.3) | [config/design_requirements.json](config/design_requirements.json), `library_lock.json` |
| **Stage 4** | Environment audit & Gmsh/GetDP smoke verification | [docs/stage_outputs/4.1_env_audit_plan.md](docs/stage_outputs/4.1_env_audit_plan.md), [docs/workflow/smoke_status.json](docs/workflow/smoke_status.json) |
| **Stage 5** | Analytical sizing, 11-node LPTN screening & Gate 5 audit | [docs/analytical_screening_results.md](docs/analytical_screening_results.md), [docs/gate5_audit.md](docs/gate5_audit.md) |
| **Stage 6** | 2D nonlinear FEA, flux-map LUT, SC ODEs, losses, NVH & demag | [docs/flux_map_lut.csv](docs/flux_map_lut.csv), [docs/fea_demag_audit_summary.md](docs/fea_demag_audit_summary.md) |
| **Stage 7** | Tolerance/Pareto audit, STEP/DXF CAD, BOM, 12-section report & Gate 7 audit | [docs/tolerance_sensitivity.md](docs/tolerance_sensitivity.md), [docs/deliverables/design_report_v1.md](docs/deliverables/design_report_v1.md), [docs/gate7_audit.md](docs/gate7_audit.md) |
| **3D Handoff** | Clash-free 10-part CAD/BOM closure, 3D multiphysics & MCU controls spec | [docs/handoff/cad_bom_closure.md](docs/handoff/cad_bom_closure.md), [docs/handoff/multiphysics_3d_report.md](docs/handoff/multiphysics_3d_report.md), [docs/handoff/mcu_controls_spec.md](docs/handoff/mcu_controls_spec.md) |

## Quickstart

Requires Python `>= 3.11` on macOS Apple Silicon (ARM64) or Linux. `gmsh` and `getdp` are optional for inspecting deliverables and running unit tests (tests requiring `getdp` skip cleanly when unavailable) and required for full FEA re-runs.

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[all]"
python3 scripts/status.py
python3 scripts/validate_config.py
python3 -m pytest -v
```

## Key Workflow Commands

- Check stage, next prompt, gate holds, and engineering flags: `python3 scripts/status.py`
- Validate `config/design_requirements.json` (Schema v2.3, raw SI units): `python3 scripts/validate_config.py`
- Run 3D multiphysics checks (eddy, Neumann EW, LPTN-BC 3D thermal, P2 TET10 modal, gyroscopic rotordynamics): `python3 -u -m src.handoff.multiphysics_3d_fea`
- Export active STEP/DXF & 12-section report: `python3 -u -m src.postproc.build_stage7_deliverables`
- Export detailed non-active 3D CAD & run 10-part boolean clash check: `python3 -u -m src.handoff.detailed_3d_cad_bom`
- Check repository hygiene (no tracked PDFs, home paths, or secrets): `python3 -m pytest tests/test_repo_hygiene.py`

## Repository Layout

- `config/design_requirements.json` — Frozen SI design contract (Schema v2.3).
- `data/materials/` — Pinned, SHA-256-verified SI material curves (`library_lock.json`).
- `docs/Baseline_Requirements_Master.md` — Living specification (`v1` → `v2` → `v3`).
- `docs/gate7_audit.md` — AI-agent-run (fresh-context) Gate 7 compliance & reconciliation audit (`HOLD_OPEN_ISSUES`).
- `docs/handoff/` — MCU controls handoff, detailed 3D CAD/BOM closure (10-part clash-free), and 3D multiphysics checks.
- `docs/references/` — Active `regulations/`, `datasheets/`, `assumptions/`, `rejected/`, and `references_links.yaml`.
- `docs/deliverables/` — Stage 7 `STEP`/`DXF` CAD (`cad/{step,dxf,png}/`), 3D/2D renders (`cad/render/`), `bom_and_mass_rollup.csv`, `design_report_v1.md`, and `design_package_summary.json` (generated `.pdf` is gitignored).
- `docs/workflow/` — Stage workflow playbook, prompt catalog, `progress.yaml`, and `smoke_status.json`.
- `src/` & `tests/` — Deterministic multi-physics sizing, LPTN, mechanics, FEA, CAD, post-processing, and `pytest` invariants.

## License, Third-Party Notices & Disclaimer

- Original scripts, configuration schemas, tests, and original documentation are licensed under the standard [MIT License](LICENSE).
- Scope restrictions, excluded third-party supplier datasheets / FIA regulations, digitized CSV caveats, and trademark notices live in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
- Generated PDF deliverables (`docs/deliverables/*.pdf`) are gitignored; regenerate locally with `python3 -u -m src.postproc.build_stage7_deliverables`.
- All decision-gate audits in this repository were executed by fresh-context **AI agents** for reproducible engineering demonstration and do **not** constitute a Professional Engineer (PE) sign-off, safety certification, or FIA homologation approval.
