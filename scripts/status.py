"""Report current project stage, next prompt (all 22 in order), gate checks, and blockers."""

from __future__ import annotations

import sys

if sys.version_info < (3, 11):
    sys.stderr.write(
        f"Error: Python 3.11+ is required (running {sys.version.split()[0]} via {sys.executable}).\n"
        "Activate your virtual environment first (e.g. `source .venv/bin/activate`).\n"
    )
    raise SystemExit(1)

import argparse
import csv
import datetime as dt
import hashlib
import importlib.util
import json
import math
import os
import platform
import re
import shutil
import subprocess
from pathlib import Path
from typing import Any

import yaml

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.config_loader import (  # noqa: E402
    check_config_plausibility,
    check_example_similarity,
    check_gate3_spec_feasibility,
    load_design_requirements,
)
from src.materials.helpers import verify_library_lock  # noqa: E402
from src.reference_utils import validate_references_links  # noqa: E402

_DOC_STATUS_RE = re.compile(r"\*\*Document Status:\*\*\s*`?([^`\n]+)`?", re.IGNORECASE)

_PLACEHOLDER_VALUES = frozenset({"", "tbd", "n/a", "na", "none", "todo", "pending", "null"})


def _is_filled_non_placeholder(val: str) -> bool:
    cleaned = val.strip().strip("`").strip()
    if cleaned.lower() in _PLACEHOLDER_VALUES:
        return False
    if "____" in cleaned or ("<" in cleaned and ">" in cleaned):
        return False
    return True


def _is_valid_iso_date(val: Any) -> bool:
    if not isinstance(val, str):
        return False
    cleaned = val.strip().strip("`").strip()
    if not re.fullmatch(r"\d{4}-\d{2}-\d{2}", cleaned):
        return False
    try:
        dt.date.fromisoformat(cleaned)
    except ValueError:
        return False
    return True


def _is_valid_waiver_dict(w: Any) -> bool:
    if not isinstance(w, dict):
        return False
    approver = w.get("approver")
    rationale = w.get("rationale")
    return (
        isinstance(approver, str)
        and _is_filled_non_placeholder(approver)
        and isinstance(rationale, str)
        and _is_filled_non_placeholder(rationale)
        and _is_valid_iso_date(w.get("date"))
    )



PROMPT_ORDER: tuple[tuple[str, int], ...] = (
    ("1.1", 1),
    ("1.2", 1),
    ("1.3", 1),
    ("2.1", 2),
    ("2.2", 2),
    ("2.3", 2),
    ("3.1", 3),
    ("3.2", 3),
    ("4.1", 4),
    ("4.2", 4),
    ("5.1", 5),
    ("5.2", 5),
    ("5.2b", 5),
    ("5.3", 5),
    ("6.1", 6),
    ("6.2", 6),
    ("6.3a", 6),
    ("6.3b", 6),
    ("7.1", 7),
    ("7.2", 7),
    ("7.3", 7),
    ("7.4", 7),
)

_PROMPT_PATHS: dict[str, str] = {
    "1.1": "docs/workflow/prompts/1.1_mission_discovery.md",
    "1.2": "docs/workflow/prompts/1.2_compliance_matrix.md",
    "1.3": "docs/workflow/prompts/1.3_baseline_v1.md",
    "2.1": "docs/workflow/prompts/2.1_material_discovery.md",
    "2.2": "docs/workflow/prompts/2.2_material_topology_brief.md",
    "2.3": "docs/workflow/prompts/2.3_baseline_v2.md",
    "3.1": "docs/workflow/prompts/3.1_fault_demag_matrix.md",
    "3.2": "docs/workflow/prompts/3.2_design_requirements_json.md",
    "4.1": "docs/workflow/prompts/4.1_env_audit_plan.md",
    "4.2": "docs/workflow/prompts/4.2_gate4_verification.md",
    "5.1": "docs/workflow/prompts/5.1_verify_config_loader.md",
    "5.2": "docs/workflow/prompts/5.2_analytical_sizing.md",
    "5.2b": "docs/workflow/prompts/5.2b_lptn_prescreening.md",
    "5.3": "docs/workflow/prompts/5.3_gate5_audit.md",
    "6.1": "docs/workflow/prompts/6.1_material_curve_validation.md",
    "6.2": "docs/workflow/prompts/6.2_gmsh_2d_mesh.md",
    "6.3a": "docs/workflow/prompts/6.3a_noload_flux_map.md",
    "6.3b": "docs/workflow/prompts/6.3b_sc_ode_fea_demag.md",
    "7.1": "docs/workflow/prompts/7.1_pareto_efficiency_dfm.md",
    "7.2": "docs/workflow/prompts/7.2_consolidate_skills.md",
    "7.3": "docs/workflow/prompts/7.3_cad_bom_report.md",
    "7.4": "docs/workflow/prompts/7.4_final_compliance_audit.md",
}

_GATE_COMMIT_MESSAGES: dict[int, str] = {
    1: "Gate 1: Freeze regulatory, mission, and operating envelope (Baseline v1)",
    2: "Gate 2: Lock materials, topology, and library_lock.json (Baseline v2)",
    3: "Gate 3: Freeze SI design_requirements.json and pinned material snapshot",
    4: "Gate 4: Verify local toolchain and FEA smoke test",
    5: "Gate 5: Analytical sizing, LPTN screening, and candidate selection",
    6: "Gate 6: 2D nonlinear FEA, flux-map LUT, and demag/SC audit",
    7: "Gate 7: Final design freeze, CAD/BOM, and Design Report (Baseline v3)",
}

_PROGRESS_HEADER = (
    "# Recorded prompt completions for scripts/status.py (do not overwrite on --refresh-workflow).\n"
    "# Managed via: python3 scripts/status.py --complete <prompt_id> [--output <path>]\n"
)


def _progress_path(project_root: Path) -> Path:
    return project_root / "docs" / "workflow" / "progress.yaml"


def _smoke_marker_path(project_root: Path) -> Path:
    return project_root / "docs" / "workflow" / "smoke_status.json"


def _load_progress(project_root: Path) -> dict[str, dict[str, Any]]:
    path = _progress_path(project_root)
    if not path.is_file():
        return {}
    try:
        loaded = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError:
        return {}
    if not isinstance(loaded, list):
        return {}
    out: dict[str, dict[str, Any]] = {}
    for item in loaded:
        if isinstance(item, dict) and item.get("prompt_id"):
            out[str(item["prompt_id"])] = dict(item)
    return out


def record_prompt_completion(
    project_root: Path,
    prompt_id: str,
    *,
    output: str | None = None,
) -> dict[str, Any]:
    """Append or update a prompt completion record in `docs/workflow/progress.yaml`."""
    if prompt_id not in _PROMPT_PATHS:
        raise ValueError(
            f"Unknown prompt ID {prompt_id!r}. Valid IDs: {', '.join(pid for pid, _ in PROMPT_ORDER)}"
        )
    path = _progress_path(project_root)
    path.parent.mkdir(parents=True, exist_ok=True)
    current = _load_progress(project_root)
    entry: dict[str, Any] = {
        "prompt_id": prompt_id,
        "completed_on": dt.date.today().isoformat(),
    }
    if output:
        entry["output"] = output
    elif prompt_id in current and current[prompt_id].get("output"):
        entry["output"] = current[prompt_id]["output"]
    current[prompt_id] = entry

    ordered_entries = [current[pid] for pid, _ in PROMPT_ORDER if pid in current]
    path.write_text(
        _PROGRESS_HEADER + yaml.safe_dump(ordered_entries, sort_keys=False),
        encoding="utf-8",
    )
    return entry


def _is_mission_brief_filled(mission_path: Path) -> bool:
    """Return True if all non-optional bullet lines in `docs/mission_brief.md` are filled."""
    if not mission_path.is_file():
        return False
    for raw_line in mission_path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line.startswith("-"):
            continue
        label = line.split(":", 1)[0].lower() if ":" in line else ""
        if "optional" in label:
            continue
        value = line.split(":", 1)[1] if ":" in line else line
        if "<e.g." in value or "<" in value or "___" in value:
            return False
    return True


def _classify_baseline_status(baseline_path: Path) -> tuple[str, str]:
    """Return `(normalized_version, raw_status_line)` from `docs/Baseline_Requirements_Master.md`."""
    if not baseline_path.is_file():
        return "missing", "missing"
    text = baseline_path.read_text(encoding="utf-8")
    m = _DOC_STATUS_RE.search(text)
    raw = m.group(1).strip() if m else "unknown"
    low = raw.lower()
    if "v3" in low or "freeze" in low:
        return "v3", raw
    if "v2" in low:
        return "v2", raw
    if "v1" in low:
        if "draft" in low and "complete" not in low:
            return "v1_draft", raw
        return "v1_complete", raw
    return "unknown", raw


def _baseline_has_matrix_entries(baseline_path: Path) -> bool:
    if not baseline_path.is_file():
        return False
    text = baseline_path.read_text(encoding="utf-8")
    sec4 = re.search(r"##\s+4\.\s+Regulatory Compliance Matrix.*?(?=\n##\s+5\.|\Z)", text, re.S)
    if not sec4:
        return False
    block = sec4.group(0)
    rows = [
        ln.strip()
        for ln in block.splitlines()
        if ln.strip().startswith("|") and "---" not in ln and "Constraint ID" not in ln
    ]
    for row in rows:
        cells = [c.strip() for c in row.strip("|").split("|")]
        if len(cells) >= 3 and any(c for c in cells[1:]):
            return True
    return False


def _baseline_has_fault_entries(baseline_path: Path) -> bool:
    if not baseline_path.is_file():
        return False
    text = baseline_path.read_text(encoding="utf-8")
    sec6 = re.search(r"##\s+6\.\s+Worst-Case Fault.*?(?=\n##\s+7\.|\Z)", text, re.S)
    if not sec6:
        return False
    block = sec6.group(0)
    if "Reserved for Stage 3" in block:
        return False
    for case_id in ("CASE-01", "CASE-02", "CASE-03", "CASE-04", "CASE-05", "CASE-06"):
        if case_id not in block:
            return False
    return True


def _extract_open_human_gate_items(project_root: Path, gate_num: int) -> list[str]:
    """Return short descriptions of unchecked `- [ ] \\`[human]\\`` items for `## Gate <N>`."""
    gates_path = project_root / "docs" / "DECISION_GATES.md"
    if not gates_path.is_file():
        return []
    text = gates_path.read_text(encoding="utf-8")
    sec = re.search(
        rf"^##\s+Gate\s+{gate_num}\b.*?(?=^##\s+Gate\s+|\Z)",
        text,
        re.MULTILINE | re.DOTALL,
    )
    if not sec:
        return []
    items: list[str] = []
    for line in sec.group(0).splitlines():
        if re.match(r"^- \[ \] `\[human\]` ", line):
            desc = re.sub(r"^- \[ \] `\[human\]`\s*", "", line).strip()
            if len(desc) > 120:
                desc = desc[:117] + "..."
            items.append(desc)
    return items


_CORE_PYTHON_PACKAGES: tuple[str, ...] = (
    "pydantic",
    "numpy",
    "scipy",
    "yaml",
    "matplotlib",
    "pytest",
)
_OPTIONAL_STAGE7_PACKAGES: tuple[str, ...] = (
    "pymoo",
    "ezdxf",
    "reportlab",
)


def _check_host_environment() -> dict[str, Any]:
    """Check host platform, Python version, core packages, and optional Stage 7 packages."""
    sys_name = platform.system()
    machine = platform.machine()
    is_macos_arm64 = (sys_name == "Darwin") and (machine == "arm64")
    missing_core = [pkg for pkg in _CORE_PYTHON_PACKAGES if importlib.util.find_spec(pkg) is None]
    missing_opt = [pkg for pkg in _OPTIONAL_STAGE7_PACKAGES if importlib.util.find_spec(pkg) is None]
    return {
        "platform": sys_name,
        "machine": machine,
        "python_version": platform.python_version(),
        "is_macos_arm64": is_macos_arm64,
        "core_packages_ok": not missing_core,
        "missing_core_packages": missing_core,
        "missing_optional_packages": missing_opt,
    }


def _parse_gate2_max_fe_hz(project_root: Path) -> float | None:
    """Extract max f_e,max (Hz) from docs/stage_outputs/feasibility_screen_gate2.md if present."""
    path = project_root / "docs" / "stage_outputs" / "feasibility_screen_gate2.md"
    if not path.is_file():
        return None
    text = path.read_text(encoding="utf-8")
    sec = re.search(
        r"##\s+Pole-Pair\s*&\s*Core-Loss\s*Frequency\s*Coverage.*?(?=\n##\s+|\Z)",
        text,
        re.IGNORECASE | re.DOTALL,
    )
    if not sec:
        return None
    vals: list[float] = []
    for line in sec.group(0).splitlines():
        s = line.strip()
        if not s.startswith("|") or "---" in s or "Pole Pairs" in s:
            continue
        cells = [c.strip() for c in s.strip("|").split("|")]
        if len(cells) >= 3:
            try:
                vals.append(float(cells[2]))
            except ValueError:
                continue
    return max(vals) if vals else None


def _check_locked_material_curve_coverage(
    project_root: Path,
    lock_data: dict[str, Any] | None,
    cfg: Any | None,
) -> dict[str, Any]:
    """Verify locked material CSV pairing, f_e,max frequency coverage, and demag temp range."""
    flags: list[str] = []
    checked_csvs: list[str] = []
    if not isinstance(lock_data, dict):
        return {"checked_csvs": checked_csvs, "required_f_e_max_hz": None, "flags": flags}

    required_f_e_max_hz: float | None = None
    if cfg is not None:
        n_max_hz = cfg.regulatory_envelope.max_operating_speed_rpm / 60.0
        denom = cfg.electrical_operating_limits.min_pwm_to_fund_ratio * n_max_hz
        if denom > 0.0:
            p_max = int(math.floor(cfg.electrical_operating_limits.f_switching_pwm_hz / denom))
            if p_max >= 1:
                required_f_e_max_hz = p_max * n_max_hz
    if required_f_e_max_hz is None:
        required_f_e_max_hz = _parse_gate2_max_fe_hz(project_root)

    bh_prefixes: set[str] = set()
    loss_prefixes: set[str] = set()
    loss_files: list[tuple[str, Path]] = []
    demag_files: list[tuple[str, Path]] = []

    for entry in lock_data.get("files") or []:
        if not isinstance(entry, dict):
            continue
        rel = entry.get("target_path")
        if not isinstance(rel, str) or not rel.startswith("data/materials/") or not rel.endswith(".csv"):
            continue
        csv_path = project_root / rel
        if not csv_path.is_file():
            continue
        checked_csvs.append(rel)
        name = csv_path.name
        if name.endswith("_bh.csv"):
            bh_prefixes.add(name[: -len("_bh.csv")])
        elif name.endswith("_core_loss.csv"):
            loss_prefixes.add(name[: -len("_core_loss.csv")])
            loss_files.append((rel, csv_path))
        elif name.endswith("_demag.csv"):
            demag_files.append((rel, csv_path))

    for prefix in sorted(bh_prefixes - loss_prefixes):
        flags.append(
            f"curve coverage: data/materials/{prefix}_bh.csv is locked without matching {prefix}_core_loss.csv."
        )
    for prefix in sorted(loss_prefixes - bh_prefixes):
        flags.append(
            f"curve coverage: data/materials/{prefix}_core_loss.csv is locked without matching {prefix}_bh.csv."
        )

    for rel, csv_path in loss_files:
        freqs: list[float] = []
        try:
            with csv_path.open("r", encoding="utf-8", newline="") as f:
                reader = csv.DictReader(f)
                for row in reader:
                    raw_f = row.get("frequency_hz")
                    if raw_f is not None and raw_f.strip() != "":
                        freqs.append(float(raw_f))
        except Exception:
            continue
        if freqs and required_f_e_max_hz is not None:
            max_freq_hz = max(freqs)
            if max_freq_hz < required_f_e_max_hz - 1e-6:
                flags.append(
                    f"curve coverage: {rel} max frequency {max_freq_hz:.1f} Hz < required "
                    f"f_e,max {required_f_e_max_hz:.1f} Hz — digitize higher-frequency data or confirm extrapolation."
                )

    if cfg is not None:
        t_min_req = cfg.regulatory_envelope.t_ambient_min_c
        t_max_req = cfg.permanent_magnet.t_magnet_max_c
        for rel, csv_path in demag_files:
            temps: list[float] = []
            try:
                with csv_path.open("r", encoding="utf-8", newline="") as f:
                    reader = csv.DictReader(f)
                    for row in reader:
                        raw_t = row.get("temp_c")
                        if raw_t is not None and raw_t.strip() != "":
                            temps.append(float(raw_t))
            except Exception:
                continue
            if temps:
                min_t = min(temps)
                max_t = max(temps)
                if min_t > t_min_req + 1e-6 or max_t < t_max_req - 1e-6:
                    flags.append(
                        f"curve coverage: {rel} temperature range [{min_t:.1f}, {max_t:.1f}] C does not cover "
                        f"[{t_min_req:.1f}, {t_max_req:.1f}] C — digitize missing extremes or confirm before proceeding."
                    )

    return {
        "checked_csvs": checked_csvs,
        "required_f_e_max_hz": required_f_e_max_hz,
        "flags": flags,
    }


def _inspect_deliverables_summary(project_root: Path) -> dict[str, Any]:
    """Inspect Stage 7 design_package_summary.json and cad_manifest.json for Gate 7 holds and flags."""
    summary_path = project_root / "docs" / "deliverables" / "design_package_summary.json"
    cad_paths = (
        project_root / "docs" / "deliverables" / "cad" / "cad_manifest.json",
        project_root / "docs" / "deliverables" / "cad_manifest.json",
    )
    standalone_cad_path = next((p for p in cad_paths if p.is_file()), None)

    result: dict[str, Any] = {
        "summary_present": summary_path.is_file(),
        "gate7_checklist_empty": False,
        "cad_manifest_present": standalone_cad_path is not None,
        "cad_manifest_missing": False,
        "error": None,
        "gate7_hold_reasons": [],
        "failed_items": [],
        "pending_items": [],
        "waiver_accepted_items": [],
        "cad_failed": False,
        "flags": [],
    }

    if not summary_path.is_file():
        result["gate7_hold_reasons"].append(
            "docs/deliverables/design_package_summary.json missing"
        )

    embedded_cad: dict[str, Any] | None = None
    if summary_path.is_file():
        try:
            data = json.loads(summary_path.read_text(encoding="utf-8"))
        except Exception as exc:
            result["error"] = f"docs/deliverables/design_package_summary.json invalid JSON: {exc}"
            return result
        if not isinstance(data, dict):
            result["error"] = "docs/deliverables/design_package_summary.json must be a JSON object"
            return result

        checklist = data.get("gate7_checklist")
        if not isinstance(checklist, list) or not checklist:
            result["gate7_checklist_empty"] = True
            result["gate7_hold_reasons"].append(
                "docs/deliverables/design_package_summary.json has empty or missing gate7_checklist"
            )
        else:
            for item in checklist:
                if not isinstance(item, dict):
                    continue
                status_val = str(item.get("status", "")).upper()
                gate_item = str(item.get("gate_item", "unknown"))
                measured = str(item.get("measured", ""))
                if status_val == "PASS":
                    continue
                if status_val in ("FAIL", "WAIVER_REQ"):
                    result["failed_items"].append(gate_item)
                    result["gate7_hold_reasons"].append(
                        f"Gate 7 {status_val}: {gate_item} ({measured})"
                    )
                elif status_val == "PENDING":
                    result["pending_items"].append(gate_item)
                    result["gate7_hold_reasons"].append(
                        f"Gate 7 PENDING: {gate_item} ({measured})"
                    )
                elif status_val == "WAIVER_ACCEPTED":
                    waivers = item.get("waivers")
                    if isinstance(waivers, list) and waivers and all(_is_valid_waiver_dict(w) for w in waivers):
                        result["waiver_accepted_items"].append(gate_item)
                    else:
                        result["failed_items"].append(gate_item)
                        result["gate7_hold_reasons"].append(
                            f"Gate 7 INVALID WAIVER_ACCEPTED: {gate_item} "
                            "(requires approver, valid YYYY-MM-DD date, and rationale)"
                        )
                else:
                    result["failed_items"].append(gate_item)
                    result["gate7_hold_reasons"].append(
                        f"Gate 7 UNKNOWN status {status_val!r}: {gate_item} ({measured})"
                    )

        comp_matrix = data.get("compliance_matrix")
        if isinstance(comp_matrix, list):
            for row in comp_matrix:
                if not isinstance(row, dict):
                    continue
                cid = str(row.get("constraint_id", "unknown"))
                r_status = str(row.get("status", "")).upper()
                if r_status in ("FAIL", "WAIVER_REQ"):
                    msg = f"Compliance {r_status}: {cid}"
                    if msg not in result["gate7_hold_reasons"]:
                        result["gate7_hold_reasons"].append(msg)
                elif r_status == "WAIVER_ACCEPTED":
                    if row.get("source_category") != "engineering_assumption" or not _is_valid_waiver_dict(row.get("waiver")):
                        result["failed_items"].append(f"compliance:{cid}")
                        result["gate7_hold_reasons"].append(
                            f"Compliance INVALID WAIVER_ACCEPTED: {cid} "
                            "(only source_category='engineering_assumption' with approver/date/rationale allowed)"
                        )

        em = data.get("em_summary") if isinstance(data.get("em_summary"), dict) else {}
        req = data.get("requirements") if isinstance(data.get("requirements"), dict) else {}
        stator_steel = req.get("stator_steel") if isinstance(req.get("stator_steel"), dict) else {}
        b_tooth = em.get("stator_tooth_flux_density_t")
        b_yoke = em.get("stator_yoke_flux_density_t")
        b_knee = stator_steel.get("b_saturation_knee_t")
        sat_confirmed = bool(em.get("saturation_exceedance_confirmed", False))
        if em:
            sat_prov_reasons: list[str] = []
            fd_source = em.get("flux_density_source")
            fd_op = em.get("flux_density_operating_point")
            if fd_source != "fea":
                sat_prov_reasons.append(f"source={fd_source or 'unsourced'}")
            if fd_op not in ("peak_torque", "worst_case_flux"):
                sat_prov_reasons.append(f"op={fd_op or 'unspecified'}")
            fd_torque = em.get("flux_density_torque_nm")
            fd_current = em.get("flux_density_current_arms")
            fd_speed = em.get("flux_density_speed_rpm")
            fd_tmag = em.get("flux_density_magnet_temp_c")
            for lbl, val in (
                ("torque", fd_torque),
                ("current", fd_current),
                ("speed", fd_speed),
                ("T_mag", fd_tmag),
            ):
                if not isinstance(val, (int, float)) or isinstance(val, bool):
                    sat_prov_reasons.append(f"missing {lbl}")
            peak_tq = em.get("peak_torque_nm")
            if (
                fd_op == "peak_torque"
                and isinstance(fd_torque, (int, float))
                and not isinstance(fd_torque, bool)
                and isinstance(peak_tq, (int, float))
                and not isinstance(peak_tq, bool)
                and fd_torque < 0.95 * peak_tq
            ):
                sat_prov_reasons.append(
                    f"torque {fd_torque:.1f} Nm < 95% peak_torque_nm ({peak_tq:.1f} Nm)"
                )
            if sat_prov_reasons:
                msg = (
                    "Core Magnetic Saturation PENDING: peak-load FEA flux-density provenance missing/invalid "
                    f"({'; '.join(sat_prov_reasons)})"
                )
                if msg not in result["gate7_hold_reasons"]:
                    result["gate7_hold_reasons"].append(msg)
                result["flags"].append(
                    "magnetic saturation provenance: peak-load FEA B_tooth/B_yoke provenance required "
                    f"({'; '.join(sat_prov_reasons)}) — Gate 7 stays PENDING even below b_saturation_knee_t."
                )
        if (
            isinstance(b_tooth, (int, float))
            and isinstance(b_yoke, (int, float))
            and isinstance(b_knee, (int, float))
            and b_knee > 0.0
            and (b_tooth > b_knee or b_yoke > b_knee)
            and not sat_confirmed
        ):
            result["flags"].append(
                f"magnetic saturation: B_tooth={b_tooth:.3f} T, B_yoke={b_yoke:.3f} T exceeds "
                f"saturation knee (stator_steel.b_saturation_knee_t={b_knee:.3f} T, not J_s) — "
                "confirm you are happy to proceed (set saturation_exceedance_confirmed=True) "
                "or revise stator geometry/material."
            )

        if em:
            mag_ang_ok = em.get("cad_vs_fea_magnet_angles_verified")
            if mag_ang_ok is False:
                result["cad_failed"] = True
                msg = "CAD-vs-FEA magnetisation angle parity FAILED (cad_vs_fea_magnet_angles_verified=False)"
                if msg not in result["gate7_hold_reasons"]:
                    result["gate7_hold_reasons"].append(msg)
            elif mag_ang_ok is not True:
                msg = (
                    "CAD-vs-FEA magnetisation angle parity PENDING "
                    "(requires cad_vs_fea_magnet_angles_verified=True)"
                )
                if msg not in result["gate7_hold_reasons"]:
                    result["gate7_hold_reasons"].append(msg)

        if em.get("core_loss_fit_status") == "WARN":
            err_pct = em.get("core_loss_fit_max_rel_err_pct")
            err_str = f"{err_pct:.1f}%" if isinstance(err_pct, (int, float)) else ">10%"
            result["flags"].append(
                f"core-loss fit warning: Bertotti fit max relative error is {err_str} (> 10.0%) — "
                "review operating-band fit quality before freeze."
            )

        for fc in data.get("fault_cases") or []:
            if not isinstance(fc, dict):
                continue
            hk_margin = fc.get("hk_margin_pct")
            cid = fc.get("case_id", "unknown")
            if isinstance(hk_margin, (int, float)) and not isinstance(hk_margin, bool) and hk_margin < 5.0:
                flux_drop = fc.get("irreversible_flux_drop_pct")
                drop_str = (
                    f"{flux_drop:.2f}%"
                    if isinstance(flux_drop, (int, float)) and not isinstance(flux_drop, bool)
                    else "N/A"
                )
                if hk_margin <= 0.0:
                    result["flags"].append(
                        f"demag margin CRITICAL: {cid} has non-positive H_k margin {hk_margin:.2f}% (<= 0.0%; "
                        f"irreversible_flux_drop_pct={drop_str}) — passes ONLY on verified nonlinear recoil "
                        "flux drop (< 1.0%) and requires explicit confirmation before freeze."
                    )
                else:
                    result["flags"].append(
                        f"demag margin: {cid} has tight H_k margin {hk_margin:.2f}% (< 5.0%; "
                        f"irreversible_flux_drop_pct={drop_str}) — verify nonlinear recoil re-solve "
                        "(< 1.0% flux drop) and confirm before freeze."
                    )

        bom_sec = data.get("bom_and_mass") if isinstance(data.get("bom_and_mass"), dict) else {}
        bom_sum = bom_sec.get("summary") if isinstance(bom_sec.get("summary"), dict) else {}
        if bom_sum:
            lim_kg = bom_sum.get("regulatory_active_mass_limit_kg")
            rss_obj = bom_sum.get("active_plus_insulation_rss_kg") or {}
            wc_obj = bom_sum.get("active_plus_insulation_worst_case_kg") or {}
            wc_pass = bom_sum.get("passes_active_mass_worst_case")
            rss_max = rss_obj.get("max_kg") if isinstance(rss_obj, dict) else None
            wc_max = wc_obj.get("max_kg") if isinstance(wc_obj, dict) else None
            if (
                isinstance(lim_kg, (int, float))
                and (
                    wc_pass is False
                    or (isinstance(rss_max, (int, float)) and rss_max > lim_kg)
                )
            ):
                rss_str = f"{rss_max:.3f} kg" if isinstance(rss_max, (int, float)) else "N/A"
                wc_str = f"{wc_max:.3f} kg" if isinstance(wc_max, (int, float)) else "N/A"
                result["flags"].append(
                    f"active mass tolerance: nominal passes <= {lim_kg:.2f} kg, "
                    f"but RSS max={rss_str} / worst-case max={wc_str} exceeds limit — tighten tolerances or confirm."
                )

        if isinstance(data.get("cad_manifest"), dict):
            embedded_cad = data["cad_manifest"]
            result["cad_manifest_present"] = True

    cad_to_check = embedded_cad
    if cad_to_check is None and standalone_cad_path is not None:
        try:
            loaded_cad = json.loads(standalone_cad_path.read_text(encoding="utf-8"))
            if isinstance(loaded_cad, dict):
                cad_to_check = loaded_cad
        except Exception as exc:
            result["cad_failed"] = True
            result["gate7_hold_reasons"].append(f"CAD manifest invalid JSON: {exc}")

    if cad_to_check is None:
        if not result["cad_failed"]:
            result["cad_manifest_missing"] = True
            result["gate7_hold_reasons"].append(
                "CAD manifest missing (expected embedded cad_manifest or docs/deliverables/cad/cad_manifest.json)"
            )
    elif isinstance(cad_to_check, dict):
        if cad_to_check.get("step_roundtrip_passed") is not True or cad_to_check.get("dxf_check_passed") is not True:
            result["cad_failed"] = True
        if cad_to_check.get("assembly_interference_passed") is False:
            pairs = cad_to_check.get("interference_pairs") or []
            pair_labels = ", ".join(
                f"{p.get('part_a')}×{p.get('part_b')}"
                for p in pairs[:4]
                if isinstance(p, dict)
            )
            result["cad_failed"] = True
            result["gate7_hold_reasons"].append(
                f"CAD assembly interference detected ({len(pairs)} pair(s)"
                + (f": {pair_labels}" if pair_labels else "")
                + ")"
            )

    # Cross-artifact staleness check: docs/gate7_audit.md vs design_package_summary.json
    gate7_audit_path = project_root / "docs" / "gate7_audit.md"
    if summary_path.is_file() and gate7_audit_path.is_file():
        actual_sha = hashlib.sha256(summary_path.read_bytes()).hexdigest()
        audit_text = gate7_audit_path.read_text(encoding="utf-8", errors="ignore")
        sha_match = re.search(
            r"(?:Summary\s+SHA-256|design_package_summary\.json[^0-9a-fA-F]{0,40})\s*[:`=*|\s]*`?([0-9a-fA-F]{12,64})`?",
            audit_text,
            re.IGNORECASE,
        )
        if sha_match:
            recorded = sha_match.group(1).lower()
            if not actual_sha.startswith(recorded):
                result["gate7_hold_reasons"].append(
                    f"docs/gate7_audit.md audited stale design_package_summary.json "
                    f"(recorded {recorded[:12]} != current {actual_sha[:12]}) — re-run Prompt 7.4"
                )
        elif summary_path.stat().st_mtime > gate7_audit_path.stat().st_mtime + 2.0:
            result["gate7_hold_reasons"].append(
                "docs/gate7_audit.md is older than docs/deliverables/design_package_summary.json "
                "— re-run Prompt 7.4"
            )

    return result


def _check_smoke_status(project_root: Path, *, run_smoke: bool) -> dict[str, Any]:
    # EMDW_ASSUME_FEA_TOOLS=1 is for tests only; it stubs tool availability without fabricating smoke_status.json.
    assume_tools = os.environ.get("EMDW_ASSUME_FEA_TOOLS") == "1"
    has_gmsh = assume_tools or (importlib.util.find_spec("gmsh") is not None)
    has_meshio = assume_tools or (importlib.util.find_spec("meshio") is not None)
    has_getdp = assume_tools or (shutil.which("getdp") is not None)
    fea_tools_ok = has_gmsh and has_meshio and has_getdp
    test_file = project_root / "tests" / "test_fea_smoke.py"
    marker_path = _smoke_marker_path(project_root)

    status = "not_run"
    if run_smoke:
        if not test_file.is_file():
            status = "missing"
        else:
            proc = subprocess.run(
                [sys.executable, "-m", "pytest", "tests/test_fea_smoke.py", "-q"],
                cwd=project_root,
                capture_output=True,
                text=True,
                check=False,
            )
            out = (proc.stdout or "") + (proc.stderr or "")
            if proc.returncode != 0:
                status = "failed"
            elif "skipped" in out and "passed" not in out:
                status = "skipped"
            else:
                status = "passed"
            marker_path.parent.mkdir(parents=True, exist_ok=True)
            marker_path.write_text(
                json.dumps(
                    {
                        "passed": status == "passed",
                        "status": status,
                        "checked_utc": dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
                        "test": "tests/test_fea_smoke.py",
                    },
                    indent=2,
                )
                + "\n",
                encoding="utf-8",
            )
    elif marker_path.is_file() and fea_tools_ok:
        try:
            marker = json.loads(marker_path.read_text(encoding="utf-8"))
            if marker.get("passed") is True:
                status = "passed"
            elif marker.get("status") in ("failed", "skipped"):
                status = str(marker["status"])
        except Exception:
            pass

    return {
        "has_gmsh": has_gmsh,
        "has_meshio": has_meshio,
        "has_getdp": has_getdp,
        "fea_tools_available": fea_tools_ok,
        "tools_assumed": assume_tools,
        "smoke_test_present": test_file.is_file(),
        "status": status,
    }


def collect_status(project_root: Path = PROJECT_ROOT, *, run_smoke: bool = False) -> dict[str, Any]:
    """Run all automatic Stage/Gate checks and walk all 22 prompts in strict order."""
    root = project_root.resolve()
    blockers: list[str] = []
    warnings: list[str] = []
    engineering_flags: list[str] = []
    progress = _load_progress(root)

    # 0. Host environment & Python packages
    host_env = _check_host_environment()
    if host_env["missing_core_packages"]:
        blockers.append(
            f"core Python package(s) missing: {', '.join(host_env['missing_core_packages'])}"
        )
    if host_env["missing_optional_packages"]:
        warnings.append(
            f"optional Stage 7 package(s) not installed: {', '.join(host_env['missing_optional_packages'])}"
        )
    if not host_env["is_macos_arm64"]:
        warnings.append(
            f"host is {host_env['platform']} {host_env['machine']} (target environment is macOS arm64)."
        )

    # 1. Inbox PDFs
    inbox_dir = root / "docs" / "references" / "inbox"
    inbox_pdfs = (
        sorted(p.name for p in inbox_dir.iterdir() if p.is_file() and p.suffix.lower() == ".pdf")
        if inbox_dir.is_dir()
        else []
    )
    if inbox_pdfs:
        blockers.append(
            f"{len(inbox_pdfs)} PDF(s) waiting in docs/references/inbox/: "
            f"{', '.join(inbox_pdfs)} — run `python3 scripts/ingest_references.py`."
        )

    # 2. References links manifest
    refs_errors = validate_references_links(root)
    if refs_errors:
        blockers.append(
            f"references_links.yaml validation failed ({len(refs_errors)} error(s)): {refs_errors[0]}"
        )

    # 3. Mission brief (ignores lines marked Optional — H2)
    mission_path = root / "docs" / "mission_brief.md"
    mission_present = mission_path.is_file()
    mission_filled = _is_mission_brief_filled(mission_path)

    # 4. Baseline Document Status version
    baseline_path = root / "docs" / "Baseline_Requirements_Master.md"
    baseline_ver, baseline_raw = _classify_baseline_status(baseline_path)
    has_matrix = _baseline_has_matrix_entries(baseline_path)
    has_fault_matrix = _baseline_has_fault_entries(baseline_path)

    # 5. config/design_requirements.json (with H6a example-similarity & H6b plausibility)
    cfg_path = root / "config" / "design_requirements.json"
    example_path = root / "config" / "design_requirements.example.json"
    cfg_present = cfg_path.is_file()
    cfg: Any | None = None
    cfg_loads = False
    cfg_status: str | None = None
    cfg_error: str | None = None
    cfg_plausibility: list[str] = []
    cfg_feasibility_errors: list[str] = []
    cfg_feasibility_warnings: list[str] = []
    cfg_example_sim_msg: str | None = None
    cfg_example_sim_blocker = False
    cfg_catalog_ids: list[str] = []
    if cfg_present:
        try:
            raw_cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
            cfg = load_design_requirements(cfg_path, warn_plausibility=False)
            cfg_loads = True
            cfg_status = cfg.project_metadata.status
            cfg_plausibility = check_config_plausibility(cfg)
            if cfg_status not in ("FROZEN_BASE", "DESIGN_FREEZE"):
                blockers.append(
                    f"config/design_requirements.json has status={cfg_status!r} "
                    "(Gate 3 requires 'FROZEN_BASE' or 'DESIGN_FREEZE')."
                )
            if isinstance(raw_cfg, dict) and example_path.is_file():
                _, _, cfg_example_sim_msg, cfg_example_sim_blocker = check_example_similarity(
                    raw_cfg, example_path
                )
                if cfg_example_sim_msg:
                    if cfg_example_sim_blocker:
                        blockers.append(f"config/design_requirements.json: {cfg_example_sim_msg}")
                    else:
                        warnings.append(f"config similarity: {cfg_example_sim_msg}")
            for msg in cfg_plausibility:
                warnings.append(f"config plausibility: {msg}")
            if not cfg_plausibility:
                feas = check_gate3_spec_feasibility(cfg)
                cfg_feasibility_errors = list(feas.errors)
                cfg_feasibility_warnings = list(feas.warnings)
                for err in cfg_feasibility_errors:
                    blockers.append(f"config feasibility: {err}")
                for w in cfg_feasibility_warnings:
                    warnings.append(f"config feasibility: {w}")
                    if "feasibility.mass_jcu_front" in w:
                        engineering_flags.append(w)
            for cid in (
                cfg.stator_steel.catalog_id,
                cfg.rotor_core_and_shaft.catalog_id,
                cfg.permanent_magnet.catalog_id,
                cfg.rotor_sleeve.catalog_id if cfg.rotor_sleeve is not None else None,
            ):
                if cid:
                    cfg_catalog_ids.append(cid)
        except Exception as exc:
            cfg_error = str(exc).splitlines()[0]
            blockers.append(
                f"config/design_requirements.json failed validation ({cfg_error}); "
                "run `python3 scripts/validate_config.py`."
            )

    cfg_frozen = cfg_loads and cfg_status in ("FROZEN_BASE", "DESIGN_FREEZE")

    # 6. library_lock.json vs selected materials
    lock_path = root / "library_lock.json"
    lock_errors = verify_library_lock(root) if lock_path.is_file() else ["Missing library_lock.json"]
    if lock_errors:
        blockers.append(f"library_lock.json check failed ({len(lock_errors)} error(s)): {lock_errors[0]}")
    selected_materials: list[str] = []
    missing_link_only: list[str] = []
    lock_data: dict[str, Any] | None = None
    if lock_path.is_file():
        try:
            lock_data = json.loads(lock_path.read_text(encoding="utf-8"))
            selected_materials = list(lock_data.get("selected_materials") or [])
            for rec in lock_data.get("link_only_pdfs") or []:
                tpath = rec.get("target_path")
                if isinstance(tpath, str) and tpath and not (root / tpath).is_file():
                    missing_link_only.append(tpath)
        except Exception:
            lock_data = None
    curve_coverage = _check_locked_material_curve_coverage(root, lock_data, cfg)
    for flag in curve_coverage["flags"]:
        engineering_flags.append(flag)
        warnings.append(flag)
    unmatched_catalog_ids = sorted(set(cfg_catalog_ids) - set(selected_materials))
    if unmatched_catalog_ids:
        blockers.append(
            f"config/design_requirements.json references catalog_id(s) not in library_lock.json: "
            f"{', '.join(unmatched_catalog_ids)} — run `python3 scripts/lock_materials.py add "
            f"{' '.join(unmatched_catalog_ids)}`."
        )
    if missing_link_only:
        warnings.append(
            f"{len(missing_link_only)} link-only PDF(s) absent locally — download into "
            "docs/references/inbox/ and run `python3 scripts/ingest_references.py` (or `--fetch`)."
        )

    # 7. Smoke test / FEA toolchain
    smoke = _check_smoke_status(root, run_smoke=run_smoke)

    # 8. Stage outputs
    analytical_path = root / "docs" / "analytical_screening_results.md"
    flux_map_path = root / "docs" / "flux_map_lut.csv"
    demag_summary_path = root / "docs" / "fea_demag_audit_summary.md"
    deliverables_dir = root / "docs" / "deliverables"
    deliverables_files = (
        sorted(p.name for p in deliverables_dir.iterdir() if p.is_file() and p.name != ".gitkeep")
        if deliverables_dir.is_dir()
        else []
    )
    outputs = {
        "analytical_screening_results": analytical_path.is_file(),
        "torque_power_speed_analytical": (root / "docs" / "torque_power_speed_analytical.png").is_file(),
        "flux_map_lut": flux_map_path.is_file(),
        "torque_power_speed_fea": (root / "docs" / "torque_power_speed_fea.png").is_file(),
        "fea_demag_audit_summary": demag_summary_path.is_file(),
        "deliverables_present": bool(deliverables_files),
        "deliverables_count": len(deliverables_files),
        "skills_consolidated": (
            root / ".agents" / "skills" / "cad-and-deliverables-package" / "SKILL.md"
        ).is_file(),
    }
    if outputs["analytical_screening_results"] and not outputs["torque_power_speed_analytical"]:
        warnings.append(
            "docs/torque_power_speed_analytical.png missing — generate Stage 5 envelope plots for human review."
        )
    if outputs["flux_map_lut"] and not outputs["torque_power_speed_fea"]:
        warnings.append(
            "docs/torque_power_speed_fea.png missing — generate Stage 6 FEA envelope plots for human review."
        )
    deliverables_summary = _inspect_deliverables_summary(root)
    for flag in deliverables_summary["flags"]:
        engineering_flags.append(flag)
        warnings.append(flag)

    # J4: Pending upstream workflow updates staged under docs/workflow/_upstream/
    upstream_dir = root / "docs" / "workflow" / "_upstream"
    pending_upstream_updates = (
        sorted(p.relative_to(root).as_posix() for p in upstream_dir.rglob("*") if p.is_file())
        if upstream_dir.is_dir()
        else []
    )
    if pending_upstream_updates:
        n_up = len(pending_upstream_updates)
        noun = "update" if n_up == 1 else "updates"
        choices: list[str] = []
        for up_rel in pending_upstream_updates:
            suffix = up_rel[len("docs/workflow/_upstream/"):]
            local_rel = suffix if suffix.startswith(".agents/") else f"docs/workflow/{suffix}"
            choices.append(
                f"take upstream: mv {up_rel} {local_rel}; "
                "keep your version: merge what you want, then delete the _upstream copy"
            )
        if n_up == 1:
            warnings.append(
                f"{n_up} upstream prompt {noun} pending review in docs/workflow/_upstream/ — "
                f"{choices[0]}"
            )
        else:
            detail = "\n".join(f"    - {c}" for c in choices)
            warnings.append(
                f"{n_up} upstream prompt {noun} pending review in docs/workflow/_upstream/\n{detail}"
            )

    # Per-prompt completion predicates covering ALL 22 prompts in strict order (H1/J1)
    prompt_done: dict[str, bool] = {
        "1.1": mission_filled
        and (("1.1" in progress) or (root / "docs" / "stage_outputs" / "1.1_mission_discovery.md").is_file()),
        "1.2": ("1.2" in progress) or has_matrix,
        "1.3": (("1.3" in progress) or baseline_ver in ("v1_complete", "v2", "v3"))
        and baseline_ver in ("v1_complete", "v2", "v3"),
        "2.1": ("2.1" in progress)
        or (root / "docs" / "stage_outputs" / "2.1_material_discovery.md").is_file(),
        "2.2": ("2.2" in progress)
        or (root / "docs" / "stage_outputs" / "2.2_material_topology_brief.md").is_file(),
        "2.3": (("2.3" in progress) or baseline_ver in ("v2", "v3"))
        and baseline_ver in ("v2", "v3")
        and bool(selected_materials)
        and not lock_errors,
        "3.1": ("3.1" in progress) or has_fault_matrix,
        "3.2": (("3.2" in progress) or cfg_frozen)
        and cfg_frozen
        and not unmatched_catalog_ids
        and not cfg_example_sim_blocker,
        "4.1": ("4.1" in progress)
        or (root / "docs" / "stage_outputs" / "4.1_env_audit_plan.md").is_file(),
        "4.2": smoke["fea_tools_available"] and smoke["status"] == "passed",
        "5.1": "5.1" in progress,
        "5.2": (("5.2" in progress) or outputs["analytical_screening_results"])
        and outputs["analytical_screening_results"],
        "5.2b": "5.2b" in progress,
        "5.3": ("5.3" in progress) or (root / "docs" / "gate5_audit.md").is_file(),
        "6.1": ("6.1" in progress) or (root / "src" / "materials" / "curve_validator.py").is_file(),
        "6.2": ("6.2" in progress) or (root / "src" / "fea" / "mesh_generator.py").is_file(),
        "6.3a": (("6.3a" in progress) or outputs["flux_map_lut"]) and outputs["flux_map_lut"],
        "6.3b": (("6.3b" in progress) or outputs["fea_demag_audit_summary"])
        and outputs["fea_demag_audit_summary"],
        "7.1": ("7.1" in progress) or (root / "docs" / "efficiency_map_data.csv").is_file(),
        "7.2": ("7.2" in progress)
        or (root / ".agents" / "skills" / "cad-and-deliverables-package" / "SKILL.md").is_file(),
        "7.3": (("7.3" in progress) or (outputs["deliverables_present"] and baseline_ver == "v3"))
        and outputs["deliverables_present"]
        and baseline_ver == "v3",
        "7.4": ("7.4" in progress) or (root / "docs" / "gate7_audit.md").is_file(),
    }

    def _stage_prompts_done(stage_num: int) -> bool:
        return all(prompt_done[pid] for pid, s in PROMPT_ORDER if s == stage_num)

    # J1: Detect earlier prompts not recorded even though a later prompt is already done.
    last_done_idx = -1
    for idx, (pid, _) in enumerate(PROMPT_ORDER):
        if prompt_done[pid]:
            last_done_idx = idx
    unrecorded_earlier_prompts = [
        pid for idx, (pid, _) in enumerate(PROMPT_ORDER) if idx < last_done_idx and not prompt_done[pid]
    ]

    # J2: Explicit hold reasons for each gate
    gate_hold_reasons: dict[int, list[str]] = {1: [], 2: [], 3: [], 4: [], 5: [], 6: [], 7: []}
    if inbox_pdfs:
        msg = f"{len(inbox_pdfs)} pending PDF(s) in docs/references/inbox/"
        gate_hold_reasons[1].append(msg)
        gate_hold_reasons[2].append(msg)
    if refs_errors:
        msg = f"references_links.yaml has {len(refs_errors)} error(s)"
        gate_hold_reasons[1].append(msg)
        gate_hold_reasons[2].append(msg)
    if not selected_materials:
        gate_hold_reasons[2].append("no materials locked in library_lock.json")
    if lock_errors:
        gate_hold_reasons[2].append("library_lock.json verification failed")
    if not cfg_present:
        gate_hold_reasons[3].append("config/design_requirements.json missing")
    elif not cfg_loads:
        gate_hold_reasons[3].append("config/design_requirements.json failed validation")
    elif not cfg_frozen:
        gate_hold_reasons[3].append(f"config status is {cfg_status!r} (requires 'FROZEN_BASE' or 'DESIGN_FREEZE')")
    if unmatched_catalog_ids:
        gate_hold_reasons[3].append(
            f"catalog_id(s) missing from lock: {', '.join(unmatched_catalog_ids)}"
        )
    if cfg_example_sim_blocker:
        gate_hold_reasons[3].append("config/design_requirements.json too similar to example")
    if cfg_plausibility:
        gate_hold_reasons[3].append(
            f"{len(cfg_plausibility)} open SI plausibility warning(s) in config/design_requirements.json"
        )
    if cfg_feasibility_errors:
        gate_hold_reasons[3].append(
            f"{len(cfg_feasibility_errors)} Gate 3 physics feasibility error(s) in config/design_requirements.json"
        )
    if host_env["missing_core_packages"]:
        gate_hold_reasons[4].append(
            f"core Python package(s) missing: {', '.join(host_env['missing_core_packages'])}"
        )
    if not smoke["fea_tools_available"]:
        gate_hold_reasons[4].append("FEA tools (gmsh/meshio/getdp) missing")
    if smoke["status"] != "passed":
        gate_hold_reasons[4].append("smoke test not passed — run `python3 scripts/status.py --run-smoke`")
    if not outputs["analytical_screening_results"]:
        gate_hold_reasons[5].append("docs/analytical_screening_results.md missing")
    if not outputs["flux_map_lut"]:
        gate_hold_reasons[6].append("docs/flux_map_lut.csv missing")
    if not outputs["fea_demag_audit_summary"]:
        gate_hold_reasons[6].append("docs/fea_demag_audit_summary.md missing")
    if not outputs["deliverables_present"]:
        gate_hold_reasons[7].append("docs/deliverables/ is empty")
    if baseline_ver != "v3":
        gate_hold_reasons[7].append("Baseline_Requirements_Master.md is not v3")
    if deliverables_summary["error"]:
        gate_hold_reasons[7].append(deliverables_summary["error"])
    gate_hold_reasons[7].extend(deliverables_summary["gate7_hold_reasons"])
    if deliverables_summary["cad_failed"]:
        gate_hold_reasons[7].append(
            "CAD verification failed (STEP/DXF round-trip check did not pass)"
        )

    # Walk stages 1..7 strictly in order; stop at the first incomplete prompt OR held gate (J2).
    stage = 7
    next_pid: str | None = None
    held_gate: int | None = None
    held_gate_reasons: list[str] = []
    for stg in range(1, 8):
        incomplete = [pid for pid, s in PROMPT_ORDER if s == stg and not prompt_done[pid]]
        if incomplete:
            stage, next_pid = stg, incomplete[0]
            break
        if gate_hold_reasons[stg]:
            stage = stg
            held_gate = stg
            held_gate_reasons = list(gate_hold_reasons[stg])
            blockers.append(f"Gate {stg} held: {'; '.join(held_gate_reasons)}")
            break

    # Cumulative automatic gate checks (Gate N requires Gate N-1 + all Stage N prompts + zero hold reasons)
    base_corpus_ok = not inbox_pdfs and not refs_errors
    g1 = base_corpus_ok and _stage_prompts_done(1) and not gate_hold_reasons[1]
    g2 = g1 and _stage_prompts_done(2) and not gate_hold_reasons[2]
    g3 = g2 and _stage_prompts_done(3) and not gate_hold_reasons[3]
    g4 = g3 and _stage_prompts_done(4) and not gate_hold_reasons[4]
    g5 = g4 and _stage_prompts_done(5) and not gate_hold_reasons[5]
    g6 = g5 and _stage_prompts_done(6) and not gate_hold_reasons[6]
    g7 = g6 and _stage_prompts_done(7) and not gate_hold_reasons[7]
    gate_auto_passed = {1: g1, 2: g2, 3: g3, 4: g4, 5: g5, 6: g6, 7: g7}

    suggested_gate: int | None = None
    for g in (7, 6, 5, 4, 3, 2, 1):
        if gate_auto_passed[g]:
            suggested_gate = g
            break

    open_human_items = (
        _extract_open_human_gate_items(root, suggested_gate)
        if suggested_gate is not None
        else []
    )
    has_non_hold_blockers = any(not b.startswith("Gate ") for b in blockers)
    suggested_commit = (
        f'git add -A && git commit -m "{_GATE_COMMIT_MESSAGES[suggested_gate]}"'
        if suggested_gate is not None and not has_non_hold_blockers
        else None
    )

    stage4_smoke_hint = (
        "Run `python3 scripts/status.py --run-smoke` to verify tests/test_fea_smoke.py."
        if stage == 4 and smoke["status"] != "passed"
        else None
    )

    return {
        "project_root": str(root),
        "stage": stage,
        "next_prompt_id": next_pid,
        "next_prompt_path": _PROMPT_PATHS[next_pid] if next_pid is not None else None,
        "held_gate": held_gate,
        "held_gate_reasons": held_gate_reasons,
        "unrecorded_earlier_prompts": unrecorded_earlier_prompts,
        "completed_prompts": [pid for pid, _ in PROMPT_ORDER if prompt_done[pid]],
        "progress_entries": progress,
        "checks": {
            "host_env": host_env,
            "inbox_pdfs": inbox_pdfs,
            "references_links_ok": not refs_errors,
            "references_links_errors": refs_errors,
            "mission_brief_present": mission_present,
            "mission_brief_filled": mission_filled,
            "baseline_version": baseline_ver,
            "baseline_status_raw": baseline_raw,
            "baseline_has_matrix": has_matrix,
            "baseline_has_fault_matrix": has_fault_matrix,
            "config_present": cfg_present,
            "config_loads": cfg_loads,
            "config_status": cfg_status,
            "config_error": cfg_error,
            "config_plausibility_warnings": cfg_plausibility,
            "config_feasibility_errors": cfg_feasibility_errors,
            "config_feasibility_warnings": cfg_feasibility_warnings,
            "config_example_similarity_warning": cfg_example_sim_msg,
            "config_example_similarity_blocker": cfg_example_sim_blocker,
            "library_lock_ok": not lock_errors,
            "library_lock_errors": lock_errors,
            "selected_materials": selected_materials,
            "curve_coverage": curve_coverage,
            "config_catalog_ids_missing_from_lock": unmatched_catalog_ids,
            "missing_link_only_pdfs": missing_link_only,
            "pending_upstream_updates": pending_upstream_updates,
            "smoke": smoke,
            "outputs": outputs,
            "deliverables_summary": deliverables_summary,
        },
        "gate_auto_passed": gate_auto_passed,
        "suggested_gate": suggested_gate,
        "suggested_commit": suggested_commit,
        "open_human_items": open_human_items,
        "stage4_smoke_hint": stage4_smoke_hint,
        "engineering_flags": engineering_flags,
        "warnings": warnings,
        "blockers": blockers,
    }


def format_status(report: dict[str, Any]) -> str:
    """Format a `collect_status()` dictionary into concise human-readable text."""
    chk = report["checks"]
    out = chk["outputs"]
    smoke = chk["smoke"]

    def _tag(ok: bool) -> str:
        return "[OK]" if ok else "[--]"

    if report.get("held_gate") is not None:
        header = (
            f"Stage {report['stage']} – Gate {report['held_gate']} held "
            "(resolve blockers before advancing)"
        )
    elif report["next_prompt_id"] is None:
        header = "Stage 7 – complete (all 22 prompts completed)"
    else:
        header = f"Stage {report['stage']} – next: Prompt {report['next_prompt_id']} ({report['next_prompt_path']})"

    cfg_has_warn = (
        bool(chk["config_plausibility_warnings"])
        or bool(chk.get("config_feasibility_warnings"))
        or bool(chk["config_example_similarity_warning"])
    )
    cfg_ok = (
        chk["config_loads"]
        and chk["config_status"] in ("FROZEN_BASE", "DESIGN_FREEZE")
        and not chk["config_example_similarity_blocker"]
        and not chk.get("config_feasibility_errors")
    )
    if cfg_ok and cfg_has_warn:
        cfg_tag = "[WARN]"
        cfg_label = f"{chk['config_status']} (with warnings)"
    elif cfg_ok:
        cfg_tag = "[OK]"
        cfg_label = str(chk["config_status"])
    elif chk["config_loads"]:
        cfg_tag = "[--]"
        cfg_label = f"{chk['config_status']} (blocked)"
    else:
        cfg_tag = "[--]"
        cfg_label = "invalid" if chk["config_present"] else "not created yet"

    refs_err_count = len(chk["references_links_errors"])
    refs_label = "valid" if chk["references_links_ok"] else f"{refs_err_count} error(s)"
    smoke_ok = smoke["fea_tools_available"] and smoke["status"] == "passed"
    if smoke.get("tools_assumed"):
        tools_str = "assumed (EMDW_ASSUME_FEA_TOOLS=1)"
    elif smoke["fea_tools_available"]:
        tools_str = "ready"
    else:
        tools_str = "missing"
    smoke_label = f"tools={tools_str}, smoke={smoke['status']}"
    completed_count = len(report["completed_prompts"])
    host_env = chk.get("host_env") or {}
    host_ok = bool(host_env.get("core_packages_ok", True))
    host_label = (
        f"{host_env.get('platform', '?')} {host_env.get('machine', '?')} "
        f"Py{host_env.get('python_version', '?')}, "
        f"core={'ok' if host_ok else 'missing'}"
    )

    lines = [
        header,
        f"Progress: {completed_count} / {len(PROMPT_ORDER)} prompts completed",
        "",
        "Checks:",
        f"  {_tag(host_ok)} Host / Python packages      : {host_label}",
        f"  {_tag(not chk['inbox_pdfs'])} Inbox PDFs                  : {len(chk['inbox_pdfs'])} pending",
        f"  {_tag(chk['references_links_ok'])} references_links.yaml       : {refs_label}",
        f"  {_tag(chk['mission_brief_filled'])} docs/mission_brief.md       : {'filled' if chk['mission_brief_filled'] else ('template (unfilled)' if chk['mission_brief_present'] else 'missing')}",
        f"  {_tag(chk['baseline_version'] != 'missing')} Baseline Document Status    : {chk['baseline_status_raw']} ({chk['baseline_version']})",
        f"  {cfg_tag} design_requirements.json    : {cfg_label}",
        (
            f"  {_tag(chk['library_lock_ok'] and not chk['config_catalog_ids_missing_from_lock'])} "
            f"library_lock.json           : {len(chk['selected_materials'])} material(s) locked"
            + ("" if chk["library_lock_ok"] else " (ERROR)")
        ),
        f"  {_tag(smoke_ok)} FEA toolchain / smoke test  : {smoke_label}",
        f"  {_tag(out['analytical_screening_results'])} docs/analytical_screening_results.md : {'present' if out['analytical_screening_results'] else 'missing'}",
        f"  {_tag(out['flux_map_lut'])} docs/flux_map_lut.csv                : {'present' if out['flux_map_lut'] else 'missing'}",
        f"  {_tag(out['fea_demag_audit_summary'])} docs/fea_demag_audit_summary.md      : {'present' if out['fea_demag_audit_summary'] else 'missing'}",
        f"  {_tag(out['deliverables_present'])} docs/deliverables/                   : {out['deliverables_count']} file(s)",
    ]

    if report.get("unrecorded_earlier_prompts"):
        lines.append("")
        for pid in report["unrecorded_earlier_prompts"]:
            lines.append(
                f"Prompt {pid} not recorded – if you ran it: python3 scripts/status.py --complete {pid}"
            )

    if report.get("stage4_smoke_hint"):
        lines.append("")
        lines.append(f"Next action: {report['stage4_smoke_hint']}")

    if report.get("engineering_flags"):
        lines.append("")
        lines.append("Flags requiring human confirmation:")
        for fl in report["engineering_flags"]:
            lines.append(f"  [FLAG] {fl}")

    if report["warnings"]:
        lines.append("")
        lines.append("Warnings:")
        for w in report["warnings"]:
            lines.append(f"  [WARN] {w}")

    lines.append("")
    if report["blockers"]:
        lines.append("Blockers:")
        for b in report["blockers"]:
            lines.append(f"  - {b}")
    else:
        lines.append("Blockers: none")

    if report["suggested_commit"]:
        lines.append("")
        lines.append(
            f"Gate {report['suggested_gate']} automatic checks passed. "
            "Review open [human] items in docs/DECISION_GATES.md before committing:"
        )
        for item in report.get("open_human_items") or []:
            lines.append(f"  [human] {item}")
        lines.append(f"  {report['suggested_commit']}")

    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Show current EM-Design-Workflow stage, next prompt, checks, and blockers."
    )
    parser.add_argument(
        "--project-root",
        type=Path,
        default=PROJECT_ROOT,
        help="Project root directory (default: parent of scripts/).",
    )
    parser.add_argument(
        "--run-smoke",
        action="store_true",
        help="Run pytest tests/test_fea_smoke.py to verify Stage 4 FEA readiness and record smoke_status.json.",
    )
    parser.add_argument(
        "--complete",
        type=str,
        default=None,
        help="Record a prompt ID as completed in docs/workflow/progress.yaml (e.g. --complete 2.2).",
    )
    parser.add_argument(
        "--output",
        type=str,
        default=None,
        help="Optional output artifact path recorded alongside --complete.",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Emit machine-readable JSON instead of formatted text.",
    )
    args = parser.parse_args(argv)

    if args.complete is not None:
        try:
            entry = record_prompt_completion(args.project_root.resolve(), args.complete, output=args.output)
        except ValueError as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 1
        print(f"Recorded completion: Prompt {entry['prompt_id']} ({entry['completed_on']})")

    report = collect_status(args.project_root, run_smoke=args.run_smoke)
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(format_status(report), end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
