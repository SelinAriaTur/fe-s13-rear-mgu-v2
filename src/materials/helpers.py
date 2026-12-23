"""Reusable SI material, stacking-factor, SVPWM, Park, and lock-verification helpers."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

MU_0 = 4.0 * math.pi * 1e-7


def remanence_at_temp(br_20c_t: float, temp_coef_br_pct_per_k: float, temp_c: float) -> float:
    """Compute temperature-shifted remanence Br(T) in Tesla (dividing %/K by 100, non-negative)."""
    return max(0.0, br_20c_t * (1.0 + (temp_coef_br_pct_per_k / 100.0) * (temp_c - 20.0)))


def coercivity_at_temp(hcj_20c_a_m: float, temp_coef_hcj_pct_per_k: float, temp_c: float) -> float:
    """Compute temperature-shifted intrinsic coercivity HcJ(T) in A/m (dividing %/K by 100, non-negative)."""
    return max(0.0, hcj_20c_a_m * (1.0 + (temp_coef_hcj_pct_per_k / 100.0) * (temp_c - 20.0)))


def bh_steel_to_gross(h_a_m: float, b_steel_t: float, k_st: float) -> float:
    """Homogenize true lamination B_steel(H) into gross 2D FEA B_gross(H)."""
    if not (0.0 < k_st <= 1.0):
        raise ValueError(f"k_st must be in (0, 1], got {k_st}")
    return k_st * b_steel_t + (1.0 - k_st) * MU_0 * h_a_m


def bh_gross_to_steel(h_a_m: float, b_gross_t: float, k_st: float) -> float:
    """Recover true iron flux density B_steel from 2D FEA gross B_gross(H)."""
    if not (0.0 < k_st <= 1.0):
        raise ValueError(f"k_st must be in (0, 1], got {k_st}")
    return (b_gross_t - (1.0 - k_st) * MU_0 * h_a_m) / k_st


def svpwm_voltage_limits(
    v_dc_v: float, m_i: float, winding_connection: str
) -> tuple[float, float]:
    """Return (V_ll_pk_v, V_winding_pk_v) under SVPWM-normalized modulation index m_i."""
    if v_dc_v <= 0 or not (0.0 < m_i <= 1.103):
        raise ValueError(f"Invalid SVPWM operating inputs: v_dc={v_dc_v}, m_i={m_i}")
    v_ll_pk = m_i * v_dc_v
    if winding_connection in ("star_isolated", "star_grounded"):
        return v_ll_pk, v_ll_pk / math.sqrt(3.0)
    if winding_connection == "delta":
        return v_ll_pk, v_ll_pk
    raise ValueError(f"Unsupported winding_connection: {winding_connection!r}")


def park_rms_to_peak(i_phase_rms_a: float) -> float:
    """Convert RMS phase current to amplitude-invariant Park peak phase current."""
    return math.sqrt(2.0) * i_phase_rms_a


def park_torque_nm(
    num_phases: int,
    pole_pairs: int,
    psi_d_wb: float,
    psi_q_wb: float,
    i_d_pk_a: float,
    i_q_pk_a: float,
) -> float:
    """Compute electromagnetic torque T_e = (m/2) * p * (psi_d * i_q_pk - psi_q * i_d_pk)."""
    if num_phases not in (3, 6):
        raise ValueError(f"num_phases must be 3 or 6, got {num_phases}")
    return 0.5 * num_phases * pole_pairs * (psi_d_wb * i_q_pk_a - psi_q_wb * i_d_pk_a)


def verify_library_lock(project_root: str | Path, *, require_pdfs: bool = False) -> list[str]:
    """Verify snapshotted files listed in library_lock.json exist and match SHA-256.

    Locked PDFs under ``docs/references/`` are typically gitignored in downstream repos.
    By default (``require_pdfs=False``), absent PDFs are skipped so fresh clones pass
    verification cleanly, while any locally present PDF is always SHA-256 checked and
    non-PDF files (such as digitized CSVs) are always required. Pass
    ``require_pdfs=True`` to fail on absent PDFs as well.
    """
    root = Path(project_root)
    lock_path = root / "library_lock.json"
    if not lock_path.is_file():
        return [f"Missing library_lock.json at {lock_path}"]

    with lock_path.open("r", encoding="utf-8") as f:
        lock_data = json.load(f)

    errors: list[str] = []
    for entry in lock_data.get("files", []):
        rel_path = entry["target_path"]
        expected_sha = entry["sha256"]
        target = root / rel_path
        is_pdf = str(entry.get("origin", "")).startswith("pdf:") or rel_path.lower().endswith(".pdf")
        if not target.is_file():
            if is_pdf and not require_pdfs:
                continue
            errors.append(f"Missing locked file: {rel_path}")
            continue
        actual_sha = hashlib.sha256(target.read_bytes()).hexdigest()
        if actual_sha != expected_sha:
            errors.append(
                f"SHA-256 mismatch for {rel_path}: expected {expected_sha}, got {actual_sha}"
            )
    return errors


def check_scaffold_drift(project_root: str | Path) -> list[str]:
    """Report informational drift on copied scaffold/template files (never a hard lock error)."""
    root = Path(project_root)
    lock_path = root / "library_lock.json"
    if not lock_path.is_file():
        return []

    with lock_path.open("r", encoding="utf-8") as f:
        lock_data = json.load(f)

    notes: list[str] = []
    for entry in lock_data.get("scaffold_files", []):
        rel_path = entry["target_path"]
        expected_sha = entry["sha256"]
        target = root / rel_path
        if not target.is_file():
            notes.append(f"Scaffold file removed downstream: {rel_path}")
            continue
        actual_sha = hashlib.sha256(target.read_bytes()).hexdigest()
        if actual_sha != expected_sha:
            notes.append(f"Scaffold file modified downstream: {rel_path}")
    return notes


def resolve_material_csv(
    project_root: str | Path,
    filename: str,
    *,
    allow_upstream_fallback: bool = True,
    upstream_root: str | Path | None = None,
) -> Path | None:
    """Resolve a material CSV in project_root/data/materials/ first, then optional upstream fallback.

    In a bootstrapped project (where library_lock.json exists), raises FileNotFoundError if
    `data/materials/<filename>` is listed in library_lock.json but missing on disk.
    Outside ``templates/project_scaffold/``, implicit ``root.parents[1]`` fallback is disabled;
    pass ``upstream_root`` explicitly if an upstream fallback is desired.
    """
    root = Path(project_root).resolve()
    local_csv = root / "data" / "materials" / filename
    if local_csv.is_file():
        return local_csv

    lock_path = root / "library_lock.json"
    if lock_path.is_file():
        with lock_path.open("r", encoding="utf-8") as f:
            lock_data = json.load(f)
        locked_targets = {entry.get("target_path") for entry in lock_data.get("files", [])}
        rel = f"data/materials/{filename}"
        if rel in locked_targets:
            raise FileNotFoundError(
                f"Locked material CSV {rel!r} is listed in library_lock.json but missing at {local_csv}"
            )
        if allow_upstream_fallback and upstream_root is not None:
            upstream_csv = Path(upstream_root).resolve() / "data" / "materials" / filename
            if upstream_csv.is_file():
                return upstream_csv
        return None

    if allow_upstream_fallback:
        if upstream_root is not None:
            upstream_csv = Path(upstream_root).resolve() / "data" / "materials" / filename
            if upstream_csv.is_file():
                return upstream_csv
        elif (
            root.name == "project_scaffold"
            and root.parent.name == "templates"
            and len(root.parents) >= 2
        ):
            upstream_csv = root.parents[1] / "data" / "materials" / filename
            if upstream_csv.is_file():
                return upstream_csv
    return None
