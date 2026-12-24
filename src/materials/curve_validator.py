"""Material curve schema, raw-SI sanity, stacking-factor B-H, and plot validation.

Reuses the locked physics conventions from :mod:`src.materials.helpers`:
- Homogenized 2D FEA B-H curve:
  ``B_gross(H) = k_st * B_steel(H) + (1 - k_st) * MU_0 * H`` via ``bh_steel_to_gross()``.
- Post-processing recovery:
  ``B_steel(H) = (B_gross(H) - (1 - k_st) * MU_0 * H) / k_st`` via ``bh_gross_to_steel()``.
"""

from __future__ import annotations

import csv
import json
import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import numpy as np

from src.config_loader import DesignRequirements, load_design_requirements
from src.materials.helpers import (
    MU_0,
    bh_gross_to_steel,
    bh_steel_to_gross,
    verify_library_lock,
)

CurveKind = Literal["bh", "core_loss", "demag", "fluid_props"]

DEFAULT_CONFIG_REL = Path("config/design_requirements.json")
DEFAULT_MATERIALS_DIR_REL = Path("data/materials")
DEFAULT_PLOT_REL = Path("docs/materials_validation_check.png")

_BH_REQUIRED = frozenset({"h_a_m", "b_t"})
_CORE_LOSS_REQUIRED = frozenset({"thickness_m", "b_peak_t", "frequency_hz", "loss_w_kg"})
_DEMAG_REQUIRED = frozenset({"temp_c", "h_a_m", "b_t", "j_t"})
_FLUID_REQUIRED = frozenset(
    {
        "temp_c",
        "density_kg_m3",
        "specific_heat_j_kgk",
        "dynamic_viscosity_pa_s",
        "thermal_conductivity_w_mk",
    }
)


@dataclass(frozen=True)
class CurveValidationResult:
    """Validation outcome for a single material curve CSV file."""

    path: Path
    kind: CurveKind
    row_count: int
    groups: tuple[str, ...]
    errors: tuple[str, ...]
    warnings: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class BhCurveSeries:
    """Parsed B-H curve series for one heat-treatment group."""

    heat_treatment: str
    h_a_m: np.ndarray
    b_steel_t: np.ndarray
    b_gross_t: np.ndarray | None = None
    k_st: float | None = None


@dataclass(frozen=True)
class ValidationSummary:
    """Aggregate validation result across all local material CSVs."""

    project_root: Path
    library_lock_errors: tuple[str, ...]
    results: tuple[CurveValidationResult, ...]
    active_bh_path: Path | None
    active_core_loss_path: Path | None
    active_demag_path: Path | None
    passed: bool


def _read_csv_rows(path: Path) -> tuple[list[str], list[dict[str, str]]]:
    if not path.is_file():
        raise FileNotFoundError(f"Material CSV not found: {path}")
    with path.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        fieldnames = [name.strip() for name in (reader.fieldnames or []) if name is not None]
        rows: list[dict[str, str]] = []
        for raw in reader:
            cleaned = {k.strip(): (v.strip() if v is not None else "") for k, v in raw.items() if k is not None}
            if any(cleaned.values()):
                rows.append(cleaned)
    return fieldnames, rows


def _parse_finite_float(row: dict[str, str], col: str, row_idx: int, errors: list[str]) -> float | None:
    raw = row.get(col, "")
    if raw == "":
        errors.append(f"Row {row_idx}: missing value for '{col}'.")
        return None
    try:
        val = float(raw)
    except ValueError:
        errors.append(f"Row {row_idx}: non-numeric value {raw!r} for '{col}'.")
        return None
    if not math.isfinite(val):
        errors.append(f"Row {row_idx}: non-finite value {val!r} for '{col}'.")
        return None
    return val


def validate_bh_csv(
    path: Path | str,
    *,
    k_st: float | None = None,
) -> tuple[CurveValidationResult, list[BhCurveSeries]]:
    """Validate a ``*_bh.csv`` file and optionally homogenize with ``k_st``."""
    csv_path = Path(path)
    errors: list[str] = []
    warnings: list[str] = []
    series_list: list[BhCurveSeries] = []

    if k_st is not None and not (0.0 < k_st <= 1.0):
        errors.append(f"Invalid stacking factor k_st={k_st}; must be in (0, 1].")
        return (
            CurveValidationResult(csv_path, "bh", 0, (), tuple(errors), tuple(warnings), False),
            series_list,
        )

    try:
        fieldnames, rows = _read_csv_rows(csv_path)
    except FileNotFoundError as exc:
        return (
            CurveValidationResult(csv_path, "bh", 0, (), (str(exc),), (), False),
            series_list,
        )

    missing = sorted(_BH_REQUIRED - set(fieldnames))
    if missing:
        errors.append(f"Missing required column(s): {', '.join(missing)}.")
        return (
            CurveValidationResult(csv_path, "bh", len(rows), (), tuple(errors), tuple(warnings), False),
            series_list,
        )
    if not rows:
        errors.append("CSV contains no data rows.")
        return (
            CurveValidationResult(csv_path, "bh", 0, (), tuple(errors), tuple(warnings), False),
            series_list,
        )

    has_ht = "heat_treatment" in fieldnames
    grouped: dict[str, list[tuple[float, float]]] = {}
    for idx, row in enumerate(rows, start=2):
        h_val = _parse_finite_float(row, "h_a_m", idx, errors)
        b_val = _parse_finite_float(row, "b_t", idx, errors)
        if h_val is None or b_val is None:
            continue
        ht = row.get("heat_treatment", "") if has_ht else ""
        grouped.setdefault(ht, []).append((h_val, b_val))

    for ht, pts in grouped.items():
        label = f"heat_treatment={ht!r}" if ht else "default"
        if len(pts) < 2:
            errors.append(f"Group {label}: need at least 2 B-H points, got {len(pts)}.")
            continue

        h_arr = np.array([p[0] for p in pts], dtype=float)
        b_arr = np.array([p[1] for p in pts], dtype=float)

        if np.any(h_arr < 0.0):
            errors.append(f"Group {label}: negative H value(s) found (min={float(h_arr.min()):.3g} A/m).")
        if np.any(b_arr < 0.0):
            errors.append(f"Group {label}: negative B value(s) found (min={float(b_arr.min()):.3g} T).")
        if np.any(b_arr >= 3.5):
            errors.append(f"Group {label}: B >= 3.5 T violates SI sanity (max={float(b_arr.max()):.3g} T).")

        dh = np.diff(h_arr)
        db = np.diff(b_arr)
        if np.any(dh <= 0.0):
            bad = np.where(dh <= 0.0)[0]
            errors.append(
                f"Group {label}: H is not strictly increasing at segment(s) {bad.tolist()}."
            )
        if np.any(db <= 0.0):
            bad = np.where(db <= 0.0)[0]
            errors.append(
                f"Group {label}: B is not strictly increasing at segment(s) {bad.tolist()}."
            )

        valid_seg = dh > 0.0
        if np.any(valid_seg):
            db_dh = db[valid_seg] / dh[valid_seg]
            if np.any(db_dh <= 0.0):
                errors.append(
                    f"Group {label}: non-positive differential permeability dB/dH <= 0 "
                    f"(min={float(db_dh.min()):.3e} H/m)."
                )
            elif np.any(db_dh < MU_0):
                min_idx = int(np.argmin(db_dh))
                ratio = float(db_dh[min_idx] / MU_0)
                warnings.append(
                    f"Group {label}: dB/dH falls slightly below mu_0 "
                    f"(min={float(db_dh[min_idx]):.3e} H/m = {ratio:.4f}*mu_0; "
                    f"likely datasheet rounding in saturation)."
                )

        b_gross_arr: np.ndarray | None = None
        if k_st is not None:
            b_gross_arr = np.array(
                [bh_steel_to_gross(float(h), float(b), k_st) for h, b in zip(h_arr, b_arr)],
                dtype=float,
            )
            if k_st < 1.0:
                ferro = (h_arr > 0.0) & (b_arr >= MU_0 * h_arr - 1e-12)
                if np.any(ferro) and np.any(b_gross_arr[ferro] > b_arr[ferro] + 1e-12):
                    errors.append(
                        f"Group {label}: B_gross exceeds B_steel for H > 0 at k_st={k_st}."
                    )
            if np.any(valid_seg):
                db_gross_dh = np.diff(b_gross_arr)[valid_seg] / dh[valid_seg]
                if np.any(db_gross_dh <= 0.0):
                    errors.append(
                        f"Group {label}: homogenized B_gross has non-positive dB_gross/dH."
                    )
            b_recovered = np.array(
                [bh_gross_to_steel(float(h), float(bg), k_st) for h, bg in zip(h_arr, b_gross_arr)],
                dtype=float,
            )
            max_rt_err = float(np.max(np.abs(b_recovered - b_arr)))
            if max_rt_err > 1e-12:
                errors.append(
                    f"Group {label}: bh_steel_to_gross/bh_gross_to_steel round-trip error "
                    f"{max_rt_err:.3e} T > 1e-12 T."
                )

        series_list.append(
            BhCurveSeries(
                heat_treatment=ht,
                h_a_m=h_arr,
                b_steel_t=b_arr,
                b_gross_t=b_gross_arr,
                k_st=k_st,
            )
        )

    res = CurveValidationResult(
        path=csv_path,
        kind="bh",
        row_count=len(rows),
        groups=tuple(grouped.keys()),
        errors=tuple(errors),
        warnings=tuple(warnings),
        passed=(len(errors) == 0),
    )
    return res, series_list


def validate_core_loss_csv(path: Path | str) -> CurveValidationResult:
    """Validate a ``*_core_loss.csv`` file for raw SI units and monotonic trends."""
    csv_path = Path(path)
    errors: list[str] = []
    warnings: list[str] = []

    try:
        fieldnames, rows = _read_csv_rows(csv_path)
    except FileNotFoundError as exc:
        return CurveValidationResult(csv_path, "core_loss", 0, (), (str(exc),), (), False)

    missing = sorted(_CORE_LOSS_REQUIRED - set(fieldnames))
    if missing:
        errors.append(f"Missing required column(s): {', '.join(missing)}.")
        return CurveValidationResult(csv_path, "core_loss", len(rows), (), tuple(errors), (), False)
    if not rows:
        return CurveValidationResult(csv_path, "core_loss", 0, (), ("CSV contains no data rows.",), (), False)

    has_ht = "heat_treatment" in fieldnames
    by_tb: dict[tuple[str, float, float], list[tuple[float, float]]] = {}
    by_tf: dict[tuple[str, float, float], list[tuple[float, float]]] = {}
    groups_set: set[str] = set()

    for idx, row in enumerate(rows, start=2):
        t_m = _parse_finite_float(row, "thickness_m", idx, errors)
        b_pk = _parse_finite_float(row, "b_peak_t", idx, errors)
        freq = _parse_finite_float(row, "frequency_hz", idx, errors)
        loss = _parse_finite_float(row, "loss_w_kg", idx, errors)
        if None in (t_m, b_pk, freq, loss):
            continue
        assert t_m is not None and b_pk is not None and freq is not None and loss is not None

        if not (0.0 < t_m <= 0.005):
            errors.append(f"Row {idx}: thickness_m={t_m} out of SI range (0, 0.005] m.")
        if not (0.0 < b_pk < 3.5):
            errors.append(f"Row {idx}: b_peak_t={b_pk} out of SI range (0, 3.5) T.")
        if not (0.0 < freq <= 2.0e5):
            errors.append(f"Row {idx}: frequency_hz={freq} out of SI range (0, 2e5] Hz.")
        if loss <= 0.0:
            errors.append(f"Row {idx}: loss_w_kg={loss} must be > 0 W/kg.")

        ht = row.get("heat_treatment", "") if has_ht else ""
        groups_set.add(f"{ht}|{t_m:.6f}m" if ht else f"{t_m:.6f}m")
        by_tb.setdefault((ht, t_m, b_pk), []).append((freq, loss))
        by_tf.setdefault((ht, t_m, freq), []).append((b_pk, loss))

    for (ht, t_m, b_pk), pts in by_tb.items():
        pts_sorted = sorted(pts, key=lambda item: item[0])
        for (f1, l1), (f2, l2) in zip(pts_sorted, pts_sorted[1:]):
            if f2 > f1 and l2 < l1 - 1e-9:
                errors.append(
                    f"Core loss decreases with frequency for ({ht!r}, t={t_m} m, B={b_pk} T): "
                    f"({f1} Hz -> {l1} W/kg) > ({f2} Hz -> {l2} W/kg)."
                )

    for (ht, t_m, freq), pts in by_tf.items():
        pts_sorted = sorted(pts, key=lambda item: item[0])
        for (b1, l1), (b2, l2) in zip(pts_sorted, pts_sorted[1:]):
            if b2 > b1 and l2 < l1 - 1e-9:
                errors.append(
                    f"Core loss decreases with B_peak for ({ht!r}, t={t_m} m, f={freq} Hz): "
                    f"({b1} T -> {l1} W/kg) > ({b2} T -> {l2} W/kg)."
                )

    return CurveValidationResult(
        path=csv_path,
        kind="core_loss",
        row_count=len(rows),
        groups=tuple(sorted(groups_set)),
        errors=tuple(errors),
        warnings=tuple(warnings),
        passed=(len(errors) == 0),
    )


def validate_demag_csv(path: Path | str) -> CurveValidationResult:
    """Validate a 2nd-quadrant ``*_demag.csv`` file (monotonicity and ``B = J + mu_0*H``)."""
    csv_path = Path(path)
    errors: list[str] = []
    warnings: list[str] = []

    try:
        fieldnames, rows = _read_csv_rows(csv_path)
    except FileNotFoundError as exc:
        return CurveValidationResult(csv_path, "demag", 0, (), (str(exc),), (), False)

    missing = sorted(_DEMAG_REQUIRED - set(fieldnames))
    if missing:
        errors.append(f"Missing required column(s): {', '.join(missing)}.")
        return CurveValidationResult(csv_path, "demag", len(rows), (), tuple(errors), (), False)
    if not rows:
        return CurveValidationResult(csv_path, "demag", 0, (), ("CSV contains no data rows.",), (), False)

    grouped: dict[float, list[tuple[float, float, float]]] = {}
    for idx, row in enumerate(rows, start=2):
        temp = _parse_finite_float(row, "temp_c", idx, errors)
        h_val = _parse_finite_float(row, "h_a_m", idx, errors)
        b_val = _parse_finite_float(row, "b_t", idx, errors)
        j_val = _parse_finite_float(row, "j_t", idx, errors)
        if None in (temp, h_val, b_val, j_val):
            continue
        assert temp is not None and h_val is not None and b_val is not None and j_val is not None
        grouped.setdefault(temp, []).append((h_val, b_val, j_val))

    groups: list[str] = []
    for temp in sorted(grouped):
        pts = grouped[temp]
        label = f"T={temp:g}C"
        groups.append(label)
        if len(pts) < 2:
            errors.append(f"Isotherm {label}: need at least 2 points, got {len(pts)}.")
            continue

        h_arr = np.array([p[0] for p in pts], dtype=float)
        b_arr = np.array([p[1] for p in pts], dtype=float)
        j_arr = np.array([p[2] for p in pts], dtype=float)

        if np.any(h_arr > 0.0):
            errors.append(f"Isotherm {label}: positive H in 2nd-quadrant demag curve (max={float(h_arr.max()):.3g}).")
        if np.any(j_arr < -1e-6):
            errors.append(f"Isotherm {label}: negative polarization J (min={float(j_arr.min()):.3e} T).")

        dh = np.diff(h_arr)
        db = np.diff(b_arr)
        dj = np.diff(j_arr)
        if np.any(dh <= 0.0):
            errors.append(f"Isotherm {label}: H is not strictly increasing.")
        if np.any(db <= 0.0):
            errors.append(f"Isotherm {label}: B is not strictly increasing (dB/dH <= 0).")
        if np.any(dj < -1e-9):
            errors.append(f"Isotherm {label}: J decreases as H increases (min dJ={float(dj.min()):.3e} T).")

        residual = np.abs(b_arr - (j_arr + MU_0 * h_arr))
        max_res = float(residual.max())
        if max_res > 1e-3:
            errors.append(
                f"Isotherm {label}: B = J + mu_0*H consistency residual {max_res:.3e} T > 1e-3 T."
            )

    return CurveValidationResult(
        path=csv_path,
        kind="demag",
        row_count=len(rows),
        groups=tuple(groups),
        errors=tuple(errors),
        warnings=tuple(warnings),
        passed=(len(errors) == 0),
    )


def validate_fluid_props_csv(path: Path | str) -> CurveValidationResult:
    """Validate a ``*_fluid_props.csv`` file for positive SI properties and ``nu = mu/rho``."""
    csv_path = Path(path)
    errors: list[str] = []
    warnings: list[str] = []

    try:
        fieldnames, rows = _read_csv_rows(csv_path)
    except FileNotFoundError as exc:
        return CurveValidationResult(csv_path, "fluid_props", 0, (), (str(exc),), (), False)

    missing = sorted(_FLUID_REQUIRED - set(fieldnames))
    if missing:
        errors.append(f"Missing required column(s): {', '.join(missing)}.")
        return CurveValidationResult(csv_path, "fluid_props", len(rows), (), tuple(errors), (), False)
    if not rows:
        return CurveValidationResult(csv_path, "fluid_props", 0, (), ("CSV contains no data rows.",), (), False)

    has_nu = "kinematic_viscosity_m2_s" in fieldnames
    temps: list[float] = []
    for idx, row in enumerate(rows, start=2):
        temp = _parse_finite_float(row, "temp_c", idx, errors)
        rho = _parse_finite_float(row, "density_kg_m3", idx, errors)
        cp = _parse_finite_float(row, "specific_heat_j_kgk", idx, errors)
        k_th = _parse_finite_float(row, "thermal_conductivity_w_mk", idx, errors)
        mu = _parse_finite_float(row, "dynamic_viscosity_pa_s", idx, errors)
        nu = _parse_finite_float(row, "kinematic_viscosity_m2_s", idx, errors) if has_nu else None
        if None in (temp, rho, cp, k_th, mu):
            continue
        assert temp is not None and rho is not None and cp is not None and k_th is not None and mu is not None

        temps.append(temp)
        if not (100.0 <= rho <= 5000.0):
            errors.append(f"Row {idx}: density_kg_m3={rho} out of SI range [100, 5000].")
        if not (500.0 <= cp <= 10000.0):
            errors.append(f"Row {idx}: specific_heat_j_kgk={cp} out of SI range [500, 10000].")
        if not (0.02 <= k_th <= 5.0):
            errors.append(f"Row {idx}: thermal_conductivity_w_mk={k_th} out of SI range [0.02, 5.0].")
        if not (1e-5 <= mu <= 10.0):
            errors.append(f"Row {idx}: dynamic_viscosity_pa_s={mu} out of SI range [1e-5, 10].")
        if nu is not None:
            if nu <= 0.0:
                errors.append(f"Row {idx}: kinematic_viscosity_m2_s={nu} must be > 0.")
            elif rho > 0.0 and mu > 0.0:
                nu_expected = mu / rho
                rel_err = abs(nu - nu_expected) / nu_expected
                if rel_err > 1e-3:
                    errors.append(
                        f"Row {idx}: kinematic_viscosity_m2_s={nu:.6e} deviates from "
                        f"mu/rho={nu_expected:.6e} (rel_err={rel_err:.3e} > 1e-3)."
                    )

    if len(temps) >= 2 and np.any(np.diff(np.array(temps, dtype=float)) <= 0.0):
        errors.append("temp_c must be strictly increasing.")

    groups = (f"{temps[0]:g}..{temps[-1]:g}C",) if temps else ()
    return CurveValidationResult(
        path=csv_path,
        kind="fluid_props",
        row_count=len(rows),
        groups=groups,
        errors=tuple(errors),
        warnings=tuple(warnings),
        passed=(len(errors) == 0),
    )


def resolve_catalog_csvs(project_root: Path | str, catalog_id: str) -> dict[str, Path]:
    """Resolve locked CSV paths for ``catalog_id`` using ``library_lock.json``."""
    root = Path(project_root)
    lock_path = root / "library_lock.json"
    if not lock_path.is_file():
        raise FileNotFoundError(f"Missing library_lock.json at {lock_path}")

    with lock_path.open("r", encoding="utf-8") as f:
        lock_data = json.load(f)

    expected_origin = f"csv:{catalog_id}"
    resolved: dict[str, Path] = {}
    for entry in lock_data.get("files", []):
        if entry.get("origin") != expected_origin:
            continue
        rel = entry.get("target_path", "")
        full = root / rel
        if not full.is_file():
            raise FileNotFoundError(
                f"Locked material CSV {rel!r} for catalog_id={catalog_id!r} missing at {full}"
            )
        if rel.endswith("_bh.csv"):
            resolved["bh"] = full
        elif rel.endswith("_core_loss.csv"):
            resolved["core_loss"] = full
        elif rel.endswith("_demag.csv"):
            resolved["demag"] = full
        elif rel.endswith("_fluid_props.csv"):
            resolved["fluid_props"] = full
    return resolved


def load_homogenized_bh_table(
    bh_csv_path: Path | str,
    k_st: float,
    *,
    heat_treatment: str = "",
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Validate ``bh_csv_path`` and return ``(h_a_m, b_steel_t, b_gross_t)`` for 2D FEA."""
    res, series_list = validate_bh_csv(bh_csv_path, k_st=k_st)
    if not res.passed:
        raise ValueError(
            f"B-H curve validation failed for {bh_csv_path}: {'; '.join(res.errors)}"
        )
    for series in series_list:
        if series.heat_treatment == heat_treatment:
            assert series.b_gross_t is not None
            return series.h_a_m.copy(), series.b_steel_t.copy(), series.b_gross_t.copy()
    available = [s.heat_treatment for s in series_list]
    raise ValueError(
        f"heat_treatment={heat_treatment!r} not found in {bh_csv_path}; available={available}"
    )


def recover_steel_flux_density(
    h_a_m: np.ndarray,
    b_gross_t: np.ndarray,
    k_st: float,
) -> np.ndarray:
    """Vectorized recovery of true steel flux density ``B_steel`` from FEA ``B_gross``."""
    h_arr = np.asarray(h_a_m, dtype=float)
    bg_arr = np.asarray(b_gross_t, dtype=float)
    if h_arr.shape != bg_arr.shape:
        raise ValueError(f"Shape mismatch: h_a_m {h_arr.shape} != b_gross_t {bg_arr.shape}")
    out = np.empty_like(bg_arr, dtype=float)
    flat_h = h_arr.ravel()
    flat_bg = bg_arr.ravel()
    flat_out = out.ravel()
    for i in range(flat_h.size):
        flat_out[i] = bh_gross_to_steel(float(flat_h[i]), float(flat_bg[i]), k_st)
    return out


def validate_all_material_curves(
    project_root: Path | str,
    *,
    config_path: Path | str | None = None,
    verify_lock: bool = True,
) -> ValidationSummary:
    """Validate all local material curves in ``data/materials/`` and check active config curves."""
    root = Path(project_root).resolve()
    lock_errors = tuple(verify_library_lock(root)) if verify_lock else ()

    cfg_file = Path(config_path) if config_path is not None else root / DEFAULT_CONFIG_REL
    cfg: DesignRequirements | None = None
    if cfg_file.is_file():
        cfg = load_design_requirements(cfg_file)

    active_bh_path: Path | None = None
    active_core_loss_path: Path | None = None
    active_demag_path: Path | None = None
    active_kst: float | None = None

    if cfg is not None:
        active_kst = cfg.stator_steel.stacking_factor_kst
        if cfg.stator_steel.catalog_id:
            st_csvs = resolve_catalog_csvs(root, cfg.stator_steel.catalog_id)
            active_bh_path = st_csvs.get("bh")
            active_core_loss_path = st_csvs.get("core_loss")
        if cfg.permanent_magnet.catalog_id:
            pm_csvs = resolve_catalog_csvs(root, cfg.permanent_magnet.catalog_id)
            active_demag_path = pm_csvs.get("demag")

    mat_dir = root / DEFAULT_MATERIALS_DIR_REL
    results: list[CurveValidationResult] = []
    if mat_dir.is_dir():
        for csv_path in sorted(mat_dir.glob("*_bh.csv")):
            k_use = active_kst if (active_bh_path is not None and csv_path.resolve() == active_bh_path.resolve()) else None
            res, _ = validate_bh_csv(csv_path, k_st=k_use)
            results.append(res)
        for csv_path in sorted(mat_dir.glob("*_core_loss.csv")):
            results.append(validate_core_loss_csv(csv_path))
        for csv_path in sorted(mat_dir.glob("*_demag.csv")):
            results.append(validate_demag_csv(csv_path))
        for csv_path in sorted(mat_dir.glob("*_fluid_props.csv")):
            results.append(validate_fluid_props_csv(csv_path))

    passed = (len(lock_errors) == 0) and all(r.passed for r in results) and len(results) > 0
    return ValidationSummary(
        project_root=root,
        library_lock_errors=lock_errors,
        results=tuple(results),
        active_bh_path=active_bh_path,
        active_core_loss_path=active_core_loss_path,
        active_demag_path=active_demag_path,
        passed=passed,
    )


def generate_validation_plots(
    project_root: Path | str,
    output_path: Path | str | None = None,
    *,
    config_path: Path | str | None = None,
) -> Path:
    """Generate a 2x2 diagnostic plot of active B-H, core-loss, demag, and fluid curves."""
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    root = Path(project_root).resolve()
    cfg_file = Path(config_path) if config_path is not None else root / DEFAULT_CONFIG_REL
    cfg = load_design_requirements(cfg_file)
    out_file = Path(output_path) if output_path is not None else root / DEFAULT_PLOT_REL

    summary = validate_all_material_curves(root, config_path=cfg_file, verify_lock=False)
    if summary.active_bh_path is None or summary.active_core_loss_path is None or summary.active_demag_path is None:
        raise FileNotFoundError(
            "Active material CSVs could not be resolved from library_lock.json "
            f"(bh={summary.active_bh_path}, core_loss={summary.active_core_loss_path}, demag={summary.active_demag_path})."
        )

    k_st = cfg.stator_steel.stacking_factor_kst
    h_arr, b_steel, b_gross = load_homogenized_bh_table(summary.active_bh_path, k_st)
    f_e_max_hz = (
        cfg.machine_topology.pole_pairs_candidates[0]
        if hasattr(cfg.machine_topology, "pole_pairs_candidates")
        else None
    )
    del f_e_max_hz

    fig, axes = plt.subplots(2, 2, figsize=(12.5, 9.2), dpi=150)
    fig.suptitle(
        f"Material Curve Validation Check — {cfg.project_metadata.project_name} (Raw SI Units)",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # Panel 1: Active Stator Steel B-H (B_steel vs B_gross)
    ax = axes[0, 0]
    pos = h_arr > 0.0
    ax.semilogx(h_arr[pos], b_steel[pos], "o-", color="#1f4e79", lw=2.0, ms=4.5, label=r"$B_{\mathrm{steel}}(H)$ (datasheet)")
    ax.semilogx(
        h_arr[pos],
        b_gross[pos],
        "s--",
        color="#d95f02",
        lw=1.8,
        ms=4.0,
        label=rf"$B_{{\mathrm{{gross}}}}(H)$ ($k_{{st}}={k_st:.2f}$ FEA input)",
    )
    ax.axhline(cfg.stator_steel.b_saturation_knee_t, color="#666666", ls=":", lw=1.2, label=rf"$B_{{\mathrm{{sat}}}}$ knee = {cfg.stator_steel.b_saturation_knee_t:.2f} T")
    min_db_dh = float(np.min(np.diff(b_steel) / np.diff(h_arr)))
    ax.set_title(f"1. {cfg.stator_steel.grade_name} B-H & Stacking Homogenization", fontsize=10.5)
    ax.set_xlabel("Magnetic Field H (A/m, log scale)")
    ax.set_ylabel("Flux Density B (T)")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend(loc="lower right", fontsize=8.0)
    ax.text(
        0.03,
        0.92,
        f"B_gross <= B_steel (H>0): PASS\nmin dB/dH = {min_db_dh:.3e} H/m",
        transform=ax.transAxes,
        fontsize=7.8,
        va="top",
        bbox={"boxstyle": "round,pad=0.3", "fc": "#f4f8fb", "ec": "#b0c4de"},
    )

    # Panel 2: Active Stator Steel Core Loss
    ax = axes[0, 1]
    _, cl_rows = _read_csv_rows(summary.active_core_loss_path)
    cl_series: dict[tuple[float, float], list[tuple[float, float]]] = {}
    for r in cl_rows:
        key = (float(r["thickness_m"]), float(r["b_peak_t"]))
        cl_series.setdefault(key, []).append((float(r["frequency_hz"]), float(r["loss_w_kg"])))
    t_active = cfg.stator_steel.lamination_thickness_m
    colors_b = {1.5: "#1b9e77", 2.0: "#7570b3"}
    for (t_m, b_pk), pts in sorted(cl_series.items()):
        pts_s = sorted(pts)
        freqs = [p[0] for p in pts_s]
        losses = [p[1] for p in pts_s]
        is_act = abs(t_m - t_active) < 1e-6
        ls = "-" if is_act else "--"
        lw = 2.3 if is_act else 1.1
        alpha = 1.0 if is_act else 0.55
        tag = " (active)" if is_act else ""
        ax.loglog(
            freqs,
            losses,
            marker="o" if is_act else ".",
            ls=ls,
            lw=lw,
            alpha=alpha,
            color=colors_b.get(b_pk, "#555555"),
            label=f"t={t_m*1e3:.2f} mm, B={b_pk:.1f} T{tag}",
        )
    ref = cfg.stator_steel.reference_core_loss
    ax.scatter(
        [ref.frequency_hz],
        [ref.loss_w_kg],
        s=95,
        marker="*",
        color="#d62728",
        zorder=5,
        label=f"Ref: {ref.loss_w_kg:.1f} W/kg @ {ref.b_peak_t:.1f} T, {ref.frequency_hz:.0f} Hz",
    )
    ax.set_title(f"2. {cfg.stator_steel.grade_name} Core Loss Curves (SI)", fontsize=10.5)
    ax.set_xlabel("Frequency f (Hz, log scale)")
    ax.set_ylabel("Specific Core Loss (W/kg, log scale)")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend(loc="upper left", fontsize=6.7, ncol=2)

    # Panel 3: Active PM 2nd-Quadrant Demag Curves
    ax = axes[1, 0]
    _, dm_rows = _read_csv_rows(summary.active_demag_path)
    dm_by_t: dict[float, list[tuple[float, float, float]]] = {}
    for r in dm_rows:
        dm_by_t.setdefault(float(r["temp_c"]), []).append(
            (float(r["h_a_m"]), float(r["b_t"]), float(r["j_t"]))
        )
    t_max_pm = cfg.permanent_magnet.t_magnet_max_c
    cmap = plt.get_cmap("coolwarm")
    t_vals = sorted(dm_by_t)
    for i, t_c in enumerate(t_vals):
        pts = sorted(dm_by_t[t_c])
        h_ka = np.array([p[0] for p in pts]) / 1e3
        b_t = np.array([p[1] for p in pts])
        j_t = np.array([p[2] for p in pts])
        col = cmap(i / max(1, len(t_vals) - 1))
        is_tmax = abs(t_c - t_max_pm) < 1e-6
        lw = 2.4 if is_tmax else 1.2
        lbl = f"{t_c:.0f} °C (T_max)" if is_tmax else f"{t_c:.0f} °C"
        ax.plot(h_ka, j_t, color=col, lw=lw, ls="-", label=lbl)
        ax.plot(h_ka, b_t, color=col, lw=lw * 0.85, ls="--", alpha=0.8)
    hk_tmax_ka = cfg.permanent_magnet.knee_field_hk_tmax_a_m / 1e3
    ax.axvline(-hk_tmax_ka, color="#222222", ls=":", lw=1.5, label=f"-H_k(T_max) = {-hk_tmax_ka:.1f} kA/m")
    ax.axhline(0.0, color="#999999", lw=0.8)
    ax.set_title(f"3. {cfg.permanent_magnet.grade_name} 2nd-Quad Demag (solid=J, dashed=B)", fontsize=10.5)
    ax.set_xlabel("Field Strength H (kA/m)")
    ax.set_ylabel("Polarization J / Flux Density B (T)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="lower right", fontsize=7.0, ncol=2)

    # Panel 4: Validated Fluid Properties CSV
    ax = axes[1, 1]
    fluid_csvs = sorted((root / DEFAULT_MATERIALS_DIR_REL).glob("*_fluid_props.csv"))
    if fluid_csvs:
        fpath = fluid_csvs[0]
        _, fl_rows = _read_csv_rows(fpath)
        t_fl = np.array([float(r["temp_c"]) for r in fl_rows])
        mu_fl = np.array([float(r["dynamic_viscosity_pa_s"]) for r in fl_rows])
        k_fl = np.array([float(r["thermal_conductivity_w_mk"]) for r in fl_rows])
        l1 = ax.semilogy(t_fl, mu_fl, "o-", color="#2b8cbe", lw=1.8, ms=3.5, label="Dynamic viscosity μ (Pa·s)")
        ax.set_ylabel("Dynamic Viscosity μ (Pa·s, log)", color="#2b8cbe")
        ax.tick_params(axis="y", labelcolor="#2b8cbe")
        ax2 = ax.twinx()
        l2 = ax2.plot(t_fl, k_fl, "s--", color="#e34a33", lw=1.6, ms=3.2, label="Thermal cond. k (W/m·K)")
        ax2.set_ylabel("Thermal Conductivity k (W/m·K)", color="#e34a33")
        ax2.tick_params(axis="y", labelcolor="#e34a33")
        lines = l1 + l2
        ax.legend(lines, [ln.get_label() for ln in lines], loc="center right", fontsize=7.6)
        ax.set_title(
            f"4. Fluid CSV Schema Check ({fpath.stem.replace('_fluid_props', '')})",
            fontsize=10.5,
        )
        ax.text(
            0.03,
            0.08,
            f"Active coolant: {cfg.winding_and_cooling.coolant_type}\n(datasheet-anchored; library fluid CSV validated)",
            transform=ax.transAxes,
            fontsize=7.3,
            va="bottom",
            bbox={"boxstyle": "round,pad=0.25", "fc": "#fff9ef", "ec": "#d4b483"},
        )
    else:
        ax.text(0.5, 0.5, "No *_fluid_props.csv found", ha="center", va="center", transform=ax.transAxes)
        ax.set_title("4. Fluid Properties CSV", fontsize=10.5)
    ax.set_xlabel("Temperature (°C)")
    ax.grid(True, which="both", alpha=0.3)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.955))
    out_file.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_file, dpi=150)
    plt.close(fig)
    return out_file


def main(argv: list[str] | None = None) -> int:
    del argv
    root = Path(__file__).resolve().parents[2]
    summary = validate_all_material_curves(root, verify_lock=True)

    print(f"Material curve validation root: {summary.project_root}")
    print(
        f"Active curves: bh={summary.active_bh_path.name if summary.active_bh_path else None}, "
        f"core_loss={summary.active_core_loss_path.name if summary.active_core_loss_path else None}, "
        f"demag={summary.active_demag_path.name if summary.active_demag_path else None}"
    )
    if summary.library_lock_errors:
        print("Library lock errors:")
        for err in summary.library_lock_errors:
            print(f"  [ERROR] {err}")

    n_warn = 0
    n_err = len(summary.library_lock_errors)
    for res in summary.results:
        status = "PASS" if res.passed else "FAIL"
        print(
            f"  [{status}] {res.path.name:<42} kind={res.kind:<11} rows={res.row_count:<4} "
            f"groups={len(res.groups)}"
        )
        for w in res.warnings:
            n_warn += 1
            print(f"         [WARN] {w}")
        for e in res.errors:
            n_err += 1
            print(f"         [ERROR] {e}")

    plot_path = generate_validation_plots(root)
    print(f"Validation check plot saved: {plot_path}")
    print(
        f"Summary: {len(summary.results)} CSV(s) validated, "
        f"{n_err} error(s), {n_warn} warning(s), passed={summary.passed}"
    )
    return 0 if summary.passed else 1


if __name__ == "__main__":
    sys.exit(main())
