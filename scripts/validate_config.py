"""Validate config/design_requirements.json and print deduplicated issues by JSON path."""

from __future__ import annotations

import sys

if sys.version_info < (3, 11):
    sys.stderr.write(
        f"Error: Python 3.11+ is required (running {sys.version.split()[0]} via {sys.executable}).\n"
        "Activate your virtual environment first (e.g. `source .venv/bin/activate`).\n"
    )
    raise SystemExit(1)

import argparse
import difflib
import json
import re
from pathlib import Path
from typing import Any

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from pydantic import ValidationError  # noqa: E402

from src.config_loader import (  # noqa: E402
    DesignRequirements,
    check_config_plausibility,
    check_example_similarity,
    check_gate3_spec_feasibility,
)


def _format_json_path(parts: Any) -> str:
    if not parts:
        return "<root>"
    out = ""
    for part in parts:
        if isinstance(part, int):
            out += f"[{part}]"
        else:
            out = f"{out}.{part}" if out else str(part)
    return out


def _schema_properties_at(schema: dict[str, Any] | None, parent_parts: tuple[Any, ...]) -> list[str]:
    """Return valid object property names at `parent_parts` inside the JSON Schema."""
    if not isinstance(schema, dict):
        return []
    node: Any = schema
    for part in parent_parts:
        if not isinstance(node, dict):
            return []
        if isinstance(part, int):
            node = node.get("items")
        else:
            props = node.get("properties")
            if isinstance(props, dict) and part in props:
                node = props[part]
            else:
                return []
    if isinstance(node, dict) and isinstance(node.get("properties"), dict):
        return sorted(str(k) for k in node["properties"])
    return []


def _pydantic_fields_at(parent_parts: tuple[Any, ...]) -> list[str]:
    """Fallback lookup of valid field names from Pydantic models when schema is absent."""
    import typing

    from pydantic import BaseModel

    model: Any = DesignRequirements
    for part in parent_parts:
        if isinstance(part, int):
            args = typing.get_args(model)
            model = args[0] if args else None
            continue
        if not (isinstance(model, type) and issubclass(model, BaseModel)):
            return []
        field = model.model_fields.get(str(part))
        if field is None:
            return []
        ann = field.annotation
        args = [a for a in typing.get_args(ann) if a is not type(None)]
        model = args[0] if len(args) == 1 else (ann if isinstance(ann, type) else None)
        if typing.get_origin(model) is list:
            inner = typing.get_args(model)
            model = inner[0] if inner else None
    if isinstance(model, type) and issubclass(model, BaseModel):
        return sorted(model.model_fields.keys())
    return []


def _display_path(path: Path) -> str:
    """Format path relative to PROJECT_ROOT when inside it to avoid leaking local home paths."""
    try:
        return path.resolve().relative_to(PROJECT_ROOT.resolve()).as_posix()
    except ValueError:
        return path.name if path.is_absolute() else str(path)


def validate_config_file(
    config_path: Path,
    *,
    schema_path: Path | None = None,
    example_path: Path | None = None,
    allow_draft: bool = False,
    strict_feasibility: bool = False,
) -> tuple[list[str], list[str]]:
    """Return deduplicated `(errors, warnings)` formatted by JSON path without raw tracebacks."""
    errors: list[str] = []
    warnings_list: list[str] = []

    if not config_path.is_file():
        return [f"{_display_path(config_path)}: file not found."], warnings_list

    try:
        raw = json.loads(config_path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        return [f"{_display_path(config_path)}: invalid JSON at line {exc.lineno} col {exc.colno}: {exc.msg}"], warnings_list

    schema_obj: dict[str, Any] | None = None
    if schema_path is not None and schema_path.is_file():
        try:
            schema_obj = json.loads(schema_path.read_text(encoding="utf-8"))
        except Exception as exc:
            errors.append(f"schema: failed to load schema {schema_path}: {exc}")

    # 1. Run Pydantic validation FIRST so we get precise leaf paths and extra_forbidden suggestions.
    reported_paths: set[str] = set()
    reported_extra_parents: set[str] = set()
    cfg: DesignRequirements | None = None
    try:
        cfg = DesignRequirements.model_validate(raw)
    except ValidationError as exc:
        for err in exc.errors():
            loc = tuple(err.get("loc", ()))
            path = _format_json_path(loc)
            msg = err.get("msg", "validation error")
            if err.get("type") == "extra_forbidden" and loc:
                parent_parts = loc[:-1]
                bad_key = str(loc[-1])
                reported_extra_parents.add(_format_json_path(parent_parts))
                valid_keys = _schema_properties_at(schema_obj, parent_parts) or _pydantic_fields_at(parent_parts)
                matches = difflib.get_close_matches(bad_key, valid_keys, n=3, cutoff=0.5)
                if matches:
                    msg = f"{msg} (did you mean: {', '.join(matches)}?)"
            errors.append(f"{path}: {msg}")
            reported_paths.add(path)

    # 2. Run jsonschema Draft 2020-12 check, skipping paths already reported by Pydantic.
    if schema_obj is not None:
        try:
            import jsonschema  # type: ignore[import-untyped]
        except ImportError:
            warnings_list.append(
                "schema: jsonschema package not installed; skipped Draft 2020-12 JSON Schema check."
            )
        else:
            try:
                validator = jsonschema.Draft202012Validator(schema_obj)
                for err in sorted(validator.iter_errors(raw), key=lambda e: list(e.absolute_path)):
                    path = _format_json_path(list(err.absolute_path))
                    if err.validator == "additionalProperties" and path in reported_extra_parents:
                        continue
                    if err.validator == "required":
                        m = re.match(r"^'([^']+)' is a required property", err.message)
                        if m:
                            missing_key = m.group(1)
                            missing_path = f"{path}.{missing_key}" if path != "<root>" else missing_key
                            if missing_path in reported_paths:
                                continue
                            errors.append(f"{missing_path}: {err.message}")
                            reported_paths.add(missing_path)
                            continue
                    if path in reported_paths:
                        continue
                    errors.append(f"{path}: {err.message}")
                    reported_paths.add(path)
            except Exception as exc:
                errors.append(f"schema: failed to validate schema {schema_path}: {exc}")

    # 3. Gate 3 status, example-similarity, and SI plausibility checks.
    if cfg is not None:
        if not allow_draft and cfg.project_metadata.status not in ("FROZEN_BASE", "DESIGN_FREEZE"):
            errors.append(
                f"project_metadata.status: expected 'FROZEN_BASE' or 'DESIGN_FREEZE' for Gate 3, "
                f"got {cfg.project_metadata.status!r}."
            )
        if example_path is not None and example_path.is_file():
            try:
                same_file = config_path.resolve() == example_path.resolve()
            except OSError:
                same_file = False
            if not allow_draft and not same_file and isinstance(raw, dict):
                _, _, sim_msg, sim_blocker = check_example_similarity(raw, example_path)
                if sim_msg:
                    if sim_blocker:
                        errors.append(f"project_metadata: {sim_msg}")
                    else:
                        warnings_list.append(sim_msg)
        plausibility_warnings = check_config_plausibility(cfg)
        warnings_list.extend(plausibility_warnings)
        feas = check_gate3_spec_feasibility(cfg)
        if plausibility_warnings:
            if feas.errors:
                warnings_list.append(
                    "feasibility: fix SI unit-slip warnings first before relying on feasibility errors."
                )
                warnings_list.extend(feas.errors)
        else:
            errors.extend(feas.errors)
            if feas.errors:
                warnings_list.append(
                    "feasibility: run `python3 scripts/feasibility_screen.py --mode gate3 --write-conflict` "
                    "to generate a Gate-Reopen conflict report with quantified single-parameter relaxations."
                )
            if getattr(cfg.electrical_operating_limits, "base_speed_control_mode", "mtpa") == "early_fw_waiver":
                warnings_list.append(
                    "feasibility: base_speed_control_mode='early_fw_waiver' is active — verify this waiver "
                    "is explicitly recorded in docs/Baseline_Requirements_Master.md."
                )
            if strict_feasibility:
                errors.extend(feas.warnings)
            else:
                warnings_list.extend(feas.warnings)

    return errors, warnings_list


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Validate design_requirements.json and report deduplicated errors/warnings by JSON path."
    )
    parser.add_argument(
        "config",
        nargs="?",
        type=Path,
        default=PROJECT_ROOT / "config" / "design_requirements.json",
        help="Path to design_requirements.json (default: config/design_requirements.json).",
    )
    parser.add_argument(
        "--schema",
        type=Path,
        default=PROJECT_ROOT / "config" / "design_requirements.schema.json",
        help="Path to design_requirements.schema.json.",
    )
    parser.add_argument(
        "--example",
        type=Path,
        default=PROJECT_ROOT / "config" / "design_requirements.example.json",
        help="Path to design_requirements.example.json for similarity checking.",
    )
    parser.add_argument(
        "--allow-draft",
        action="store_true",
        help="Allow non-frozen status ('EXAMPLE' or 'DRAFT') and skip example-similarity blocking during authoring.",
    )
    parser.add_argument(
        "--strict-feasibility",
        action="store_true",
        help="Promote Gate 3 physics feasibility warnings to errors.",
    )
    args = parser.parse_args(argv)

    errors, warnings_list = validate_config_file(
        args.config,
        schema_path=args.schema,
        example_path=args.example,
        allow_draft=args.allow_draft,
        strict_feasibility=args.strict_feasibility,
    )

    for w in warnings_list:
        print(f"[WARN] {w}")

    if errors:
        print(f"\nConfiguration validation FAILED ({len(errors)} error(s)):", file=sys.stderr)
        for e in errors:
            print(f"  - {e}", file=sys.stderr)
        return 1

    warn_note = f" with {len(warnings_list)} warning(s)" if warnings_list else ""
    print(f"Configuration validation PASSED{warn_note}: {_display_path(args.config)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
