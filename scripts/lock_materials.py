"""Manage locked materials from inside a downstream project repository.

Wraps upstream `EM-Design-Workflow/scripts/init_project.py --update-materials`
with project-local `{list, add, remove, set}` ergonomics and `--dry-run`.
"""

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
import os
import subprocess
from pathlib import Path
from typing import Any

PROJECT_ROOT = Path(__file__).resolve().parent.parent


def _load_lock(project_root: Path) -> dict[str, Any]:
    lock_path = project_root / "library_lock.json"
    if not lock_path.is_file():
        raise FileNotFoundError(
            f"Missing library_lock.json at {lock_path}. "
            "Run this inside a project bootstrapped by EM-Design-Workflow."
        )
    return json.loads(lock_path.read_text(encoding="utf-8"))


def _resolve_init_script(upstream_root: Path) -> Path:
    script = upstream_root / "scripts" / "init_project.py"
    if not script.is_file():
        raise FileNotFoundError(
            f"Upstream init_project.py not found at {script}. "
            "Pass --upstream /path/to/EM-Design-Workflow."
        )
    return script


def _build_common_parser(*, suppress_defaults: bool = False) -> argparse.ArgumentParser:
    d_none: Any = argparse.SUPPRESS if suppress_defaults else None
    d_root: Any = argparse.SUPPRESS if suppress_defaults else PROJECT_ROOT
    d_false: Any = argparse.SUPPRESS if suppress_defaults else False
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument(
        "--upstream",
        type=Path,
        default=d_none,
        help="Path to upstream EM-Design-Workflow repo (default: ../EM-Design-Workflow).",
    )
    common.add_argument(
        "--project-root",
        type=Path,
        default=d_root,
        help="Downstream project root containing library_lock.json.",
    )
    common.add_argument(
        "--dry-run",
        action="store_true",
        default=d_false,
        help="Show the copy/move/prune plan without modifying files or library_lock.json.",
    )
    common.add_argument(
        "--no-prune",
        action="store_true",
        default=d_false,
        help="Keep deselected locked files on disk (passed to init_project.py).",
    )
    common.add_argument(
        "--allow-dirty",
        action="store_true",
        default=d_false,
        help="Allow updating from an upstream repo with uncommitted changes.",
    )
    common.add_argument(
        "--refresh-workflow",
        action="store_true",
        default=d_false,
        help="Explicitly refresh docs/workflow/ and .agents/skills/prompt-*/ from upstream.",
    )
    common.add_argument(
        "--force",
        action="store_true",
        default=d_false,
        help=(
            "With --refresh-workflow, overwrite only conflicted workflow files instead of staging "
            "docs/workflow/_upstream/ copies (preserves locally tailored files whose upstream is unchanged)."
        ),
    )
    return common


def _append_common_flags(cmd: list[str], args: argparse.Namespace) -> None:
    if args.dry_run:
        cmd.append("--dry-run")
    if args.no_prune:
        cmd.append("--no-prune")
    if args.allow_dirty:
        cmd.append("--allow-dirty")
    if args.refresh_workflow:
        cmd.append("--refresh-workflow")
    if args.force:
        cmd.append("--force")


def _run_upstream(cmd: list[str], cwd: Path) -> int:
    env = {**os.environ, "EM_LOCK_MATERIALS_CALLER": "1"}
    proc = subprocess.run(cmd, cwd=cwd, env=env, check=False)
    return proc.returncode


def main(argv: list[str] | None = None) -> int:
    common_top = _build_common_parser(suppress_defaults=False)
    common_sub = _build_common_parser(suppress_defaults=True)
    parser = argparse.ArgumentParser(
        description="List, add, remove, or set locked materials via upstream init_project.py.",
        parents=[common_top],
    )
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("list", parents=[common_sub], help="Show currently locked IDs and upstream catalog.")

    p_add = sub.add_parser("add", parents=[common_sub], help="Add material IDs to the current lock.")
    p_add.add_argument("ids", nargs="+", help="Material ID(s) to add.")

    p_rm = sub.add_parser("remove", parents=[common_sub], help="Remove material IDs from the current lock.")
    p_rm.add_argument("ids", nargs="+", help="Material ID(s) to remove.")

    p_set = sub.add_parser("set", parents=[common_sub], help="Replace locked materials with the given IDs.")
    p_set.add_argument("ids", nargs="*", help="Material ID(s) to lock.")
    p_set.add_argument("--all", action="store_true", help="Lock all acquired catalog materials.")
    p_set.add_argument("--clear", action="store_true", help="Clear all locked materials (and standards).")

    args = parser.parse_args(argv)
    project_root = args.project_root.resolve()
    upstream_root = (
        args.upstream.resolve()
        if args.upstream is not None
        else (project_root.parent / "EM-Design-Workflow").resolve()
    )

    try:
        lock_data = _load_lock(project_root)
        init_script = _resolve_init_script(upstream_root)
    except (FileNotFoundError, json.JSONDecodeError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    current_materials = list(lock_data.get("selected_materials") or [])
    current_standards = list(lock_data.get("selected_standards") or [])

    if args.command == "list":
        print(f"Currently locked materials ({len(current_materials)}):")
        if current_materials:
            for mid in current_materials:
                print(f"  - {mid}")
        else:
            print("  (none)")
        if current_standards:
            print(f"Currently locked standards ({len(current_standards)}):")
            for sid in current_standards:
                print(f"  - {sid}")
        print("")
        return _run_upstream([sys.executable, str(init_script), "--list-catalog"], upstream_root)

    base_cmd = [
        sys.executable,
        str(init_script),
        "--target",
        str(project_root),
        "--update-materials",
    ]

    if args.command == "add":
        merged = list(dict.fromkeys(current_materials + list(args.ids)))
        cmd = [*base_cmd, "--materials", *merged]
        _append_common_flags(cmd, args)
        return _run_upstream(cmd, upstream_root)

    if args.command == "remove":
        missing = [mid for mid in args.ids if mid not in current_materials]
        if missing:
            lines = [f"Error: Material ID(s) not currently locked: {missing}."]
            for bad in missing:
                matches = difflib.get_close_matches(bad, current_materials, n=3, cutoff=0.4)
                if matches:
                    lines.append(f"  Did you mean for '{bad}': {', '.join(matches)}?")
            print("\n".join(lines), file=sys.stderr)
            return 1
        remove_set = set(args.ids)
        remaining = [mid for mid in current_materials if mid not in remove_set]
        if remaining:
            cmd = [*base_cmd, "--materials", *remaining]
        elif not current_standards:
            cmd = [*base_cmd, "--clear"]
        else:
            print(
                "Error: Removing the last material while standards remain locked cannot be done "
                "with --clear (which clears both). Use upstream init_project.py --update-materials "
                "--clear or pass remaining selections explicitly.",
                file=sys.stderr,
            )
            return 1
        _append_common_flags(cmd, args)
        return _run_upstream(cmd, upstream_root)

    if args.command == "set":
        if args.all and args.clear:
            parser.error("set --all and --clear are mutually exclusive.")
        if args.all and args.ids:
            parser.error("set --all cannot be combined with explicit IDs.")
        if args.clear and args.ids:
            parser.error("set --clear cannot be combined with explicit IDs.")
        if args.all:
            cmd = [*base_cmd, "--all-materials"]
        elif args.clear:
            cmd = [*base_cmd, "--clear"]
        elif args.ids:
            cmd = [*base_cmd, "--materials", *dict.fromkeys(args.ids)]
        else:
            parser.error("set requires one or more material IDs, --all, or --clear.")
        _append_common_flags(cmd, args)
        return _run_upstream(cmd, upstream_root)

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
