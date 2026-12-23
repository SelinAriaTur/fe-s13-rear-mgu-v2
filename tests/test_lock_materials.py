"""Tests for scripts/lock_materials.py (G3 project-side material locking CLI)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

SCAFFOLD_ROOT = Path(__file__).resolve().parent.parent
if str(SCAFFOLD_ROOT) not in sys.path:
    sys.path.insert(0, str(SCAFFOLD_ROOT))

from scripts import lock_materials as lm  # noqa: E402


def _setup_mock_env(tmp_path: Path, selected: list[str], standards: list[str] | None = None) -> tuple[Path, Path]:
    proj = tmp_path / "my-proj"
    proj.mkdir(parents=True)
    (proj / "library_lock.json").write_text(
        json.dumps(
            {
                "upstream_repo": "EM-Design-Workflow",
                "selected_materials": selected,
                "selected_standards": standards or [],
            }
        ),
        encoding="utf-8",
    )
    upstream = tmp_path / "EM-Design-Workflow"
    (upstream / "scripts").mkdir(parents=True)
    (upstream / "scripts" / "init_project.py").write_text("# stub\n", encoding="utf-8")
    return proj, upstream


def test_lock_materials_list_add_remove_set_delegation(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    proj, upstream = _setup_mock_env(tmp_path, ["vac_vacodur_49"])
    captured: list[tuple[list[str], Path]] = []

    def _fake_run(cmd: list[str], cwd: Path) -> int:
        captured.append((cmd, cwd))
        return 0

    monkeypatch.setattr(lm, "_run_upstream", _fake_run)

    # list
    assert lm.main(["--project-root", str(proj), "--upstream", str(upstream), "list"]) == 0
    assert "--list-catalog" in captured[-1][0]
    assert captured[-1][1] == upstream

    # add (merges existing + deduplicates)
    assert lm.main(["--project-root", str(proj), "--upstream", str(upstream), "add", "arnold_recoma_35e", "vac_vacodur_49", "--dry-run"]) == 0
    cmd_add = captured[-1][0]
    assert "--update-materials" in cmd_add
    assert "--dry-run" in cmd_add
    idx = cmd_add.index("--materials")
    assert cmd_add[idx + 1 : idx + 3] == ["vac_vacodur_49", "arnold_recoma_35e"]

    # remove last material (with no standards) -> --clear
    assert lm.main(["--project-root", str(proj), "--upstream", str(upstream), "remove", "vac_vacodur_49"]) == 0
    assert "--clear" in captured[-1][0]

    # set --all
    assert lm.main(["--project-root", str(proj), "--upstream", str(upstream), "set", "--all"]) == 0
    assert "--all-materials" in captured[-1][0]

    # set explicit IDs + --refresh-workflow --force forwarding (H3)
    assert lm.main(["--project-root", str(proj), "--upstream", str(upstream), "set", "toray_t1000g", "--refresh-workflow", "--force"]) == 0
    cmd_set = captured[-1][0]
    assert cmd_set[cmd_set.index("--materials") + 1] == "toray_t1000g"
    assert "--refresh-workflow" in cmd_set
    assert "--force" in cmd_set


def test_lock_materials_remove_unknown_suggests_close_match(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    proj, upstream = _setup_mock_env(tmp_path, ["vac_vacodur_49", "arnold_recoma_35e"])
    rc = lm.main(["--project-root", str(proj), "--upstream", str(upstream), "remove", "vac_vacodur_48"])
    err = capsys.readouterr().err
    assert rc == 1
    assert "not currently locked" in err
    assert "vac_vacodur_49" in err
