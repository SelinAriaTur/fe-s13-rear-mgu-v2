"""Repository hygiene guard tests for downstream design projects."""

from __future__ import annotations

import re
import subprocess
from pathlib import Path

import pytest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
_SELF_NAME = "test_repo_hygiene.py"
_TEXT_SUFFIXES = frozenset({".md", ".py", ".json", ".yaml", ".yml", ".toml", ".csv", ".txt"})

# Build patterns without embedding literal path prefixes that would trip self-scans.
_HOME_PATH_RE = re.compile(
    r"(?:(?:/" + r"(?:Users|home)/[A-Za-z0-9._-]+/)|(?:[A-Za-z]:\\" + r"Users\\[A-Za-z0-9._-]+\\))"
)
_SECRET_RES = (
    ("GitHub classic token", re.compile(r"ghp_[A-Za-z0-9]{20,}")),
    ("GitHub fine-grained token", re.compile(r"github_pat_[A-Za-z0-9_]{20,}")),
    ("AWS access key ID", re.compile(r"AKIA[0-9A-Z]{16}")),
    ("Private key block", re.compile(r"-----BEGIN (?:RSA |OPENSSH |EC |)?PRIVATE KEY-----")),
)


def _tracked_files_under_root() -> list[Path]:
    try:
        inside = subprocess.run(
            ["git", "rev-parse", "--is-inside-work-tree"],
            cwd=PROJECT_ROOT,
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError:
        pytest.skip("git executable unavailable")
    if inside.returncode != 0 or inside.stdout.strip() != "true":
        pytest.skip("Not inside a git checkout")

    res = subprocess.run(
        ["git", "ls-files", "-z", "--", "."],
        cwd=PROJECT_ROOT,
        capture_output=True,
        check=True,
    )
    files: list[Path] = []
    for raw in res.stdout.split(b"\x00"):
        if not raw:
            continue
        p = PROJECT_ROOT / raw.decode("utf-8", errors="replace")
        if p.is_file():
            files.append(p)
    return files


def test_no_tracked_pdfs() -> None:
    pdfs = [
        p.relative_to(PROJECT_ROOT).as_posix()
        for p in _tracked_files_under_root()
        if p.suffix.lower() == ".pdf"
    ]
    assert pdfs == [], f"Tracked PDFs found in git index: {pdfs}"


_URL_RE = re.compile(r"https?://\S+")


def test_no_local_home_paths_in_tracked_files() -> None:
    hits: list[str] = []
    for path in _tracked_files_under_root():
        if path.name == _SELF_NAME or path.suffix.lower() not in _TEXT_SUFFIXES:
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        for idx, line in enumerate(text.splitlines(), 1):
            scrubbed = _URL_RE.sub("", line)
            m = _HOME_PATH_RE.search(scrubbed)
            if m:
                rel = path.relative_to(PROJECT_ROOT).as_posix()
                hits.append(f"{rel}:{idx}: {m.group(0)}")
    assert hits == [], "Local absolute home paths found in tracked files:\n" + "\n".join(hits[:20])


def test_no_obvious_secrets_in_tracked_files() -> None:
    hits: list[str] = []
    for path in _tracked_files_under_root():
        if path.name == _SELF_NAME or path.suffix.lower() not in _TEXT_SUFFIXES:
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        for label, pat in _SECRET_RES:
            if pat.search(text):
                rel = path.relative_to(PROJECT_ROOT).as_posix()
                hits.append(f"{rel}: matched {label}")
    assert hits == [], "Potential credentials found in tracked files:\n" + "\n".join(hits[:20])
