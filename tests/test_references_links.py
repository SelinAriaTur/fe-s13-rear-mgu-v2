"""Validate provenance entries and SHA-256 hashes for PDFs under docs/references/."""

from __future__ import annotations

import sys
from pathlib import Path

import yaml

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.reference_utils import sha256_file as _sha256_file  # noqa: E402
from src.reference_utils import validate_references_links  # noqa: E402

REFERENCES_DIR = PROJECT_ROOT / "docs" / "references"
MANIFEST_PATH = REFERENCES_DIR / "references_links.yaml"


def test_project_references_links_manifest() -> None:
    assert validate_references_links(PROJECT_ROOT) == []


def test_validate_references_links_catches_missing_and_mismatched_pdfs(tmp_path: Path) -> None:
    refs_dir = tmp_path / "docs" / "references"
    regs_dir = refs_dir / "regulations"
    regs_dir.mkdir(parents=True)
    manifest = refs_dir / "references_links.yaml"

    # Empty manifest + no PDFs passes
    manifest.write_text("[]\n", encoding="utf-8")
    assert validate_references_links(tmp_path) == []

    # Link-only absent PDF passes
    absent_entry = {
        "path": "docs/references/regulations/Sample_Std.pdf",
        "title": "Sample Standard",
        "issuer": "IEC",
        "url": "https://example.org/sample.pdf",
        "access": "public_direct",
        "retrieved_on": None,
        "revision": "Ed. 1",
        "sha256": None,
    }
    manifest.write_text(yaml.safe_dump([absent_entry], sort_keys=False), encoding="utf-8")
    assert validate_references_links(tmp_path) == []

    # PDF on disk without entry fails
    pdf_path = regs_dir / "Local_Doc.pdf"
    pdf_path.write_bytes(b"%PDF-1.4\n%test\n")
    actual_sha = _sha256_file(pdf_path)
    errs_missing = validate_references_links(tmp_path)
    assert any("Local_Doc.pdf" in e and "no entry" in e for e in errs_missing)

    # Matching entry passes
    present_entry = {
        "path": "docs/references/regulations/Local_Doc.pdf",
        "title": "Local Doc",
        "issuer": "Supplier",
        "url": None,
        "access": "on_request",
        "retrieved_on": "2026-12-22",
        "revision": None,
        "sha256": actual_sha,
    }
    manifest.write_text(yaml.safe_dump([present_entry], sort_keys=False), encoding="utf-8")
    assert validate_references_links(tmp_path) == []

    # Mismatched sha256 fails
    bad_entry = dict(present_entry, sha256="0" * 64)
    manifest.write_text(yaml.safe_dump([bad_entry], sort_keys=False), encoding="utf-8")
    errs_bad = validate_references_links(tmp_path)
    assert any("SHA-256 mismatch" in e for e in errs_bad)

    # Waiting PDF in docs/references/inbox/ does not fail manifest validation
    manifest.write_text(yaml.safe_dump([present_entry], sort_keys=False), encoding="utf-8")
    inbox_dir = refs_dir / "inbox"
    inbox_dir.mkdir(parents=True, exist_ok=True)
    (inbox_dir / "waiting.pdf").write_bytes(b"%PDF-1.4\n" + b"w" * 1500)
    assert validate_references_links(tmp_path) == []
