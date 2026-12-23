"""Tests for scripts/ingest_references.py (hash-match, --kind, --reject, and error guards)."""

from __future__ import annotations

import datetime as dt
import hashlib
import json
import shutil
import sys
from pathlib import Path

import pytest
import yaml

SCAFFOLD_ROOT = Path(__file__).resolve().parent.parent
if str(SCAFFOLD_ROOT) not in sys.path:
    sys.path.insert(0, str(SCAFFOLD_ROOT))

from scripts import ingest_references as ir  # noqa: E402
from src.reference_utils import DEFAULT_REFERENCES_MANIFEST_HEADER, ensure_reference_subdirs  # noqa: E402


def _make_pdf(path: Path, payload: bytes = b"%PDF-1.4\n%sample\n" + b"0" * 2048) -> str:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(payload)
    return hashlib.sha256(payload).hexdigest()


def _init_project_dir(tmp_path: Path, name: str = "proj") -> Path:
    proj = tmp_path / name
    ensure_reference_subdirs(proj)
    manifest = proj / "docs" / "references" / "references_links.yaml"
    manifest.write_text(DEFAULT_REFERENCES_MANIFEST_HEADER + "[]\n", encoding="utf-8")
    tests_dst = proj / "tests"
    tests_dst.mkdir(parents=True, exist_ok=True)
    shutil.copy2(SCAFFOLD_ROOT / "tests" / "test_references_links.py", tests_dst / "test_references_links.py")
    src_dst = proj / "src"
    src_dst.mkdir(parents=True, exist_ok=True)
    (src_dst / "__init__.py").write_text("", encoding="utf-8")
    shutil.copy2(SCAFFOLD_ROOT / "src" / "reference_utils.py", src_dst / "reference_utils.py")
    return proj


def test_hash_match_upstream_and_lock(tmp_path: Path) -> None:
    import os

    proj = _init_project_dir(tmp_path, "proj_hash")
    upstream = tmp_path / "EM-Design-Workflow"
    (upstream / "datasheets").mkdir(parents=True, exist_ok=True)

    pdf_up = proj / "docs" / "references" / "inbox" / "drop_upstream.pdf"
    sha_up = _make_pdf(pdf_up, b"%PDF-1.4\n%upstream-match\n" + b"a" * 1200)
    # H7: distinct mtime date vs upstream url_checked_on (2026-12-01)
    mtime_ts = dt.datetime(2025, 7, 19, 12, 0, tzinfo=dt.timezone.utc).timestamp()
    os.utime(pdf_up, (mtime_ts, mtime_ts))
    pdf_lock = proj / "docs" / "references" / "inbox" / "drop_lock.pdf"
    sha_lock = _make_pdf(pdf_lock, b"%PDF-1.4\n%lock-match\n" + b"b" * 1200)

    up_links = [
        {
            "path": "datasheets/laminations/VAC_Sample_020mm.pdf",
            "supplier": "Vacuumschmelze (VAC)",
            "product": "Sample Grade",
            "url": "https://example.org/vac-sample.pdf",
            "access": "public_direct",
            "url_checked_on": "2026-12-01",
            "sha256": sha_up,
            "online_matches_local": True,
            "note": "Rev A",
        }
    ]
    (upstream / "datasheets" / "datasheet_links.yaml").write_text(
        yaml.safe_dump(up_links, sort_keys=False), encoding="utf-8"
    )

    lock_payload = {
        "upstream_repo": "EM-Design-Workflow",
        "files": [
            {
                "origin": "pdf:iec_sample",
                "source_path": "standards_and_regs/IEC_Sample_Ed1.pdf",
                "target_path": "docs/references/regulations/IEC_Sample_Ed1.pdf",
                "url": "https://example.org/iec-sample.pdf",
                "access": "public_direct",
                "sha256": sha_lock,
            }
        ],
        "link_only_pdfs": [],
    }
    (proj / "library_lock.json").write_text(json.dumps(lock_payload), encoding="utf-8")

    rc = ir.main(["--project-root", str(proj), "--upstream", str(upstream)])
    assert rc == 0
    assert not pdf_up.exists()
    assert not pdf_lock.exists()
    assert (proj / "docs" / "references" / "datasheets" / "VAC_Sample_020mm.pdf").is_file()
    assert (proj / "docs" / "references" / "regulations" / "IEC_Sample_Ed1.pdf").is_file()

    raw_manifest = (proj / "docs" / "references" / "references_links.yaml").read_text(encoding="utf-8")
    assert raw_manifest.startswith("# Downstream reference PDF provenance manifest")
    entries = {e["path"]: e for e in yaml.safe_load(raw_manifest)}

    up_entry = entries["docs/references/datasheets/VAC_Sample_020mm.pdf"]
    assert up_entry["issuer"] == "Vacuumschmelze (VAC)"
    assert up_entry["title"] == "Sample Grade"
    assert up_entry["url"] == "https://example.org/vac-sample.pdf"
    assert up_entry["access"] == "public_direct"
    assert str(up_entry["retrieved_on"]) == "2025-07-19"
    assert up_entry["revision"] == "Rev A"
    assert up_entry["sha256"] == sha_up

    lock_entry = entries["docs/references/regulations/IEC_Sample_Ed1.pdf"]
    assert lock_entry["sha256"] == sha_lock
    assert lock_entry["url"] == "https://example.org/iec-sample.pdf"


def test_kind_regulation_and_datasheet_rename_and_record(tmp_path: Path) -> None:
    proj = _init_project_dir(tmp_path, "proj_kind")
    upstream = tmp_path / "upstream_empty"

    reg_pdf = proj / "docs" / "references" / "inbox" / "raw download (1).pdf"
    sha_reg = _make_pdf(reg_pdf, b"%PDF-1.4\n%reg\n" + b"r" * 1200)
    rc_reg = ir.main(
        [
            "--project-root",
            str(proj),
            "--upstream",
            str(upstream),
            "--kind",
            "regulation",
            "--issuer",
            "IEC",
            "--title",
            "60034-18-41",
            "--revision",
            "Ed 1.1",
            "--url",
            "https://webstore.iec.ch/example",
            "--access",
            "licensed",
        ]
    )
    assert rc_reg == 0
    expected_reg = proj / "docs" / "references" / "regulations" / "IEC_60034-18-41_Ed-1.1.pdf"
    assert expected_reg.is_file()
    assert not reg_pdf.exists()

    ds_pdf = proj / "docs" / "references" / "inbox" / "vendor_sheet.pdf"
    sha_ds = _make_pdf(ds_pdf, b"%PDF-1.4\n%ds\n" + b"d" * 1200)
    rc_ds = ir.main(
        [
            "--project-root",
            str(proj),
            "--upstream",
            str(upstream),
            "--kind",
            "datasheet",
            "--issuer",
            "Supplier A",
            "--title",
            "Grade X",
            "--revision",
            "0.20 mm",
            "--access",
            "on_request",
        ]
    )
    assert rc_ds == 0
    expected_ds = proj / "docs" / "references" / "datasheets" / "Supplier-A_Grade-X_0.20-mm.pdf"
    assert expected_ds.is_file()
    assert not ds_pdf.exists()

    entries = {
        e["path"]: e
        for e in yaml.safe_load((proj / "docs" / "references" / "references_links.yaml").read_text(encoding="utf-8"))
    }
    assert entries["docs/references/regulations/IEC_60034-18-41_Ed-1.1.pdf"]["sha256"] == sha_reg
    assert entries["docs/references/datasheets/Supplier-A_Grade-X_0.20-mm.pdf"]["sha256"] == sha_ds


def test_missing_kind_errors_and_leaves_inbox_untouched(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    proj = _init_project_dir(tmp_path, "proj_nokind")
    pdf = proj / "docs" / "references" / "inbox" / "unknown.pdf"
    _make_pdf(pdf, b"%PDF-1.4\n%unknown\n" + b"u" * 1200)

    rc = ir.main(
        [
            "--project-root",
            str(proj),
            "--upstream",
            str(tmp_path / "no_upstream"),
            "--title",
            "Unknown Doc",
            "--issuer",
            "Unknown Org",
        ]
    )
    captured = capsys.readouterr()
    assert rc == 1
    assert "--kind" in captured.err
    assert pdf.is_file()


def test_refuses_duplicate_active_filename(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    proj = _init_project_dir(tmp_path, "proj_dup")
    existing = proj / "docs" / "references" / "datasheets" / "ACME_G1_Rev1.pdf"
    sha_old = _make_pdf(existing, b"%PDF-1.4\n%old\n" + b"1" * 1200)
    manifest = proj / "docs" / "references" / "references_links.yaml"
    manifest.write_text(
        DEFAULT_REFERENCES_MANIFEST_HEADER
        + yaml.safe_dump(
            [
                {
                    "path": "docs/references/datasheets/ACME_G1_Rev1.pdf",
                    "title": "G1",
                    "issuer": "ACME",
                    "url": None,
                    "access": "unknown",
                    "retrieved_on": "2026-12-01",
                    "revision": "Rev1",
                    "sha256": sha_old,
                }
            ],
            sort_keys=False,
        ),
        encoding="utf-8",
    )

    inbox_pdf = proj / "docs" / "references" / "inbox" / "new_copy.pdf"
    _make_pdf(inbox_pdf, b"%PDF-1.4\n%new-different\n" + b"2" * 1200)

    rc = ir.main(
        [
            "--project-root",
            str(proj),
            "--upstream",
            str(tmp_path / "no_upstream"),
            "--kind",
            "datasheet",
            "--issuer",
            "ACME",
            "--title",
            "G1",
            "--revision",
            "Rev1",
        ]
    )
    captured = capsys.readouterr()
    assert rc == 1
    assert "Duplicate active PDF filename" in captured.err
    assert inbox_pdf.is_file()


def test_reject_moves_to_rejected_and_handles_superseded_suffix(tmp_path: Path) -> None:
    proj = _init_project_dir(tmp_path, "proj_reject")
    active1 = proj / "docs" / "references" / "datasheets" / "ACME_Part_v1.pdf"
    sha1 = _make_pdf(active1, b"%PDF-1.4\n%v1\n" + b"1" * 1200)
    manifest = proj / "docs" / "references" / "references_links.yaml"
    manifest.write_text(
        DEFAULT_REFERENCES_MANIFEST_HEADER
        + yaml.safe_dump(
            [
                {
                    "path": "docs/references/datasheets/ACME_Part_v1.pdf",
                    "title": "Part",
                    "issuer": "ACME",
                    "url": None,
                    "access": "unknown",
                    "retrieved_on": "2026-12-01",
                    "revision": "v1",
                    "sha256": sha1,
                }
            ],
            sort_keys=False,
        ),
        encoding="utf-8",
    )

    rc1 = ir.main(
        ["--project-root", str(proj), "--reject", "docs/references/datasheets/ACME_Part_v1.pdf"]
    )
    assert rc1 == 0
    assert not active1.exists()
    rej1 = proj / "docs" / "references" / "rejected" / "ACME_Part_v1.pdf"
    assert rej1.is_file()

    # Reject a second, different-SHA PDF with the same filename -> _superseded_<YYYYMMDD>
    active2 = proj / "docs" / "references" / "datasheets" / "ACME_Part_v1.pdf"
    sha2 = _make_pdf(active2, b"%PDF-1.4\n%v1-different\n" + b"2" * 1200)
    entries = yaml.safe_load(manifest.read_text(encoding="utf-8"))
    entries.append(
        {
            "path": "docs/references/datasheets/ACME_Part_v1.pdf",
            "title": "Part",
            "issuer": "ACME",
            "url": None,
            "access": "unknown",
            "retrieved_on": "2026-12-02",
            "revision": "v1",
            "sha256": sha2,
        }
    )
    manifest.write_text(
        DEFAULT_REFERENCES_MANIFEST_HEADER + yaml.safe_dump(entries, sort_keys=False),
        encoding="utf-8",
    )

    rc2 = ir.main(
        ["--project-root", str(proj), "--reject", "docs/references/datasheets/ACME_Part_v1.pdf"]
    )
    assert rc2 == 0
    today_tag = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%d")
    rej_names = sorted(p.name for p in (proj / "docs" / "references" / "rejected").glob("*.pdf"))
    assert rej_names == ["ACME_Part_v1.pdf", f"ACME_Part_v1_superseded_{today_tag}.pdf"]


def test_dry_run_leaves_files_and_manifest_unchanged(tmp_path: Path) -> None:
    proj = _init_project_dir(tmp_path, "proj_dry")
    pdf = proj / "docs" / "references" / "inbox" / "drop.pdf"
    _make_pdf(pdf, b"%PDF-1.4\n%dry\n" + b"z" * 1200)
    manifest = proj / "docs" / "references" / "references_links.yaml"
    before = manifest.read_text(encoding="utf-8")

    rc = ir.main(
        [
            "--project-root",
            str(proj),
            "--upstream",
            str(tmp_path / "no_upstream"),
            "--kind",
            "regulation",
            "--issuer",
            "ISO",
            "--title",
            "26262",
            "--dry-run",
        ]
    )
    assert rc == 0
    assert pdf.is_file()
    assert manifest.read_text(encoding="utf-8") == before
    assert list((proj / "docs" / "references" / "regulations").glob("*.pdf")) == []


def test_pending_inbox_pdf_passes_manifest_check_and_prints_reminder(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    proj = _init_project_dir(tmp_path, "proj_pending")
    pdf1 = proj / "docs" / "references" / "inbox" / "first.pdf"
    pdf2 = proj / "docs" / "references" / "inbox" / "second_waiting.pdf"
    _make_pdf(pdf1, b"%PDF-1.4\n%first\n" + b"1" * 1500)
    _make_pdf(pdf2, b"%PDF-1.4\n%second\n" + b"2" * 1500)

    rc = ir.main(
        [
            "--project-root",
            str(proj),
            "--upstream",
            str(tmp_path / "no_upstream"),
            str(pdf1),
            "--kind",
            "regulation",
            "--issuer",
            "IEC",
            "--title",
            "60664-1",
            "--revision",
            "Ed3",
        ]
    )
    out = capsys.readouterr().out
    assert rc == 0
    assert not pdf1.exists()
    assert pdf2.is_file()
    assert "Pending PDFs still waiting in docs/references/inbox/ (1):" in out
    assert "second_waiting.pdf" in out


def test_reject_warns_for_link_only_lock_and_resolves_cwd_relative_path(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    proj = _init_project_dir(tmp_path, "proj_reject_e5")
    ds_dir = proj / "docs" / "references" / "datasheets"
    pdf = ds_dir / "VAC_LinkOnly_020mm.pdf"
    sha = _make_pdf(pdf, b"%PDF-1.4\n%link-only\n" + b"l" * 1500)
    manifest = proj / "docs" / "references" / "references_links.yaml"
    manifest.write_text(
        DEFAULT_REFERENCES_MANIFEST_HEADER
        + yaml.safe_dump(
            [
                {
                    "path": "docs/references/datasheets/VAC_LinkOnly_020mm.pdf",
                    "title": "LinkOnly",
                    "issuer": "VAC",
                    "url": None,
                    "access": "unknown",
                    "retrieved_on": "2026-12-01",
                    "revision": "020mm",
                    "sha256": sha,
                }
            ],
            sort_keys=False,
        ),
        encoding="utf-8",
    )
    (proj / "library_lock.json").write_text(
        json.dumps(
            {
                "upstream_repo": "EM-Design-Workflow",
                "files": [],
                "link_only_pdfs": [
                    {
                        "origin": "pdf:vac_link_only",
                        "target_path": "docs/references/datasheets/VAC_LinkOnly_020mm.pdf",
                        "expected_sha256": sha,
                    }
                ],
            }
        ),
        encoding="utf-8",
    )

    monkeypatch.chdir(ds_dir)
    rc = ir.main(["--project-root", str(proj), "--reject", "VAC_LinkOnly_020mm.pdf"])
    captured = capsys.readouterr()
    assert rc == 0
    assert "library_lock.json" in captured.err
    assert not pdf.exists()
    assert (proj / "docs" / "references" / "rejected" / "VAC_LinkOnly_020mm.pdf").is_file()


def test_empty_inbox_skips_pytest(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """G6: Empty inbox returns 0 without running pytest."""
    proj = _init_project_dir(tmp_path, "proj_empty_inbox")
    called = False

    def _fail_if_called(_root: Path) -> int:
        nonlocal called
        called = True
        return 99

    monkeypatch.setattr(ir, "_run_references_test", _fail_if_called)
    rc = ir.main(["--project-root", str(proj), "--upstream", str(tmp_path / "none")])
    assert rc == 0
    assert not called
    assert "No PDFs found" in capsys.readouterr().out


def test_missing_all_flags_reported_together_and_title_suggested(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """G6: Missing --kind, --title, --issuer are reported together; PDF /Title is suggested only."""
    proj = _init_project_dir(tmp_path, "proj_all_missing")
    pdf = proj / "docs" / "references" / "inbox" / "mystery.pdf"
    _make_pdf(pdf, b"%PDF-1.4\n<< /Title (Sample Standard Spec) >>\n" + b"x" * 1200)

    rc = ir.main(["--project-root", str(proj), "--upstream", str(tmp_path / "none")])
    err = capsys.readouterr().err
    assert rc == 1
    assert "--kind" in err and "--title" in err and "--issuer" in err
    assert "Sample Standard Spec" in err
    assert "suggested from PDF /Title" in err
    assert pdf.is_file()


def test_batch_files_matched_and_lists_all_unmatched_and_uses_mtime(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """G6/N6: Batch mode files SHA-matched PDFs, reports every unmatched PDF, and uses file mtime."""
    import os

    proj = _init_project_dir(tmp_path, "proj_batch")
    upstream = tmp_path / "EM-Design-Workflow"
    (upstream / "datasheets").mkdir(parents=True, exist_ok=True)

    matched_pdf = proj / "docs" / "references" / "inbox" / "matched.pdf"
    sha_m = _make_pdf(matched_pdf, b"%PDF-1.4\n%matched\n" + b"m" * 1200)
    past_ts = dt.datetime(2025, 3, 14, 12, 0, tzinfo=dt.timezone.utc).timestamp()
    os.utime(matched_pdf, (past_ts, past_ts))

    unm1 = proj / "docs" / "references" / "inbox" / "unmatched_a.pdf"
    unm2 = proj / "docs" / "references" / "inbox" / "unmatched_b.pdf"
    _make_pdf(unm1, b"%PDF-1.4\n%unm1\n" + b"1" * 1200)
    _make_pdf(unm2, b"%PDF-1.4\n%unm2\n" + b"2" * 1200)

    (upstream / "datasheets" / "datasheet_links.yaml").write_text(
        yaml.safe_dump(
            [
                {
                    "path": "datasheets/laminations/ACME_Matched.pdf",
                    "supplier": "ACME",
                    "product": "Matched Grade",
                    "url": "https://example.org/matched.pdf",
                    "access": "public_direct",
                    "url_checked_on": None,
                    "sha256": sha_m,
                    "online_matches_local": None,
                    "note": None,
                }
            ],
            sort_keys=False,
        ),
        encoding="utf-8",
    )

    rc = ir.main(["--project-root", str(proj), "--upstream", str(upstream)])
    err = capsys.readouterr().err
    assert rc == 1
    assert not matched_pdf.exists()
    assert (proj / "docs" / "references" / "datasheets" / "ACME_Matched.pdf").is_file()
    assert unm1.is_file() and unm2.is_file()
    assert "unmatched_a.pdf" in err and "unmatched_b.pdf" in err

    entries = {
        e["path"]: e
        for e in yaml.safe_load((proj / "docs" / "references" / "references_links.yaml").read_text(encoding="utf-8"))
    }
    assert str(entries["docs/references/datasheets/ACME_Matched.pdf"]["retrieved_on"]) == "2025-03-14"


def test_fetch_verifies_sha_and_sets_checked_only_on_match(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """G4: --fetch sets url_checked_on/online_matches_local ONLY on SHA match; mismatches stay in inbox."""
    proj = _init_project_dir(tmp_path, "proj_fetch")
    upstream = tmp_path / "EM-Design-Workflow"
    (upstream / "datasheets").mkdir(parents=True, exist_ok=True)

    good_bytes = b"%PDF-1.4\n%good-fetch\n" + b"g" * 1200
    good_sha = hashlib.sha256(good_bytes).hexdigest()
    bad_expected_sha = "a" * 64

    (proj / "library_lock.json").write_text(
        json.dumps(
            {
                "upstream_repo": "EM-Design-Workflow",
                "files": [],
                "link_only_pdfs": [
                    {
                        "origin": "pdf:good_mat",
                        "source_path": "datasheets/laminations/Good.pdf",
                        "target_path": "docs/references/datasheets/Good.pdf",
                        "url": "https://example.org/good.pdf",
                        "access": "public_direct",
                        "expected_sha256": good_sha,
                    },
                    {
                        "origin": "pdf:bad_mat",
                        "source_path": "datasheets/laminations/Bad.pdf",
                        "target_path": "docs/references/datasheets/Bad.pdf",
                        "url": "https://example.org/bad.pdf",
                        "access": "public_direct",
                        "expected_sha256": bad_expected_sha,
                    },
                    {
                        "origin": "pdf:reg_mat",
                        "source_path": "datasheets/magnets/Reg.pdf",
                        "target_path": "docs/references/datasheets/Reg.pdf",
                        "url": "https://example.org/reg.pdf",
                        "access": "registration",
                        "expected_sha256": "b" * 64,
                    },
                ],
            }
        ),
        encoding="utf-8",
    )

    def _fake_download(url: str, dest: Path, timeout_s: float = 30.0) -> None:
        dest.parent.mkdir(parents=True, exist_ok=True)
        if "good.pdf" in url:
            dest.write_bytes(good_bytes)
        else:
            dest.write_bytes(b"%PDF-1.4\n%tampered\n" + b"t" * 1200)

    monkeypatch.setattr(ir, "_download_url", _fake_download)

    rc = ir.main(["--project-root", str(proj), "--upstream", str(upstream), "--fetch"])
    captured = capsys.readouterr()
    assert rc == 1  # bad_mat mismatched
    assert (proj / "docs" / "references" / "datasheets" / "Good.pdf").is_file()
    assert not (proj / "docs" / "references" / "datasheets" / "Bad.pdf").exists()
    assert (proj / "docs" / "references" / "inbox" / "Bad.pdf").is_file()
    assert "SHA-256 mismatch" in captured.err
    assert "Skipped docs/references/datasheets/Reg.pdf" in captured.out

    entries = {
        e["path"]: e
        for e in yaml.safe_load((proj / "docs" / "references" / "references_links.yaml").read_text(encoding="utf-8"))
    }
    good_entry = entries["docs/references/datasheets/Good.pdf"]
    assert good_entry["online_matches_local"] is True
    assert str(good_entry["url_checked_on"]) == dt.date.today().isoformat()
    assert "docs/references/datasheets/Bad.pdf" not in entries
    assert "Fetch summary: 1 fetched, 1 failed, 1 manual." in captured.out


def test_fetch_ssl_cert_error_prints_macos_hint_and_summary(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """H5: SSLCertVerificationError prints Install Certificates.command + browser/inbox hint and summary."""
    import ssl
    import urllib.error

    proj = _init_project_dir(tmp_path, "proj_ssl")
    upstream = tmp_path / "EM-Design-Workflow"
    (upstream / "datasheets").mkdir(parents=True, exist_ok=True)
    (proj / "library_lock.json").write_text(
        json.dumps(
            {
                "upstream_repo": "EM-Design-Workflow",
                "files": [],
                "link_only_pdfs": [
                    {
                        "origin": "pdf:toray_t1000g",
                        "source_path": "datasheets/sleeves/Toray.pdf",
                        "target_path": "docs/references/datasheets/Toray.pdf",
                        "url": "https://example.org/toray.pdf",
                        "access": "public_direct",
                        "expected_sha256": "c" * 64,
                    },
                    {
                        "origin": "pdf:reg_doc",
                        "source_path": "datasheets/magnets/Reg.pdf",
                        "target_path": "docs/references/datasheets/Reg.pdf",
                        "url": "https://example.org/reg.pdf",
                        "access": "registration",
                        "expected_sha256": "d" * 64,
                    },
                ],
            }
        ),
        encoding="utf-8",
    )

    def _ssl_fail(url: str, dest: Path, timeout_s: float = 30.0) -> None:
        raise urllib.error.URLError(ssl.SSLCertVerificationError(1, "CERTIFICATE_VERIFY_FAILED"))

    monkeypatch.setattr(ir, "_download_url", _ssl_fail)
    rc = ir.main(["--project-root", str(proj), "--upstream", str(upstream), "--fetch"])
    captured = capsys.readouterr()
    assert rc == 1
    assert "Install Certificates.command" in captured.err
    assert "docs/references/inbox/" in captured.err
    assert "Fetch summary: 0 fetched, 1 failed, 1 manual." in captured.out


def test_ingest_prints_result_lines_before_pytest_output(tmp_path: Path) -> None:
    """H8: Piped stdout shows `Ingested PDF:` before pytest summary output."""
    import subprocess

    proj = _init_project_dir(tmp_path, "proj_order")
    scripts_dst = proj / "scripts"
    scripts_dst.mkdir(parents=True, exist_ok=True)
    shutil.copy2(SCAFFOLD_ROOT / "scripts" / "ingest_references.py", scripts_dst / "ingest_references.py")
    pdf = proj / "docs" / "references" / "inbox" / "std.pdf"
    _make_pdf(pdf, b"%PDF-1.4\n%order\n" + b"o" * 1200)

    res = subprocess.run(
        [
            sys.executable,
            "scripts/ingest_references.py",
            "--upstream",
            str(tmp_path / "none"),
            "--kind",
            "regulation",
            "--issuer",
            "IEC",
            "--title",
            "60034",
        ],
        cwd=proj,
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, res.stderr + res.stdout
    idx_ingest = res.stdout.find("Ingested PDF:")
    idx_pytest = res.stdout.find("passed")
    assert idx_ingest != -1 and idx_pytest != -1 and idx_ingest < idx_pytest

