"""Ingest, fetch, or retire project reference PDFs under docs/references/.

Default mode scans `docs/references/inbox/` (or explicit positional PDF paths):
1. If a PDF's SHA-256 matches `library_lock.json` or an upstream
   `datasheets/datasheet_links.yaml` entry, move it to `docs/references/datasheets/`
   (or `regulations/` if locked there) and copy its provenance metadata.
2. Otherwise require `--kind regulation|datasheet` plus `--title` and `--issuer`
   (and optional `--url`, `--access`, `--revision`), rename canonically, and file
   it under `docs/references/regulations/` or `docs/references/datasheets/`.
   In batch mode, SHA-matched PDFs are filed first and every unmatched PDF is
   listed with its missing flags and a ready-to-fill command (never stopping at
   the first unmatched PDF).

Use `--fetch` to download absent `access: public_direct` link-only PDFs from
`library_lock.json` into `docs/references/inbox/`, verify SHA-256 against
`datasheet_links.yaml` / `library_lock.json`, and file matching PDFs (setting
`url_checked_on` and `online_matches_local: true` ONLY on an exact SHA match).

Use `--reject <path>` to retire an active PDF to `docs/references/rejected/`
(with `_superseded_<YYYYMMDD>` conflict handling) and update
`docs/references/references_links.yaml`.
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
import datetime as dt
import json
import re
import shlex
import shutil
import ssl
import subprocess
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

import yaml

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.reference_utils import (  # noqa: E402
    VALID_REFERENCE_ACCESS_MODES,
    build_pdf_filename,
    ensure_reference_subdirs,
    load_references_manifest,
    resolve_rejected_pdf_dest,
    sha256_file,
    verify_pdf_magic,
    write_references_manifest,
)

_PDF_TITLE_LIT_RE = re.compile(rb"/Title\s*\(((?:\\.|[^\\()])*)\)")
_PDF_TITLE_HEX_RE = re.compile(rb"/Title\s*<([0-9A-Fa-f\s]+)>")


def _file_mtime_date_iso(path: Path) -> str:
    """Return the UTC calendar date of `path`'s modification time (YYYY-MM-DD)."""
    return dt.datetime.fromtimestamp(path.stat().st_mtime, tz=dt.timezone.utc).date().isoformat()


def _unescape_pdf_string(raw: bytes) -> str:
    out = bytearray()
    i = 0
    escapes = {
        ord("n"): ord("\n"),
        ord("r"): ord("\r"),
        ord("t"): ord("\t"),
        ord("b"): ord("\b"),
        ord("f"): ord("\f"),
        ord("("): ord("("),
        ord(")"): ord(")"),
        ord("\\"): ord("\\"),
    }
    while i < len(raw):
        b = raw[i]
        if b == ord("\\") and i + 1 < len(raw):
            nxt = raw[i + 1]
            if nxt in escapes:
                out.append(escapes[nxt])
                i += 2
                continue
            if ord("0") <= nxt <= ord("7"):
                oct_digits = raw[i + 1 : i + 4]
                match = re.match(rb"[0-7]{1,3}", oct_digits)
                if match:
                    out.append(int(match.group(0), 8) & 0xFF)
                    i += 1 + len(match.group(0))
                    continue
        out.append(b)
        i += 1
    data = bytes(out)
    if data.startswith(b"\xfe\xff"):
        return data[2:].decode("utf-16-be", errors="ignore")
    if data.startswith(b"\xff\xfe"):
        return data[2:].decode("utf-16-le", errors="ignore")
    return data.decode("latin-1", errors="ignore")


def _extract_pdf_title(pdf_path: Path, max_bytes: int = 4 * 1024 * 1024) -> str | None:
    """Best-effort extraction of PDF `/Title` metadata (suggestion only; never authoritative)."""
    try:
        with pdf_path.open("rb") as f:
            chunk = f.read(max_bytes)
    except OSError:
        return None

    text: str | None = None
    lit_match = _PDF_TITLE_LIT_RE.search(chunk)
    if lit_match:
        text = _unescape_pdf_string(lit_match.group(1))
    else:
        hex_match = _PDF_TITLE_HEX_RE.search(chunk)
        if hex_match:
            hex_clean = re.sub(rb"\s+", b"", hex_match.group(1))
            if len(hex_clean) % 2 == 1:
                hex_clean += b"0"
            try:
                raw_bytes = bytes.fromhex(hex_clean.decode("ascii"))
                if raw_bytes.startswith(b"\xfe\xff"):
                    text = raw_bytes[2:].decode("utf-16-be", errors="ignore")
                elif raw_bytes.startswith(b"\xff\xfe"):
                    text = raw_bytes[2:].decode("utf-16-le", errors="ignore")
                else:
                    text = raw_bytes.decode("latin-1", errors="ignore")
            except ValueError:
                return None

    if not text:
        return None
    cleaned = " ".join(ch for ch in "".join(c if c.isprintable() else " " for c in text).split())
    if not cleaned or len(cleaned) > 160:
        return None
    return cleaned


def _build_ssl_context() -> ssl.SSLContext:
    """Use `certifi`'s CA bundle when installed; otherwise fall back to system default."""
    try:
        import certifi  # type: ignore[import-not-found]
    except ImportError:
        return ssl.create_default_context()
    return ssl.create_default_context(cafile=certifi.where())


def _is_ssl_cert_error(exc: BaseException) -> bool:
    return (
        isinstance(exc, ssl.SSLCertVerificationError)
        or isinstance(getattr(exc, "reason", None), ssl.SSLCertVerificationError)
        or "CERTIFICATE_VERIFY_FAILED" in str(exc)
    )


def _download_url(url: str, dest: Path, timeout_s: float = 30.0) -> None:
    """Download an HTTPS URL to `dest` via stdlib urllib (never allows non-HTTPS)."""
    if not url.startswith("https://"):
        raise ValueError(f"Refusing non-HTTPS download URL: {url!r}")
    dest.parent.mkdir(parents=True, exist_ok=True)
    req = urllib.request.Request(url, headers={"User-Agent": "EM-Design-Workflow/2.3"})
    with urllib.request.urlopen(req, timeout=timeout_s, context=_build_ssl_context()) as resp:
        with dest.open("wb") as out:
            shutil.copyfileobj(resp, out)


def _load_lock_data(project_root: Path) -> dict[str, Any]:
    lock_path = project_root / "library_lock.json"
    if not lock_path.is_file():
        return {}
    try:
        loaded = json.loads(lock_path.read_text(encoding="utf-8"))
        return loaded if isinstance(loaded, dict) else {}
    except Exception:
        return {}


def _load_lock_indexes(
    project_root: Path,
) -> tuple[dict[str, dict[str, Any]], set[str]]:
    """Return `(by_sha, locked_active_targets)` from `library_lock.json`."""
    lock_data = _load_lock_data(project_root)
    by_sha: dict[str, dict[str, Any]] = {}
    locked_targets: set[str] = set()
    for rec in lock_data.get("files", []) or []:
        if not isinstance(rec, dict):
            continue
        tpath = rec.get("target_path")
        if isinstance(tpath, str) and tpath:
            locked_targets.add(tpath)
        for key in ("sha256", "expected_sha256", "actual_sha256"):
            val = rec.get(key)
            if isinstance(val, str) and val and val not in by_sha:
                by_sha[val] = rec
    for rec in lock_data.get("link_only_pdfs", []) or []:
        if not isinstance(rec, dict):
            continue
        tpath = rec.get("target_path")
        if isinstance(tpath, str) and tpath:
            locked_targets.add(tpath)
        val = rec.get("expected_sha256") or rec.get("sha256")
        if isinstance(val, str) and val and val not in by_sha:
            by_sha[val] = rec
    return by_sha, locked_targets


def _load_upstream_links_indexes(
    upstream_root: Path,
) -> tuple[dict[str, dict[str, Any]], dict[str, dict[str, Any]]]:
    """Return `(by_sha, by_path)` from upstream `datasheets/datasheet_links.yaml`."""
    links_path = upstream_root / "datasheets" / "datasheet_links.yaml"
    by_sha: dict[str, dict[str, Any]] = {}
    by_path: dict[str, dict[str, Any]] = {}
    if not links_path.is_file():
        return by_sha, by_path
    loaded = yaml.safe_load(links_path.read_text(encoding="utf-8"))
    if not isinstance(loaded, list):
        return by_sha, by_path
    for item in loaded:
        if not isinstance(item, dict):
            continue
        sha = item.get("sha256")
        if isinstance(sha, str) and sha and sha not in by_sha:
            by_sha[sha] = item
        rel = item.get("path")
        if isinstance(rel, str) and rel:
            by_path[rel] = item
    return by_sha, by_path


def _print_pending_inbox(project_root: Path) -> None:
    inbox_dir = project_root / "docs" / "references" / "inbox"
    if not inbox_dir.is_dir():
        return
    pending = sorted(
        p.name for p in inbox_dir.iterdir() if p.is_file() and p.suffix.lower() == ".pdf"
    )
    if pending:
        print(f"Pending PDFs still waiting in docs/references/inbox/ ({len(pending)}):")
        for name in pending:
            print(f"  - {name}")


def _run_references_test(project_root: Path) -> int:
    test_file = project_root / "tests" / "test_references_links.py"
    if not test_file.is_file():
        return 0
    sys.stdout.flush()
    sys.stderr.flush()
    proc = subprocess.run(
        [sys.executable, "-m", "pytest", "tests/test_references_links.py", "-q"],
        cwd=project_root,
        check=False,
    )
    return proc.returncode


def _handle_reject(
    project_root: Path,
    reject_arg: Path,
    *,
    dry_run: bool,
) -> int:
    refs_dir = (project_root / "docs" / "references").resolve()
    rejected_dir = (refs_dir / "rejected").resolve()
    inbox_dir = (refs_dir / "inbox").resolve()

    if reject_arg.is_absolute():
        candidate = reject_arg
    else:
        cwd_candidate = (Path.cwd() / reject_arg).resolve()
        candidate = cwd_candidate if cwd_candidate.is_file() else (project_root / reject_arg).resolve()
    src_file = candidate.resolve()
    if not src_file.is_file():
        print(f"Error: File to reject not found: {reject_arg}", file=sys.stderr)
        return 1
    if src_file.suffix.lower() != ".pdf":
        print(f"Error: --reject accepts only PDF files, got: {reject_arg}", file=sys.stderr)
        return 1
    if refs_dir not in src_file.parents:
        print(
            f"Error: File to reject must live under docs/references/: {src_file}",
            file=sys.stderr,
        )
        return 1
    if rejected_dir in src_file.parents:
        print(f"Error: File is already in docs/references/rejected/: {src_file}", file=sys.stderr)
        return 1
    if inbox_dir in src_file.parents:
        print(f"Error: File is still in docs/references/inbox/: {src_file}", file=sys.stderr)
        return 1

    old_rel = src_file.relative_to(project_root.resolve()).as_posix()
    date_tag = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%d")
    rejected_rel, dest_path, same_sha = resolve_rejected_pdf_dest(
        project_root.resolve(), src_file, date_tag
    )
    actual_sha = sha256_file(src_file)

    _, locked_targets = _load_lock_indexes(project_root)
    if old_rel in locked_targets:
        print(
            f"WARNING: {old_rel} is listed in library_lock.json; "
            "also update the lock via scripts/lock_materials.py (or init_project.py --update-materials) "
            "if deselecting it.",
            file=sys.stderr,
        )

    manifest_path = project_root / "docs" / "references" / "references_links.yaml"
    header, existing_list = load_references_manifest(manifest_path)
    by_path = {
        str(e["path"]): dict(e)
        for e in existing_list
        if isinstance(e, dict) and e.get("path")
    }

    if old_rel in by_path:
        entry = by_path.pop(old_rel)
        entry["path"] = rejected_rel
        entry["sha256"] = actual_sha
        by_path[rejected_rel] = entry
    else:
        by_path[rejected_rel] = {
            "path": rejected_rel,
            "title": src_file.stem,
            "issuer": "Unknown",
            "url": None,
            "access": "unknown",
            "retrieved_on": None,
            "revision": None,
            "sha256": actual_sha,
        }

    if dry_run:
        action = "remove duplicate" if same_sha else f"move to {rejected_rel}"
        print(f"[DRY RUN] Would {action}: {old_rel}")
        print(f"[DRY RUN] Would update manifest entry -> {rejected_rel}")
        return 0

    if same_sha:
        src_file.unlink()
        print(f"Removed duplicate of rejected PDF: {old_rel} (matches {rejected_rel})")
    else:
        dest_path.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(src_file), str(dest_path))
        print(f"Rejected PDF: {old_rel} -> {rejected_rel}")

    write_references_manifest(manifest_path, by_path, header=header)
    _print_pending_inbox(project_root)
    return _run_references_test(project_root)


def _handle_fetch(
    project_root: Path,
    upstream_root: Path,
    *,
    dry_run: bool,
) -> int:
    """Download absent `access=public_direct` link-only PDFs, verify SHA-256, and file matches."""
    if not dry_run:
        ensure_reference_subdirs(project_root)

    lock_data = _load_lock_data(project_root)
    link_only = [rec for rec in (lock_data.get("link_only_pdfs") or []) if isinstance(rec, dict)]
    if not link_only:
        print("No link_only_pdfs entries found in library_lock.json.")
        return 0

    _, upstream_by_path = _load_upstream_links_indexes(upstream_root)
    manifest_path = project_root / "docs" / "references" / "references_links.yaml"
    header, existing_entries = load_references_manifest(manifest_path)
    by_path = {
        str(e["path"]): dict(e)
        for e in existing_entries
        if isinstance(e, dict) and e.get("path")
    }
    inbox_dir = project_root / "docs" / "references" / "inbox"
    today_iso = dt.date.today().isoformat()

    filed_count = 0
    failed_count = 0
    skipped_count = 0

    for rec in link_only:
        target_rel = str(rec.get("target_path", ""))
        if not target_rel or not target_rel.lower().endswith(".pdf"):
            continue
        dest_abs = project_root / target_rel
        if dest_abs.is_file():
            continue

        src_rel = str(rec.get("source_path", ""))
        up_rec = upstream_by_path.get(src_rel) or {}
        url = up_rec.get("url") if "url" in up_rec else rec.get("url")
        access = up_rec.get("access") or rec.get("access") or "unknown"
        expected_sha = up_rec.get("sha256") or rec.get("expected_sha256") or rec.get("sha256")

        if access != "public_direct":
            print(
                f"Skipped {target_rel}: access={access!r} requires manual download into "
                "docs/references/inbox/ and `python3 scripts/ingest_references.py`."
            )
            skipped_count += 1
            continue
        if not isinstance(url, str) or not url.startswith("https://"):
            print(
                f"Skipped {target_rel}: missing or non-HTTPS url ({url!r}); download manually "
                "into docs/references/inbox/ and run `python3 scripts/ingest_references.py`."
            )
            skipped_count += 1
            continue
        if not isinstance(expected_sha, str) or not expected_sha:
            print(
                f"Error: {target_rel} has no expected SHA-256 in library_lock.json or "
                "datasheet_links.yaml; refusing unverified auto-fetch.",
                file=sys.stderr,
            )
            failed_count += 1
            continue

        if dry_run:
            print(
                f"[DRY RUN] Would fetch {url} -> docs/references/inbox/{Path(target_rel).name} "
                f"(expect SHA-256 {expected_sha})"
            )
            continue

        inbox_dest = inbox_dir / Path(target_rel).name
        try:
            _download_url(url, inbox_dest)
        except (urllib.error.URLError, ssl.SSLError, OSError, ValueError) as exc:
            if inbox_dest.exists() and inbox_dest.stat().st_size == 0:
                inbox_dest.unlink(missing_ok=True)
            if _is_ssl_cert_error(exc):
                print(
                    f"Error downloading {url} for {target_rel}: SSL certificate verification failed ({exc}). "
                    'Hint: on python.org macOS builds run "Install Certificates.command" '
                    "(or install certifi), or download the PDF in a browser into "
                    "docs/references/inbox/ and run `python3 scripts/ingest_references.py` "
                    "(SHA-256 matching files it automatically).",
                    file=sys.stderr,
                )
            else:
                print(f"Error downloading {url} for {target_rel}: {exc}", file=sys.stderr)
            failed_count += 1
            continue

        try:
            verify_pdf_magic(inbox_dest)
            actual_sha = sha256_file(inbox_dest)
        except ValueError as exc:
            print(
                f"Error: Downloaded file for {target_rel} failed PDF check ({exc}); "
                f"kept at {inbox_dest.relative_to(project_root).as_posix()} for inspection.",
                file=sys.stderr,
            )
            failed_count += 1
            continue

        if actual_sha != expected_sha:
            print(
                f"Error: SHA-256 mismatch for {target_rel}: expected {expected_sha}, "
                f"got {actual_sha}. Kept in docs/references/inbox/{inbox_dest.name} "
                "without updating url_checked_on or online_matches_local.",
                file=sys.stderr,
            )
            failed_count += 1
            continue

        dest_abs.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(inbox_dest), str(dest_abs))

        prev_entry = by_path.get(target_rel) or {}
        by_path[target_rel] = {
            "path": target_rel,
            "title": str(up_rec.get("product") or prev_entry.get("title") or Path(target_rel).stem),
            "issuer": str(up_rec.get("supplier") or prev_entry.get("issuer") or "Unknown"),
            "url": url,
            "access": "public_direct",
            "retrieved_on": today_iso,
            "url_checked_on": today_iso,
            "online_matches_local": True,
            "revision": up_rec.get("note") or prev_entry.get("revision"),
            "sha256": actual_sha,
        }
        print(f"Fetched & verified PDF: {target_rel} (SHA-256 matched)")
        filed_count += 1

    if dry_run:
        return 0

    if filed_count > 0:
        write_references_manifest(manifest_path, by_path, header=header)

    if filed_count == 0 and failed_count == 0 and skipped_count == 0:
        print("All link_only_pdfs are already present locally.")
    print(f"Fetch summary: {filed_count} fetched, {failed_count} failed, {skipped_count} manual.")
    _print_pending_inbox(project_root)

    if filed_count > 0:
        test_rc = _run_references_test(project_root)
        if test_rc != 0:
            return test_rc
    return 1 if failed_count > 0 else 0


def _collect_active_pdfs(project_root: Path) -> tuple[dict[str, str], set[str]]:
    """Return `(by_lower_filename, active_shas)` for PDFs outside `rejected/` and `inbox/`."""
    refs_dir = project_root / "docs" / "references"
    by_name: dict[str, str] = {}
    if refs_dir.is_dir():
        for pdf in sorted(refs_dir.rglob("*.pdf")):
            rel = pdf.relative_to(project_root).as_posix()
            if rel.startswith("docs/references/rejected/") or rel.startswith("docs/references/inbox/"):
                continue
            by_name[pdf.name.lower()] = rel

    active_shas: set[str] = set()
    manifest_path = refs_dir / "references_links.yaml"
    if manifest_path.is_file():
        _, entries = load_references_manifest(manifest_path)
        for item in entries:
            rel = item.get("path")
            sha = item.get("sha256")
            if (
                isinstance(rel, str)
                and isinstance(sha, str)
                and not rel.startswith("docs/references/rejected/")
                and not rel.startswith("docs/references/inbox/")
                and (project_root / rel).is_file()
            ):
                active_shas.add(sha)
    return by_name, active_shas


def _build_missing_flags_list(
    kind: str | None,
    title: str,
    issuer: str,
) -> list[str]:
    missing: list[str] = []
    if not kind:
        missing.append("--kind")
    if not title:
        missing.append("--title")
    if not issuer:
        missing.append("--issuer")
    return missing


def _format_unmatched_command(
    project_root: Path,
    src_pdf: Path,
    *,
    kind: str | None,
    title: str,
    issuer: str,
    suggested_title: str | None,
) -> str:
    try:
        pdf_arg = src_pdf.relative_to(project_root).as_posix()
    except ValueError:
        pdf_arg = str(src_pdf)
    parts = ["python3", "scripts/ingest_references.py", shlex.quote(pdf_arg)]
    parts.extend(["--kind", kind or "<regulation|datasheet>"])
    parts.extend(["--issuer", shlex.quote(issuer) if issuer else '"<ISSUER>"'])
    if title:
        parts.extend(["--title", shlex.quote(title)])
    elif suggested_title:
        parts.extend(["--title", shlex.quote(suggested_title)])
    else:
        parts.extend(["--title", '"<TITLE>"'])
    cmd = " ".join(parts)
    if not title and suggested_title:
        cmd += "  # --title suggested from PDF /Title metadata"
    return cmd


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Ingest reference PDFs from docs/references/inbox/ (or explicit paths), "
            "fetch absent public_direct link-only PDFs with --fetch, or retire active PDFs "
            "with --reject, and update docs/references/references_links.yaml."
        )
    )
    parser.add_argument(
        "pdfs",
        nargs="*",
        type=Path,
        help="PDF file(s) to ingest (default: every *.pdf in docs/references/inbox/).",
    )
    parser.add_argument(
        "--fetch",
        action="store_true",
        help=(
            "Download absent access=public_direct link-only PDFs into docs/references/inbox/, "
            "verify SHA-256, and file exact matches."
        ),
    )
    parser.add_argument(
        "--reject",
        type=Path,
        default=None,
        help="Retire an active PDF under docs/references/ into docs/references/rejected/.",
    )
    parser.add_argument(
        "--upstream",
        type=Path,
        default=None,
        help="Path to upstream EM-Design-Workflow repo (default: ../EM-Design-Workflow).",
    )
    parser.add_argument(
        "--kind",
        choices=("regulation", "datasheet"),
        default=None,
        help="Document kind for PDFs not matched by SHA-256 against lock/upstream.",
    )
    parser.add_argument("--title", type=str, default=None, help="Document title or product name.")
    parser.add_argument("--issuer", type=str, default=None, help="Issuing body or supplier name.")
    parser.add_argument("--url", type=str, default=None, help="Official HTTPS source URL.")
    parser.add_argument(
        "--access",
        type=str,
        default=None,
        help=f"Access mode (one of: {', '.join(sorted(VALID_REFERENCE_ACCESS_MODES))}).",
    )
    parser.add_argument(
        "--revision",
        type=str,
        default=None,
        help="Edition, revision, or key specification suffix.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print planned actions without moving files or editing references_links.yaml.",
    )
    parser.add_argument(
        "--project-root",
        type=Path,
        default=PROJECT_ROOT,
        help="Project root containing docs/references/.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    project_root = args.project_root.resolve()
    upstream_root = (
        args.upstream.resolve()
        if args.upstream is not None
        else (project_root.parent / "EM-Design-Workflow").resolve()
    )

    if args.reject is not None and args.fetch:
        parser.error("--reject cannot be combined with --fetch.")
    if args.fetch and args.pdfs:
        parser.error("--fetch cannot be combined with positional PDF paths.")
    if args.reject is not None:
        if args.pdfs:
            parser.error("--reject cannot be combined with positional PDF paths.")
        return _handle_reject(project_root, args.reject, dry_run=args.dry_run)
    if args.fetch:
        return _handle_fetch(project_root, upstream_root, dry_run=args.dry_run)

    try:
        if not args.dry_run:
            ensure_reference_subdirs(project_root)

        if args.pdfs:
            input_pdfs = [
                (p if p.is_absolute() else (Path.cwd() / p)).resolve() for p in args.pdfs
            ]
        else:
            inbox_dir = project_root / "docs" / "references" / "inbox"
            input_pdfs = (
                sorted(
                    p.resolve()
                    for p in inbox_dir.iterdir()
                    if p.is_file() and p.suffix.lower() == ".pdf"
                )
                if inbox_dir.is_dir()
                else []
            )

        if not input_pdfs:
            print("No PDFs found in docs/references/inbox/.")
            return 0

        url = args.url.strip() if args.url else None
        if url is not None and not url.startswith("https://"):
            raise ValueError(f"--url must start with 'https://', got {url!r}.")
        access = args.access or ("public_direct" if url else "unknown")
        if access not in VALID_REFERENCE_ACCESS_MODES:
            raise ValueError(
                f"Invalid --access {access!r}. Valid modes: {', '.join(sorted(VALID_REFERENCE_ACCESS_MODES))}."
            )

        manifest_path = project_root / "docs" / "references" / "references_links.yaml"
        header, existing_entries = load_references_manifest(manifest_path)
        by_path = {
            str(e["path"]): dict(e)
            for e in existing_entries
            if isinstance(e, dict) and e.get("path")
        }
        lock_by_sha, _ = _load_lock_indexes(project_root)
        upstream_by_sha, upstream_by_path = _load_upstream_links_indexes(upstream_root)
        active_by_name, _ = _collect_active_pdfs(project_root)
        active_entry_by_sha = {
            str(e["sha256"]): str(e["path"])
            for e in by_path.values()
            if e.get("sha256")
            and not str(e.get("path", "")).startswith("docs/references/rejected/")
            and not str(e.get("path", "")).startswith("docs/references/inbox/")
            and (project_root / str(e["path"])).is_file()
        }

        matched_moves: list[tuple[Path, str, dict[str, Any]]] = []
        unmatched_pdfs: list[Path] = []
        batch_names: set[str] = set()
        batch_shas: set[str] = set()

        for src_pdf in input_pdfs:
            verify_pdf_magic(src_pdf)
            actual_sha = sha256_file(src_pdf)

            if actual_sha in active_entry_by_sha:
                raise ValueError(
                    f"Duplicate PDF SHA-256 {actual_sha}: already active at {active_entry_by_sha[actual_sha]}."
                )
            if actual_sha in batch_shas:
                raise ValueError(f"Duplicate PDF SHA-256 {actual_sha} within current batch: {src_pdf.name}.")

            lock_rec = lock_by_sha.get(actual_sha)
            upstream_rec = upstream_by_sha.get(actual_sha)
            if lock_rec is not None and upstream_rec is None:
                src_rel = lock_rec.get("source_path")
                if isinstance(src_rel, str):
                    upstream_rec = upstream_by_path.get(src_rel)

            if lock_rec is not None or upstream_rec is not None:
                if lock_rec is not None and str(lock_rec.get("target_path", "")).startswith(
                    "docs/references/regulations/"
                ):
                    dest_rel = str(lock_rec["target_path"])
                elif upstream_rec is not None and isinstance(upstream_rec.get("path"), str):
                    dest_rel = f"docs/references/datasheets/{Path(upstream_rec['path']).name}"
                else:
                    dest_rel = f"docs/references/datasheets/{Path(str(lock_rec['target_path'])).name}"

                prev_entry = by_path.get(dest_rel) or {}
                matched_issuer = (
                    (upstream_rec or {}).get("supplier")
                    or prev_entry.get("issuer")
                    or prev_entry.get("supplier")
                    or "Unknown"
                )
                matched_title = (
                    (upstream_rec or {}).get("product")
                    or prev_entry.get("title")
                    or Path(dest_rel).stem
                )
                matched_url = (
                    (upstream_rec or {}).get("url")
                    if upstream_rec is not None and "url" in upstream_rec
                    else (lock_rec or {}).get("url", prev_entry.get("url"))
                )
                matched_access = (
                    (upstream_rec or {}).get("access")
                    or (lock_rec or {}).get("access")
                    or prev_entry.get("access")
                    or "unknown"
                )
                # H7: retrieved_on is always the local file's mtime date (url_checked_on stays upstream/--fetch only).
                matched_retrieved = prev_entry.get("retrieved_on") or _file_mtime_date_iso(src_pdf)
                if prev_entry.get("sha256") != actual_sha:
                    matched_retrieved = _file_mtime_date_iso(src_pdf)
                matched_revision = (upstream_rec or {}).get("note") or prev_entry.get("revision")

                manifest_entry = {
                    "path": dest_rel,
                    "title": str(matched_title),
                    "issuer": str(matched_issuer),
                    "url": matched_url,
                    "access": str(matched_access),
                    "retrieved_on": matched_retrieved,
                    "revision": matched_revision,
                    "sha256": actual_sha,
                }
                dest_name_lower = Path(dest_rel).name.lower()
                dest_abs = project_root / dest_rel
                if dest_name_lower in batch_names:
                    raise ValueError(
                        f"Duplicate target filename {Path(dest_rel).name!r} within current batch."
                    )
                if dest_name_lower in active_by_name and (project_root / active_by_name[dest_name_lower]).resolve() != src_pdf:
                    raise ValueError(
                        f"Duplicate active PDF filename {Path(dest_rel).name!r}: "
                        f"already exists at {active_by_name[dest_name_lower]}."
                    )
                if dest_abs.exists() and dest_abs.resolve() != src_pdf:
                    raise ValueError(f"Destination already exists: {dest_rel}.")

                batch_names.add(dest_name_lower)
                batch_shas.add(actual_sha)
                matched_moves.append((src_pdf, dest_rel, manifest_entry))
            else:
                batch_shas.add(actual_sha)
                unmatched_pdfs.append(src_pdf)

        title = (args.title or "").strip()
        issuer = (args.issuer or "").strip()
        missing_flags = _build_missing_flags_list(args.kind, title, issuer)
        planned_moves = list(matched_moves)
        remaining_unmatched: list[Path] = []

        if len(unmatched_pdfs) == 1 and not missing_flags:
            src_pdf = unmatched_pdfs[0]
            actual_sha = sha256_file(src_pdf)
            revision = args.revision.strip() if args.revision else None
            filename = (
                build_pdf_filename(issuer, title, revision)
                if revision
                else build_pdf_filename(issuer, title)
            )
            subdir = "regulations" if args.kind == "regulation" else "datasheets"
            dest_rel = f"docs/references/{subdir}/{filename}"
            dest_name_lower = Path(dest_rel).name.lower()
            dest_abs = project_root / dest_rel
            if dest_name_lower in batch_names:
                raise ValueError(
                    f"Duplicate target filename {Path(dest_rel).name!r} within current batch."
                )
            if dest_name_lower in active_by_name and (project_root / active_by_name[dest_name_lower]).resolve() != src_pdf:
                raise ValueError(
                    f"Duplicate active PDF filename {Path(dest_rel).name!r}: "
                    f"already exists at {active_by_name[dest_name_lower]}."
                )
            if dest_abs.exists() and dest_abs.resolve() != src_pdf:
                raise ValueError(f"Destination already exists: {dest_rel}.")

            planned_moves.append(
                (
                    src_pdf,
                    dest_rel,
                    {
                        "path": dest_rel,
                        "title": title,
                        "issuer": issuer,
                        "url": url,
                        "access": access,
                        "retrieved_on": _file_mtime_date_iso(src_pdf),
                        "revision": revision,
                        "sha256": actual_sha,
                    },
                )
            )
        else:
            remaining_unmatched = list(unmatched_pdfs)

        if args.dry_run:
            if planned_moves:
                print("[DRY RUN] Would ingest:")
                for src_pdf, dest_rel, entry in planned_moves:
                    print(f"  Move    : {src_pdf} -> {dest_rel}")
                    print(f"  Manifest: {entry}")
            if remaining_unmatched:
                print(
                    f"Unmatched PDF(s) requiring manual metadata ({len(remaining_unmatched)}):",
                    file=sys.stderr,
                )
                for src_pdf in remaining_unmatched:
                    suggested = _extract_pdf_title(src_pdf)
                    if len(unmatched_pdfs) > 1:
                        print(f"  - {src_pdf.name}: pass one unmatched PDF per invocation with --kind, --title, --issuer:", file=sys.stderr)
                    else:
                        print(f"  - {src_pdf.name}: missing {', '.join(missing_flags)}:", file=sys.stderr)
                    cmd = _format_unmatched_command(
                        project_root,
                        src_pdf,
                        kind=args.kind if len(unmatched_pdfs) == 1 else None,
                        title=title if len(unmatched_pdfs) == 1 else "",
                        issuer=issuer if len(unmatched_pdfs) == 1 else "",
                        suggested_title=suggested,
                    )
                    print(f"      {cmd}", file=sys.stderr)
            return 1 if remaining_unmatched else 0

        if planned_moves:
            for src_pdf, dest_rel, entry in planned_moves:
                dest_abs = project_root / dest_rel
                dest_abs.parent.mkdir(parents=True, exist_ok=True)
                if src_pdf != dest_abs.resolve():
                    shutil.move(str(src_pdf), str(dest_abs))
                by_path[dest_rel] = entry
                print(f"Ingested PDF: {dest_rel}")
            write_references_manifest(manifest_path, by_path, header=header)

        if remaining_unmatched:
            if len(unmatched_pdfs) == 1 and missing_flags:
                src_pdf = remaining_unmatched[0]
                suggested = _extract_pdf_title(src_pdf)
                print(
                    f"Error: SHA-256 of {src_pdf.name} did not match library_lock.json or upstream "
                    f"datasheet_links.yaml; missing required flag(s): {', '.join(missing_flags)}.",
                    file=sys.stderr,
                )
                print(
                    "  "
                    + _format_unmatched_command(
                        project_root,
                        src_pdf,
                        kind=args.kind,
                        title=title,
                        issuer=issuer,
                        suggested_title=suggested,
                    ),
                    file=sys.stderr,
                )
            else:
                print(
                    f"Unmatched PDF(s) left in docs/references/inbox/ ({len(remaining_unmatched)}). "
                    "Multiple unmatched PDFs require one invocation per file with --kind, --title, and --issuer:",
                    file=sys.stderr,
                )
                for src_pdf in remaining_unmatched:
                    suggested = _extract_pdf_title(src_pdf)
                    print(f"  - {src_pdf.name}:", file=sys.stderr)
                    print(
                        "      "
                        + _format_unmatched_command(
                            project_root,
                            src_pdf,
                            kind=None,
                            title="",
                            issuer="",
                            suggested_title=suggested,
                        ),
                        file=sys.stderr,
                    )
            _print_pending_inbox(project_root)
            if planned_moves:
                _run_references_test(project_root)
            return 1
    except (FileNotFoundError, ValueError, yaml.YAMLError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    _print_pending_inbox(project_root)
    return _run_references_test(project_root)


if __name__ == "__main__":
    raise SystemExit(main())
