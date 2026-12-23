"""Shared reference PDF, filename, and provenance-manifest helpers.

Used by both downstream `scripts/ingest_references.py` and upstream
`scripts/init_project.py` so manifest formatting, rejected-file versioning,
and inbox/subdirectory management stay identical.
"""

from __future__ import annotations

import datetime as dt
import hashlib
import re
from pathlib import Path
from typing import Any

import yaml

REFERENCE_SUBDIRS = (
    "docs/references/regulations",
    "docs/references/datasheets",
    "docs/references/assumptions",
    "docs/references/rejected",
    "docs/references/inbox",
)

VALID_REFERENCE_ACCESS_MODES = frozenset(
    {
        "public_direct",
        "public_page",
        "registration",
        "on_request",
        "licensed",
        "proprietary",
        "unknown",
    }
)

DEFAULT_REFERENCES_MANIFEST_HEADER = (
    "# Downstream reference PDF provenance manifest for this project.\n"
    "#\n"
    "# Third-party PDFs under docs/references/ stay local on disk (gitignored via\n"
    "# `docs/references/**/*.pdf`), while folders (.gitkeep), assumption specs, and\n"
    "# this YAML manifest are Git-tracked. Update this file whenever a PDF is added,\n"
    "# replaced, or moved (including to docs/references/rejected/).\n"
    "#\n"
    "# Entry template:\n"
    "# - path: docs/references/regulations/<Issuer>_<Standard-ID>_<Edition>.pdf\n"
    "#   title: <Document title or product name>\n"
    "#   issuer: <Issuing body or supplier name>   # `supplier` is also accepted\n"
    "#   url: https://<official-domain>/...        # or null if licensed / on request\n"
    "#   access: public_direct                     # public_direct | public_page | registration | on_request | licensed | proprietary | unknown\n"
    '#   retrieved_on: "YYYY-MM-DD"                # file mtime date (or fetch date), or null if not yet downloaded\n'
    "#   revision: null                            # edition / revision / provenance note (or null)\n"
    "#   sha256: <64-char lowercase hex sha256>    # or null if not yet downloaded\n"
    "\n"
)

_UNSAFE_TOKEN_RE = re.compile(r'[/\\:*?"<>|]+')
_WHITESPACE_RE = re.compile(r"\s+")
_MULTI_DASH_RE = re.compile(r"-+")


def sha256_file(path: Path) -> str:
    """Compute lowercase hex SHA-256 digest of a file using 64 KiB chunks."""
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def verify_pdf_magic(path: Path) -> None:
    """Verify `path` exists and begins with the `%PDF-` magic bytes."""
    if not path.is_file():
        raise FileNotFoundError(f"PDF file not found: {path}")
    with path.open("rb") as f:
        magic = f.read(5)
    if magic != b"%PDF-":
        raise ValueError(
            f"File is not a valid PDF binary (magic={magic!r}, expected b'%PDF-'): {path}"
        )


def sanitize_filename_token(text: str) -> str:
    """Convert free-form metadata into a safe, space-free filename segment."""
    cleaned = text.strip()
    cleaned = _UNSAFE_TOKEN_RE.sub("-", cleaned)
    cleaned = _WHITESPACE_RE.sub("-", cleaned)
    cleaned = _MULTI_DASH_RE.sub("-", cleaned)
    cleaned = cleaned.strip(".-_")
    return cleaned


def build_pdf_filename(*parts: str) -> str:
    """Build a canonical `<Part1>_<Part2>_...pdf` filename with zero spaces."""
    tokens = [tok for p in parts if p and (tok := sanitize_filename_token(p))]
    if not tokens:
        raise ValueError("Cannot build PDF filename from empty metadata parts.")
    stem = "_".join(tokens)
    if stem.lower().endswith(".pdf"):
        stem = stem[:-4].rstrip(".-_")
    if not stem:
        raise ValueError("Cannot build PDF filename from empty metadata parts.")
    return f"{stem}.pdf"


def resolve_rejected_pdf_dest(
    resolved_target: Path, src_file: Path, date_tag: str
) -> tuple[str, Path, bool]:
    """Return `(rel_path, abs_path, is_identical_existing)` inside `docs/references/rejected/`."""
    base_rel = f"docs/references/rejected/{src_file.name}"
    base_dest = (resolved_target / base_rel).resolve()
    if not base_dest.exists():
        return base_rel, base_dest, False
    src_sha = sha256_file(src_file)
    if sha256_file(base_dest) == src_sha:
        return base_rel, base_dest, True
    idx = 0
    while True:
        suffix = f"_superseded_{date_tag}" if idx == 0 else f"_superseded_{date_tag}_{idx}"
        cand_name = f"{src_file.stem}{suffix}{src_file.suffix}"
        cand_rel = f"docs/references/rejected/{cand_name}"
        cand_dest = (resolved_target / cand_rel).resolve()
        if not cand_dest.exists():
            return cand_rel, cand_dest, False
        if sha256_file(cand_dest) == src_sha:
            return cand_rel, cand_dest, True
        idx += 1


def extract_yaml_header(text: str) -> str:
    """Extract leading `#` comment and blank lines before the first YAML node."""
    header_lines: list[str] = []
    for line in text.splitlines():
        if line.startswith("#") or line == "":
            header_lines.append(line)
        else:
            break
    if not header_lines:
        return ""
    return "\n".join(header_lines).rstrip() + "\n\n"


def load_references_manifest(
    manifest_path: Path, fallback_template: Path | None = None
) -> tuple[str, list[dict[str, Any]]]:
    """Load `(header, entries)` from `references_links.yaml`, preserving comment headers."""
    header = ""
    entries: list[dict[str, Any]] = []
    if manifest_path.is_file():
        raw_text = manifest_path.read_text(encoding="utf-8")
        header = extract_yaml_header(raw_text)
        loaded = yaml.safe_load(raw_text)
        if isinstance(loaded, list):
            entries = [dict(item) for item in loaded if isinstance(item, dict)]

    if not header and fallback_template is not None and fallback_template.is_file():
        header = extract_yaml_header(fallback_template.read_text(encoding="utf-8"))
    if not header:
        header = DEFAULT_REFERENCES_MANIFEST_HEADER
    return header, entries


def write_references_manifest(
    manifest_path: Path,
    entries_by_path: dict[str, dict[str, Any]],
    header: str | None = None,
) -> None:
    """Write `references_links.yaml` sorted by `path`, keeping the comment header."""
    manifest_path.parent.mkdir(parents=True, exist_ok=True)
    effective_header = DEFAULT_REFERENCES_MANIFEST_HEADER if header is None else header
    entries_sorted = [entries_by_path[k] for k in sorted(entries_by_path)]
    body = yaml.safe_dump(entries_sorted, sort_keys=False) if entries_sorted else "[]\n"
    manifest_path.write_text(effective_header + body, encoding="utf-8")


def ensure_reference_subdirs(project_root: Path) -> None:
    """Create all standard `docs/references/` subdirectories with `.gitkeep` markers."""
    for rel_dir in REFERENCE_SUBDIRS:
        subdir = project_root / rel_dir
        subdir.mkdir(parents=True, exist_ok=True)
        (subdir / ".gitkeep").touch(exist_ok=True)


_SHA256_RE = re.compile(r"^[0-9a-f]{64}$")


def _is_valid_iso_date(value: Any) -> bool:
    if isinstance(value, dt.date) and not isinstance(value, dt.datetime):
        return True
    if not isinstance(value, str) or not re.fullmatch(r"\d{4}-\d{2}-\d{2}", value):
        return False
    try:
        dt.date.fromisoformat(value)
        return True
    except ValueError:
        return False


def validate_references_links(project_root: Path) -> list[str]:
    """Validate `docs/references/references_links.yaml` against PDFs present on disk."""
    refs_dir = project_root / "docs" / "references"
    manifest_path = refs_dir / "references_links.yaml"
    if not manifest_path.is_file():
        return [f"Missing references manifest: {manifest_path}"]

    try:
        data = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        return [f"Invalid YAML in references_links.yaml: {exc}"]

    if not isinstance(data, list):
        return ["references_links.yaml must parse to a YAML list."]

    errors: list[str] = []
    entries_by_path: dict[str, dict[str, Any]] = {}
    for idx, entry in enumerate(data):
        if not isinstance(entry, dict):
            errors.append(f"references_links.yaml[{idx}]: entry must be a mapping.")
            continue

        rel_path = entry.get("path")
        if (
            not isinstance(rel_path, str)
            or not rel_path.startswith("docs/references/")
            or not rel_path.lower().endswith(".pdf")
        ):
            errors.append(
                f"references_links.yaml[{idx}]: 'path' must be a PDF under 'docs/references/', got {rel_path!r}."
            )
            continue

        if rel_path in entries_by_path:
            errors.append(f"[{rel_path}] Duplicate entry in references_links.yaml.")
            continue
        entries_by_path[rel_path] = entry

        for req_key in ("title", "url", "access", "retrieved_on", "revision", "sha256"):
            if req_key not in entry:
                errors.append(f"[{rel_path}] Missing required field '{req_key}'.")
        if "issuer" not in entry and "supplier" not in entry:
            errors.append(f"[{rel_path}] Missing required field 'issuer' (or 'supplier').")

        title = entry.get("title")
        if not isinstance(title, str) or not title.strip():
            errors.append(f"[{rel_path}] 'title' must be a non-empty string.")

        issuer = entry.get("issuer", entry.get("supplier"))
        if not isinstance(issuer, str) or not issuer.strip():
            errors.append(f"[{rel_path}] 'issuer' (or 'supplier') must be a non-empty string.")

        url = entry.get("url")
        if url is not None and (not isinstance(url, str) or not url.startswith("https://")):
            errors.append(f"[{rel_path}] 'url' must be null or start with 'https://', got {url!r}.")

        access = entry.get("access")
        if not isinstance(access, str) or access not in VALID_REFERENCE_ACCESS_MODES:
            errors.append(
                f"[{rel_path}] Invalid 'access'={access!r}; expected one of {sorted(VALID_REFERENCE_ACCESS_MODES)}."
            )

        retrieved_on = entry.get("retrieved_on")
        if retrieved_on is not None and not _is_valid_iso_date(retrieved_on):
            errors.append(
                f"[{rel_path}] 'retrieved_on' must be null or ISO date YYYY-MM-DD, got {retrieved_on!r}."
            )

        url_checked_on = entry.get("url_checked_on")
        if url_checked_on is not None and not _is_valid_iso_date(url_checked_on):
            errors.append(
                f"[{rel_path}] 'url_checked_on' must be null or ISO date YYYY-MM-DD, got {url_checked_on!r}."
            )

        online_matches_local = entry.get("online_matches_local")
        if online_matches_local is not None and not isinstance(online_matches_local, bool):
            errors.append(
                f"[{rel_path}] 'online_matches_local' must be null or boolean, got {online_matches_local!r}."
            )

        sha = entry.get("sha256")
        if sha is not None and (not isinstance(sha, str) or not _SHA256_RE.fullmatch(sha)):
            errors.append(
                f"[{rel_path}] 'sha256' must be null or 64 lowercase hex characters, got {sha!r}."
            )

    if refs_dir.is_dir():
        for pdf_path in sorted(refs_dir.rglob("*.pdf")):
            rel_pdf = pdf_path.relative_to(project_root).as_posix()
            if rel_pdf.startswith("docs/references/inbox/"):
                continue
            entry = entries_by_path.get(rel_pdf)
            if entry is None:
                errors.append(f"PDF on disk has no entry in references_links.yaml: {rel_pdf}")
                continue
            expected_sha = entry.get("sha256")
            if not isinstance(expected_sha, str) or not _SHA256_RE.fullmatch(expected_sha):
                errors.append(
                    f"[{rel_pdf}] Present PDF requires a valid 64-char sha256 in references_links.yaml."
                )
                continue
            actual_sha = sha256_file(pdf_path)
            if actual_sha != expected_sha:
                errors.append(
                    f"[{rel_pdf}] SHA-256 mismatch: expected {expected_sha}, got {actual_sha}."
                )

    return errors
