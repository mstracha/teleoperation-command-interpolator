"""Verify that the public TCI tracked tree is complete and disclosure-clean."""

from __future__ import annotations

import hashlib
import json
import re
import subprocess
from pathlib import Path

PRIVATE_PATTERNS = (
    re.compile(r"[A-Za-z]:[\\/]+Users[\\/]", re.IGNORECASE),
    re.compile(r"(?:^|[\\/])AppData(?:[\\/]|$)", re.IGNORECASE),
    re.compile(r"(?:^|[\\/])\.codex(?:[\\/]|$)", re.IGNORECASE),
    re.compile(r"\bsk-[A-Za-z0-9_-]{20,}\b"),
)

MARKDOWN_LINK = re.compile(r"(?<!!)\[[^\]]*\]\(([^)]+)\)")


def _git(root: Path, *arguments: str) -> str:
    completed = subprocess.run(
        ["git", *arguments],
        cwd=root,
        check=True,
        capture_output=True,
        text=True,
    )
    return completed.stdout.strip()


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _scan_text(path: Path) -> list[str]:
    data = path.read_bytes()
    if b"\x00" in data:
        return []
    try:
        text = data.decode("utf-8")
    except UnicodeDecodeError:
        return []
    return [pattern.pattern for pattern in PRIVATE_PATTERNS if pattern.search(text)]


def verify() -> dict[str, object]:
    root = Path(_git(Path.cwd(), "rev-parse", "--show-toplevel"))
    if _git(root, "status", "--porcelain"):
        raise RuntimeError("source checkout must be clean before verification")

    tracked = [line for line in _git(root, "ls-files").splitlines() if line]
    private_matches: list[dict[str, object]] = []
    for relative in tracked:
        path = root / relative
        matches = _scan_text(path)
        if matches:
            private_matches.append({"path": relative, "patterns": matches})
    if private_matches:
        raise RuntimeError(
            "private-pattern scan failed: "
            + json.dumps(private_matches, sort_keys=True, separators=(",", ":"))
        )

    links_checked = 0
    missing: list[str] = []
    for relative in tracked:
        if not relative.lower().endswith(".md"):
            continue
        document = root / relative
        text = document.read_text(encoding="utf-8")
        for raw_target in MARKDOWN_LINK.findall(text):
            target = raw_target.strip().split(" ", 1)[0].strip("<>")
            if not target or target.startswith(("#", "http://", "https://", "mailto:")):
                continue
            links_checked += 1
            relative_path = target.split("#", 1)[0]
            if relative_path and not (document.parent / relative_path).resolve().exists():
                missing.append(f"{document.relative_to(root).as_posix()} -> {target}")
    if missing:
        raise RuntimeError("tracked-tree link check failed: " + "; ".join(missing))

    inventory_digest = hashlib.sha256()
    for relative in tracked:
        inventory_digest.update(relative.encode("utf-8"))
        inventory_digest.update(b"\x00")
        inventory_digest.update(_sha256(root / relative).encode("ascii"))
        inventory_digest.update(b"\n")

    return {
        "status": "verified",
        "source_commit": _git(root, "rev-parse", "HEAD"),
        "source_tree": _git(root, "show", "-s", "--format=%T", "HEAD"),
        "file_count": len(tracked),
        "markdown_links_checked": links_checked,
        "inventory_sha256": inventory_digest.hexdigest(),
    }


if __name__ == "__main__":
    print(json.dumps(verify(), sort_keys=True))
