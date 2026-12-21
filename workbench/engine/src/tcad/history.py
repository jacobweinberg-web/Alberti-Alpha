"""Every build is a version of the design, so the app's Undo and Redo can step between them.

`.history/` in the design folder holds one folder per version, a copy of the design's files and
its build, and `history.json`: `{"current": n, "versions": [{"n", "at", "ok", "verdict", "digest", "files"}]}`.
The app does the stepping: it copies a version's files back over the design, deletes the files
the version does not list, and moves `current`. A build after an undo starts a new branch, so the
versions after the current one are dropped.
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import sys
from datetime import datetime, timezone
from pathlib import Path
from tempfile import TemporaryDirectory

from tcad.pipeline import BUILD_DIR
from tcad.schema import DESIGN_FILE, DesignTree

HISTORY_DIR = ".history"
INDEX_FILE = "history.json"
KEEP = 20
_SKIPPED = {HISTORY_DIR, "__pycache__", ".pytest_cache", ".git", "node_modules"}


def design_files(tree: DesignTree) -> list[str]:
    """The design's own files, relative to its root, which an undo may overwrite or delete:

    - `design.yaml`;
    - every file in each piece's folder, caches left out;
    - the loose `.py` files beside `design.yaml`, which its models can import, and any other
      loose file whose name the design's Python mentions, such as `params.json`;
    - the last build's outputs in `build/`.

    Nothing else beside `design.yaml` is the design's: not its README or agent instructions, nor
    the other files of a project the design sits at the root of.
    """
    root = tree.root
    found = {DESIGN_FILE}
    for node in tree.walk():
        if node.directory == root:
            continue
        for path in node.directory.rglob("*"):
            relative = path.relative_to(root)
            if path.is_file() and not _SKIPPED.intersection(relative.parts) and relative.parts[0] != BUILD_DIR:
                found.add(relative.as_posix())
    loose = [path for path in root.iterdir() if path.is_file() and not path.name.startswith(".") and path.name != DESIGN_FILE]
    found.update(path.name for path in loose if path.suffix == ".py")
    code = "\n".join((root / name).read_text(encoding="utf-8", errors="replace") for name in found if name.endswith(".py"))
    found.update(path.name for path in loose if re.search(rf"(?<![\w.-]){re.escape(path.name)}(?![\w-]|\.\w)", code))
    build = root / BUILD_DIR
    if build.is_dir():
        found.update(f"{BUILD_DIR}/{path.name}" for path in build.iterdir() if path.is_file() and path.name != ".gitignore")
    return sorted(found)


def _digest(root: Path, files: list[str]) -> str:
    """Of the design's own files, not its build: a rebuild of the same files is not a new version."""
    digest = hashlib.sha256()
    for name in files:
        if name.startswith(f"{BUILD_DIR}/"):
            continue
        digest.update(name.encode())
        digest.update(b"\0")
        digest.update((root / name).read_bytes())
        digest.update(b"\0")
    return digest.hexdigest()


def source_digest(tree: DesignTree) -> str:
    return _digest(tree.root, design_files(tree))


def _copy(root: Path, files: list[str], target: Path) -> None:
    for name in files:
        destination = target / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(root / name, destination)


def _read_index(history: Path) -> dict:
    """The index, or a fresh one when there is none. One that cannot be read is moved aside, not
    deleted, and the build carries on: a damaged undo list says nothing about the design."""
    path = history / INDEX_FILE
    if not path.is_file():
        return {"current": 0, "versions": []}
    try:
        index = json.loads(path.read_text(encoding="utf-8"))
        if isinstance(index["current"], int) and all(isinstance(version["n"], int) for version in index["versions"]):
            return index
    except (ValueError, KeyError, TypeError):
        pass
    kept = path.with_name(f"{INDEX_FILE}.unreadable-{datetime.now(timezone.utc):%Y%m%dT%H%M%S}")
    path.replace(kept)
    print(f"warning: {path} could not be read, so undo starts again from this build; the old file is kept as {kept.name}", file=sys.stderr)
    return {"current": 0, "versions": []}


def record(tree: DesignTree, ok: bool, verdict: str | None = None) -> int:
    """Keep the design as just built; returns its version number."""
    root = tree.root
    history = root / HISTORY_DIR
    history.mkdir(exist_ok=True)
    (history / ".gitignore").write_text("*\n", encoding="utf-8")
    index = _read_index(history)
    files = design_files(tree)
    digest = _digest(root, files)
    versions = index["versions"]
    current = next((v for v in versions if v["n"] == index["current"]), None)
    refresh = current is not None and current.get("digest") == digest
    stamp = datetime.now(timezone.utc).isoformat(timespec="seconds")

    # Published folders are immutable. A refreshed build can replace its own
    # entry without moving it in the undo list or losing later redo steps.
    if refresh and current["files"] == files:
        snapshot = history / f"{current['n']:04d}"
        if (current.get("ok") == ok and current.get("verdict") == verdict
                and all((snapshot / name).is_file() and (root / name).read_bytes() == (snapshot / name).read_bytes()
                        for name in files)):
            return current["n"]

    folders = [int(path.name) for path in history.iterdir() if path.is_dir() and path.name.isdigit()]
    number = max([version["n"] for version in versions] + folders, default=0) + 1
    entry = {"n": number, "at": stamp, "ok": ok, "verdict": verdict, "digest": digest, "files": files}
    if current is None:
        updated = [entry]
    else:
        position = versions.index(current)
        updated = versions[:position] + [entry] + versions[position + 1:] if refresh else versions[:position + 1] + [entry]
    updated = updated[-KEEP:]
    with TemporaryDirectory(dir=history, prefix=".record-") as temp:
        staged = Path(temp) / "snapshot"
        _copy(root, files, staged)
        written = Path(temp) / INDEX_FILE
        written.write_text(json.dumps({"current": number, "versions": updated}, indent=2), encoding="utf-8")
        staged.rename(history / f"{number:04d}")
        os.replace(written, history / INDEX_FILE)

    kept = {version["n"] for version in updated}
    for dropped in versions:
        if dropped["n"] not in kept:
            shutil.rmtree(history / f"{dropped['n']:04d}", ignore_errors=True)
    return number
