"""Runs a design's geometry sources in a process of their own, for `tcad.pipeline`.

`Rebuild` starts it as `python -I -m tcad.rebuild_child OUT`. It loads the geometry kernel and
then waits for the engine's go: one line on its standard input, a JSON list of [ID, PATH], one
per source. Only that line names the sources, so no design code runs before it, and none runs
if the input ends without it.

For the n-th source it writes OUT/n.brep, the finished part in binary BREP, then OUT/n.json:
either {"part", "faces", "lost"}, with one record per face in `part.faces()` order, or
{"error"}. Nothing in either file is ever executed by the reader.
"""

import contextlib
import importlib.util
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

# Enough sectors to keep the bore, keeper recess and stop slot open in a single part.
MAX_COLLISION_HULLS = 24

# All of the engine's environment that design code gets: no tokens or credentials.
_CHILD_ENV = ("PATH", "SYSTEMROOT", "WINDIR", "TEMP", "TMP", "TMPDIR", "HOME", "USERPROFILE", "LANG", "LC_ALL", "LC_CTYPE")


def validate_solid(part, *, purchased: bool = False) -> None:
    """A fabricated part is one solid. Catalog models can represent whole assemblies."""
    solids = part.solids()
    if not solids or (len(solids) != 1 and not purchased):
        raise ValueError(f"Expected one solid per manufactured piece, found {len(solids)}. "
                         "Split distinct bodies into separate subsystems.")
    if not part.is_valid or any(not math.isfinite(s.volume) or s.volume <= 0 for s in solids):
        raise ValueError("Invalid BREP or nonpositive solid volume")
    if len(part.faces()) != sum(len(s.faces()) for s in solids):
        raise ValueError("Part contains faces outside its solids")


class Rebuild:
    """The child process, started in the design folder `root`, and the folder it writes into.
    Leaving the `with` block stops it if it is still running and removes that folder."""

    def __init__(self, root: Path) -> None:
        self._scratch = tempfile.TemporaryDirectory(prefix="tcad-rebuild-", ignore_cleanup_errors=True)
        self.out = Path(self._scratch.name)
        env = {name: os.environ[name] for name in _CHILD_ENV if name in os.environ}
        try:
            self.process = subprocess.Popen(
                [sys.executable, "-I", "-m", "tcad.rebuild_child", self._scratch.name], cwd=root, env=env,
                stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, start_new_session=sys.platform != "win32",
            )
        except BaseException:
            self._scratch.cleanup()
            raise

    def go(self, jobs: list[tuple[str, Path]]) -> None:
        line = json.dumps([[identifier, str(path)] for identifier, path in jobs]).encode() + b"\n"
        # If it has ended already, its exit code says how.
        with contextlib.suppress(OSError):
            self.process.stdin.write(line)  # type: ignore[union-attr]
            self.process.stdin.close()  # type: ignore[union-attr]

    def __enter__(self) -> "Rebuild":
        return self

    def __exit__(self, *_) -> None:
        if self.process.poll() is None:
            self.process.kill()
            self.process.wait()
        with contextlib.suppress(OSError):
            self.process.stdin.close()  # type: ignore[union-attr]
        self._scratch.cleanup()


def _build(identifier: str, path: Path, out: Path) -> dict:
    from build123d import Part
    from OCP.BinTools import BinTools, BinTools_FormatVersion

    from tcad.model import Model, ModelError

    module_name = f"_tcad_source_{identifier}"
    spec = importlib.util.spec_from_file_location(module_name, path)
    if spec is None or spec.loader is None:
        raise ModelError(f"{path}: cannot be loaded as Python")
    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    try:
        spec.loader.exec_module(module)
        build = getattr(module, "build", None)
        if build is None:
            raise ModelError(f"{path}: must define build() returning a tcad.Model")
        model = build()
        collision_parts = getattr(module, "collision_parts", None)
        hulls = None
        if collision_parts is not None:
            shapes = collision_parts()
            if not isinstance(shapes, list) or not 1 <= len(shapes) <= MAX_COLLISION_HULLS:
                raise ModelError(f"collision_parts must return 1 to {MAX_COLLISION_HULLS} solids")
            hulls = []
            for shape in shapes:
                if len(shape.solids()) != 1 or shape.volume <= 0:
                    raise ModelError("each collision part must be a solid")
                vertices, _ = shape.tessellate(0.05, 0.15)
                points = sorted(set(tuple(point) for point in vertices))
                hulls.append([value for point in points for value in point])
    finally:
        sys.modules.pop(module_name, None)
    if not isinstance(model, Model) or model.part is None:
        raise ModelError(f"{path}: build() must return a tcad.Model with `part` set")
    entities, lost = model.resolve(identifier)
    if not BinTools.Write_s(model.part.wrapped, str(out), False, False, BinTools_FormatVersion.BinTools_FormatVersion_CURRENT):
        raise ModelError(f"{path}: the part could not be written as BREP")
    faces = [{"id": e.id, "tag": e.tag, "aliases": e.aliases, "file": e.file, "line": e.line} for e in entities]
    return {"part": isinstance(model.part, Part), "faces": faces, "lost": lost, "collision_hulls": hulls}


def main(arguments: list[str]) -> None:
    out = Path(arguments[0])
    # The kernel loads while the engine gets ready, before the go.
    import OCP.BinTools  # noqa: F401
    import tcad.model  # noqa: F401

    line = sys.stdin.buffer.readline()
    if not line:
        return
    jobs = json.loads(line)
    # Whatever design code prints goes to stderr, so the files above are the only thing returned.
    os.dup2(2, 1)
    sys.stdout = sys.stderr
    for index, (identifier, path) in enumerate(jobs):
        try:
            result = _build(identifier, Path(path), out / f"{index}.brep")
        except (Exception, SystemExit) as error:  # noqa: BLE001 - a geometry source can fail in any way
            result = {"error": f"{type(error).__name__}: {error}"}
        (out / f"{index}.json").write_text(json.dumps(result), encoding="utf-8")


if __name__ == "__main__":
    main(sys.argv[1:])
