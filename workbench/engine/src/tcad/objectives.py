"""Per-design objectives, independent of generated output and undo snapshots."""
import hashlib
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from pydantic import BaseModel, ConfigDict, Field

from tcad.schema import DesignTree, SchemaError


class Snapshot(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    purpose: str | None
    criteria: dict[str, object]


class ConnectorMove(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    requirement: str
    previous_mm: list[float] = Field(min_length=3, max_length=3)
    surroundings_sha256: str = Field(pattern=r"^[0-9a-f]{64}$")


class Record(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    version: int = Field(ge=1, le=1)
    design: str
    move: ConnectorMove | None = None
    original: Snapshot
    active: Snapshot
    revision: int = Field(ge=1)
    reason: str = Field(min_length=1, max_length=1000)


def _hash(data) -> str:
    return hashlib.sha256(json.dumps(data, allow_nan=False, sort_keys=True).encode()).hexdigest()


def _path(tree: DesignTree) -> Path:
    directory = tree.root / ".tcad"
    path = directory / "objectives.json"
    if directory.is_symlink() or path.is_symlink() or directory.resolve().parent != tree.root:
        raise SchemaError("The objective record must be local to this design")
    return path


def read(tree: DesignTree) -> Record | None:
    path = _path(tree)
    if not path.exists():
        return None
    try:
        data = json.loads(path.read_bytes())
        checksum = data.pop("sha256")
        record = Record.model_validate(data)
        if record.design != tree.spec.id or checksum != _hash(data):
            raise ValueError("Design ID or checksum mismatch")
        return record
    except (OSError, ValueError, TypeError, KeyError, AttributeError) as error:
        raise SchemaError(f"Cannot trust {path}. Restore the design's objective record before building.") from error


def _save(tree, before, record):
    path = _path(tree)
    payload = record.model_dump(mode="json")
    text = json.dumps({**payload, "sha256": _hash(payload)}, indent=2, allow_nan=False) + "\n"
    try:
        path.parent.mkdir(exist_ok=True)
        with NamedTemporaryFile("w", dir=path.parent, encoding="utf8", delete=False) as temp:
            temp.write(text)
        try:
            if read(tree) != before:
                raise SchemaError("Objectives changed concurrently. Review the current revision.")
            os.replace(temp.name, path)
        finally:
            Path(temp.name).unlink(missing_ok=True)
    except OSError as error:
        raise SchemaError(f"Could not save design objectives: {error}") from error


def _current(tree):
    from tcad.pipeline import criteria
    return Snapshot(purpose=tree.spec.purpose, criteria=criteria(tree))


def _proposal(tree, record, current):
    return _hash({"design": tree.spec.id, "record": record.model_dump() if record else None,
                  "proposed": current.model_dump()})


def inspect(tree: DesignTree) -> dict:
    current = _current(tree)
    record = read(tree)
    changes = {}
    if record:
        a, b = record.active.criteria, current.criteria
        for key in sorted(a.keys() | b.keys()):
            if a.get(key) != b.get(key):
                changes[key] = {"saved": a.get(key), "proposed": b.get(key)}
        if record.active.purpose != current.purpose:
            changes["purpose"] = {"saved": record.active.purpose, "proposed": current.purpose}
    return {"record": record.model_dump() if record else None, "changes": changes,
            "proposal_sha256": _proposal(tree, record, current),
            "current": current.model_dump()}


def accept(tree: DesignTree, proposal: str, reason: str):
    record = read(tree)
    current = _current(tree)
    if not reason.strip() or len(reason) > 1000:
        raise SchemaError("Provide a reason of 1 to 1000 characters")
    if proposal != _proposal(tree, record, current):
        raise SchemaError("Objective proposal changed. Review the current values before accepting.")
    if record and current == record.active and not record.move:
        raise SchemaError("No pending objective changes")
    updated = Record(version=1, design=tree.spec.id, original=record.original if record else current,
                     active=current, revision=record.revision + 1 if record else 1, reason=reason.strip())
    _save(tree, record, updated)


def move_connector(tree, identifier, target):
    from math import isfinite
    from tcad.pipeline import BUILD_DIR, stale, verification_status

    record = read(tree)
    if record is None or record.active != _current(tree):
        raise SchemaError("Start with a checked design with no pending objective changes")
    try:
        report = json.loads((tree.root / BUILD_DIR / "report.json").read_bytes())
        if stale(tree, report) or verification_status(report) != "passed":
            raise SchemaError("Rebuild and resolve outstanding checks before moving a connector")
        rows = {row["id"]: row for row in report["requirements"]}
    except (OSError, ValueError, TypeError, KeyError, AttributeError) as error:
        raise SchemaError("A current passing build is required to move a connector") from error

    active = record.active.model_copy(deep=True)
    port = active.criteria.get(f"requirement {identifier}", {}).get("connector")
    if not port:
        raise SchemaError("Choose an existing connector requirement ID")
    center = port["center_mm"]
    axis = "xyz".index(port["entry"][1])
    if not all(isfinite(x) for x in target) or target == center or target[axis] != center[axis]:
        raise SchemaError("Choose a different finite center on the same wall plane")
    digest = rows.get(identifier, {}).get("evidence", {}).get("surroundings_sha256")
    if not digest:
        raise SchemaError("This move requires a verified connector and straight-edged planar parts")
    port["center_mm"] = target
    move = ConnectorMove(requirement=identifier, previous_mm=center, surroundings_sha256=digest)
    updated = Record(version=1, design=tree.spec.id, original=record.original, active=active,
                     revision=record.revision + 1, move=move,
                     reason=f"Move connector {identifier} from {center} to {target} mm")
    _save(tree, record, updated)


def check_move(record, tree, rows):
    move = record.move
    target = record.active.criteria[f"requirement {move.requirement}"]["connector"]["center_mm"]
    if record.active != _current(tree):
        return "fail", f"Only {move.requirement} may move to {target} mm. Review the objective differences."
    row = next((r for r in rows if r["id"] == move.requirement), None)
    if not row or row["status"] != "pass":
        return "not_checked", f"Resolve access and wall checks for {move.requirement} at {target} mm."
    digest = row["evidence"].get("surroundings_sha256")
    if not digest:
        return "not_checked", "Could not compare the surrounding geometry with the saved design."
    if digest != move.surroundings_sha256:
        return "fail", f"Geometry or design settings outside the requested {move.requirement} move changed."
    return "pass", f"Verified {move.requirement} moved from {move.previous_mm} to {target} mm with matching surroundings."


def baseline(tree, previous, judged, pinned):
    from tcad.pipeline import _drift
    prior = read(tree)
    if not prior and previous.get("objective_revision"):
        raise SchemaError("Missing .tcad/objectives.json. Restore it before rebuilding.")
    purpose = tree.spec.purpose
    original = prior.original if prior else Snapshot(purpose=purpose, criteria=previous.get("criteria", judged))
    active = prior.active if prior else original
    changes, kept = _drift(active.criteria, judged)
    if prior and prior.move:
        # The requested change was pinned before editing. A candidate hash must
        # never silently adopt other edits or drop that instruction.
        return prior, changes
    if pinned:
        kept, changes = judged, []
    updated = Snapshot(purpose=active.purpose or purpose, criteria=kept)
    if prior is None or updated != active:
        reason = "Initial baseline" if prior is None else "Additional criteria or first purpose"
        if pinned and active.criteria != judged:
            reason = "Explicit requirements hash accepted"
        record = Record(version=1, design=tree.spec.id, original=original, active=updated,
                        revision=prior.revision + 1 if prior else 1, reason=reason)
        _save(tree, prior, record)
    else:
        record = prior
    return record, changes


def stamp(tree, record):
    return _hash({"record": record.model_dump(), "current_purpose": tree.spec.purpose})
