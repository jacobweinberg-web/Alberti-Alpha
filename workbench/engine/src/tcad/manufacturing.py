"""Export the solids from one checked build without executing design sources a second time."""

import hashlib
import json
import math
import struct
from collections import Counter, defaultdict
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from build123d import Compound, export_step, export_stl, import_step

from tcad import history
from tcad.pipeline import Built, Report, run, stale
from tcad.rebuild_child import validate_solid
from tcad.schema import DesignTree, SchemaError

_STL_DEFLECTION = 1e-3


def _verify_step(path: Path, source) -> None:
    try:
        restored = import_step(path)
        validate_solid(restored, purchased=True)
    except Exception as exc:
        raise SchemaError(f"Cannot reopen {path.name} as valid solids: {exc}") from exc

    def signature(solid):
        bounds = solid.bounding_box()
        return (solid.volume, solid.area, *solid.center(), *bounds.min, *bounds.max)

    # STEP can reorder components. Match each solid exactly once in assembly coordinates.
    remaining = [(signature(solid), solid) for solid in restored.solids()]
    for solid in source.solids():
        expected = signature(solid)
        for index, (actual, candidate) in enumerate(remaining):
            if not np.allclose(expected, actual, rtol=1e-6, atol=1e-5):
                continue
            # Equal summary properties can hide relocated features. One intersection
            # measures both missing and added material in the assembly frame.
            try:
                common = (solid & candidate).volume
            except Exception as exc:
                raise SchemaError(f"Cannot compare solid geometry in {path.name}: {exc}") from exc
            if all(math.isclose(common, v, rel_tol=1e-6, abs_tol=1e-5) for v in (expected[0], actual[0])):
                remaining.pop(index)
                break
        else:
            raise SchemaError(f"{path.name} does not match the checked geometry")
    if remaining:
        raise SchemaError(f"{path.name} contains extra solids")


def _ordered_faces(ids):
    # Keep winding, ignoring only facet order and cyclic shifts of the first vertex.
    faces = np.take_along_axis(ids, (ids.argmin(axis=1)[:, None] + np.arange(3)) % 3, axis=1)
    return faces[np.lexsort(faces.T)]


def _verify_stl(path: Path, source) -> None:
    with path.open("rb") as stream:
        stream.seek(80)
        header = stream.read(4)
        count = struct.unpack("<I", header)[0] if len(header) == 4 else 0
        if not count or path.stat().st_size != 84 + count * 50:
            raise SchemaError(f"{path.name} is empty or truncated")
        records = np.fromfile(stream, dtype=[("vectors", "<f4", (4, 3)), ("attribute", "<u2")], count=count)
    triangles = records["vectors"][:, 1:].astype(float)
    if not np.isfinite(records["vectors"]).all():
        raise SchemaError(f"Nonfinite STL geometry in {path.name}")
    # STL stores independent float32 coordinates. Weld sub-micron roundoff at curved seams.
    points, ids = np.unique(triangles.reshape(-1, 3).round(6), axis=0, return_inverse=True)
    ids = ids.reshape(-1, 3)
    # OCCT emits collapsed triangles at singularities such as the poles of a fillet.
    # Remove only zero-length edges before publishing, then verify the remaining mesh.
    keep = np.all(ids != np.roll(ids, -1, axis=1), axis=1)
    if not keep.any():
        raise SchemaError(f"{path.name} contains no nondegenerate triangles")
    if not keep.all():
        with path.open("r+b") as stream:
            stream.seek(80)
            stream.write(struct.pack("<I", int(keep.sum())))
            records[keep].tofile(stream)
            stream.truncate()
        triangles, ids = triangles[keep], ids[keep]
    edges = np.stack([ids, np.roll(ids, -1, axis=1)], axis=-1).reshape(-1, 2)
    oriented, occurrences = np.unique(edges, axis=0, return_counts=True)
    if (np.any(occurrences != 1)
            or not np.array_equal(oriented, np.unique(edges[:, ::-1], axis=0))):
        raise SchemaError(f"{path.name} has open, degenerate or inconsistently oriented edges")
    a, b, c = (triangles - triangles[0, 0]).transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    volume = np.sum(a * normals) / 6
    bounds = source.bounding_box()
    if (np.any(np.all(normals == 0, axis=1)) or not math.isclose(volume, source.volume, rel_tol=0.01)
            or not np.allclose(triangles.min(axis=(0, 1)), tuple(bounds.min), atol=0.05, rtol=1e-6)
            or not np.allclose(triangles.max(axis=(0, 1)), tuple(bounds.max), atol=0.05, rtol=1e-6)):
        raise SchemaError(f"{path.name} has degenerate triangles or mismatched volume or bounds")

    # This is our own export. Compare the actual triangulation in STL precision
    # against the checked solid, applying the same seam weld and pole cleanup.
    vertices, faces = source.tessellate(_STL_DEFLECTION)
    xyz = np.asarray([tuple(v) for v in vertices], dtype=np.float32).astype(float).round(6)
    expected, mapping = np.unique(xyz, axis=0, return_inverse=True)
    reference = mapping.reshape(-1)[np.asarray(faces)]
    reference = reference[np.all(reference != np.roll(reference, -1, axis=1), axis=1)]
    if not np.array_equal(points, expected) or not np.array_equal(_ordered_faces(ids), _ordered_faces(reference)):
        raise SchemaError(f"{path.name} has mismatched surface geometry")


def _documents(tree: DesignTree, built: dict[str, Built], report: Report) -> dict[str, str]:
    pieces = []
    fasteners = defaultdict(Counter)
    data = report.to_json()
    notes = [
        tree.spec.name, f"Checks {data['verdict']}. Review the limits below before fabrication.",
        "A passing check does not establish safety or fitness for use.",
        "All dimensions use millimeters. Import STL files as mm.",
        "Use assembly.step for placement. Individual files use each piece's local coordinates.",
        "Purchased parts are reference geometry. Buy them from the parts list.",
        "", "Parts (one each)",
    ]
    for item in built.values():
        if item.part is None:
            continue
        spec = item.node.spec
        making = report.pieces[item.id]
        stem = f"part_{item.id}"
        for fastener in item.hardware:
            fasteners[fastener.connection][fastener.kind, fastener.size] += 1
        pieces.append({"id": item.id, "name": spec.name, "count": 1, "material": spec.material.name,
                       "made": making["made"], "catalog": spec.bought.catalog if spec.bought else None,
                       "step": f"parts/{stem}.step", "stl": f"parts/{stem}.stl"})
        notes.append(f"- {item.id} ({spec.name}), {spec.material.name}. {making['how'] or 'Confirm fabrication method.'}")
        if spec.bought:
            notes.append(f"  Buy {spec.bought.catalog}. {spec.bought.datasheet}")
        if making["risk_why"]:
            notes.append(f"  Risk if it breaks or comes loose — {making['risk_why']}")
    if not pieces:
        raise SchemaError("No solid parts to export")

    notes.extend(["", "Connection guide", "Check access and assembly order before fastening."])
    for connection in tree.spec.connections:
        kind = "hinge" if connection.hinge else "slide" if connection.slide else "connection"
        a, b = connection.ends
        notes.append(f"- {connection.id} ({kind}). Align {a} with {b}.")
        if connection.put:
            notes.append(f"  Offset (mm) {connection.offset_mm}, turn {connection.turn_deg:g} degrees.")
        if connection.fasten:
            head = connection.a if connection.fasten.head_on == "a" else connection.b
            fastener = "bolt" if connection.fasten.head == "hex" else "screw"
            notes.append(f"  Fit {fastener} heads on {head}.")
        for (kind, size), count in sorted(fasteners[connection.id].items()):
            notes.append(f"  {count} x {size} {kind}")
    notes.extend(["", "Unresolved checks and limits"])
    for row in report.requirements + report.budgets:
        if row["status"] != "pass":
            label = row["statement"] if "statement" in row else f"{row['subject']} {row['metric']}"
            notes.append(f"- {label} — {row['detail']}")
    notes.extend(f"- {check.subject} — {check.detail}" for check in report.checks if check.status != "pass")
    notes.extend(f"- {line}" for line in report.open + report.not_checked)
    bom = {"design": tree.spec.id, "units": "mm", "parts": pieces, "hardware": report.hardware}
    return {
        "ASSEMBLY.txt": "\n".join(notes) + "\n",
        "bom.json": json.dumps(bom, indent=2, allow_nan=False) + "\n",
        "report.json": json.dumps(data, indent=2, allow_nan=False) + "\n",
    }


def _assembly(tree: DesignTree, built: dict[str, Built]) -> Compound:
    children = []
    for item in built.values():
        placed = item.placed()
        if placed is None:
            continue
        placed.label = item.id
        children.append(placed)
        for fastener in item.hardware:
            hardware = item.world * fastener.shape.moved(fastener.pose)
            hardware.label = f"{fastener.connection} {fastener.kind} {fastener.size}"
            children.append(hardware)
    return Compound(children=children, label=tree.spec.id)


def _write(folder: Path, tree: DesignTree, built: dict[str, Built], report: Report) -> None:
    parts = folder / "parts"
    parts.mkdir()
    for name, text in _documents(tree, built, report).items():
        (folder / name).write_bytes(text.encode("utf-8"))
    for item in built.values():
        if item.part is None:
            continue
        stem = f"part_{item.id}"
        if not export_step(item.part, parts / f"{stem}.step") or not export_stl(
            item.part, parts / f"{stem}.stl", tolerance=_STL_DEFLECTION
        ):
            raise SchemaError(f"Could not export {item.id}")
    if not export_step(_assembly(tree, built), folder / "assembly.step"):
        raise SchemaError("Could not export assembly")


def _verify_package(folder: Path, tree: DesignTree, built: dict[str, Built], report: Report) -> None:
    # Derive the inventory from the checked design, never from paths in the written BOM.
    documents = _documents(tree, built, report)
    solids = {f"parts/part_{item.id}": item.part for item in built.values() if item.part is not None}
    if {f"parts/part_{key}" for key, piece in report.pieces.items() if "made" in piece} != solids.keys():
        raise SchemaError("Exported parts do not match the checked parts list")
    hardware = Counter((f.kind, f.size) for item in built.values() for f in item.hardware)
    recorded = {(row["kind"], row["size"]): row["count"] for row in report.hardware}
    if len(recorded) != len(report.hardware) or dict(hardware) != recorded:
        raise SchemaError("Hardware counts do not match the assembly")
    names = {"assembly.step", *documents, *(stem + ext for stem in solids for ext in (".stl", ".step"))}
    parts = folder / "parts"
    if (folder.is_symlink() or parts.is_symlink() or not parts.is_dir()
            or {p.relative_to(folder).as_posix() for p in [*folder.iterdir(), *parts.iterdir()]} != names | {"parts"}
            or any((folder / name).is_symlink() or not (folder / name).is_file() for name in names)):
        raise SchemaError("Export has missing, unexpected or linked files")
    for name, text in documents.items():
        if (folder / name).read_bytes() != text.encode("utf-8"):
            raise SchemaError(f"{name} does not match the checked design")
    bounds_mm = {}
    for stem, solid in solids.items():
        _verify_step(folder / f"{stem}.step", solid)
        _verify_stl(folder / f"{stem}.stl", solid)
        box = solid.bounding_box()
        bounds_mm[f"{stem}.stl"] = [*box.min, *box.max]
    _verify_step(folder / "assembly.step", _assembly(tree, built))
    # Hash after STL pole cleanup, so consumers can check the exact published bytes.
    hashes = {}
    for name in sorted(names):
        with (folder / name).open("rb") as stream:
            hashes[name] = hashlib.file_digest(stream, "sha256").hexdigest()
    with (folder / "manifest.json").open("x", encoding="utf-8") as stream:
        json.dump({"schema": "tcad.export/1", "sha256": hashes, "bounds_mm": bounds_mm},
                  stream, indent=2, allow_nan=False)


def export_package(root: Path, out: Path, *, require_pass: bool = False, require_visual: bool = False) -> str:
    if out.exists() or out.is_symlink():
        raise SchemaError(f"Choose a new output directory. {out} already exists.")
    built: dict[str, Built] = {}
    report, tree = run(root, on_built=built.update)
    if (require_pass or require_visual) and report.to_json()["verdict"] != "passed":
        raise SchemaError("Checks must pass before strict export.")
    if require_visual:
        from tcad.visual_review import packet_for, summary
        try:
            status = summary(*packet_for(tree, report.to_json()))["status"]
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise SchemaError("Build and review the current model before visual export.") from exc
        if status != "clear":
            raise SchemaError(f"Visual review is {status}. Resolve findings before visual export.")
    return publish_checked(out, report, tree, built)


def publish_checked(out: Path, report: Report, tree: DesignTree, built: dict[str, Built]) -> str:
    verdict = report.to_json()["verdict"]
    if stale(tree, report.to_json()):
        raise SchemaError("Design changed during build. Rebuild before exporting.")
    history.record(tree, report.ok, verdict)
    if verdict == "failed":
        raise SchemaError("Checks failed. See build/report.json and correct the design before exporting.")
    if not built:
        raise SchemaError("The build did not return any checked geometry.")
    if any(out.resolve().is_relative_to(node.directory.resolve()) for node in tree.walk() if node.directory != tree.root):
        raise SchemaError("Choose a directory outside the design's piece folders.")
    out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=out.parent, prefix=".tcad-export-") as staging:
        folder = Path(staging) / "package"
        folder.mkdir()
        _write(folder, tree, built, report)
        _verify_package(folder, tree, built, report)
        if stale(tree, report.to_json()):
            raise SchemaError("Design changed during export. Rebuild before exporting.")
        if out.exists() or out.is_symlink():
            raise SchemaError(f"Output directory already exists: {out}")
        folder.rename(out)
    return verdict
