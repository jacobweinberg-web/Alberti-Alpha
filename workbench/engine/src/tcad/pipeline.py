"""The check pipeline: rebuild, placement, contract check, budget roll-up, propagation, requirements.

Every result is `pass`, `fail` or `not_checked`. A check that has no way to run says so
instead of passing.
"""

from __future__ import annotations

import hashlib
import io
import json
import math
import re
import subprocess
from collections.abc import Callable
from dataclasses import asdict, dataclass, field
from functools import cached_property, reduce
from itertools import combinations
from pathlib import Path

from build123d import Align, Compound, Cylinder, Face, GeomType, Location, Part
from OCP.BinTools import BinTools
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.TopoDS import TopoDS_Shape
from pydantic import Field, FiniteFloat, TypeAdapter

from tcad import checklist, hardware, objectives
from tcad.gear_specs import CompoundSpec
from tcad.glb import FaceMesh, HardwareNode, Mesh, PartMesh, write_glb
from tcad.inertia import inertia_g_mm2
from tcad.lift import _stop, check_lift
from tcad.model import TAG_NAME, Entity, Surface, is_cylinder, surface_of, xyz
from tcad.provenance import physics_identity
from tcad.rebuild_child import MAX_COLLISION_HULLS, Rebuild
from tcad.schema import (
    MOTION_METRICS,
    Bearing,
    Budgets,
    Connection,
    Design,
    DesignTree,
    Drive,
    Hinge,
    Load,
    MechanicalMount,
    Placement,
    SchemaError,
    Strict,
    SubsystemNode,
    Working,
    load_design,
    piece_of,
)

BUILD_DIR = "build"
# Wall-clock limit on one build's design code, and the most its results may weigh.
SOURCE_TIMEOUT_S = 300
_MAX_RETURNED_BYTES = 64 * 2**20
_FIT_TOLERANCE_MM = 0.01
_INTERFERENCE_TOLERANCE_MM3 = 1e-3
# Gravity, in m/s2, pulls along minus Z of the design's frame.
_G = 9.81
# One kilogram-force centimetre, by its definition from standard gravity.
N_MM_PER_KG_CM = 98.0665
_PALETTE = [(0.55, 0.62, 0.70), (0.85, 0.55, 0.30), (0.45, 0.68, 0.50), (0.70, 0.52, 0.75), (0.80, 0.72, 0.40)]

Vec = tuple[float, float, float]


@dataclass
class Check:
    id: str
    kind: str
    subject: str
    status: str
    detail: str


@dataclass
class Fastener:
    """A screw, bolt, nut or washer, hung under one of the two pieces it joins."""

    kind: str
    size: str
    connection: str
    # In its own frame, and that frame's pose in the piece's.
    shape: Part
    pose: Location
    mass: float
    hole: int | None = None

    @property
    def centre(self) -> Vec:
        return _apply(self.pose, xyz(self.shape.center()))


@dataclass
class Built:
    """A subsystem's rebuilt geometry, in its own frame, and its pose in its parent and the design."""

    node: SubsystemNode
    # Pose in its parent; None until `_place` has placed it.
    local: Location | None = None
    world: Location = field(default_factory=Location)
    part: Part | None = None
    entities: list[Entity] = field(default_factory=list)
    hardware: list[Fastener] = field(default_factory=list)
    collision_hulls: list[list[float]] | None = None

    @property
    def id(self) -> str:
        return self.node.spec.id

    def tagged(self, tag: str) -> list[Entity]:
        return [entity for entity in self.entities if entity.tag == tag or tag in entity.aliases]

    def assembled(self) -> Part | Compound:
        assert self.part is not None
        if not self.hardware:
            return self.part
        return Compound([self.part, *(fastener.pose * fastener.shape for fastener in self.hardware)])

    def placed(self) -> Part | None:
        return None if self.part is None else self.world * self.part


@dataclass
class Report:
    design: str
    checks: list[Check] = field(default_factory=list)
    budgets: list[dict] = field(default_factory=list)
    requirements: list[dict] = field(default_factory=list)
    structural_cases: dict[str, dict] = field(default_factory=dict)
    # Each subsystem's pose in its parent, and where it came from: "placement", "origin" or
    # "connection:<id>" when a connection snapped it into place.
    placements: dict[str, dict] = field(default_factory=dict)
    # Each hinge and slide, as model.glb's `asset.extras.joints` carries it for a viewer.
    joints: list[dict] = field(default_factory=list)
    # Each piece: how it is made and printed, the harm if it breaks, and which model designs it.
    pieces: dict[str, dict] = field(default_factory=dict)
    # In plain sentences: what the checks showed works, and what is still not known about how it
    # works (a motor's torque under its real load), for wherever the person sees the verdict.
    summary: list[str] = field(default_factory=list)
    open: list[str] = field(default_factory=list)
    # What no check here looks at for this design, such as strength. On every report, a passing
    # one too, and it never changes the verdict.
    not_checked: list[str] = field(default_factory=list)
    # The fasteners, counted by kind and size: {"kind", "size", "count", "connections"}.
    hardware: list[dict] = field(default_factory=list)
    changed: list[str] = field(default_factory=list)
    stale: list[str] = field(default_factory=list)
    ids_added: list[str] = field(default_factory=list)
    ids_removed: list[str] = field(default_factory=list)
    source_sha256: str | None = None
    model_sha256: str | None = None
    objectives_sha256: str | None = None
    objective_stamp: str | None = None
    requirements_sha256: str | None = None
    physics_sha256: str | None = None
    physics_manifest: dict[str, str] = field(default_factory=dict)
    mass_g: float | None = None
    coverage: dict = field(default_factory=dict)
    calibration: dict = field(default_factory=dict)
    gears: dict = field(default_factory=dict)
    transmission: dict = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        failed = [check for check in self.checks if check.status == "fail"]
        failed += [row for row in self.budgets + self.requirements if row["status"] == "fail"]
        return not failed

    def to_json(self) -> dict:
        data = asdict(self)
        return {"ok": self.ok, "verdict": verification_status(data), **data}


def verification_status(data: dict) -> str:
    """Also evaluate saved reports written before verdicts were recorded."""
    rows = data.get("checks", []) + data.get("budgets", []) + data.get("requirements", [])
    if data.get("ok") is False or data.get("verdict") == "failed" or any(row["status"] == "fail" for row in rows):
        return "failed"
    if not rows or data.get("open") or data.get("verdict") == "incomplete" or any(row["status"] != "pass" for row in rows):
        return "incomplete"
    return "passed"


def _add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _scale(a: Vec, factor: float) -> Vec:
    return (a[0] * factor, a[1] * factor, a[2] * factor)


def _mean(points: list[Vec]) -> Vec:
    return _scale((sum(p[0] for p in points), sum(p[1] for p in points), sum(p[2] for p in points)), 1 / len(points))


def _dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _norm(a: Vec) -> float:
    return _dot(a, a) ** 0.5


def _cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _rows(location: Location) -> list[list[float]]:
    transform = location.wrapped.Transformation()
    return [[transform.Value(row, column) for column in range(1, 5)] for row in range(1, 4)]


def _apply(location: Location | list[list[float]], point: Vec, *, direction: bool = False) -> Vec:
    rows = _rows(location) if isinstance(location, Location) else location
    w = 0.0 if direction else 1.0
    return tuple(row[0] * point[0] + row[1] * point[1] + row[2] * point[2] + row[3] * w for row in rows)  # type: ignore[return-value]


def _matrix(location: Location) -> list[float]:
    transform = location.wrapped.Transformation()
    rows = [[transform.Value(row, column) for column in range(1, 5)] for row in range(1, 4)] + [[0.0, 0.0, 0.0, 1.0]]
    return [rows[row][column] for column in range(4) for row in range(4)]


def _trace(location: Location) -> float:
    """The rotation's trace: 1 + 2 cos(angle turned), so the larger, the less it turns."""
    transform = location.wrapped.Transformation()
    return sum(transform.Value(i, i) for i in (1, 2, 3))


def _turn_onto(start: Vec, end: Vec) -> Location:
    """The smallest rotation taking unit vector `start` to unit vector `end`."""
    axis = _cross(start, end)
    if _norm(axis) < 1e-9:
        if _dot(start, end) > 0:
            return Location()
        # Opposite: any half turn about a perpendicular axis works, so pick one by a fixed rule.
        axes = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)]
        axis = _cross(start, min(axes, key=lambda candidate: abs(_dot(candidate, start))))
    return Location((0, 0, 0), axis, math.degrees(math.atan2(_norm(_cross(start, end)), _dot(start, end))))


def _as_placement(location: Location) -> Placement:
    """A solved pose as the placement that reproduces it, rounded clear of float noise."""
    return Placement(
        translate_mm=tuple(round(value, 6) + 0.0 for value in xyz(location.position)),  # type: ignore[arg-type]
        rotate_deg=tuple(round(value, 6) + 0.0 for value in xyz(location.orientation)),  # type: ignore[arg-type]
    )


@dataclass
class Contact:
    """Where a piece meets another, in some frame: the face's outward normal, a point on the face,
    and the marks that must land on the other side's (its bolt holes, or the spot it rests on)."""

    normal: Vec
    point: Vec
    marks: list[Vec]
    patches: list[Face] = field(default_factory=list)

    def moved(self, location: Location) -> Contact:
        return Contact(
            _apply(location, self.normal, direction=True),
            _apply(location, self.point),
            [_apply(location, mark) for mark in self.marks],
            [location * face for face in self.patches],
        )


def _flat_face(item: Built, mount: MechanicalMount) -> tuple[Entity, Vec] | None:
    """The mount's mating face and its centre. A tag may name several flat faces in one plane, such
    as a servo's two mounting tabs; their centre is the middle of them all."""
    faces = item.tagged(mount.face)
    if not faces or any(face.surface.kind != "plane" for face in faces):
        return None
    first = faces[0].surface
    level = _dot(first.direction, xyz(faces[0].face.center()))
    for face in faces[1:]:
        if _dot(face.surface.direction, first.direction) < 1 - 1e-6 or abs(_dot(first.direction, xyz(face.face.center())) - level) > _FIT_TOLERANCE_MM:
            return None
    return faces[0], _centroid([(face.face.area, xyz(face.face.center())) for face in faces])


def _geometry(item: Built, built: dict[str, Built]) -> list[tuple[Built, Location]]:
    """The parts that stand for a piece, each with its pose in the piece's frame: its own part, or
    when it has none (an assembly), every part inside it that is placed so far."""
    if item.part is not None:
        return [(item, Location())]
    found: list[tuple[Built, Location]] = []

    def visit(node: SubsystemNode, frame: Location) -> None:
        for child in node.children:
            inner = built[child.spec.id]
            if inner.local is None:
                continue
            pose = frame * inner.local
            if inner.part is not None:
                found.append((inner, pose))
            visit(child, pose)

    visit(item.node, Location())
    return found


def _faces_named(item: Built, name: str) -> list[Entity]:
    """The faces a connection names: a face ID, or every face carrying a tag."""
    return [entity for entity in item.entities if entity.id == f"{item.id}/face:{name}" or name in (entity.tag, *entity.aliases)]


def _centroid(faces: list[tuple[float, Vec]]) -> Vec:
    total = sum(area for area, _ in faces)
    return _scale(reduce(_add, (_scale(centre, area) for area, centre in faces)), 1 / total)


def _resting_contact(
    item: Built, built: dict[str, Built], face: str, up: bool, offset: Vec, at: Vec | None = None
) -> Contact | str:
    """The face a piece rests on (`up` false) or carries another on (`up` true), in its own frame.

    A named face is a tag or a face ID. Otherwise it is the lowest (or highest) flat face, all
    of it when it comes in pieces, or the bottom (or top) of the bounding box when no flat face
    is there. The mark defaults to the face's centre. A local mark can lie in a hole
    since the actual supporting patches are checked separately.
    """
    patches = []
    if face:
        faces = _faces_named(item, face)
        if not faces:
            return f"{item.id} has no face '{face}'"
        if not all(entity.surface.kind == "plane" and entity.surface.matches(faces[0].surface) for entity in faces):
            return f"'{face}' on {item.id} is not one flat face"
        patches = [entity.face for entity in faces]
        normal = faces[0].surface.direction
        centre = _centroid([(entity.face.area, xyz(entity.face.center())) for entity in faces])
    else:
        parts = _geometry(item, built)
        if not parts:
            return f"{item.id} has no geometry"
        normal = (0.0, 0.0, 1.0 if up else -1.0)
        boxes = [(pose * part_item.part).bounding_box() for part_item, pose in parts]  # type: ignore[operator]
        low = [min(xyz(box.min)[axis] for box in boxes) for axis in range(3)]
        high = [max(xyz(box.max)[axis] for box in boxes) for axis in range(3)]
        level = high[2] if up else low[2]
        flats: list[tuple[float, Vec]] = []
        for part_item, pose in parts:
            for entity in part_item.entities:
                if entity.surface.kind != "plane" or _dot(_apply(pose, entity.surface.direction, direction=True), normal) < 1 - 1e-6:
                    continue
                centre = _apply(pose, xyz(entity.face.center()))
                if abs(centre[2] - level) <= _FIT_TOLERANCE_MM:
                    flats.append((entity.face.area, centre))
                    patches.append(pose * entity.face)
        centre = _centroid(flats) if flats else ((low[0] + high[0]) / 2, (low[1] + high[1]) / 2, level)
    mark = centre
    if at is not None:
        gap = _dot(_sub(at, centre), normal)
        if abs(gap) > _FIT_TOLERANCE_MM:
            field = "onto_at_mm" if up else "put_at_mm"
            return f"{field} is {abs(gap):.3f} mm off the plane of {item.id}/face:{face}"
        mark = _sub(at, _scale(normal, gap))
    slide = _sub(offset, _scale(normal, _dot(offset, normal)))
    return Contact(normal, centre, [_add(mark, slide)], patches)


def _contact(connection: Connection, index: int, built: dict[str, Built]) -> tuple[Built, Contact | str]:
    """One end of a connection, in its piece's own frame, or why it cannot be found."""
    end = connection.ends[index]
    if connection.a:
        piece, _, interface = end.partition(".")
        item = built[piece]
        mount = next(mount for mount in item.node.spec.interfaces if mount.id == interface)
        flat = _flat_face(item, mount)
        if flat is None:
            return item, f"{item.id} has no geometry" if item.part is None else f"{item.id} has no flat face, or faces in one plane, tagged '{mount.face}'"
        face, centre = flat
        return item, Contact(face.surface.direction, centre, list(mount.bolt_pattern.positions_mm))
    piece, _, face_name = end.partition("/face:")
    item = built[piece]
    offset = connection.offset_mm if index == 1 else (0.0, 0.0, 0.0)
    at = connection.onto_at_mm if index == 1 else connection.put_at_mm
    return item, _resting_contact(item, built, face_name, up=index == 1, offset=offset, at=at)


def _snap(fixed: Contact, free: Contact, turn: float) -> tuple[Location, bool]:
    """The pose that puts the `free` contact onto the `fixed` one: normals opposed, faces touching,
    marks lined up, then turned `turn` degrees about the face normal. Also whether the marks
    could be lined up; when they cannot, the faces still touch with the marks' centres together.

    Where the marks allow several turns (one mark, a symmetric pattern), the one nearest the
    piece's own orientation wins, ties broken by angle, so the answer never varies.
    """
    toward = _scale(fixed.normal, -1)
    base = _turn_onto(free.normal, toward)

    def spun(angle: float) -> Location:
        return Location((0, 0, 0), toward, angle) * base

    def flat(vector: Vec) -> Vec:
        return _sub(vector, _scale(toward, _dot(vector, toward)))

    centre, free_centre = _mean(fixed.marks), _mean(free.marks)
    targets = [flat(_sub(mark, centre)) for mark in fixed.marks]
    sources = [flat(_apply(base, _sub(mark, free_centre), direction=True)) for mark in free.marks]

    # trace(spun(a)) = c + p cos(a) + q sin(a), so its peak is the turn nearest the piece's own orientation.
    at_0, at_90, at_180 = (_trace(spun(angle)) for angle in (0, 90, 180))
    p, q = (at_0 - at_180) / 2, at_90 - (at_0 + at_180) / 2
    angles = [math.degrees(math.atan2(q, p)) if abs(p) + abs(q) > 1e-9 else 0.0]
    lined_up = len(sources) == len(targets)
    reach = max(sources, key=_norm)
    if lined_up and _norm(reach) > _FIT_TOLERANCE_MM:
        # Every turn carrying the outermost mark onto some mark is a candidate; keep those that carry them all.
        fits = []
        for target in targets:
            angle = math.degrees(math.atan2(_dot(toward, _cross(reach, target)), _dot(reach, target)))
            spin = Location((0, 0, 0), toward, angle)
            turned = [_apply(spin, source, direction=True) for source in sources]
            if all(any(_norm(_sub(mark, other)) <= _FIT_TOLERANCE_MM for other in targets) for mark in turned):
                fits.append(angle)
        angles, lined_up = fits or angles, bool(fits)
    angle = min(angles, key=lambda candidate: (-round(_trace(spun(candidate)), 9), round(candidate, 6) % 360))

    # Turning by `turn` about the on face's normal is the same turn whichever side is the free one.
    rotation = spun(angle - turn)
    shift = _sub(centre, _apply(rotation, free_centre))
    # The faces touch whatever the marks say: slide along the normal until they do.
    gap = _dot(_sub(fixed.point, _add(_apply(rotation, free.point), shift)), fixed.normal)
    return Location(_add(shift, _scale(fixed.normal, gap))) * rotation, lined_up


Links = dict[str, tuple[str | None, tuple[str, str]]]


def _place(tree: DesignTree, built: dict[str, Built], report: Report) -> tuple[dict[str, str], Links]:
    """Position every subsystem in its parent, then in the design. Returns, by connection ID,
    why a connection fell short of snapping its piece into place, and for each connection that
    placed a member, the assembly and the two members it joins (the end it names first, first).

    Each assembly (the design, or a subsystem with children) arranges its own members, inner
    assemblies first, so a member moves as one rigid whole with everything inside it. A member
    with a written placement keeps it exactly. One without snaps onto an already placed member
    through the first listed connection between the two; the assembly itself never moves. When
    no connection reaches a member, the first one left stays at the origin and the rest go on
    from there.
    """
    parents = {child.spec.id: node.spec.id for node in tree.walk() for child in node.children}

    def path(piece: str) -> list[str]:
        steps = [piece]
        while steps[0] in parents:
            steps.insert(0, parents[steps[0]])
        return steps

    def inside(piece: str, member: str) -> Location:
        """The pose of `piece` in the frame of `member`, which is the piece or holds it."""
        steps = path(piece)
        return reduce(lambda frame, step: frame * built[step].local, steps[steps.index(member) + 1 :], Location())  # type: ignore[operator]

    # A connection belongs to the innermost assembly holding both ends, and joins the two members
    # of that assembly that hold them. An end on the assembly itself joins it as a fixed member.
    joins: dict[str | None, list[tuple[Connection, list[str]]]] = {}
    for connection in tree.spec.connections:
        first, second = (path(piece) for piece in connection.pieces)
        shared = 0
        while shared < min(len(first), len(second)) and first[shared] == second[shared]:
            shared += 1
        if first == second:
            continue
        members = [steps[shared] if len(steps) > shared else steps[-1] for steps in (first, second)]
        joins.setdefault(first[shared - 1] if shared else None, []).append((connection, members))

    snags: dict[str, str] = {}
    links: Links = {}

    def settle(node: SubsystemNode, placement: Placement, source: str) -> None:
        built[node.spec.id].local = Location(placement.translate_mm, placement.rotate_deg)
        report.placements[node.spec.id] = {"from": source, **placement.model_dump()}

    def arrange(assembly: str | None, members: list[SubsystemNode]) -> None:
        nodes = {node.spec.id: node for node in members}
        settled: set[str | None] = {assembly}
        pending: list[str] = []
        for node in members:
            if node.spec.placed:
                settle(node, node.spec.placement, "placement")
                settled.add(node.spec.id)
            else:
                pending.append(node.spec.id)
        while pending:
            step = next(
                (
                    (connection, ends, index)
                    for connection, ends in joins.get(assembly, [])
                    for index in (0, 1)
                    if ends[index] in settled and ends[1 - index] in pending
                ),
                None,
            )
            if step is None:
                settle(nodes[pending[0]], Placement(), "origin")
                settled.add(pending.pop(0))
                continue
            connection, ends, index = step
            fixed, free = ends[index], ends[1 - index]
            links[connection.id] = (assembly, (ends[0], ends[1]))
            pending.remove(free)
            settled.add(free)
            fixed_item, fixed_contact = _contact(connection, index, built)
            free_item, free_contact = _contact(connection, 1 - index, built)
            if isinstance(fixed_contact, str) or isinstance(free_contact, str):
                reason = fixed_contact if isinstance(fixed_contact, str) else free_contact
                snags[connection.id] = f"{free} stays at the origin because {reason}"
                settle(nodes[free], Placement(), "origin")
                continue
            frame = inside(fixed_item.id, fixed)
            if fixed != assembly:
                frame = built[fixed].local * frame
            pose, lined_up = _snap(fixed_contact.moved(frame), free_contact.moved(inside(free_item.id, free)), connection.turn_deg)
            if not lined_up:
                snags[connection.id] = f"{free} sits on the mating face, but its holes could not be lined up"
            settle(nodes[free], _as_placement(pose), f"connection:{connection.id}")

    def arrange_inside(node: SubsystemNode) -> None:
        for child in node.children:
            arrange_inside(child)
        if node.children:
            arrange(node.spec.id, node.children)

    def locate(node: SubsystemNode, parent: Location) -> None:
        item = built[node.spec.id]
        item.world = parent * item.local  # type: ignore[operator]
        for child in node.children:
            locate(child, item.world)

    for top in tree.subsystems:
        arrange_inside(top)
    arrange(None, tree.subsystems)
    for top in tree.subsystems:
        locate(top, Location())
    report.placements = {node.spec.id: report.placements[node.spec.id] for node in tree.walk()}
    return snags, links


class _Face(Strict):
    id: str
    tag: str | None
    aliases: list[str]
    file: str | None
    line: int | None


class _Piece(Strict):
    collision_hulls: list[list[FiniteFloat]] | None = Field(default=None, min_length=1, max_length=MAX_COLLISION_HULLS)
    part: bool
    faces: list[_Face]
    lost: list[str]


class _Failed(Strict):
    error: str


_RETURNED = TypeAdapter(_Piece | _Failed)
Rebuilt = tuple[Part, list[Entity], list[str], list[list[float]] | None]


def _exit_status(code: int) -> str:
    return f"signal {-code}" if code < 0 else f"exit code {code:#x}" if code > 255 else f"exit code {code}"


def _returned(tree: DesignTree, node: SubsystemNode, json_path: Path, read) -> Rebuilt | str:
    """One source's part, entities and lost tags as the child wrote them, checked as data."""
    result = _RETURNED.validate_json(read(json_path), strict=True)
    if isinstance(result, _Failed):
        return result.error[:1000]
    shape = TopoDS_Shape()
    BinTools.Read_s(shape, io.BytesIO(read(json_path.with_suffix(".brep"))))
    if shape.IsNull():
        raise ValueError("the part is empty")
    part = Compound.cast(shape)
    if result.part and isinstance(part, Compound):
        part = Part(shape)
    faces = part.faces()
    if faces and not all(math.isfinite(value) for corner in _box(shape) for value in corner):
        raise ValueError("the part has coordinates that are not finite numbers")
    if len(faces) != len(result.faces) or not all(TAG_NAME.fullmatch(tag) for tag in result.lost):
        raise ValueError("the face records do not match the part")
    entities: list[Entity] = []
    for face, record in zip(faces, result.faces, strict=True):
        prefix, _, name = record.id.partition("/face:")
        if record.tag is None:
            valid = re.fullmatch(r"~[0-9a-f]{8}", name) and not record.aliases and record.file is None and record.line is None
        else:
            valid = (all(TAG_NAME.fullmatch(tag) for tag in (record.tag, *record.aliases))
                     and re.fullmatch(rf"{record.tag}(\[[0-9]+\])?", name) and record.file and record.line is not None)
        if prefix != node.spec.id or not valid:
            raise ValueError(f"face record '{record.id[:100]}' is not a face of {node.spec.id}")
        file = None if record.file is None else Path(record.file).resolve().relative_to(tree.root).as_posix()
        entities.append(Entity(record.id, face, surface_of(face), record.tag, record.aliases, file, record.line))
    if result.collision_hulls:
        low, high = _box(shape)
        for hull in result.collision_hulls:
            if not 12 <= len(hull) <= 3072 or len(hull) % 3:
                raise ValueError("expected 4 to 1024 points per collision hull")
            if any(not low[i % 3] - 0.1 <= x <= high[i % 3] + 0.1 for i, x in enumerate(hull)):
                raise ValueError("collision hull outside CAD bounds")
    from tcad.rebuild_child import validate_solid

    validate_solid(part, purchased=node.spec.bought is not None)
    return part, entities, result.lost, result.collision_hulls


def _run_sources(tree: DesignTree, nodes: list[SubsystemNode], rebuild: Rebuild | None) -> list[Rebuilt | str]:
    """Run the design's geometry sources, in order, in one child process with a minimal
    environment and the design folder as working directory, and take back only data: each
    piece's part, entities and lost tags, or why it did not rebuild. `rebuild` is that process
    when the caller started it early; it has run nothing until it is told to go here."""
    if not nodes:
        return []
    with rebuild or Rebuild(tree.root) as child:
        process = child.process
        code: int | None = None
        try:
            child.go([(node.spec.id, node.directory / node.spec.source) for node in nodes])  # type: ignore[operator]
            code = process.wait(timeout=SOURCE_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            pass
        finally:
            if process.returncode is None:
                _stop(process)
        out = child.out
        running = next((node.spec.id for index, node in enumerate(nodes) if not (out / f"{index}.json").is_file()), None)
        if code != 0 or running is not None:
            how = (f"design code ran longer than {SOURCE_TIMEOUT_S:g} s and was stopped" if code is None
                   else f"the process running design code ended with {_exit_status(code)}" if code
                   else "the process running design code ended early")
            return [f"{how} {'after every piece was rebuilt' if running is None else f'while rebuilding {running}'}"] * len(nodes)

        room = _MAX_RETURNED_BYTES

        def read(path: Path) -> bytes:
            nonlocal room
            with path.open("rb") as file:
                data = file.read(room + 1)
            room -= len(data)
            if room < 0:
                raise ValueError(f"more than {_MAX_RETURNED_BYTES // 2**20} MiB in all")
            return data

        results: list[Rebuilt | str] = []
        for index, node in enumerate(nodes):
            try:
                results.append(_returned(tree, node, out / f"{index}.json", read))
            except Exception as error:  # noqa: BLE001 - returned data can be malformed in any way
                reason = (str(error).splitlines() or [""])[0][:200]
                results.append(f"design code returned something the engine cannot read: {type(error).__name__}: {reason}")
        return results


def _proxy_check(item: Built) -> Check:
    import numpy as np
    from scipy.spatial import ConvexHull, QhullError

    def result(status, detail):
        return Check(f"proxy:{item.id}", "collision_proxy", item.id, status, detail)

    # A proxy may be larger than the real part in a recess. Sampling only
    # screens for omitted surface points and does not establish exact contact.
    vertices, triangles = item.part.tessellate(0.05, 0.15)
    points = np.array([xyz(v) for v in vertices])
    samples = np.vstack([points, points[np.asarray(triangles)].mean(axis=1)])
    for coords in item.collision_hulls:
        try:
            planes = ConvexHull(np.asarray(coords).reshape(-1, 3)).equations
        except QhullError:
            return result("fail", "Collision proxy has no solid volume")
        remaining = []
        for start in range(0, len(samples), 512):
            batch = samples[start:start + 512]
            outside = (batch @ planes[:, :3].T + planes[:, 3] > 0.1).any(axis=1)
            remaining.append(batch[outside])
        if remaining:
            samples = np.vstack(remaining)
    if len(samples):
        return result("not_checked", f"{len(samples)} CAD surface samples outside collision proxies by over 0.1 mm")
    return result("pass", "Sampled CAD surface covered within 0.1 mm, exact contact not verified")


def _rebuild(tree: DesignTree, report: Report, rebuild: Rebuild | None) -> dict[str, Built]:
    """Run every geometry source. Poses are left to `_place`."""
    built = {node.spec.id: Built(node) for node in tree.walk()}
    for item in built.values():
        if not item.node.spec.source and not item.node.children:
            report.checks.append(Check(f"rebuild:{item.id}", "rebuild", item.id, "not_checked",
                                       "This component has no geometry source or children"))
    nodes = [node for node in tree.walk() if node.spec.source]
    for node, result in zip(nodes, _run_sources(tree, nodes, rebuild), strict=True):
        item = built[node.spec.id]
        if isinstance(result, str):
            report.checks.append(Check(f"rebuild:{item.id}", "rebuild", item.id, "fail", result))
            continue
        item.part, item.entities, lost, item.collision_hulls = result
        report.checks.append(Check(f"rebuild:{item.id}", "rebuild", item.id, "pass", f"{len(item.entities)} faces"))
        if item.collision_hulls:
            check = _proxy_check(item)
            report.checks.append(check)
            if check.status != "pass":
                report.open.append(f"{item.id}: {check.detail}")
        for tag in lost:
            report.checks.append(Check(f"tag:{item.id}:{tag}", "stable_id", item.id, "fail", f"tag '{tag}' no longer matches any face"))
    return built


def _check_mount(item: Built, mount: MechanicalMount) -> Check:
    subject = f"{item.id}.{mount.id}"
    check_id = f"contract:{subject}"

    def result(status: str, detail: str) -> Check:
        return Check(check_id, "mechanical_mount", subject, status, detail)

    if item.part is None:
        return result("not_checked", "the subsystem has no rebuilt geometry")
    flat = _flat_face(item, mount)
    if flat is None:
        found = len(item.tagged(mount.face))
        return result("fail", f"tag '{mount.face}' must name one flat face, or flat faces in one plane, found {found} that are not")
    normal = flat[0].surface.direction
    offset = flat[0].surface.anchor[0]

    pattern = mount.bolt_pattern
    holes = [entity for entity in item.tagged(pattern.holes) if is_cylinder(entity)]
    problems: list[str] = []
    if len(holes) != len(pattern.positions_mm):
        problems.append(f"contract lists {len(pattern.positions_mm)} holes, tag '{pattern.holes}' has {len(holes)}")
    available = holes.copy()
    for position in pattern.positions_mm:
        if abs(_dot(normal, position) - offset) > _FIT_TOLERANCE_MM:
            problems.append(f"position {list(position)} is not on the mating face")
            continue
        match = next(
            (
                hole
                for hole in available
                # Distance from the position to the hole's axis line.
                if _norm(_cross(_sub(position, hole.surface.anchor), hole.surface.direction)) <= _FIT_TOLERANCE_MM
            ),
            None,
        )
        if match is None:
            problems.append(f"no hole at {list(position)}")
        elif abs(abs(_dot(match.surface.direction, normal)) - 1) > 1e-6:
            problems.append(f"hole at {list(position)} is not square to the mating face")
        elif abs(2 * match.surface.radius - pattern.hole_diameter_mm) > _FIT_TOLERANCE_MM:
            problems.append(
                f"hole at {list(position)} is {2 * match.surface.radius:.3f} mm, contract says {pattern.hole_diameter_mm} mm"
            )
        else:
            available.remove(match)
            wall = match.face
            inward = _dot(xyz(wall.normal_at()), _sub(xyz(wall.position_at(0.5, 0.5)), position)) < 0
            rim = any(edge.is_closed and any(edge in plane.face.edges() for plane in item.tagged(mount.face))
                      for edge in wall.edges().filter_by(GeomType.CIRCLE))
            if not inward or not rim:
                problems.append(f"no complete hole opening on the mating face at {list(position)}")
    if problems:
        return result("fail", "; ".join(problems))
    return result("pass", f"{len(holes)} x {pattern.hole_diameter_mm} mm holes on '{mount.face}'")


def _collision_hint(common, *, at_rest: bool) -> str:
    """Bound the actual shared solids, which may occupy separate regions."""
    try:
        solids = sorted(common.solids(), key=lambda s: s.volume, reverse=True)
        boxes = [_box(s.wrapped) for s in solids[:3]]
        bounds = ", ".join(f"{_point(low)} to {_point(high)}" for low, high in boxes)
        if len(solids) > 3:
            bounds += f" and {len(solids) - 3} more regions"
        location = f" Overlap bounds in world XYZ mm {bounds}." if boxes else ""
    except (ValueError, RuntimeError, ArithmeticError):
        location = ""
    if at_rest:
        return location + " Check mating offsets at the built pose and trim intersecting material before testing travel."
    return location + " Inspect this pose and relieve the obstruction along the moving part's path."


def _overlap(a: Built, b: Built, overlaps: dict[tuple[str, str], tuple[float, str]]) -> tuple[float, str]:
    """Cache volume and location without retaining the intersection geometry."""
    key = (a.id, b.id) if a.id < b.id else (b.id, a.id)
    if key not in overlaps:
        common = a.placed() & b.placed()  # type: ignore[operator]
        volume = common.volume if common is not None else 0.0
        overlaps[key] = volume, _collision_hint(common, at_rest=True) if volume > _INTERFERENCE_TOLERANCE_MM3 else ""
    return overlaps[key]


def _shared_patch(first: list[Face], second: list[Face], normal: Vec) -> bool | None:
    """Project each pair within the placement tolerance, retaining holes and cutouts."""
    if not first or not second:
        return None
    try:
        for a in first:
            for b in second:
                gap = _dot(_sub(xyz(a.center()), xyz(b.center())), normal)
                if abs(gap) <= _FIT_TOLERANCE_MM:
                    common = a & b.moved(Location(_scale(normal, gap)))
                    if common is not None and common.area > 1e-9:
                        return True
    except (ValueError, RuntimeError):
        return None
    return False


def _check_resting(connection: Connection, built: dict[str, Built], snag: str | None, overlaps: dict) -> Check:
    put, onto = connection.ends

    def result(status: str, detail: str) -> Check:
        return Check(f"connection:{connection.id}", "connection", f"{put} onto {onto}", status, detail)

    (low, below), (high, above) = _contact(connection, 0, built), _contact(connection, 1, built)
    if isinstance(below, str) or isinstance(above, str):
        return result("fail", snag or (below if isinstance(below, str) else above))  # type: ignore[arg-type]
    below, above = below.moved(low.world), above.moved(high.world)
    problems = [snag] if snag else []
    if _dot(below.normal, above.normal) > -1 + 1e-6:
        problems.append("the faces do not face each other")
    else:
        gap = _dot(_sub(below.point, above.point), above.normal)
        miss = _sub(below.marks[0], above.marks[0])
        miss = _norm(_sub(miss, _scale(above.normal, _dot(miss, above.normal))))
        if abs(gap) > _FIT_TOLERANCE_MM:
            problems.append(f"the faces are {gap:+.3f} mm apart")
        elif miss > _FIT_TOLERANCE_MM:
            problems.append(f"{low.id} is {miss:.3f} mm from its spot on {high.id}")
    volume = sum(
        _overlap(a, b, overlaps)[0]
        for a, _ in _geometry(low, built)
        for b, _ in _geometry(high, built)
        if a is not b
    )
    if volume > _INTERFERENCE_TOLERANCE_MM3:
        problems.append(f"{low.id} and {high.id} overlap by {volume:.3f} mm3")
    if not problems:
        contact = _shared_patch(below.patches, above.patches, above.normal)
        if contact is None:
            return result("not_checked", "Could not establish flat supporting contact")
        if not contact:
            problems.append("No shared contact area between support faces")
    return result("fail" if problems else "pass", "; ".join(problems) or f"{low.id} rests on {high.id} without overlapping")


def _resting_balance(connection: Connection, tree: DesignTree, built: dict[str, Built]) -> Check:
    def result(status, detail):
        return Check(f"support:{connection.id}", "support", connection.moving, status, detail)

    payload, bottom = _contact(connection, 0, built)
    base, top = _contact(connection, 1, built)
    if isinstance(bottom, str) or isinstance(top, str):
        return result("not_checked", "Missing support face")
    bottom, top = bottom.moved(payload.world), top.moved(base.world)
    if top.normal[2] < 1 - 1e-9:
        return result("not_checked", "Inclined support needs a restraint or friction analysis")
    # Cut this one interface out of the load path. Include everything carried
    # above it, and decline to infer reaction forces across alternate supports.
    group = {payload.id}
    while True:
        more = {child.spec.id for name in group for child in built[name].node.children}
        more.update(c.moving for c in tree.spec.connections if c.still in group)
        if more <= group:
            break
        group.update(more)
    if base.id in group or any(c is not connection and c.moving in group and c.still not in group
                               for c in tree.spec.connections):
        return result("not_checked", "Multiple load paths require separate support analysis")
    weights = [(_mass(built[k]), _apply(built[k].world, _centre(built[k])))
               for k in sorted(group) if built[k].part is not None]
    if not weights or any((c.hinge or c.slide) and c.moving in group for c in tree.spec.connections):
        return result("not_checked", "Unresolved or articulated payload on a resting face")
    center = _scale(reduce(_add, (_scale(pt, mass) for mass, pt in weights)), 1 / sum(m for m, _ in weights))
    points = []
    for a in bottom.patches:
        for b in top.patches:
            gap = a.center().Z - b.center().Z
            if abs(gap) > _FIT_TOLERANCE_MM:
                continue
            common = a & b.moved(Location((0, 0, gap)))
            if common is not None and common.area > 1e-9:
                points.extend((v.X, v.Y) for v in common.tessellate(0.05)[0])
    hull = _hull(points)
    if len(hull) < 3:
        return result("not_checked", "Could not determine the shared support footprint")
    margin = _inside_by(hull, center[:2])
    return result("pass" if margin > 1e-7 else "fail",
                  f"Static payload balance margin on {base.id} at rest: {margin:.4g} mm")


def _check_connections(tree: DesignTree, built: dict[str, Built], report: Report, snags: dict[str, str], overlaps: dict) -> None:
    mounts = {
        f"{item.id}.{interface.id}": (item, interface) for item in built.values() for interface in item.node.spec.interfaces
    }
    for connection in tree.spec.connections:
        snag = snags.get(connection.id)
        if not connection.a:
            resting = _check_resting(connection, built, snag, overlaps)
            report.checks.append(resting)
            continue
        (a, mount_a), (b, mount_b) = mounts[connection.a], mounts[connection.b]  # type: ignore[index]
        check_id = f"connection:{connection.id}"
        subject = f"{connection.a} <-> {connection.b}"
        flat_a, flat_b = _flat_face(a, mount_a), _flat_face(b, mount_b)
        if flat_a is None or flat_b is None:
            status, detail = ("fail", snag) if snag else ("not_checked", "a mating face is missing")
            report.checks.append(Check(check_id, "connection", subject, status, detail))
            continue

        problems: list[str] = [snag] if snag else []
        normal_a = _apply(a.world, flat_a[0].surface.direction, direction=True)
        normal_b = _apply(b.world, flat_b[0].surface.direction, direction=True)
        point_a = _apply(a.world, flat_a[1])
        point_b = _apply(b.world, flat_b[1])
        if _dot(normal_a, normal_b) > -1 + 1e-6:
            problems.append("mating faces do not face each other")
        if (mount_a.spline_teeth or mount_b.spline_teeth) and mount_a.spline_teeth != mount_b.spline_teeth:
            def teeth(mount: MechanicalMount, end: str) -> str:
                return f"{end} has {f'{mount.spline_teeth} teeth' if mount.spline_teeth else 'no spline'}"
            problems.append(f"the splines do not mesh: {teeth(mount_a, connection.a)}, {teeth(mount_b, connection.b)}")
        else:
            gap = _dot(_sub(point_b, point_a), normal_a)
            if abs(gap) > _FIT_TOLERANCE_MM:
                problems.append(f"mating faces are {gap:+.3f} mm apart")

        holes_a = [_apply(a.world, position) for position in mount_a.bolt_pattern.positions_mm]
        holes_b = [_apply(b.world, position) for position in mount_b.bolt_pattern.positions_mm]
        unmatched = [
            position
            for position in holes_a
            if not any(_norm(_sub(position, other)) <= _FIT_TOLERANCE_MM for other in holes_b)
        ]
        if len(holes_a) != len(holes_b):
            problems.append(f"bolt patterns have {len(holes_a)} and {len(holes_b)} holes")
        elif unmatched:
            problems.append(f"{len(unmatched)} of {len(holes_a)} holes do not line up")

        if not problems:
            contact = _shared_patch([a.world * e.face for e in a.tagged(mount_a.face)],
                                    [b.world * e.face for e in b.tagged(mount_b.face)], normal_a)
            if contact is None:
                report.checks.append(Check(check_id, "connection", subject, "not_checked",
                                           "Could not establish flat mating contact"))
                continue
            if not contact:
                problems.append("No shared contact area between mating faces")
        status = "fail" if problems else "pass"
        detail = "; ".join(problems) or f"faces meet and {len(holes_a)} holes line up"
        report.checks.append(Check(check_id, "connection", subject, status, detail))


def _check_interference(built: dict[str, Built], report: Report, overlaps: dict) -> None:
    solids = [item for item in built.values() if item.part is not None]
    for a, b in combinations(solids, 2):
        id_a, id_b = a.id, b.id
        overlap, hint = _overlap(a, b, overlaps)
        status = "fail" if overlap > _INTERFERENCE_TOLERANCE_MM3 else "pass"
        detail = f"{overlap:.3f} mm3 overlap between {id_a} and {id_b}.{hint}" if status == "fail" else "no overlap"
        report.checks.append(Check(f"interference:{id_a}:{id_b}", "interference", f"{id_a} x {id_b}", status, detail))


def _point(position: Vec) -> str:
    return f"[{', '.join(f'{round(value, 3) + 0.0:g}' for value in position)}]"


def _hole_span(item: Built, mount: MechanicalMount, point: Vec, down: Vec) -> tuple[float, float] | None:
    """How far a hole of the mount's pattern on the line through `point` along `down` runs each
    way from `point`, from the hole walls of the pattern's tag and diameter. None when none is there."""
    pattern = mount.bolt_pattern
    rows = _rows(item.world)
    reach: list[float] = []
    for entity in item.tagged(pattern.holes):
        if entity.surface.kind != "cylinder" or abs(2 * entity.surface.radius - pattern.hole_diameter_mm) > _FIT_TOLERANCE_MM:
            continue
        axis, anchor = _apply(rows, entity.surface.direction, direction=True), _apply(rows, entity.surface.anchor)
        if abs(abs(_dot(axis, down)) - 1) > 1e-6 or _norm(_cross(_sub(point, anchor), axis)) > _FIT_TOLERANCE_MM:
            continue
        reach += [_dot(_sub(_apply(rows, xyz(vertex)), point), down) for vertex in entity.face.vertices()]
    return (min(reach), max(reach)) if reach else None


def _bearing_issue(shape, pose: Location, support) -> str | None:
    """The local z=0 bearing face must have contact around the fastener axis."""
    try:
        seat = next(f for f in shape.faces() if f.geom_type == GeomType.PLANE
                    and f.normal_at().Z < -1 + 1e-9 and abs(f.center().Z) < 1e-7)
        local = pose.inverse()
        points = []
        for face in support.faces():
            if face.geom_type != GeomType.PLANE:
                continue
            plane = local * face
            if plane.normal_at().Z < 1 - 1e-9 or abs(plane.center().Z) > 1e-7:
                continue
            contact = seat & plane
            if contact is not None and contact.area > 1e-9:
                points.extend((v.X, v.Y) for v in contact.tessellate(0.05)[0])
        if not points:
            return "has no bearing contact"
        if _inside_by(_hull(points), (0, 0)) <= 1e-7:
            return "has only one-sided bearing contact"
    except (ValueError, RuntimeError, ArithmeticError, StopIteration):
        return "has no verified bearing surface"
    return None


def _fasten_one(connection: Connection, built: dict[str, Built], mounts: dict, joined: str | None) -> Check:
    """Put a screw, and a nut and washers when asked, through every hole of a bolted connection,
    and check that it reaches, grips, passes its holes and runs into nothing.

    The fasteners hang under the `a` piece, the side a joint on the connection holds still."""
    fasten = connection.fasten
    assert fasten is not None
    name, length = hardware.parse_screw(fasten.screw)
    size = hardware.SIZES[name]
    ends = (connection.b, connection.a) if fasten.head_on == "b" else (connection.a, connection.b)
    (head, head_mount), (far, far_mount) = (mounts[end] for end in ends)

    def result(status: str, detail: str) -> Check:
        return Check(f"fasten:{connection.id}", "fasten", f"{connection.a} <-> {connection.b}", status, detail)

    if joined != "pass":
        return result("not_checked", f"the screws are not placed until the pieces meet with their holes lined up (connection:{connection.id})")
    face, _ = _flat_face(head, head_mount)  # type: ignore[misc]
    down = _apply(head.world, face.surface.direction, direction=True)
    # Each hole: its position in the head piece's pattern, the point on the mating face, how deep
    # the head piece's hole runs back from it, and how far the far piece's runs on.
    holes: list[tuple[Vec, Vec, float, float]] = []
    for position in head_mount.bolt_pattern.positions_mm:
        point = _apply(head.world, position)
        spans = _hole_span(head, head_mount, point, down), _hole_span(far, far_mount, point, down)
        if spans[0] is None or spans[1] is None:
            item, mount = (head, head_mount) if spans[0] is None else (far, far_mount)
            pattern = mount.bolt_pattern
            return result(
                "not_checked",
                f"the screws are not placed: {item.id} has no {pattern.hole_diameter_mm:g} mm hole tagged '{pattern.holes}' "
                f"in line with the one at {_point(position)} on {head.id}",
            )
        holes.append((position, point, -spans[0][0], spans[1][1]))

    diameter, nut_height = size.diameter, size.nut_height
    washer = size.washer_thickness if fasten.washers else 0.0
    grip = hardware.ENGAGEMENT_DIAMETERS * diameter
    # Under the head to the end of the screw, as each hole needs it.
    needs = [washer + back + (on + washer + nut_height if fasten.nut else grip) for _, _, back, on in holes]
    # The thickest stack controls minimum reach, the thinnest controls maximum overhang.
    low, high = fasten.min_protrusion_mm, fasten.max_protrusion_mm
    thinnest, thickest = min(needs), max(needs)
    minimum = thickest + (low or 0)
    maximum = thinnest + high if high is not None else float("inf")
    compatible = [value for value in size.lengths if minimum - 1e-6 <= value <= maximum + 1e-6]
    series = "modeled" if fasten.head == "hex" else "standard"
    no_fit = f"no {series} {name} length meets the protrusion limits at every hole (minimum length {minimum:g} mm"
    no_fit += f", maximum {maximum:g} mm)" if high is not None else ")"
    note = ""
    if length is None:
        if not compatible:
            if low is not None or high is not None:
                return result("fail", no_fit)
            longest = hardware.screw_name(name, size.lengths[-1])
            return result("fail", f"no {series} {name} screw is long enough: these holes need {thickest:.1f} mm, and the longest is {longest}")
        length = compatible[0]
        note = f"{name} picked as {hardware.screw_name(name, length)}, the shortest {series} length long enough for these holes; "
    label = hardware.screw_name(name, length)
    shortest = f"; {hardware.screw_name(name, compatible[0])} is the shortest that does" if compatible else ""

    problems: list[str] = []
    if fasten.nut:
        spare = length - thickest + nut_height
        projection = f"{round(length - thickest, 9):g}"
        if thickest - thinnest > 1e-6:
            projection += f" to {round(length - thinnest, 9):g}"
        if spare < nut_height - 1e-6:
            reach = f"stops {-spare:.1f} mm short of the nut" if spare < 0 else f"reaches {spare:.1f} mm into the nut"
            problems.append(f"{label} is too short: it {reach}, and has to reach through its {nut_height:g} mm height{shortest}")
        elif length not in compatible:
            limit = f"minimum {low:g}" if length < minimum - 1e-6 else f"maximum {high:g}"
            advice = f"try {hardware.screw_name(name, compatible[0])} for this stack" if compatible else no_fit
            problems.append(f"{label} protrudes {projection} mm past the nut ({limit} mm), {advice}")
    else:
        engaged = min(min(length - washer - back, on) for _, _, back, on in holes)
        shallow = min(on for _, _, _, on in holes)
        if shallow < grip - 1e-6:
            problems.append(f"the holes in {far.id} are {shallow:.1f} mm deep, and an {name} screw needs {grip:g} mm (1.5 times its diameter) to screw into")
        elif engaged < grip - 1e-6:
            reach = f"does not reach {far.id}" if engaged <= 0 else f"goes {engaged:.1f} mm into {far.id}"
            problems.append(f"{label} is too short: it {reach}, and needs {grip:g} mm (1.5 times its diameter){shortest}")
    passes = diameter + hardware.CLEARANCE_MM
    for item, mount in [(head, head_mount), *([(far, far_mount)] if fasten.nut else [])]:
        if mount.bolt_pattern.hole_diameter_mm < passes - 1e-9:
            problems.append(f"the holes in {item.id} are {mount.bolt_pattern.hole_diameter_mm:g} mm, too narrow for an {name} screw to pass (needs at least {passes:g} mm)")
    if not fasten.nut and far_mount.bolt_pattern.hole_diameter_mm >= diameter:
        problems.append(
            f"the holes in {far.id} are {far_mount.bolt_pattern.hole_diameter_mm:g} mm, so an {name} screw passes through them without gripping: "
            f"add `nut: true`, or make them narrower than {diameter:g} mm for it to screw into"
        )

    holder = built[connection.pieces[0]]
    into_holder = holder.world.inverse()
    up = _scale(down, -1)
    pieces = [(item, item.placed(), _moved_box(_rows(item.world), _box(item.part.wrapped))) for item in built.values() if item.part is not None]
    hits: list[tuple[str, Vec, str]] = []
    if fasten.head == "hex":
        kind_name, body = "bolt", hardware.hex_bolt(name, length)
        head_shape = hardware.hex_head(name, hardware.HEX_HEIGHT[name])
    else:
        kind_name, body = "screw", hardware.screw(name, length)
        head_shape = Cylinder(size.head_diameter / 2, size.head_height, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for hole, (position, point, back, on) in enumerate(holes):

        def at(distance: float, toward: Vec) -> Location:
            """A frame on the hole's line, `distance` along `down` from the mating face, its Z along `toward`."""
            return Location(_add(point, _scale(down, distance))) * _turn_onto((0.0, 0.0, 1.0), toward)

        seat, tip = -back - washer, -back - washer + length
        placed = [(kind_name, label, body, at(seat, up))]
        if washer:
            placed.append(("washer", name, hardware.washer(name), at(-back, up)))
        if fasten.nut:
            if washer:
                placed.append(("washer", name, hardware.washer(name), at(on, down)))
            placed.append(("nut", name, hardware.nut(name), at(on + washer, down)))
        for kind, label_of, shape, pose in placed:
            holder.hardware.append(Fastener(kind, label_of, connection.id, shape, into_holder * pose,
                                             shape.volume / 1000 * hardware.STEEL_G_CM3, hole))

        stacks = [(head, placed[0], placed[1] if washer else None)]
        if fasten.nut:
            stacks.append((far, placed[-1], placed[-2] if washer else None))
        for item, end, ring in stacks:
            support = item.placed()
            surface = item.id
            for kind, _, shape, pose in ([ring, end] if ring else [end]):
                if issue := _bearing_issue(shape, pose, support):
                    part = f"{kind} head" if kind == kind_name else kind
                    problems.append(f"{part} at {_point(xyz(pose.position))} mm {issue} on {surface}")
                if kind == "washer":
                    support, surface = pose * shape, "washer"

        # What may not run into anything: the head, nut and washers, and the shank, slimmed to
        # each hole it is meant to fill so a tight or threaded hole does not count as a hit.
        probes = [(kind_name, head_shape.moved(at(seat, up)))] + [(kind, shape.moved(pose)) for kind, _, shape, pose in placed[1:]]
        widths = [
            (seat, 0.0, min(diameter, head_mount.bolt_pattern.hole_diameter_mm) - 2 * _FIT_TOLERANCE_MM),
            (0.0, on, min(diameter, far_mount.bolt_pattern.hole_diameter_mm) - 2 * _FIT_TOLERANCE_MM),
            (on, tip, diameter),
        ]
        for start, end, width in widths:
            if min(end, tip) - start > _FIT_TOLERANCE_MM:
                rod = Cylinder(width / 2, min(end, tip) - start, align=(Align.CENTER, Align.CENTER, Align.MIN))
                probes.append((kind_name, rod.moved(at(start, down))))
        for kind, probe in probes:
            box = _box(probe.wrapped)
            for item, solid, item_box in pieces:
                if _box_gap(box, item_box) > _FIT_TOLERANCE_MM:
                    continue
                common = probe & solid
                if common is not None and common.volume > _INTERFERENCE_TOLERANCE_MM3:
                    hits.append((kind, position, item.id))
    if hits:
        kind, position, piece = hits[0]
        more = len({(hit[0], tuple(hit[1])) for hit in hits}) - 1
        problems.append(
            f"the {kind} at {_point(position)} on {head.id} runs into {piece}" + (f", and {more} more fastener{'s' if more > 1 else ''} run into something" if more else "")
        )

    if problems:
        return result("fail", note + "; ".join(problems))
    count = len(holes)
    screws = f"{count} {label} {kind_name}{'s' if count > 1 else ''} go{'' if count > 1 else 'es'}"
    them = "them" if count > 1 else "it"
    if fasten.nut:
        summary = f"{screws} through {head.id} and {far.id}, leaving {spare:.1f} mm for an {name} nut (needs {nut_height:g} mm), protrusion {projection} mm past the nut; the holes let {them} pass freely"
    else:
        engaged = min(min(length - washer - back, on) for _, _, back, on in holes)
        summary = (
            f"{screws} through {head.id} and {engaged:.1f} mm into {far.id} (needs {grip:g} mm, 1.5 times the diameter); "
            f"the holes in {head.id} let {them} pass freely"
        )
    return result("pass", f"{note}{summary}, and {'they run' if count > 1 else 'it runs'} into nothing")


def _fasten(tree: DesignTree, built: dict[str, Built], report: Report) -> None:
    from tcad.access import insertion_issue, installed_conflicts

    joined = {check.id: check.status for check in report.checks}
    mounts = {f"{item.id}.{interface.id}": (item, interface) for item in built.values() for interface in item.node.spec.interfaces}
    checks = [(c, _fasten_one(c, built, mounts, joined.get(f"connection:{c.id}")))
              for c in tree.spec.connections if c.fasten]
    conflicts = installed_conflicts(built)
    for connection, fastening in checks:
        if connection.id in conflicts and fastening.status == "pass":
            fastening.status, fastening.detail = conflicts[connection.id]
        report.checks.append(fastening)
        if fastening.status == "pass":
            issue = insertion_issue(connection.id, built)
            report.checks.append(Check(f"access:{connection.id}", "access", connection.id,
                                       "not_checked" if issue else "pass",
                                       issue or f"Straight {'bolt' if connection.fasten.head == 'hex' else 'screw'} insertion path clear of other parts"))
    rows: dict[tuple[str, str], dict] = {}
    for item in built.values():
        for fastener in item.hardware:
            row = rows.setdefault((fastener.kind, fastener.size), {"kind": fastener.kind, "size": fastener.size, "count": 0, "connections": []})
            row["count"] += 1
            if fastener.connection not in row["connections"]:
                row["connections"].append(fastener.connection)
    order = ["screw", "bolt", "nut", "washer"]
    report.hardware = sorted(rows.values(), key=lambda row: (order.index(row["kind"]), row["size"]))


_SWEEP_STEPS = 20


@dataclass
class Joint:
    """A hinge or a slide at the built pose: its line in the design's frame and the pieces that move."""

    id: str
    kind: str
    piece: str
    moves: list[str]
    origin: Vec
    axis: Vec
    low: float
    high: float
    clearance: float
    drive: Drive | None
    load: Load | None
    hold: str | None
    # Pieces that move but did not rebuild, so their mass is unknown.
    unweighed: list[str]
    friction: float | None = None
    damping: float | None = None
    backlash: float = 0
    bearing: Bearing | None = None
    running_clearance_mm: float | None = None

    def positions(self, steps: int = _SWEEP_STEPS) -> list[float]:
        """Static poses repeat every turn. Sampling the entire travel can alias every step to rest."""
        low, high = self.low, self.high
        if self.kind == "hinge" and high - low >= 360:
            high = min(high, 360.0)
            low = high - 360.0
        return sorted({low + (high - low) * step / steps for step in range(steps + 1)} | {0.0})

    def at(self, position: float) -> Location:
        """The move that takes the moving pieces from the built pose to `position`."""
        if self.kind == "slide":
            return Location(_scale(self.axis, position))
        return Location(self.origin) * Location((0, 0, 0), self.axis, position) * Location(_scale(self.origin, -1))

    def amount(self, position: float, *, unit: bool = True) -> str:
        return f"{round(position, 2) + 0.0:g}" + (f" {'degrees' if self.kind == 'hinge' else 'mm'}" if unit else "")

    def record(self, needs: float | None) -> dict:
        """The joint for a viewer. `speed` is in the joint's unit per second and `needs` is the
        holding torque in N mm (hinge) or force in N (slide); each is None when unknown."""
        return {
            "id": self.id,
            "kind": self.kind,
            "piece": self.piece,
            "moves": self.moves,
            "origin_mm": [round(value, 6) + 0.0 for value in self.origin],
            "axis": [round(value, 6) + 0.0 for value in self.axis],
            "range": [self.low + 0.0, self.high + 0.0],
            "speed": None if self.drive is None else self.drive.speed,
            "drive": None if self.drive is None else self.drive.name,
            "needs": None if needs is None else round(needs, 6) + 0.0,
            **({"backlash": self.backlash} if self.backlash else {}),
            **({"bearing": self.bearing.model_dump()} if self.bearing is not None else {}),
            **({"friction": self.friction} if self.friction is not None else {}),
            **({"damping": self.damping} if self.damping is not None else {}),
            # What the drive gives, in the unit of `needs`; a joint without one moves freely.
            "effort": None if self.drive is None else self.drive.gives,
            # What keeps it where it is left without a drive: "free", something that holds it, or None.
            "hold": self.hold,
            # The bought piece that drives it, and for a servo, what is missing between its spline
            # and what moves (None when the path is whole or there is no servo).
            "driven_by": None if self.drive is None else self.drive.part,
            "attachment": None,
        }


def _joint(connection: Connection, tree: DesignTree, built: dict[str, Built], links: Links) -> Joint | str:
    """A connection's hinge or slide at the built pose, or why it cannot move anything.

    What moves is everything on the moving end's side of the connection: the members of its
    assembly still joined to that end once this connection is cut, and all that is inside them.
    """
    spec = connection.hinge or connection.slide
    kind = "hinge" if connection.hinge else "slide"
    if connection.id not in links:
        return f"{connection.id} does not place either piece (a `placement` or another connection does), so its {kind} has nothing to move"
    assembly, ends = links[connection.id]
    side = {ends[1 if connection.a else 0]}
    others = [pair for other, (inside, pair) in links.items() if inside == assembly and other != connection.id]
    while grown := {member for pair in others if side & set(pair) for member in pair} - side:
        side |= grown
    nodes = tree.by_id()
    moved = {node.spec.id for member in side - {assembly} for node in nodes[member].walk()}  # type: ignore[operator]
    moves = [item.id for item in built.values() if item.id in moved and item.part is not None]

    frame = built[connection.still].world
    if connection.hinge and connection.hinge.about:
        piece, _, name = connection.hinge.about.partition("/face:")
        faces = _faces_named(built[piece], name)
        if not faces:
            return f"{piece} has no face '{name}'"
        line = faces[0].surface
        if not all(
            face.surface.kind == "cylinder"
            and _norm(_sub(face.surface.anchor, line.anchor)) <= _FIT_TOLERANCE_MM
            and _norm(_sub(face.surface.direction, line.direction)) <= 1e-6
            for face in faces
        ):
            return f"'{name}' on {piece} is not one round face, so it gives no line to turn about"
        origin = _apply(built[piece].world, line.anchor)
        axis = _apply(built[piece].world, line.direction, direction=True)
        if spec.axis is not None:
            chosen = _apply(frame, spec.axis, direction=True)
            if abs(_dot(chosen, axis)) < _norm(chosen) * (1 - 1e-6):
                return f"`axis` does not run along {connection.hinge.about}"
            axis = chosen
    else:
        axis = _apply(frame, spec.axis, direction=True)  # type: ignore[arg-type]
        if connection.hinge:
            origin = _apply(frame, connection.hinge.at_mm)  # type: ignore[arg-type]
        else:
            # A slide has no line of its own; give the middle of what moves, for a viewer to draw at.
            boxes = [_moved_box(_rows(built[piece].world), _box(built[piece].part.wrapped)) for piece in moves] or [((0.0,) * 3,) * 2]  # type: ignore[union-attr]
            corners = [[corner[i] for box in boxes for corner in box] for i in range(3)]
            origin = tuple((min(values) + max(values)) / 2 for values in corners)  # type: ignore[assignment]
    low, high = connection.hinge.range_deg if connection.hinge else connection.slide.range_mm  # type: ignore[union-attr]
    unweighed = [item.id for item in built.values() if item.id in moved and item.part is None and item.node.spec.source]
    if isinstance(spec, Hinge):
        friction, damping, backlash = spec.friction_n_mm, spec.damping_n_mm_s_per_rad, spec.backlash_deg
    else:
        assert spec is not None
        friction, damping, backlash = spec.friction_n, spec.damping_n_s_per_mm, spec.backlash_mm
    return Joint(connection.id, kind, connection.moving, moves, origin, _scale(axis, 1 / _norm(axis)),
                 low, high, spec.clearance_mm, spec.drive, spec.load, spec.hold, unweighed, friction, damping, backlash,
                 bearing=spec.bearing if isinstance(spec, Hinge) else None,
                 running_clearance_mm=connection.slide.running_clearance_mm if connection.slide else None)


Box3 = tuple[Vec, Vec]
_TIE_MM = 1e-4


def _box(shape: TopoDS_Shape) -> Box3:
    """A shape's tight bounding box, from its exact geometry rather than any mesh."""
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    low, high = box.CornerMin(), box.CornerMax()
    return (low.X(), low.Y(), low.Z()), (high.X(), high.Y(), high.Z())


def _moved_box(rows: list[list[float]], box: Box3) -> Box3:
    corners = [_apply(rows, (x, y, z)) for x in (box[0][0], box[1][0]) for y in (box[0][1], box[1][1]) for z in (box[0][2], box[1][2])]
    return tuple(min(c[i] for c in corners) for i in range(3)), tuple(max(c[i] for c in corners) for i in range(3))  # type: ignore[return-value]


def _box_gap(a: Box3, b: Box3) -> float:
    return _norm(tuple(max(0.0, a[0][i] - b[1][i], b[0][i] - a[1][i]) for i in range(3)))  # type: ignore[arg-type]


Placed = tuple[str, Vec, Vec, float]


def _placed(surface: Surface, rows: list[list[float]]) -> Placed:
    """A face's plane or cylinder moved: its kind, normal or axis, a point on it, and radius."""
    direction = _apply(rows, surface.direction, direction=True)
    point = _scale(surface.direction, surface.anchor[0]) if surface.kind == "plane" else surface.anchor
    return surface.kind, direction, _apply(rows, point), surface.radius


def _surface_gap(a: Placed, b: Placed) -> float:
    """How far apart the whole planes or cylinders two faces lie on are when they run parallel, and
    0 otherwise. No part of either face can come closer than that."""
    (kind_a, along_a, point_a, radius_a), (kind_b, along_b, point_b, radius_b) = sorted((a, b), key=lambda placed: placed[0] != "plane")
    offset, turn = _sub(point_b, point_a), abs(_dot(along_a, along_b))
    if kind_a == kind_b == "plane" and turn > 1 - 1e-9:
        return abs(_dot(along_a, offset))
    if kind_a == "plane" and kind_b == "cylinder" and turn < 1e-9:
        return max(0.0, abs(_dot(along_a, offset)) - radius_b)
    if kind_a == kind_b == "cylinder" and turn > 1 - 1e-9:
        apart = _norm(_sub(offset, _scale(along_a, _dot(offset, along_a))))
        return max(0.0, apart - radius_a - radius_b, abs(radius_a - radius_b) - apart)
    return 0.0


def _apart(a: Face, at_a: Location, b: Face, at_b: Location) -> float:
    """Shortest distance between two faces, each moved; 0 where they touch or cross."""
    return BRepExtrema_DistShapeShape(a.wrapped.Moved(at_a.wrapped), b.wrapped.Moved(at_b.wrapped)).Value()


class _Body:
    """A piece's part made ready to be moved and measured many times, in its own frame."""

    def __init__(self, item: Built) -> None:
        self.item = item
        self.shape = item.assembled()
        self.box = _box(self.shape.wrapped)
        self.faces = [entity.face for entity in item.entities]
        self.surfaces = [entity.surface for entity in item.entities]

    @cached_property
    def placed(self) -> Part:
        return self.item.world * self.shape

    def at(self, location: Location) -> list[tuple[Box3, Placed]]:
        """Each face's box and surface with the piece at `location`."""
        rows = _rows(location)
        return [(_box(face.wrapped.Moved(location.wrapped)), _placed(surface, rows)) for face, surface in zip(self.faces, self.surfaces)]


def _closest_center_pose(joint: Joint, moving: Vec, still: Vec) -> float | None:
    """Find an interior probe between regular samples using the centers of the boxes."""
    if joint.kind == "slide":
        position = _dot(_sub(still, moving), joint.axis)
    else:
        a, b = _sub(moving, joint.origin), _sub(still, joint.origin)
        x = _dot(a, b) - _dot(a, joint.axis) * _dot(b, joint.axis)
        y = _dot(joint.axis, _cross(a, b))
        if math.hypot(x, y) < 1e-12:
            return None
        angle = math.degrees(math.atan2(y, x))
        position = joint.low + (angle - joint.low) % 360
    return position if joint.low < position < joint.high else None


def _between_samples(joint: Joint, moving: list[_Body], still: list[_Body], positions: list[float]):
    for m in moving:
        center = _apply(m.item.world, _mean(list(m.box)))
        for s in still:
            target = _apply(s.item.world, _mean(list(s.box)))
            position = _closest_center_pose(joint, center, target)
            if position is None or any(abs(position - p) < 1e-9 for p in positions):
                continue
            pose = joint.at(position) * m.item.world
            if _box_gap(_moved_box(_rows(pose), m.box), _moved_box(_rows(s.item.world), s.box)) > 0:
                continue
            common = (pose * m.shape) & s.placed
            if common is not None and common.volume > _INTERFERENCE_TOLERANCE_MM3:
                return position, m.item.id, s.item.id, _collision_hint(common, at_rest=False)
    return None


def _sweep(joint: Joint, built: dict[str, Built], bodies: dict[str, _Body], overlaps: dict) -> list[Check]:
    """Step a joint through its range, both ends and 0 included, against everything that stays.

    A collision is shared volume, as in the interference check, so touching never counts. The
    gap is the smallest distance between a moving and a still piece, with two things left out.
    Faces that touch at the built pose are how the two meet (a `put` resting on its face), so
    the way they open from 0 is not a gap. And where two pieces touch, the distances between
    the faces around the touch say nothing about clearance, so that pair is not measured at that
    position; the touch is reported instead, not failed.
    """
    subject = f"{joint.id} ({joint.kind})"

    def check(kind: str, status: str, detail: str) -> Check:
        return Check(f"{kind}:{joint.id}", kind, subject, status, detail)

    def body(item: Built) -> _Body:
        if item.id not in bodies:
            bodies[item.id] = _Body(item)
        return bodies[item.id]

    moving = [body(built[piece]) for piece in joint.moves]
    still = [body(item) for item in built.values() if item.part is not None and item.id not in joint.moves]
    if not moving or not still:
        return [check("motion", "not_checked", f"nothing {'that moves' if not moving else 'else'} has geometry")]

    tolerance = _FIT_TOLERANCE_MM
    still_boxes = {s.item.id: _moved_box(_rows(s.item.world), s.box) for s in still}
    still_faces = {s.item.id: s.at(s.item.world) for s in still}

    def face_pairs(m: _Body, at: Location, s: _Body, reach: float) -> list[tuple[float, int, int]]:
        """Pairs of faces that may come within `reach`, nearest first, by a distance that is never
        more than the true one: their boxes', or their surfaces' when those run parallel."""
        pairs = []
        for i, (box, surface) in enumerate(m.at(at)):
            for j, (other, other_surface) in enumerate(still_faces[s.item.id]):
                if (bound := _box_gap(box, other)) <= reach and (bound := max(bound, _surface_gap(surface, other_surface))) <= reach:
                    pairs.append((bound, i, j))
        return sorted(pairs)

    contacts: dict[tuple[str, str], set[tuple[int, int]]] = {}
    for m in moving:
        for s in still:
            contacts[m.item.id, s.item.id] = {
                (i, j)
                for _, i, j in face_pairs(m, m.item.world, s, tolerance)
                if _apart(m.faces[i], m.item.world, s.faces[j], s.item.world) <= tolerance
            }

    positions = joint.positions()
    hit: tuple[float, str, str, str] | None = None
    gap: tuple[float, str, str, float] | None = None
    # For each clear position away from the built pose, the first pair found touching there, if any.
    touches: list[tuple[str, str, float] | None] = []
    clear = 0
    for position in positions:
        motion = joint.at(position)
        at = {m.item.id: motion * m.item.world for m in moving}
        pairs = sorted(
            ((_box_gap(_moved_box(_rows(at[m.item.id]), m.box), still_boxes[s.item.id]), m, s) for m in moving for s in still),
            key=lambda pair: pair[0],
        )

        collided = False
        for reach, m, s in pairs:
            if reach > tolerance:
                break
            if position == 0 and not (m.item.hardware or s.item.hardware):
                volume, hint = _overlap(m.item, s.item, overlaps)
                if volume <= _INTERFERENCE_TOLERANCE_MM3:
                    continue
            else:
                common = (at[m.item.id] * m.shape) & s.placed  # type: ignore[operator]
                if common is None or common.volume <= _INTERFERENCE_TOLERANCE_MM3:
                    continue
                hint = _collision_hint(common, at_rest=position == 0) if hit is None else ""
            hit = hit or (position, m.item.id, s.item.id, hint)
            collided = True
            break
        if collided:
            continue
        clear += 1
        # Only a pair that could touch, or come closer than the smallest gap so far, is measured.
        # A tie changes nothing, and skipping ties keeps the many faces flush with a gap cheap.
        best = gap[0] if gap else math.inf
        touching: tuple[str, str, float] | None = None
        for reach, m, s in pairs:
            if reach > max(best - _TIE_MM, tolerance):
                break
            key = (m.item.id, s.item.id)
            if position == 0 and contacts[key]:
                continue
            faces = face_pairs(m, at[key[0]], s, max(best - _TIE_MM, tolerance))
            # Faces that met at rest go first: on a slide they usually still touch.
            touches_here = any(
                _apart(m.faces[i], at[key[0]], s.faces[j], s.item.world) <= tolerance
                for face_reach, i, j in faces
                if face_reach <= tolerance and (i, j) in contacts[key]
            )
            nearest = best
            for face_reach, i, j in faces:
                if touches_here or face_reach > max(nearest - _TIE_MM, tolerance):
                    break
                if (i, j) in contacts[key]:
                    continue
                distance = _apart(m.faces[i], at[key[0]], s.faces[j], s.item.world)
                touches_here = distance <= tolerance
                if not touches_here and distance < nearest - _TIE_MM:
                    nearest = distance
            if touches_here:
                touching = touching or (*key, position)
            elif nearest < best:
                best = nearest
                gap = (nearest, *key, position)
        if position != 0:
            touches.append(touching)

    if hit is None:
        hit = _between_samples(joint, moving, still, positions)
    if hit:
        motion_check = check("motion", "fail", f"{hit[1]} hits {hit[2]} at {joint.amount(hit[0])}.{hit[3]}")
    else:
        verb = "turns" if joint.kind == "hinge" else "slides"
        span = f"from {joint.amount(joint.low, unit=False)} to {joint.amount(joint.high)}"
        motion_check = check("motion", "pass", f"{joint.piece} {verb} {span} without hitting anything ({len(positions)} positions)")
    touched = [touch for touch in touches if touch]
    lead, note = "", ""
    if touched and len(touched) == len(touches):
        lead = f"{touched[0][0]} and {touched[0][1]} touch all the way, so print them separately; "
    elif touched:
        note = f"; {touched[0][0]} touches {touched[0][1]} at {joint.amount(touched[0][2])}"
    if gap is None:
        status, detail = ("not_checked", "it hits something at every position") if not clear else ("pass", f"{lead}no gap to measure{note}")
    elif gap[0] < joint.clearance:
        status = "fail"
        detail = f"{lead}{gap[1]} and {gap[2]} are {gap[0]:.2f} mm apart at {joint.amount(gap[3])}: too tight to print and still move (needs {joint.clearance:g} mm){note}"
    else:
        status = "pass"
        smallest = "smallest gap to anything else" if lead else "smallest gap"
        detail = f"{lead}{smallest} {gap[0]:.2f} mm ({gap[1]} to {gap[2]} at {joint.amount(gap[3])}), enough to print (needs {joint.clearance:g} mm){note}"
    checks = [motion_check, check("print_gap", status, detail)]
    if joint.kind == "slide" and not hit and joint.low < joint.high:
        from tcad.slide_fit import slide_fit

        result = slide_fit([m.placed for m in moving], [s.placed for s in still],
                           joint.axis, positions, joint.running_clearance_mm)
        if result:
            checks.append(check("slide_fit", *result))
    return checks


def _own_mass(item: Built) -> float:
    return item.part.volume / 1000 * item.node.spec.material.density_g_cm3  # type: ignore[union-attr]


def _mass(item: Built) -> float | None:
    """A piece's own mass in grams, fasteners hung under it included: 0 with no geometry of its
    own, None when its geometry failed."""
    if item.part is None:
        return None if item.node.spec.source else 0.0
    return _own_mass(item) + sum(fastener.mass for fastener in item.hardware)


def _centre(item: Built) -> Vec | None:
    """A piece's centre of mass in its own frame, fasteners hung under it included."""
    if item.part is None:
        return None
    weights = [(_own_mass(item), xyz(item.part.center())), *((fastener.mass, fastener.centre) for fastener in item.hardware)]
    return _scale(reduce(_add, (_scale(point, mass) for mass, point in weights)), 1 / sum(mass for mass, _ in weights))


def _active_axes(joints: list[Joint]) -> list[Joint]:
    active = sorted((j for j in joints if j.low < j.high), key=lambda j: -len(j.moves))
    if len(active) > 3:
        raise ValueError("Coordinated static checks support up to three moving joints")
    for outer, inner in combinations(active, 2):
        a, b = set(outer.moves), set(inner.moves)
        if a & b and not b < a:
            raise ValueError(f"Cannot order overlapping groups {outer.id} and {inner.id}")
    return active


def _pose(active, positions):
    moves = {}
    frames = {}
    for joint, value in zip(active, positions):
        parent = moves.get(joint.moves[0], Location()) if joint.moves else Location()
        frames[joint.id] = parent
        if value:
            move = parent * joint.at(value)
            moves.update(dict.fromkeys(joint.moves, move))
    return moves, frames


def _coordinated(active: list[Joint]):
    """Sample two or three active axes. Outer transforms act on all descendants."""
    from itertools import product

    if len(active) < 2:
        return
    samples = [j.positions(4) for j in active]
    for positions in product(*samples):
        moving = [(j, v) for j, v in zip(active, positions) if v]
        if len(moving) < 2:
            continue
        moves, frames = _pose(active, positions)
        yield moves, frames, ", ".join(f"{j.id} at {j.amount(v)}" for j, v in moving)


def _motion_bounds(active, measure):
    """Enclose scalar or vector values affine in each slide and each hinge's (cos, sin) pair."""
    from itertools import product
    import numpy as np

    # At most 27 CAD transforms. Vector components emerge first as each joint axis moves last.
    basis = [(0, 90, 180) if j.kind == "hinge" else (j.low, j.high) for j in active]
    probes = np.array([measure(*_pose(active, values)) for values in product(*basis)], dtype=float)
    probes = probes.reshape(tuple(map(len, basis)) + probes.shape[1:])
    for segments in (8, 16, 32, 64):
        bounds = probes
        poses = []
        slices = []
        for j in active:
            if j.kind == "slide":
                poses.append((j.low, j.high))
                slices.append(slice(None))
                bounds = np.moveaxis(bounds, 0, -1)
                continue
            span = j.positions(1)
            theta = np.linspace(span[0], span[-1], 2 * segments + 1)
            poses.append(theta[::2])
            slices.append(slice(None, None, 2))
            # Each arc lies in the triangle formed by its ends and their tangent
            # intersection. Only the ends (even indices) represent physical poses.
            c, s = np.cos(np.radians(theta)), np.sin(np.radians(theta))
            radius = 1 / math.cos(math.radians(theta[1] - theta[0]))
            c[1::2] *= radius
            s[1::2] *= radius
            weights = np.array([(1 - s + c) / 2, s, (1 - s - c) / 2])
            bounds = np.tensordot(bounds, weights, axes=(0, 0))
        yield bounds, poses, tuple(slices)
        if all(j.kind == "slide" for j in active):
            return


def _coordinated_gravity(active, joint, effort, best):
    """Enclose simultaneous static loads and distinguish witnessed overload from uncertainty."""
    import numpy as np

    if joint not in active:
        return "Cannot evaluate a locked axis in coordinated motion"
    drive = joint.drive
    limit = drive.gives / drive.safety_factor if drive and drive.gives is not None else math.inf
    for bounds, poses, slices in _motion_bounds(active, lambda moves, frames: effort(moves, frames[joint.id])):
        np.abs(bounds, out=bounds)
        upper = float(bounds.max())
        if not math.isfinite(upper):
            return "Cannot bound the coordinated gravity load"
        real = bounds[slices]
        index = np.unravel_index(real.argmax(), real.shape)
        if real[index] > best[0]:
            where = ", ".join(f"{j.id} at {j.amount(values[i])}" for j, values, i in zip(active, poses, index))
            best = float(real[index]), where
        if best[0] > limit or (upper <= limit and upper <= best[0] + 1e-12):
            return best
        if upper <= limit and upper <= best[0] * 1.001:
            break
    if upper > limit:
        return "The drive margin lies within the uncertainty in the coordinated gravity peak"
    return upper, "coordinated motion (upper bound)"


def _holding(joint: Joint, built: dict[str, Built], connections: list[Connection], joints: list[Joint]):
    """Gravity load, including rotation of the joint by upstream hinges."""
    if joint.unweighed:
        return f"{joint.unweighed[0]} did not rebuild, so its mass is unknown"
    weights = [(key, _mass(built[key]), _apply(built[key].world, _centre(built[key]))) for key in joint.moves]
    for connection in connections:
        moving = connection.hinge or connection.slide
        if moving and moving.load and (connection.id == joint.id or connection.moving in joint.moves):
            weights.append((connection.moving, moving.load.mass_g, _apply(built[connection.moving].world, moving.load.at_mm)))
    grams = sum(mass for _, mass, _ in weights)
    if not grams:
        return 0.0, 0.0
    weight = (0.0, 0.0, -grams / 1000 * _G)

    def effort(moves, frame):
        axis = _apply(frame, joint.axis, direction=True)
        if joint.kind == "slide":
            return _dot(weight, axis)
        origin = _apply(frame, joint.origin)
        centre = _scale(reduce(_add, (_scale(_apply(moves[key], pt) if key in moves else pt, mass)
                                      for key, mass, pt in weights)), 1 / grams)
        return _dot(axis, _cross(_sub(centre, origin), weight))

    def peak(other):
        upstream = set(joint.moves) < set(other.moves)

        def signed(angle):
            move = other.at(angle)
            return effort(dict.fromkeys(other.moves, move), move if upstream else Location())

        poses = other.positions()
        if other.kind == "hinge":
            # With the other axes fixed, gravity effort is C + A cos(theta) + B sin(theta).
            # Signed probes recover the phase even when only a subset of the mass rotates.
            zero, opposite = signed(0), signed(180)
            a = (zero - opposite) / 2
            b = signed(90) - (zero + opposite) / 2
            start, end = poses[0], poses[-1]
            first = start + (math.degrees(math.atan2(b, a)) - start) % 180
            poses.extend(v for v in (first, first + 180) if start < v < end)
        return max(((abs(signed(v)), v) for v in poses), key=lambda item: item[0])

    best = peak(joint)
    linked = [j for j in joints if set(j.moves).intersection(joint.moves)]
    for other in linked:
        if other is joint:
            continue
        needs, value = peak(other)
        if needs > best[0]:
            best = needs, f"{other.id} at {other.amount(value)}"
    try:
        active = _active_axes(linked)
        if len(active) >= 2:
            return _coordinated_gravity(active, joint, effort, best)
    except ValueError as error:
        return str(error)
    return best


def _figure(value: float) -> str:
    """Three significant figures, written out in full, without trailing zeros."""
    text = f"{value:.{max(0, 2 - math.floor(math.log10(value)))}f}"
    return text.rstrip("0").rstrip(".") if "." in text else text


def _effort(value: float, kind: str) -> str:
    # Hobby servos are sold by kg cm.
    return f"{_figure(value)} N mm ({_figure(value / N_MM_PER_KG_CM)} kg cm)" if kind == "hinge" else f"{_figure(value)} N"


def _check_drive(joint: Joint, held: tuple[float, float | str] | str) -> Check:
    def result(status: str, detail: str) -> Check:
        return Check(f"drive:{joint.id}", "drive", f"{joint.id} ({joint.kind})", status, detail)

    if isinstance(held, str):
        return result("not_checked", f"what it takes to hold {joint.piece} is not worked out: {held}")
    needs, position = held
    effort = "torque" if joint.kind == "hinge" else "force"
    drive = joint.drive
    name = f"the {drive.name or 'drive'}" if drive else ""
    if needs < 1e-9:
        why = f"gravity does not turn {joint.piece} about its hinge" if joint.kind == "hinge" else f"{joint.piece} slides level, so gravity does not push it along"
        if drive is not None and drive.gives is None:
            return result("not_checked", f"{why}, but no {effort} is given for {name}, so whether it can move {joint.piece} is not known")
        return result("pass", f"{why}: it needs no {effort} to hold, only enough to beat friction and get it moving")
    where = (f"with {position}" if isinstance(position, str) else
             f"at {joint.amount(position)}" if joint.kind == "hinge" else "anywhere along its slide")
    text = f"{joint.piece} needs {_effort(needs, joint.kind)} to hold {where}"
    if drive is None:
        if joint.hold is None:
            return result(
                "fail",
                f"nothing holds {joint.piece}: it needs {_effort(needs, joint.kind)} to stay put {where}. "
                "Add a drive, or write `hold:` with what keeps it there (a lock pin, a detent, a spring, "
                "friction), or `hold: free` if it should fall or swing",
            )
        if joint.hold.strip().lower() == "free":
            return result("pass", f"{text}; it falls or swings freely on purpose")
        return result("not_checked", f"{text}; held by {joint.hold}, which is not checked: it needs a real test")
    if drive.gives is None:
        return result("not_checked", f"{text}; no {effort} is given for {name}")
    gives = f"{text}; {name} gives {_effort(drive.gives, joint.kind)}"
    ratio = drive.gives / needs
    if ratio >= drive.safety_factor:
        return result("pass", f"{gives}, {ratio:.{0 if ratio >= 10 else 1}f} times what is needed to hold it still")
    return result(
        "fail",
        f"{gives}, under the {_effort(drive.safety_factor * needs, joint.kind)} it should give "
        f"({drive.safety_factor:g} times what is needed to hold it still, to allow for friction and speeding up)",
    )


def _slide_overlap_pose(first: Joint, second: Joint, nested: bool, a: Box3, b: Box3):
    """Clip the travel rectangle to poses where the two translated boxes can overlap."""
    polygon = [(first.low, second.low), (first.high, second.low),
               (first.high, second.high), (first.low, second.high)]
    # Relative displacement is linear in the two strokes. A child travels with
    # the parent, whereas an independent obstacle moves on the opposite side.
    for axis in range(3):
        x = first.axis[axis]
        y = second.axis[axis] * (1 if nested else -1)
        for dx, dy, limit in ((x, y, b[1][axis] - a[0][axis]),
                              (-x, -y, a[1][axis] - b[0][axis])):
            clipped = []
            prev = polygon[-1]
            before = dx * prev[0] + dy * prev[1] - limit
            for point in polygon:
                after = dx * point[0] + dy * point[1] - limit
                if (before > 0) != (after > 0):
                    t = before / (before - after)
                    clipped.append((prev[0] + t * (point[0] - prev[0]), prev[1] + t * (point[1] - prev[1])))
                if after <= 0:
                    clipped.append(point)
                prev, before = point, after
            if not clipped:
                return None
            polygon = clipped
    return tuple(sum(values) / len(polygon) for values in zip(*polygon))


def _paired_motion(first: Joint, second: Joint, built: dict[str, Built]) -> Check:
    """Only compare bodies whose relative pose depends on both joints."""
    subject = f"{first.id} and {second.id}"

    def result(status, detail):
        return Check(f"paired_motion:{first.id}:{second.id}", "paired_motion", subject, status, detail)

    left, right = set(first.moves), set(second.moves)
    if left < right:
        first, second = second, first
        left, right = right, left
    nested = right < left
    if left & right and not nested:
        return result("not_checked", "Cannot order overlapping joint groups")
    # For a child joint the entire parent moves together. Only external obstacles
    # change their distance to the child when the parent also moves.
    moving = right if nested else left
    obstacles = {k for k, item in built.items() if item.part is not None and k not in left} if nested else right
    shapes = {key: built[key].assembled() for key in moving | obstacles}
    boxes = {key: _box(shape.wrapped) for key, shape in shapes.items()}

    def samples(joint):
        return [v for v in (joint.low + (joint.high - joint.low) * i / 4 for i in range(5)) if v != 0]

    grid = [(u, v) for u in samples(first) for v in samples(second)]
    initial = {key: _moved_box(_rows(built[key].world), box) for key, box in boxes.items()}
    for a in sorted(moving):
        for b in sorted(obstacles):
            poses = grid
            if first.kind == second.kind == "slide":
                candidate = _slide_overlap_pose(first, second, nested, initial[a], initial[b])
                if candidate is None:
                    continue
                # Overlapping boxes only nominate a pose. The solids decide.
                if candidate not in grid:
                    poses = [candidate, *grid]
            for u, v in poses:
                parent, child = first.at(u), second.at(v)
                pa = (parent * child if nested else parent) * built[a].world
                pb = built[b].world if nested else child * built[b].world
                if _box_gap(_moved_box(_rows(pa), boxes[a]), _moved_box(_rows(pb), boxes[b])) > 0:
                    continue
                common = (pa * shapes[a]) & (pb * shapes[b])
                if common is not None and common.volume > _INTERFERENCE_TOLERANCE_MM3:
                    return result("fail", f"{a} hits {b} with {first.id} at {first.amount(u)} "
                                  f"and {second.id} at {second.amount(v)}."
                                  + _collision_hint(common, at_rest=u == v == 0))
    return result("pass", f"No shared volume found on the {len(grid)}-pose grid or at slide overlap probes")


def _uses_cycle_check(tree: DesignTree) -> bool:
    network = tree.spec.shaft_network
    if not network:
        return False
    if network.linkages:
        return True
    return all(not c.contact and not c.slide and
               (not c.hinge or c.hinge.range_deg[1] - c.hinge.range_deg[0] >= 360)
               for c in tree.spec.connections)


def _axial_check(joint: Joint, built: dict[str, Built], limit: float | None, motion: Check) -> Check:
    from tcad.hinge_fit import hinge_retention

    if motion.status != "pass" or any(item.part is None and item.node.spec.source for item in built.values()):
        status, detail = "not_checked", "Resolve missing parts and check hinge motion before testing axial capture."
    else:
        moving, still = [], []
        for item in built.values():
            if item.part is not None:
                (moving if item.id in joint.moves else still).append(item.world * item.assembled())
        status, detail = hinge_retention(moving, still, joint.axis, joint.origin, joint.positions(), limit)
    if limit is None and status != "pass":
        # A lift-off joint can be intentional. Never infer a permitted amount of play.
        status = "not_checked"
        detail += (" If this joint must stay together, model an installable keeper and set "
                   "hinge.max_axial_play_mm. A simulated hinge prevents withdrawal by assumption.")
    return Check(f"hinge_retention:{joint.id}", "hinge_retention", joint.id, status, detail)


def _check_joints(tree: DesignTree, built: dict[str, Built], report: Report, snags: dict[str, str], links: Links, overlaps: dict) -> list[Joint]:
    """Each joint's motion and drive checks; returns the joints that could be placed."""
    bodies: dict[str, _Body] = {}
    candidates: list[Joint] = []
    for connection in tree.spec.connections:
        if not (connection.hinge or connection.slide):
            continue
        joint = _joint(connection, tree, built, links)
        if isinstance(joint, str):
            subject = f"{connection.id} ({'hinge' if connection.hinge else 'slide'})"
            report.checks.append(Check(f"motion:{connection.id}", "motion", subject, "fail", joint))
            continue
        candidates.append(joint)
    placed = [joint for joint in candidates if joint.id not in snags]
    connections = {c.id: c for c in tree.spec.connections}
    linked = _uses_cycle_check(tree)
    for joint in candidates:
        held = None if joint.id in snags else _holding(joint, built, tree.spec.connections, placed)
        if joint.moves:
            report.joints.append(joint.record(held[0] if isinstance(held, tuple) else None))
        if held is None:
            subject = f"{joint.id} ({joint.kind})"
            detail = f"{joint.id} could not put its pieces in place, so how {joint.piece} moves is not checked"
            report.checks.append(Check(f"motion:{joint.id}", "motion", subject, "not_checked", detail))
            continue
        train = tree.spec.gear_train
        link = train.coupling if train else None
        scene = built
        if (link and link.fixed_rack and link.joint == joint.id and joint.piece == "carriage"
                and not {"pinion", "wheel"}.intersection(joint.moves)):
            # The gears travel with these axles. Their rotating envelopes and
            # rack engagement are checked separately before enabling the drive.
            scene = {k: v for k, v in built.items() if k not in ("pinion", "wheel")}
        if linked:
            # A fixed connecting rod and independently swept joints would test
            # unreachable poses, sometimes even reporting false interference.
            kinds = ["motion", "print_gap"]
            if joint.running_clearance_mm is not None:
                kinds.append("slide_fit")
            sweep = [Check(f"{kind}:{joint.id}", kind, joint.id, "not_checked",
                           "No independent sweep on a shared drive. See cycle_collision for coordinated interference only.")
                     for kind in kinds]
        else:
            sweep = _sweep(joint, scene, bodies, overlaps)
        report.checks.extend(sweep)
        connection = connections[joint.id]
        if connection.hinge:
            limit = connection.hinge.max_axial_play_mm
            # A drive specified only by its axis can stand in for an unmodelled
            # actuator. A round mating face gives us a physical interface to test.
            physical = not joint.drive or connection.hinge.about is not None
            if limit is not None or (physical and not linked and not connection.fasten and sweep[0].status == "pass"):
                report.checks.append(_axial_check(joint, built, limit, sweep[0]))
        if connection.slide and (capture := connection.slide.retention):
            from tcad.slide_fit import slide_retention

            guide = built[connection.still]
            slider = built[joint.piece]
            if guide.part is None or slider.part is None or sweep[0].status != "pass":
                status, detail = "not_checked", "Check retention after resolving slide geometry and motion."
            else:
                pull = _apply(guide.world, capture.pull_axis, direction=True)
                status, detail = slide_retention([slider.placed()], [guide.placed()], joint.axis,
                                                 joint.positions(), _scale(pull, 1 / _norm(pull)), capture.max_play_mm)
            report.checks.append(Check(f"slide_retention:{joint.id}", "slide_retention", joint.id, status, detail))
        transmission = tree.spec.transmission
        if tree.spec.shaft_network and tree.spec.shaft_network.couplings:
            report.checks.append(Check(f"drive:{joint.id}", "drive", f"{joint.id} ({joint.kind})", "not_checked",
                                       "Shared shaft drive. Check available effort with all connected loads."))
        elif transmission and transmission.kind == "lead_screw" and transmission.coupling.joint == joint.id:
            from dataclasses import replace
            from tcad.transmission import calculate

            ratings = calculate(transmission)
            drive = Drive(name="Lead screw", force_n=ratings["stall_thrust_n"], speed_mm_s=ratings["no_load_mm_s"])
            report.checks.append(_check_drive(replace(joint, drive=drive), held))
        else:
            report.checks.append(_check_drive(joint, held))
    for first, second in combinations(placed, 2):
        if first.low < first.high and second.low < second.high:
            if linked:
                report.checks.append(Check(f"paired_motion:{first.id}:{second.id}", "paired_motion",
                                           f"{first.id} and {second.id}", "not_checked",
                                           "These joints share one drive. See cycle_collision for synchronized motion."))
            else:
                report.checks.append(_paired_motion(first, second, built))
    return placed


_FLOOR_TOUCH_MM = 1e-5
_BALANCE_MARGIN_MM = 1e-7


def _hull(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """The convex outline of points on the floor, anticlockwise."""
    points = sorted(set(points))
    if len(points) < 3:
        return points

    def half(ordered: list[tuple[float, float]]) -> list[tuple[float, float]]:
        out: list[tuple[float, float]] = []
        for p in ordered:
            while len(out) >= 2 and (out[-1][0] - out[-2][0]) * (p[1] - out[-2][1]) - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0]) <= 1e-9:
                out.pop()
            out.append(p)
        return out[:-1]

    return half(points) + half(points[::-1])


def _inside_by(hull: list[tuple[float, float]], point: tuple[float, float]) -> float:
    """How far a point is inside the outline, in mm: negative when it is outside, by that much."""
    if len(hull) < 3:
        return -math.inf
    edges = list(zip(hull, hull[1:] + hull[:1]))

    def to_segment(a: tuple[float, float], b: tuple[float, float]) -> float:
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = max(0.0, min(1.0, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / (dx * dx + dy * dy)))
        return math.hypot(point[0] - a[0] - t * dx, point[1] - a[1] - t * dy)

    nearest = min(to_segment(a, b) for a, b in edges)
    inside = all((b[0] - a[0]) * (point[1] - a[1]) - (b[1] - a[1]) * (point[0] - a[0]) >= -1e-9 for a, b in edges)
    return nearest if inside else -nearest


def _bound_balance(active, support, centre, check_pose) -> str | None:
    """Prove containment using permanent contacts. Only a physical pose can prove tipping."""
    import numpy as np

    moving = {piece for joint in active for piece in joint.moves}
    fixed = _hull([p for key, points in support.items() if key not in moving for p in points])
    if len(fixed) < 3:
        return "No fixed support polygon to bound balance between sampled positions"
    for (x, y), poses, slices in _motion_bounds(active, lambda moves, _: centre(moves)):
        xmin, xmax, ymin, ymax = x.min(), x.max(), y.min(), y.max()
        if not all(map(math.isfinite, (xmin, xmax, ymin, ymax))):
            return "Cannot bound the centre of mass over the joint ranges"
        for (ax, ay), (bx, by) in zip(fixed, fixed[1:] + fixed[:1]):
            # Test the inward half-plane, skipping the full projection if even the
            # bounding rectangle clears this edge.
            nx, ny = ay - by, bx - ax
            threshold = _BALANCE_MARGIN_MM * math.hypot(nx, ny)
            corner_x = xmin if nx >= 0 else xmax
            corner_y = ymin if ny >= 0 else ymax
            if nx * (corner_x - ax) + ny * (corner_y - ay) > threshold:
                continue
            distance = nx * (x - ax) + ny * (y - ay)
            if distance.min() > threshold:
                continue
            real = distance[slices]
            index = np.unravel_index(real.argmin(), real.shape)
            if real[index] <= threshold:
                values = [axis[i] for axis, i in zip(poses, index)]
                moves, _ = _pose(active, values)
                label = ", ".join(f"{j.id} at {j.amount(v)}" for j, v in zip(active, values))
                if check_pose(moves, label):
                    return None
            break
        else:
            return None
    return "Cannot confirm the centre of mass stays inside the fixed footprint between sampled positions"


def _check_stand(tree: DesignTree, built: dict[str, Built], joints: list[Joint], report: Report) -> None:
    """Whether the design stays standing on the floor it rests on: its lowest point as built.
    Bound the loaded centre of mass over fixed supports throughout motion. Check moving
    contacts and floor penetration at sampled poses. Mounting itself remains unchecked."""
    subject = tree.spec.id
    mounted = tree.spec.mounted

    def row(status: str, detail: str) -> None:
        report.checks.append(Check("stand", "stand", subject, status, detail))

    if tree.spec.shaft_network and tree.spec.shaft_network.linkages:
        row("not_checked", "Check mounting and stability with the moving connecting rods under load.")
        return
    pieces = [item for item in built.values() if item.part is not None]
    unweighed = [item.id for item in built.values() if item.part is None and item.node.spec.source]
    if not pieces:
        return
    if unweighed:
        row("not_checked", f"{unweighed[0]} did not rebuild, so whether it stays standing is not worked out")
        return
    shapes = {item.id: item.assembled() for item in pieces}
    boxes = {item.id: _box(shapes[item.id].wrapped.Moved(item.world.wrapped)) for item in pieces}
    floor = min(box[0][2] for box in boxes.values())
    vertices = {}

    def contacts(item: Built, move: Location | None = None):
        if item.id not in vertices:
            vertices[item.id] = [xyz(v) for v in (item.world * shapes[item.id]).tessellate(0.2)[0]]
        points = vertices[item.id]
        if move is not None:
            points = (_apply(move, vertex) for vertex in points)
        return [(x, y) for x, y, z in points if z <= floor + _FLOOR_TOUCH_MM]

    support = {item.id: contacts(item) for item in pieces if boxes[item.id][0][2] <= floor + _FLOOR_TOUCH_MM}

    weights = {item.id: (_mass(item), _apply(item.world, _centre(item))) for item in pieces}  # type: ignore[arg-type]
    # A load rides on its joint's piece, so it moves when that piece does.
    loads = [(joint.piece, joint.load.mass_g, _apply(built[joint.piece].world, joint.load.at_mm)) for joint in joints if joint.load]
    total = sum(mass for mass, _ in weights.values()) + sum(mass for _, mass, _ in loads)  # type: ignore[misc]
    if total <= 0:
        return

    def centre(moves) -> tuple[float, float]:
        points = [(mass, _apply(moves[piece], point) if piece in moves else point) for piece, (mass, point) in weights.items()]
        points += [(mass, _apply(moves[piece], point) if piece in moves else point) for piece, mass, point in loads]
        x = sum(mass * point[0] for mass, point in points) / total  # type: ignore[operator]
        y = sum(mass * point[1] for mass, point in points) / total  # type: ignore[operator]
        return x, y

    footprint = _hull([point for points in support.values() for point in points])
    at = centre({})
    margin = _inside_by(footprint, at)
    where = "as built"
    below = []

    def check_pose(moves, label):
        nonlocal footprint, at, margin, where
        touching = [p for key, points in support.items() if key not in moves for p in points]
        for piece, move in moves.items():
            item = built[piece]
            if item.part is None:
                continue
            low = _box(shapes[item.id].wrapped.Moved((move * item.world).wrapped))[0][2]
            if low < floor - _FLOOR_TOUCH_MM:
                below.append((floor - low, piece, label))
            elif low <= floor + _FLOOR_TOUCH_MM:
                touching.extend(contacts(item, move))
        outline = _hull(touching)
        point = centre(moves)
        distance = _inside_by(outline, point)
        if distance < margin:
            footprint, at, margin = outline, point, distance
            where = f"with {label}"
        return margin <= _BALANCE_MARGIN_MM or bool(below)

    for joint in joints:
        for position in joint.positions():
            check_pose(dict.fromkeys(joint.moves, joint.at(position)), f"{joint.id} at {joint.amount(position)}")
    coordinated = False
    uncertain = None
    try:
        active = _active_axes(joints)
        for moves, _, label in _coordinated(active):
            coordinated = True
            check_pose(moves, label)
        if active and margin > _BALANCE_MARGIN_MM and not below:
            uncertain = _bound_balance(active, support, centre, check_pose)
    except ValueError as error:
        uncertain = str(error)
    sinks = max(below, key=lambda b: b[0]) if below else None
    sink_text = f"{sinks[1]} goes {sinks[0]:.4g} mm below the floor with {sinks[2]}" if sinks else ""

    if len(footprint) < 3:
        tip = "it touches the floor only at a point or along a line, so it cannot stand on its own"
        fix = "Give it a flat base"
    elif abs(margin) <= _BALANCE_MARGIN_MM:
        tip = f"its centre of mass lies on the support boundary {where}, with no balance margin"
        fix = "Widen the base"
    elif margin > 0:
        tip = ""
        fix = ""
    else:
        cx = sum(p[0] for p in footprint) / len(footprint)
        cy = sum(p[1] for p in footprint) / len(footprint)
        low_t, high_t = 0.0, 1.0
        for _ in range(40):
            t = (low_t + high_t) / 2
            if _inside_by(footprint, (at[0] + (cx - at[0]) * t, at[1] + (cy - at[1]) * t)) >= 0:
                high_t = t
            else:
                low_t = t
        add = total * high_t / (1 - high_t) if high_t < 1 else math.inf
        heavier = f"add about {_figure(add)} g low in the middle of the base, " if math.isfinite(add) else ""
        dx, dy = at[0] - cx, at[1] - cy
        side = ("+X" if dx > 0 else "-X") if abs(dx) >= abs(dy) else ("+Y" if dy > 0 else "-Y")
        tip = f"it tips over {where}: its centre of mass is {-margin:.0f} mm outside its footprint, on its {side} side"
        fix = f"Widen the base by about {math.ceil(-margin)} mm toward {side}, {heavier}or hold it down and say how with `mounted:`"

    if mounted:
        concern = tip or sink_text or uncertain
        without = f"without it, {concern}" if concern else "it would stand without it too"
        row("not_checked", f"held down by {mounted}, which is not checked: it needs a real test; {without}")
        if tip or sink_text:
            report.open.append(f"It stays up only because it is held down ({mounted}); that is not checked.")
        return
    if tip or sink_text:
        detail = "; ".join(text for text in (tip, sink_text) if text)
        fixes = fix or "Raise it, shorten what moves, or say how it is held down with `mounted:`"
        row("fail", f"{detail}. {fixes}")
        return
    if uncertain:
        row("not_checked", uncertain)
        return
    if len(pieces) > 1:
        from tcad.support import independent_balance

        issue = independent_balance(tree.spec, built, boxes, support, weights, loads, bool(active))
        if issue:
            row(*issue)
            return
    scope = "including coordinated poses" if coordinated else "one joint at a time"
    row("pass", f"static balance at sampled positions, {scope}: its centre of mass stays at least {margin:.0f} mm inside its footprint (closest {where})")
    report.summary.append(f"Its centre of mass stays over the footprint at the sampled positions, {scope}.")


def _limit_row(subject: str, metric: str, value: float | None, limit: float, unit: str, missing: str = "no source for this number yet") -> dict:
    if value is None:
        status, detail = "not_checked", missing
    else:
        status = "pass" if value <= limit + 1e-9 else "fail"
        detail = f"{value:.2f} of {limit:g} {unit}"
    return {"subject": subject, "metric": metric, "value": value, "limit": limit, "status": status, "detail": detail}


def _lost(items: list[Built]) -> list[str]:
    """The pieces among `items` whose geometry source failed to rebuild."""
    return [item.id for item in items if item.part is None and item.node.spec.source]


def _review_envelopes(report: Report, state: dict) -> None:
    """Keep the last fitting measurement only while the same axis limit remains in force."""
    previous = state.get("fitting_envelopes")
    fitting = {}
    for row in report.budgets:
        if not row["metric"].startswith("envelope_"):
            continue
        key = f"{row['subject']}/{row['metric']}"
        limit = row["limit"]
        prior = previous.get(key) if isinstance(previous, dict) else None
        if row["status"] == "pass":
            fitting[key] = [limit, row["value"]]
            continue
        if (isinstance(prior, list) and len(prior) == 2 and prior[0] == limit
                and type(prior[1]) in (float, int) and 0 <= prior[1] <= limit + 1e-9):
            fitting[key] = prior
        if row["status"] == "fail":
            axis = row["metric"].split("_")[1].upper()
            detail = f"{row['subject']} {axis} exceeds its envelope by {row['value'] - limit:g} mm."
            if key in fitting:
                detail += f" Last fit was {prior[1]:g} mm. The limit remains {limit:g} mm."
            row["detail"] += f". {detail} Review the geometry and budgets.envelope_mm against the intended revision."
    state["fitting_envelopes"] = fitting


def _roll_up(tree: DesignTree, built: dict[str, Built], report: Report) -> dict[str, float | None]:
    """Budget rows, and the design's totals for requirements: None for a total that a piece
    which failed to rebuild leaves unknown."""

    def subtree(node: SubsystemNode) -> list[Built]:
        return [built[child.spec.id] for child in node.walk()]

    def mass_of(items: list[Built]) -> float | None:
        masses = [_mass(item) for item in items]
        return None if any(mass is None for mass in masses) else sum(masses)  # type: ignore[arg-type]

    def envelope_of(items: list[Built], frame: Location, *, assembly: bool = True) -> Vec | None:
        # Fasteners belong to the assembly, not the manufacturing drawing of a single part.
        parts = [frame.inverse() * item.world * (item.assembled() if assembly else item.part)
                 for item in items if item.part is not None]
        if not parts or _lost(items):
            return None
        boxes = [part.bounding_box() for part in parts]
        low = [min(xyz(box.min)[axis] for box in boxes) for axis in range(3)]
        high = [max(xyz(box.max)[axis] for box in boxes) for axis in range(3)]
        return (high[0] - low[0], high[1] - low[1], high[2] - low[2])

    def rows(subject: str, budgets, items: list[Built], frame: Location) -> None:
        lost = _lost(items)
        missing = f"not worked out: {lost[0]} did not rebuild" if lost else "no source for this number yet"
        if budgets.mass_g is not None:
            report.budgets.append(_limit_row(subject, "mass_g", mass_of(items), budgets.mass_g, "g", missing))
        if budgets.envelope_mm is not None:
            size = envelope_of(items, frame, assembly=subject == tree.spec.id or built[subject].part is None)
            for axis, name in enumerate("xyz"):
                value = None if size is None else size[axis]
                report.budgets.append(_limit_row(subject, f"envelope_{name}_mm", value, budgets.envelope_mm[axis], "mm", missing))
        # Nothing computes cost or power yet, so these report as not checked.
        if budgets.cost_usd is not None:
            report.budgets.append(_limit_row(subject, "cost_usd", None, budgets.cost_usd, "USD"))
        if budgets.power_w is not None:
            report.budgets.append(_limit_row(subject, "power_w", None, budgets.power_w, "W"))

    for node in tree.walk():
        rows(node.spec.id, node.spec.budgets, subtree(node), built[node.spec.id].world)
    everything = list(built.values())
    rows(tree.spec.id, tree.spec.budgets, everything, Location())

    metrics: dict[str, float | None] = {}
    total = mass_of(everything)
    if total is not None:
        metrics["mass_g"] = total
    size = envelope_of(everything, Location())
    if size is not None:
        metrics.update({f"envelope_{name}_mm": size[axis] for axis, name in enumerate("xyz")})
    if _lost(everything):
        metrics.update(dict.fromkeys(("mass_g", "envelope_x_mm", "envelope_y_mm", "envelope_z_mm")))
    return metrics


_PRINTABLE = re.compile(r"\b(pla|petg|pet|abs|asa|tpu|tpe|nylon|pa\d*|pc|polycarbonate|resin|hips)\b", re.IGNORECASE)


# Each way a piece can lie on the bed: the direction that points down, and its name.
_WAYS: list[tuple[Vec, str]] = [
    ((0.0, 0.0, -1.0), "the right way up"),
    ((0.0, 0.0, 1.0), "upside down"),
    ((1.0, 0.0, 0.0), "on its side"),
    ((-1.0, 0.0, 0.0), "on its side"),
    ((0.0, 1.0, 0.0), "on its front"),
    ((0.0, -1.0, 0.0), "on its back"),
]
# Steeper than 45 degrees from upright needs support; under this much area, a few strands will do.
_OVERHANG_COS = math.cos(math.radians(45))
_SUPPORT_FREE_MM2 = 25.0
_SUPPORT_HEAVY_MM2 = 1500.0


def _printing(part: Part, bed: Vec) -> tuple[str, float] | None:
    """The way up that fits the bed and needs the least support, with the area that needs it in
    mm², or None when no way up fits. Only the six square-on ways are tried."""
    vertices, triangles = part.tessellate(0.1, 0.3)
    points = [xyz(vertex) for vertex in vertices]
    box = part.bounding_box()
    size = (box.size.X, box.size.Y, box.size.Z)
    best: tuple[str, float] | None = None
    for down, name in _WAYS:
        axis = next(index for index in range(3) if down[index] != 0)
        across = sorted(size[index] for index in range(3) if index != axis)
        if size[axis] > bed[2] or across[0] > min(bed[0], bed[1]) or across[1] > max(bed[0], bed[1]):
            continue
        depth = [_dot(point, down) for point in points]
        bottom = max(depth)
        area = 0.0
        for a, b, c in triangles:
            normal = _cross(_sub(points[b], points[a]), _sub(points[c], points[a]))
            twice = _norm(normal)
            # Facing down, and not lying on the bed.
            if twice > 0 and _dot(normal, down) / twice > _OVERHANG_COS and min(depth[a], depth[b], depth[c]) < bottom - 0.05:
                area += twice / 2
        if best is None or area < best[1]:
            best = (name, area)
    return best


def designer(risk: int | None, difficulty: int | None, split: bool) -> str | None:
    """Which model designs a piece: "small", "standard" or "strongest", "split" when it must be
    split into children first, or None until its difficulty is rated. Harm only ever raises it."""
    if difficulty is None:
        return None
    if difficulty == 5 and not split:
        return "split"
    if (risk or 0) >= 7 or difficulty >= 4:
        return "strongest"
    if (risk or 0) >= 4 or difficulty == 3:
        return "standard"
    return "small"


def _check_pieces(tree: DesignTree, built: dict[str, Built], report: Report) -> None:
    """For each piece: how hard it is to print, what is at stake if it breaks, and which model
    designs it. A rating of harm is never a pass: a high one says what was not checked."""
    bed = tree.spec.printer_bed_mm
    for item in built.values():
        spec = item.node.spec
        rated = spec.difficulty.rating if spec.difficulty else None
        who = designer(spec.risk.rating if spec.risk else None, rated, bool(item.node.children))
        bought = spec.bought is not None or (spec.material is not None and spec.material.made == "buy")
        if spec.bought is not None and spec.bought.unconfirmed:
            report.checks.append(
                Check(f"part:{spec.id}", "part", spec.id, "not_checked",
                      f"{spec.bought.catalog}: not confirmed by the maker's drawing or datasheet: {'; '.join(spec.bought.unconfirmed)}. "
                      "Check these on a real one before printing what holds it")
            )
        if bought:
            who = None
        elif rated is None and spec.source is not None:
            report.checks.append(
                Check(f"difficulty:{spec.id}", "plan", spec.id, "not_checked",
                      "no `difficulty`: rate 1 to 5 how hard it is to design, so the right model builds it")
            )
        elif who == "split":
            report.checks.append(
                Check(f"difficulty:{spec.id}", "plan", spec.id, "not_checked",
                      "difficulty 5: too much for one go. Split it into `children`, each rated on its own")
            )
        if item.part is None or spec.material is None:
            if who is not None:
                report.pieces[spec.id] = {"designer": who, "difficulty": rated}
            continue
        material = spec.material
        made = "buy" if spec.bought else material.made or ("print" if _PRINTABLE.search(material.name) else None)
        difficulty: int | None = None
        how = {"buy": "bought ready-made", "workshop": f"made from {material.name} in a workshop"}.get(made or "")
        if made == "workshop":
            difficulty = 4
        elif made == "print":
            way = _printing(item.part, bed)
            if way is None:
                difficulty, how = 5, f"too big for a {bed[0]:g} x {bed[1]:g} x {bed[2]:g} mm printer any way up"
                detail = f"{how}: split it into pieces that join, such as with screws, or set `printer_bed_mm` for a bigger printer"
                report.checks.append(Check(f"make:{spec.id}", "make", spec.id, "fail", detail))
            else:
                name, area = way
                if area < _SUPPORT_FREE_MM2:
                    difficulty, how = 1, f"prints {name} with no supports"
                    status = "pass"
                elif area < _SUPPORT_HEAVY_MM2:
                    difficulty, how = 2, f"prints {name} with supports under about {area:.0f} square mm"
                    status = "pass"
                else:
                    difficulty, how = 3, f"prints {name} with supports under about {area:.0f} square mm"
                    status = "not_checked"
                detail = how if status == "pass" else f"{how}: that much support is slow and leaves rough faces; split it so each part prints flat"
                report.checks.append(Check(f"make:{spec.id}", "make", spec.id, status, detail))

        risk = spec.risk
        if risk is None and bought:
            pass
        elif risk is None:
            report.checks.append(
                Check(f"risk:{spec.id}", "plan", spec.id, "not_checked",
                      "no `risk`: rate 1 to 10 how badly someone could be hurt if it breaks or comes loose, and say why")
            )
        elif risk.rating >= 9 and made == "print":
            detail = (
                f"harm if it breaks {risk.rating}/10 ({risk.why}), and it is printed plastic: use a bought or workshop "
                "part made for this load, or change the design so a break cannot hurt anyone"
            )
            report.checks.append(Check(f"risk:{spec.id}", "risk", spec.id, "fail", detail))
        elif risk.rating >= 7:
            detail = (
                f"harm if it breaks {risk.rating}/10 ({risk.why}): its strength is not checked, so it needs a "
                "real-world test or a professional's view before anyone relies on it"
            )
            report.checks.append(Check(f"risk:{spec.id}", "risk", spec.id, "not_checked", detail))
        report.pieces[spec.id] = {
            "made": made,
            "printing": difficulty,
            "how": how,
            "designer": who,
            "difficulty": rated,
            "risk": None if risk is None else risk.rating,
            "risk_why": None if risk is None else risk.why,
        }


def _check_plan(tree: DesignTree, report: Report) -> None:
    """What the build cannot measure but a design must say: what it is for, what each piece does,
    and how each piece gets made. Each gap is a `--` line, so the agent reports it and fills it in."""

    def gap(check_id: str, subject: str, detail: str) -> None:
        report.checks.append(Check(check_id, "plan", subject, "not_checked", detail))

    if not tree.spec.purpose:
        gap("purpose", tree.spec.id, "no `purpose` in design.yaml: say what the design is for and what does the work")
    if tree.spec.question:
        gap("question", tree.spec.id, f"waiting on the person's answer: {tree.spec.question}")
    for node in tree.walk():
        spec = node.spec
        if spec.source is None or spec.material is None:
            continue
        if not spec.purpose:
            gap(f"purpose:{spec.id}", spec.id, f"no `purpose`: say what {spec.id} does in the design")
        material = spec.material
        made = material.made or ("print" if _PRINTABLE.search(material.name) else None)
        if made is None:
            gap(
                f"made:{spec.id}",
                spec.id,
                f"{material.name} cannot be printed at home: set `made: buy` for a bought part, `made: workshop` "
                "if it needs machining or casting, or choose a print material such as PLA or PETG",
            )
        elif made == "workshop":
            gap(f"made:{spec.id}", spec.id, f"made from {material.name} in a workshop, not on a home printer")


def _check_attachments(tree: DesignTree, report: Report) -> None:
    """Each hinge a library servo drives needs a real path from the servo to what moves: a horn
    whose spline meshes with the servo's (that carries the turn), its centre screw (that keeps it
    on), and every moving piece screwed to the horn. Touching faces or a hinge line are no path.
    The motion, clearance and torque checks run apart from this one."""
    nodes = tree.by_id()
    rows = {check.id: check for check in report.checks}
    records = {record["id"]: record for record in report.joints}
    connections = tree.spec.connections

    def screwed(connection: Connection) -> Check | None:
        """Why the connection's screws do not hold, as its failing check; None when they do."""
        row = rows.get(f"fasten:{connection.id}")
        return row if row is not None and row.status != "pass" else None

    for connection in connections:
        drive = connection.hinge.drive if connection.hinge else None
        servo = nodes[drive.part].spec if drive is not None and drive.part is not None else None
        if servo is None or servo.bought is None or not servo.bought.catalog.startswith("servo/"):
            continue
        record = records.get(connection.id)
        moves = [piece for piece in (record["moves"] if record else []) if piece != servo.id]
        splines = {f"{servo.id}.{mount.id}": mount for mount in servo.interfaces if mount.spline_teeth}
        coupling = next((other for other in connections if other.a and set(other.ends) & set(splines)), None)
        gaps: list[str] = []
        if coupling is None:
            what = ", ".join(moves) or "what moves"
            fresh = "" if splines else f" This copy of {servo.id} has no spline interface: add it again from the library."
            gaps.append(
                f"no torque path: nothing meshes with {servo.id}'s output spline, so {what} only touches the shaft. "
                f"Add its horn (`tcad parts`) and bolt the horn's `hub` to `{next(iter(splines), servo.id + '.output')}`.{fresh}"
            )
            gaps.append(f"nothing keeps {what} on the shaft: the horn's centre screw (`fasten`) holds it")
        else:
            servo_end = next(end for end in coupling.ends if end in splines)
            horn_end = next(end for end in coupling.ends if end != servo_end)
            horn = horn_end.partition(".")[0]
            joined = rows.get(f"connection:{coupling.id}")
            if joined is not None and joined.status != "pass":
                gaps.append(f"no torque path: {horn} does not sit on the spline ({joined.detail})")
            if coupling.fasten is None:
                gaps.append(f"nothing holds {horn} on the spline: add its centre screw, `fasten: {{ screw: M3 }}` (M2 on a micro servo), to {coupling.id}")
            elif (failed := screwed(coupling)) is not None:
                gaps.append(f"the centre screw does not hold {horn} on: {failed.detail}")
            if coupling.id != connection.id:
                gaps.append(f"the hinge is on {connection.id}, not on {coupling.id}, where the servo turns {horn}: move the hinge there")
            else:
                reached = {horn}
                grew = True
                while grew:
                    grew = False
                    for other in connections:
                        if other is coupling or not other.a or other.fasten is None or screwed(other) is not None:
                            continue
                        first, second = other.pieces
                        if (first in reached) != (second in reached):
                            reached |= {first, second}
                            grew = True
                held = {inner.spec.id for piece in reached for inner in nodes[piece].walk()}
                for piece in moves:
                    if piece in held:
                        continue
                    link = next((other for other in connections if piece in other.pieces and set(other.pieces) & held and other is not coupling), None)
                    if link is None:
                        gaps.append(f"{piece} moves with the hinge but nothing joins it to {horn}: bolt it to {horn}'s `arms` with `fasten`")
                    elif not link.a:
                        gaps.append(f"{piece} only rests on {horn} ({link.id}): bolt it to {horn}'s `arms` with `a`, `b` and `fasten`")
                    elif link.fasten is None:
                        gaps.append(f"{piece} is not secured to {horn}: {link.id} has no screws. Add `fasten: {{ screw: M2 }}`")
                    else:
                        gaps.append(f"{piece} is not secured to {horn}: {screwed(link).detail}")  # type: ignore[union-attr]
        subject = f"{servo.id} -> {', '.join(moves) or '?'}"
        if gaps:
            detail = "; ".join(gap.rstrip(".") for gap in gaps)
            report.checks.append(Check(f"attachment:{connection.id}", "attachment", subject, "fail", detail))
            if record is not None:
                record["attachment"] = detail
        else:
            path = " -> ".join([servo.id, horn, *[piece for piece in moves if piece != horn]])  # type: ignore[possibly-undefined]
            report.checks.append(
                Check(f"attachment:{connection.id}", "attachment", subject, "pass",
                      f"{path}: the splines mesh, the centre screw holds the horn on, and everything that moves is screwed to it")
            )


def _running_work(connection: Connection, gravity: float | None, rated: float | None) -> tuple[str, str, str]:
    """Screen a steady opposing load at the worst sampled gravity pose using linear drive v1."""
    joint = connection.hinge or connection.slide
    assert joint and joint.drive and joint.working
    drive, work = joint.drive, joint.working
    need, stall, speed, free = work.needs, drive.gives, work.speed, drive.speed
    assert need is not None and stall is not None
    unit, rate = ("N mm", "deg/s") if connection.hinge else ("N", "mm/s")
    name = drive.name or "the drive"
    unknown = f"Running effort under {work.against} is unverified."
    known_speed = speed is not None and free is not None and all(map(math.isfinite, (speed, free)))
    rate_for_loss = speed if speed is not None and math.isfinite(speed) else 0
    if isinstance(joint, Hinge):
        loss = (joint.friction_n_mm or 0) + (joint.damping_n_mm_s_per_rad or 0) * math.radians(rate_for_loss)
    else:
        loss = (joint.friction_n or 0) + (joint.damping_n_s_per_mm or 0) * rate_for_loss
    available = stall * max(0, (free - speed) / free) if known_speed else stall
    if rated is not None:
        available = min(available, rated)
    demand = need + (gravity or 0) + loss
    required = drive.safety_factor * demand
    detail = (f"{work.against} takes {need:g} {unit} ({work.basis}), plus "
              f"{gravity:g} for peak opposing gravity and {loss:g} for joint resistance. "
              if gravity is not None else f"External load and joint resistance need at least {demand:g} {unit}. ")
    point = f"At {speed:g} {rate}, linear drive v1 limits {name} to" if known_speed else f"{name} can supply at most"
    detail += (f"{point} {available:g} {unit}"
               + (f" including the {rated:g} {unit} continuous cap" if rated is not None else "")
               + f". A safety factor of {drive.safety_factor:g} requires {required:g} {unit}.")
    if demand > available or ((rated is not None or work.measured) and required > available):
        return "fail", detail, f"{name} cannot meet the load and speed together under {work.against}."
    if not known_speed:
        return "not_checked", detail + " Give both the working speed and the drive's no-load speed.", unknown
    if rated is None:
        return "not_checked", detail + " A motor cannot run at stall. Supply a continuous rating.", unknown
    if gravity is None:
        return "not_checked", detail + " Gravity load is unknown.", unknown
    if isinstance(joint, Hinge) and joint.bearing and joint.bearing.friction_coefficient:
        return "not_checked", detail + " Bearing drag under the working load is unknown.", unknown
    if not work.measured:
        return "not_checked", detail + " Measure the working load on the real mechanism.", unknown
    return "pass", detail, ""


def _check_work(tree: DesignTree, report: Report) -> None:
    """What each driven joint must do while it works, against what its drive can keep up.
    A paddle can need nothing to hold still and a lot to turn through
    dough. A stall or holding torque is never taken as a running torque. Each joint's record
    gains what the viewer needs to explain it, and the report its plain-words summary."""
    nodes = tree.by_id()
    rows = {check.id: check for check in report.checks}
    records = {record["id"]: record for record in report.joints}
    for connection in tree.spec.connections:
        spec = connection.hinge or connection.slide
        record = records.get(connection.id)
        if spec is None or record is None:
            continue
        kind = "hinge" if connection.hinge else "slide"
        piece = nodes[record["piece"]].spec.name
        drive = spec.drive
        bought = nodes[drive.part].spec.bought if drive is not None and drive.part is not None else None
        about = piece_of(connection.hinge.about) if connection.hinge and connection.hinge.about else None
        full = kind == "hinge" and record["range"][1] - record["range"][0] >= 360
        motion = rows.get(f"motion:{connection.id}")
        record.update(
            gearbox_ratio=bought.gearbox_ratio if bought else None,
            # The piece whose shaft the joint turns on, when that is not the drive's own.
            via=about if drive is not None and drive.part is not None and about not in (None, drive.part) else None,
            full_turn=full,
            motion=motion.status if motion else None,
            work=None,
        )
        fit = rows.get(f"slide_fit:{connection.id}")
        retention = rows.get(f"{kind}_retention:{connection.id}")
        issues = [row.detail for row in (fit, retention) if row and row.status != "pass"]
        if issues:
            report.open.extend(f"{piece}: {detail}" for detail in issues)
        elif motion is not None and motion.status == "pass":
            line = f"{piece} clears other pieces at the sampled positions with other joints at rest."
            report.summary.append(line[0].upper() + line[1:])
        if drive:
            effort = drive.torque_n_mm if connection.hinge else drive.force_n
            friction = spec.friction_n_mm if connection.hinge else spec.friction_n
            if effort is not None and friction is not None and effort <= friction:
                report.open.append(
                    f"{connection.id}: rated drive effort cannot overcome joint friction alone. "
                    "Verify breakaway under the actual load before approving motion."
                )
            elif effort and friction and record["needs"] is not None and effort <= record["needs"] + friction:
                report.open.append(
                    f"{connection.id}: drive effort cannot overcome joint friction and peak opposing gravity together."
                )
        if drive is None or (spec.working is None and not full):
            continue
        working = spec.working
        unit, word = ("N mm", "Torque") if kind == "hinge" else ("N", "Force")
        name = drive.name or "the drive"
        if working is None:
            status = "not_checked"
            detail = (
                f"what {piece} works against while it turns is not said: stirring, cutting or rolling takes torque that "
                "holding it against gravity does not show. Write `working:` with what it turns against, how fast, the "
                "torque that takes and where that number comes from"
            )
            open_ = f"What {piece} works against while it turns is not known, so {name} is not checked for the job."
        else:
            need, against, basis = working.needs, working.against, working.basis
            rated = bought.rated_torque_n_mm if bought is not None and kind == "hinge" else None
            if working.speed is not None and drive.speed is not None and working.speed > drive.speed:
                status = "fail"
                detail = f"{piece} must move at {working.speed:g} but {name} manages {drive.speed:g} with no load (degrees or mm a second)"
                open_ = f"{name} is too slow for {against}."
            elif need is None:
                status = "not_checked"
                detail = f"{word.lower()} under {against} is not known yet: {basis}. Until it is, {name} is a provisional choice"
                open_ = f"{word} under {against} is unverified."
            elif drive.gives is None:
                status = "not_checked"
                detail = f"{against} takes about {need:g} {unit} ({basis}); {name} has no {word.lower()} number to compare"
                open_ = f"{word} under {against} is unverified."
            elif need >= drive.gives:
                status = "fail"
                detail = (
                    f"{against} takes about {need:g} {unit} ({basis}); {name} gives {drive.gives:g} {unit} even at stall. "
                    "Choose a stronger motor or more gear reduction"
                )
                open_ = f"{word} under {against} is more than {name} gives."
            else:
                status, detail, open_ = _running_work(connection, record["needs"], rated)
        report.checks.append(Check(f"work:{connection.id}", "work", f"{connection.id} ({kind})", status, detail))
        record["work"] = {"against": working.against if working else None, "status": status}
        if open_:
            report.open.append(open_[0].upper() + open_[1:])


def _unchecked(tree: DesignTree) -> list[str]:
    """What no check here looks at for this design: strength, wear and heat always, and what its
    drives leave out. From the design files alone, so a build that stops early still lists it."""
    lines = [
        ("Strength outside the specified single-piece linear load cases, including joint failure and buckling."
         if tree.spec.structural_cases else "Strength (whether any piece breaks, bends or comes loose under its loads)."),
        "Wear (how the pieces wear or loosen with use).",
        "Heat (how warm anything gets, and what that does to the pieces).",
    ]
    nodes = tree.by_id()
    joints = [(connection, connection.hinge or connection.slide) for connection in tree.spec.connections if connection.hinge or connection.slide]
    for connection, joint in joints:
        drive = joint.drive
        if drive is None:
            continue
        name = f"{drive.name or 'drive'} on {connection.id}"
        if connection.hinge and not connection.hinge.about and connection.hinge.max_axial_play_mm is None:
            lines.append(f"Axial capture of {connection.id}. A driven axis alone cannot establish how the part stays on. "
                         "Model the retainer and declare hinge.max_axial_play_mm to test it.")
        if drive.part is None:
            lines.append(
                f"The {name}, which is named in words, not chosen from the parts library: its numbers are taken as written, "
                f"and how it is mounted and how it moves {connection.moving} are not checked."
            )
        elif not nodes[drive.part].spec.bought.catalog.startswith("servo/"):  # type: ignore[union-attr]
            lines.append(f"How {drive.part} is coupled to {connection.moving} ({connection.id}).")
        full = connection.hinge is not None and connection.hinge.range_deg[1] - connection.hinge.range_deg[0] >= 360
        if joint.working is None and not full:
            lines.append(
                f"The running {'torque' if connection.hinge else 'force'} of the {name}: nothing says what it works against "
                f"while it moves, so only holding {connection.moving} still against gravity is checked."
            )
    if any(joint.drive for _, joint in joints):
        lines.append("Friction, and the effort to start and stop (drives are checked for holding still against gravity only).")
    if _uses_cycle_check(tree):
        lines.append("Loaded gear engagement, impact forces, running fits and real pin retention during the cycle.")
    elif len(joints) > 1:
        lines.append("Continuous coordinated motion between samples, including simultaneous impacts and dynamic loads.")
    return lines


# Criteria with a default: leaving one out is the same as writing the default.
_CRITERION_DEFAULTS: dict[str, object] = {
    "clearance_mm": Hinge.model_fields["clearance_mm"].default,
    "safety_factor": Drive.model_fields["safety_factor"].default,
    "printer_bed_mm": list(Design.model_fields["printer_bed_mm"].default),
    "working.measured": Working.model_fields["measured"].default,
}


def criteria(tree: DesignTree) -> dict[str, object]:
    """Everything the design is judged against, as opposed to the design itself: requirements,
    budgets, the printer, each piece's harm and difficulty ratings, and each joint's clearance,
    safety factor, carried mass and the work it must do. Geometry, materials, parts, drives,
    ordinary placements and joint ranges are the design. A trial payload's support and starting
    placement are part of its test conditions. Keys name each
    criterion in words; one left at its default is left out."""
    found: dict[str, object] = {f"requirement {requirement.id}": requirement.model_dump(mode="json", exclude_none=True) for requirement in tree.spec.requirements}

    # Absence is part of the experiment. Adding the first assist can turn a failed lift into a pass.
    found["simulation inputs"] = tree.spec.simulation_inputs()
    found["base support"] = {"mounted": tree.spec.mounted}
    payloads = {}
    found["attached payloads"] = payloads
    targets = {r.scenario.piece for r in tree.spec.requirements if r.scenario}
    found["payload placements"] = {
        c.id: c.model_dump(mode="json", exclude_none=True, include={
            "put", "onto", "contact", "offset_mm", "turn_deg", "put_at_mm", "onto_at_mm",
        })
        for c in tree.spec.connections
        if c.contact or (c.put and not c.hinge and not c.slide and c.moving in targets)
    }
    for case in tree.spec.structural_cases:
        found[f"structural case {case.id}"] = case.model_dump(mode="json", by_alias=True, exclude_none=True)

    def budgets(owner: str, limits: Budgets) -> None:
        found.update({f"{metric} budget of {owner}": value for metric, value in limits.model_dump(mode="json", exclude_none=True).items()})

    budgets("the design", tree.spec.budgets)
    if network := tree.spec.shaft_network:
        found["shaft network input"] = network.input
        found["shaft network drive"] = network.drive.model_dump()
        if network.motor:
            found["shaft network motor"] = network.motor.model_dump()
        if network.travel_control:
            found["shaft network travel control"] = network.travel_control.model_dump()
        if network.input_shaft:
            found["shaft network input shaft"] = network.input_shaft.model_dump()
        for span in network.spans:
            found[f"shaft span on {span.shaft}"] = span.model_dump()
        for edge in network.edges:
            found[f"shaft drive to {edge.target}"] = edge.model_dump(exclude_none=True)
        for branch in network.branches:
            found[f"shaft load on {branch.shaft}"] = branch.model_dump(exclude_none=True)
        for link in network.couplings:
            found[f"shaft coupling to {link.joint}"] = link.model_dump(exclude_none=True)
        for link in network.linkages:
            found[f"shaft linkage to {link.follower}"] = link.model_dump()
    if tree.spec.transmission:
        transmission = tree.spec.transmission
        found["transmission output load N mm"] = transmission.drive.load_n_mm
        if transmission.coupling:
            found["transmission joint"] = transmission.coupling.joint
        for name in ("allowable_tension_n", "allowable_thrust_n", "travel_mm"):
            if getattr(transmission, name, None) is not None:
                found[f"transmission {name}"] = getattr(transmission, name)
    if tree.spec.gear_train:
        train = tree.spec.gear_train
        if train.coupling:
            found["gear output coupling"] = train.coupling.model_dump(exclude_none=True, exclude={"fixed_rack"} if not train.coupling.fixed_rack else set())
        if train.drive:
            found["gear output load N mm"] = train.drive.load_n_mm
        if isinstance(train, CompoundSpec) and train.branches:
            for branch in train.branches:
                found[f"gear branch on {branch.shaft}"] = branch.model_dump(mode="json", exclude_none=True)
        for mesh, rating in train.bending.items():
            found[f"gear bending {mesh}"] = rating.model_dump()
    found["printer_bed_mm"] = list(tree.spec.printer_bed_mm)
    for node in tree.walk():
        spec = node.spec
        budgets(spec.id, spec.budgets)
        axial = spec.model_dump(mode="json", include={"axial_play", "width_tolerance_mm", "stop_face_tolerance_mm"}, exclude_none=True)
        if axial:
            found[f"axial stack on {spec.id}"] = axial
        if spec.risk:
            found[f"risk of {spec.id}"] = spec.risk.rating
        if spec.difficulty:
            found[f"difficulty of {spec.id}"] = spec.difficulty.rating
    bound_motion = bool(tree.spec.shaft_network and tree.spec.shaft_network.couplings) or any(
        r.metric in MOTION_METRICS for r in tree.spec.requirements)
    checked_joints = {test.joint for r in tree.spec.requirements for test in (r.gate, r.pin_lock) if test}
    checked_joints.update(r.insertion.open_joint for r in tree.spec.requirements if r.insertion and r.insertion.open_joint)
    for connection in tree.spec.connections:
        if connection.fasten:
            limits = connection.fasten.model_dump(include={"min_protrusion_mm", "max_protrusion_mm"}, exclude_none=True)
            if limits:
                found[f"screw protrusion on {connection.id}"] = {"a": connection.a, "b": connection.b, **limits}
        joint = connection.hinge or connection.slide
        if joint is None:
            continue
        if bound_motion or connection.id in checked_joints or (connection.hinge and connection.hinge.max_axial_play_mm is not None):
            found[f"motion on {connection.id}"] = {
                "moving": connection.moving, "fixed": connection.still, "axis": list(joint.axis) if joint.axis else None,
                "range_mm" if connection.slide else "range_deg": list(joint.range_mm if connection.slide else joint.range_deg),
            }
        found[f"clearance_mm on {connection.id}"] = joint.clearance_mm
        if connection.hinge and connection.hinge.max_axial_play_mm is not None:
            found[f"max_axial_play_mm on {connection.id}"] = connection.hinge.max_axial_play_mm
        if connection.slide and connection.slide.running_clearance_mm is not None:
            found[f"running_clearance_mm on {connection.id}"] = connection.slide.running_clearance_mm
        if connection.slide and connection.slide.retention:
            found[f"retention on {connection.id}"] = {
                **connection.slide.retention.model_dump(mode="json"),
                "travel_mm": list(connection.slide.range_mm),
                "axis": list(connection.slide.axis),
                "moving": connection.moving, "guide": connection.still,
            }
        if joint.drive:
            found[f"safety_factor on {connection.id}"] = joint.drive.safety_factor
        if joint.load:
            found[f"load mass_g on {connection.id}"] = joint.load.mass_g
            payloads[connection.id] = {"piece": connection.moving, "at_mm": list(joint.load.at_mm)}
        if joint.working:
            found.update({f"working.{name} on {connection.id}": value for name, value in joint.working.model_dump(mode="json", exclude_none=True).items()})
    return {key: value for key, value in found.items() if value != _CRITERION_DEFAULTS.get(key.split(" ", 1)[0])}


def fingerprint(judged: dict[str, object]) -> str:
    """`requirements_sha256`: the same for 60 and 60.0 and in any key order."""
    return hashlib.sha256(json.dumps(judged, sort_keys=True).encode()).hexdigest()


def _drift(reference: dict[str, object], judged: dict[str, object]) -> tuple[list[str], dict[str, object]]:
    """What changed or went away since the reference, in words, and the reference to keep. A
    criterion that is new and has no default only adds to what is judged, so it joins the
    reference; a change, or a new one looser than its default, stays out until it is adopted."""
    changes: list[str] = []
    kept = dict(reference)
    for key in sorted(reference.keys() | judged.keys()):
        default = _CRITERION_DEFAULTS.get(key.split(" ", 1)[0])
        before, after = reference.get(key, default), judged.get(key, default)
        if (before is None and key in ("simulation inputs", "base support", "attached payloads", "payload placements",
                                      "shaft network travel control") and after and after != {"mounted": None}):
            # Older objective records cannot vouch for a clamp, load point or previously absent input.
            changes.append(f"{key} added")
        elif before is None:
            kept[key] = after
        elif before != after:
            numbers = all(type(value) in (int, float) for value in (before, after))
            changes.append(f"{key} {'removed' if after is None else f'{before:g} to {after:g}' if numbers else 'changed'}")
    return changes, kept


def objectives_changed(tree: DesignTree, last: dict) -> bool:
    """Whether a saved report was judged against other criteria than the design now has."""
    if last.get("requirements_sha256") != fingerprint(criteria(tree)):
        return True
    record = objectives.read(tree)
    return last.get("objective_stamp") != (objectives.stamp(tree, record) if record else None)


def _file_digest(path: Path) -> str | None:
    if not path.is_file() or path.is_symlink():
        return None
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def _stale_reason(tree: DesignTree, last: dict) -> str | None:
    from tcad.history import source_digest

    if last.get("design") != tree.spec.id:
        return "These results belong to a different design. Build again."
    model = tree.root / BUILD_DIR / "model.glb"
    # A failed rebuild can legitimately have no geometry. Keep its diagnostic visible.
    failed_without_model = last.get("verdict") == "failed" and last.get("model_sha256") is None and not model.exists()
    if not failed_without_model and (not last.get("model_sha256") or last["model_sha256"] != _file_digest(model)):
        return "The model is missing or differs from the checked geometry. Build again."
    if (not last.get("objectives_sha256")
            or last["objectives_sha256"] != _file_digest(tree.root / ".tcad" / "objectives.json")
            or objectives_changed(tree, last)):
        return _STALE
    if last.get("source_sha256") != source_digest(tree):
        return "Design files changed or the build lacks a source fingerprint. Build again to check this design."
    current, _ = physics_identity(any(r.scenario is not None for r in tree.spec.requirements),
                                  with_structures=bool(tree.spec.structural_cases))
    if last.get("physics_sha256") != current:
        return "The verification engine changed or its fingerprint is missing. Rebuild to refresh the results."
    return None


def stale(tree: DesignTree, last: dict) -> bool:
    return _stale_reason(tree, last) is not None


def _motion_brief(row: dict) -> dict:
    """Expose the scored criteria at each rate, without mixing in hypothetical probes."""
    scenario = row["scenario"]
    targets = {**scenario, "mass_g": scenario["min_mass_g"], "min_hold_mm": row["min"],
               "peak_mm": row["min"], "require_contact": 0}
    trials = []
    for run in (row, row.get("refinement", {})):
        if not run.get("criteria") or run.get("model_sha256") != row.get("model_sha256"):
            continue
        values = run["measurement"]
        metrics = []
        for key, passed in run["criteria"].items():
            if key == "require_contact":
                actual = values["unsupported_steps"]
            elif key == "max_base_tilt_deg" and "base_tilt" in values:
                actual = values["base_tilt"]["max_deg"]
            else:
                actual = values[key]
            metrics.append({"key": key, "value": actual, "limit": targets[key], "passed": passed})
        trial = {"hz": run["step_hz"], "metrics": metrics}
        if "timeline" in run:
            trial["timeline"] = run["timeline"]
        trials.append(trial)
    return {**{key: row[key] for key in ("id", "statement", "status", "detail")},
            "assumptions": row.get("assumptions", []), "trials": trials}


def write_brief(tree: DesignTree, listed: list[dict] | None = None) -> None:
    """What the model pane shows about a design, with or without geometry: its name, what it is
    for, the question still waiting on the person, what the last build showed, if any, and the
    planning questions in force (from `listed`, the checklist's items). A build judged against
    criteria the design no longer has shows no verdict."""
    listed = checklist.items() if listed is None else listed
    out = tree.root / BUILD_DIR
    out.mkdir(exist_ok=True)
    path = out / "report.json"
    report_bytes = path.read_bytes() if path.is_file() else None
    last = json.loads(report_bytes) if report_bytes is not None else None
    warning = _stale_reason(tree, last) if last is not None else None
    current = None if warning else last
    results = []
    mass = None
    if current is not None:
        def add(label: str, row: dict) -> None:
            results.append({"label": label, "status": row["status"], "detail": row["detail"]})

        mass_ids = {r.id for r in tree.spec.requirements if r.metric == "mass_g"}
        for row in current.get("requirements", []):
            add(row["statement"], row)
            if row["id"] in mass_ids:
                mass = row.get("value")
        limits = {"mass_g": "Mass", "cost_usd": "Cost", "power_w": "Power",
                  "envelope_x_mm": "Width", "envelope_y_mm": "Depth", "envelope_z_mm": "Height"}
        for row in current.get("budgets", []):
            name = row["subject"].replace("_", " ")
            add(f"{limits.get(row['metric'], row['metric'])} limit for {name}", row)
            if row["subject"] == tree.spec.id and row["metric"] == "mass_g" and tree.spec.budgets.mass_g is not None:
                mass = row.get("value")
        labels = {"stand": "Balance", "rebuild": "Geometry", "make": "Manufacturing",
                  "fasten": "Fasteners", "yield": "Yield strength", "stable_id": "Surface identity"}
        for row in current.get("checks", []):
            kind = labels.get(row["kind"], row["kind"].replace("_", " ").capitalize())
            add(f"{kind} ({row['subject'].replace('_', ' ')})", row)
            if row["kind"] in {"gear_contact", "gear_drive", "gear_geometry", "cycle_collision", "tooth_bending", "transmission"}:
                results[-1]["group"] = "gears"
    brief = {
        "source_sha256": current.get("source_sha256") if current else None,
        "report_sha256": hashlib.sha256(report_bytes).hexdigest() if current and report_bytes else None,
        "simulations": [_motion_brief(r) for r in current.get("requirements", [])
                        if r.get("scenario")] if current else [],
        "calibration": current.get("calibration", {}) if current else {},
        "input_bounds": {r["id"]: r["input_bounds"] for r in current.get("requirements", [])
                         if r.get("input_bounds")} if current else {},
        "input_sensitivity": {r["id"]: r["input_sensitivity"] for r in current.get("requirements", [])
                              if r.get("input_sensitivity")} if current else {},
        "results": results,
        "mass_g": current.get("mass_g", mass) if current is not None else None,
        "name": tree.spec.name,
        "purpose": tree.spec.purpose,
        "question": tree.spec.question,
        "built": last is not None,
        "ok": None if current is None else current["ok"],
        "verdict": None if current is None else verification_status(current),
        "summary": [] if current is None else current.get("summary", []),
        "open": [warning] if warning else [] if current is None else current.get("open", []),
        "not_checked": [] if current is None else current.get("not_checked", []),
        "checklist": [item["id"] for item in listed if item["section"] == "plan" and item["on"]],
    }
    (out / "brief.json").write_text(json.dumps(brief, indent=2), encoding="utf-8")


_STALE = "What this design is judged against changed after its last build, so that build's verdict no longer applies. Build it again."


def _check_structures(tree: DesignTree, built: dict[str, Built], report: Report, out: Path) -> None:
    from tcad.automatic import STRESS, evaluate, simulate

    for case in tree.spec.structural_cases:
        evidence = simulate(case, built[case.piece].part, out)
        report.structural_cases[case.id] = evidence
        screen = evaluate(evidence, STRESS, case.study.material.yield_strength_mpa, yield_limit=True)
        report.checks.append(Check(f"yield:{case.id}", "yield", case.piece, screen["status"], screen["detail"]))
        if screen["status"] != "pass":
            report.open.append(f"{case.id} yield screen: {screen['detail']}")


def _check_openings(tree: DesignTree, built: dict[str, Built], report: Report) -> None:
    measured = {}
    assigned = set()
    for requirement in tree.spec.requirements:
        target = requirement.bore or requirement.slot
        if target is None:
            continue
        from tcad.bore import BoreMismatch, measure

        item = built[target.piece]
        row = {**requirement.model_dump(mode="json", exclude_none=True), "status": "not_checked",
               "value": None, "evidence": {"method": "cad_geometry", "physically_validated": False}}
        report.requirements.append(row)
        if item.part is None:
            row["detail"] = "No rebuilt solid for " + item.id
            continue
        try:
            if requirement.slot:
                from tcad.slot import measure_slot

                actual, face = measure_slot(item.part, requirement.slot)
            else:
                actual, face = measure(item.part, target)
        except BoreMismatch as error:
            row.update(status="fail", detail=str(error))
            continue
        except ValueError as error:
            row["detail"] = str(error)
            continue
        center = tuple(actual[key] for key in ("x_mm", "y_mm", "z_mm"))
        offset = math.dist(center, target.center_mm)
        if requirement.bore:
            measured[target.piece, target.tag] = center[:2]
            dimensions = ("diameter_mm", "depth_mm")
        else:
            dimensions = ("length_mm", "width_mm", "depth_mm")
        error_mm = max(offset, target.min_floor_mm - actual["floor_mm"],
                       *(abs(actual[key] - getattr(target, key)) for key in dimensions))
        row["evidence"]["measured"] = actual
        assert requirement.max is not None
        sizes = ", ".join(f"{key[:-3]} {actual[key]:g} mm (target {getattr(target, key):g})"
                          for key in dimensions)
        row.update(value=error_mm, status="pass" if error_mm <= requirement.max + 1e-7 else "fail",
                   detail=(f"{sizes}, floor {actual['floor_mm']:g} mm (minimum {target.min_floor_mm:g}), "
                           f"center offset {offset:.4g} mm, tolerance {requirement.max:g} mm"))
        if requirement.bore and requirement.bore.fit:
            fit = requirement.bore.fit
            assert requirement.bore.shank_mm is not None
            nominal = actual["diameter_mm"] - requirement.bore.shank_mm
            spread = fit.bore_tolerance_mm + fit.shaft_tolerance_mm
            low, high = nominal - spread, nominal + spread
            row["evidence"]["diametral_clearance_mm"] = {"min": low, "max": high}
            if fit.shaft_position_mm is not None and fit.bore_position_mm is not None:
                eccentricity = (math.dist(center[:2], target.center_mm[:2])
                                + fit.shaft_position_mm + fit.bore_position_mm)
                low -= 2 * eccentricity
                high += 2 * eccentricity
                row["evidence"]["fixed_axis_radial_gap_mm"] = {"min": low / 2, "max": high / 2}
                row["detail"] += f", worst axis offset {eccentricity:g} mm, equivalent diametral limits"
            row["detail"] += (f", clearance {low:g} to {high:g} mm "
                              f"(allowed {fit.min_clearance_mm:g} to {fit.max_clearance_mm:g} mm)")
            if low < fit.min_clearance_mm - 1e-7 or high > fit.max_clearance_mm + 1e-7:
                row["status"] = "fail"
        # Never transfer a missing socket's identity onto another socket.
        if face is None or offset > requirement.max + 1e-7:
            continue
        entity = next((e for e in item.entities if e.face.is_same(face)), None)
        if entity is None or id(entity) in assigned or any(e is not entity for e in item.tagged(target.tag)):
            row.update(status="fail", detail=f"Cannot uniquely assign face tag {target.tag}")
            continue
        elif entity.tag is None:
            entity.tag = target.tag
            entity.id = f"{item.id}/face:{target.tag}"
        elif entity.tag != target.tag and target.tag not in entity.aliases:
            entity.aliases.append(target.tag)
        assigned.add(id(entity))

    for requirement in tree.spec.requirements:
        pitch = requirement.pitch
        if not pitch:
            continue
        row = {**requirement.model_dump(mode="json", exclude_none=True), "status": "not_checked",
               "value": None, "evidence": {"method": "cad_geometry", "physically_validated": False}}
        report.requirements.append(row)
        distances = []
        for a, b in pitch.pairs:
            if (pitch.piece, a) not in measured or (pitch.piece, b) not in measured:
                row["detail"] = f"Cannot measure pitch between {a} and {b}"
                break
            distances.append(math.dist(measured[pitch.piece, a], measured[pitch.piece, b]))
        else:
            worst = max(range(len(distances)), key=lambda i: abs(distances[i] - pitch.pitch_mm))
            error_mm = abs(distances[worst] - pitch.pitch_mm)
            a, b = pitch.pairs[worst]
            assert requirement.max is not None
            row["evidence"]["distances_mm"] = distances
            row.update(value=error_mm, status="pass" if error_mm <= requirement.max + 1e-7 else "fail",
                       detail=(f"{len(distances)} spacings, worst pair {a} to {b}: {distances[worst]:g} mm "
                               f"(target {pitch.pitch_mm:g}, tolerance {requirement.max:g} mm)"))


def _check_requirements(tree: DesignTree, built: dict[str, Built], metrics: dict[str, float | None],
                        report: Report, joints: list[Joint]) -> None:
    from tcad.gate import check_gate
    from tcad.pin_lock import check_pin_lock
    from tcad.operating import check_dimension, operating_envelope

    spec = tree.spec
    motion = None
    declared = {c.id for c in spec.connections if c.slide or c.hinge}
    unsupported = spec.shaft_network is not None or declared != {j.id for j in joints} or any(
        t and t.coupling for t in (spec.gear_train, spec.transmission)
    )
    for requirement in spec.requirements:
        if requirement.metric in MOTION_METRICS or requirement.gate or requirement.pin_lock:
            if unsupported:
                row = dict(requirement.model_dump(exclude_none=True), status="not_checked", value=None, detail="Unplaced or coupled motion")
            elif requirement.pin_lock:
                row = check_pin_lock(requirement, tree, built, joints, report.checks)
            elif requirement.gate:
                row = check_gate(requirement, tree, built, joints)
            else:
                if motion is None:
                    motion = operating_envelope(built, joints)
                row = check_dimension(requirement, motion)
            report.requirements.append(row)
            lines = report.summary if row["status"] == "pass" else report.open
            lines.append(f"{requirement.id}: {row['detail']}")
            continue
        if requirement.connector:
            from tcad.connector import check_connector

            row = check_connector(requirement, tree, built)
            report.requirements.append(row)
            lines = report.summary if row["status"] == "pass" else report.open
            lines.append(f"{requirement.id}: {row['detail']}")
            continue
        if requirement.insertion:
            from tcad.access import check_insertion

            insertion = check_insertion(requirement, built, [] if unsupported else joints)
            report.requirements.append(insertion)
            lines = report.summary if insertion["status"] == "pass" else report.open
            lines.append(f"{requirement.id}: {insertion['detail']}")
            continue
        if requirement.bore or requirement.slot or requirement.pitch:
            continue
        if requirement.structural_case is not None:
            from tcad.automatic import RELATIVE_LIMIT, STRESS, evaluate, linearization_issue

            evidence = report.structural_cases[requirement.structural_case]
            assert requirement.max is not None
            outcome = evaluate(evidence, requirement.metric, requirement.max)
            if outcome["status"] == "pass":
                # Uniform force scaling is exact for these fixed-support linear elastic solves.
                factor = 1.1
                value = factor * outcome["value"]
                peak = factor * max(t[STRESS] for t in evidence["trials"])
                issue = linearization_issue(evidence, factor)
                elastic = peak < evidence["study"]["material"]["yield_strength_mpa"]
                outcome["input_sensitivity"] = [{
                    "parameter": "applied_force", "factor": factor, "value": value,
                    "status": "not_checked" if issue or not elastic else "pass" if value <= requirement.max else "fail",
                    "detail": issue or f"{requirement.metric} {value:.6g}, limit {requirement.max:g}" if elastic
                              else "Linear estimate reaches yield",
                }]
            change = evidence.get("relative_change", {}).get(requirement.metric)
            report.requirements.append({
                **requirement.model_dump(exclude_none=True), **outcome,
                "evidence": {"method": "mesh_refinement", "physically_validated": False,
                             "within_tolerance": None if change is None else change <= RELATIVE_LIMIT},
            })
            line = f"{requirement.id} ({requirement.structural_case}): {outcome['detail']}"
            if outcome["status"] == "pass":
                report.summary.append(line)
            else:
                report.open.append(line)
            continue
        if requirement.scenario is not None:
            row, open_ = check_lift(tree, requirement, tree.root / BUILD_DIR / "model.glb")
            sensitivity = row.get("height_sensitivity", {})
            row["evidence"] = {"method": "time_step_refinement", "physically_validated": False,
                               "within_tolerance": sensitivity.get("within_tolerance")}
            report.requirements.append(row)
            if open_ and open_ not in report.open:
                report.open.append(open_)
            continue
        value = metrics.get(requirement.metric)
        if value is None:
            unknown = "not worked out, because a piece did not rebuild" if requirement.metric in metrics else f"nothing computes '{requirement.metric}' yet"
            if requirement.metric == "loaded_gear_revolutions":
                unknown = "ideal pitch checks do not verify loaded tooth behavior over a full revolution"
            status, detail = "not_checked", unknown
        else:
            lower, upper = requirement.min, requirement.max
            if requirement.metric in ("envelope_x_mm", "envelope_y_mm", "envelope_z_mm"):
                # Subtracting the bounding box extrema can round an exact span by one float.
                if lower is not None:
                    lower = math.nextafter(lower, -math.inf)
                if upper is not None:
                    upper = math.nextafter(upper, math.inf)
            within = (upper is None or value <= upper) and (lower is None or value >= lower)
            status, detail = ("pass" if within else "fail"), f"{requirement.metric} = {value:.2f}"
        report.requirements.append(
            {"id": requirement.id, "statement": requirement.statement, "value": value, "status": status, "detail": detail,
             "evidence": {"method": "calculated" if value is not None else "unavailable", "physically_validated": False}}
        )


def _fingerprints(tree: DesignTree) -> dict[str, str]:
    prints: dict[str, str] = {}
    for node in tree.walk():
        digest = hashlib.sha256((node.directory / "subsystem.yaml").read_bytes())
        if node.spec.source:
            digest.update((node.directory / node.spec.source).read_bytes())
        prints[node.spec.id] = digest.hexdigest()
    return prints


def _propagate(tree: DesignTree, previous: dict, prints: dict[str, str], report: Report) -> None:
    """Mark what changed since the last run, and what it touches."""
    before = previous.get("fingerprints")
    if before is None:
        return
    report.changed = sorted(identifier for identifier, value in prints.items() if before.get(identifier) != value)
    stale: set[str] = set()
    for connection in tree.spec.connections:
        ends = set(connection.pieces)
        if ends & set(report.changed):
            stale |= ends
    for top in tree.subsystems:
        for node in top.walk():
            if any(child.spec.id in report.changed for child in node.walk()):
                stale.add(node.spec.id)
    report.stale = sorted(stale - set(report.changed))


def _rounded(values: Vec) -> list[float]:
    return [round(value, 6) + 0.0 for value in values]


def _export(tree: DesignTree, built: dict[str, Built], out: Path, joints: list[dict], pieces: dict[str, dict],
            report: Report | None = None) -> list[dict]:
    records: list[dict] = []
    meshes: list[PartMesh] = []
    shapes: dict[int, Mesh] = {}
    loose = {c.moving: c.still for c in tree.spec.connections if c.contact}
    for index, item in enumerate(item for item in built.values() if item.part is not None):
        # Mass and centre as the budgets and the drive check take them, so a physics view agrees.
        mass, centre = _mass(item), _centre(item)
        assert item.part is not None and centre is not None and mass is not None
        points = [(joint.load.mass_g, joint.load.at_mm) for c in tree.spec.connections
                  for joint in (c.hinge, c.slide) if joint and joint.load and c.moving == item.id]
        for grams, point in points:
            centre = _scale(_add(_scale(centre, mass), _scale(point, grams)), 1 / (mass + grams))
            mass += grams
        inertia = inertia_g_mm2(centre, [
            (item.part, _own_mass(item)),
            *((f.shape.moved(f.pose), f.mass) for f in item.hardware),
        ], points)
        extras = {
            "subsystem": item.id,
            **({"material_name": item.node.spec.material.name} if item.node.spec.material else {}),
            **({"attached_points": [{"mass_g": g, "at_mm": p} for g, p in points]} if points else {}),
            **({"surface_friction": item.node.spec.surface_friction} if item.node.spec.surface_friction is not None else {}),
            **({"collision_hulls_mm": item.collision_hulls} if item.collision_hulls else {}),
            **({"inertia_g_mm2": inertia} if inertia is not None else {}),
            **({"contact": True, "support_id": loose[item.id]} if item.id in loose else {}),
            "mass_g": None if mass is None else round(mass, 6) + 0.0,
            "center_of_mass_mm": None if centre is None else _rounded(centre),
            # How it is made and the harm if it breaks, for the viewer to show on a click.
            **({"making": pieces[item.id]} if item.id in pieces else {}),
        }
        mesh = PartMesh(item.id, _matrix(item.world), _PALETTE[index % len(_PALETTE)], extras)
        for entity in item.entities:
            record = {**entity.record(), "subsystem": item.id}
            records.append(record)
            vertices, triangles = entity.face.tessellate(0.05, 0.2)
            mesh.faces.append(FaceMesh([xyz(vertex) for vertex in vertices], list(triangles), record))
        numbers: dict[tuple[str, str], int] = {}
        for fastener in item.hardware:
            if id(fastener.shape) not in shapes:
                vertices, triangles = fastener.shape.tessellate(0.05, 0.3)
                shapes[id(fastener.shape)] = Mesh([xyz(vertex) for vertex in vertices], list(triangles))
            number = numbers[fastener.connection, fastener.kind] = numbers.get((fastener.connection, fastener.kind), -1) + 1
            mesh.hardware.append(
                HardwareNode(
                    f"{fastener.connection}/{fastener.kind}[{number}]",
                    _matrix(fastener.pose),
                    shapes[id(fastener.shape)],
                    {"hardware": {"kind": fastener.kind, "size": fastener.size, "connection": fastener.connection}, "mass_g": round(fastener.mass, 6) + 0.0},
                )
            )
        meshes.append(mesh)
    metadata = {"design": tree.spec.id, "units": "mm", "joints": joints, "mounted": tree.spec.mounted}
    metadata.update(tree.spec.simulation_inputs())
    if tree.spec.shaft_network and report is not None:
        from tcad.shaft_network import bind_input_shaft, evaluate as evaluate_network
        preview = evaluate_network(tree.spec.shaft_network, built, {mesh.name: mesh.extras for mesh in meshes}, report)
        if _uses_cycle_check(tree):
            if preview:
                from tcad.cycle_check import check_cycle
                check_cycle(tree.spec.shaft_network, built, report)
                if obstruction := report.gears["cycle"].get("obstruction"):
                    preview["obstruction"] = obstruction
            else:
                report.checks.append(Check("cycle_collision", "cycle_collision", "shaft network",
                                           "not_checked", "Resolve the assembly and drive geometry before checking the cycle."))
        if preview:
            metadata["gear_train"] = bind_input_shaft(tree.spec.shaft_network, preview, report)
        elif tree.spec.shaft_network.couplings:
            # Prevent fallback to a plausible but disconnected passive mechanism.
            metadata["gear_train"] = {"kind": "mechanism_network", "invalid": True}
    if tree.spec.transmission and report is not None:
        from tcad.transmission import evaluate as evaluate_transmission
        preview = evaluate_transmission(tree.spec.transmission, built, {mesh.name: mesh.extras for mesh in meshes}, report)
        if preview:
            metadata["gear_train"] = preview
    if tree.spec.gear_train and report is not None:
        from tcad.gear_system import evaluate
        link = tree.spec.gear_train.coupling
        if link and link.fixed_rack:
            from tcad.rack import check_support
            check_support(tree, built, report, meshes)
        preview = evaluate(tree.spec.gear_train, built, {mesh.name: mesh.extras for mesh in meshes}, report)
        if preview:
            metadata["gear_train"] = preview
    write_glb(out / "model.glb", meshes, metadata)
    (out / "entities.json").write_text(json.dumps({"design": tree.spec.id, "entities": records}, indent=2), encoding="utf-8")
    return records


def run(root: Path, *, expect_requirements: str | None = None,
        expect_physics: str | None = None, rebuild: Rebuild | None = None,
        on_built: Callable[[dict[str, Built]], None] | None = None) -> tuple[Report, DesignTree]:
    """Build and check the design at `root`. `rebuild`, if given, is the process for its design
    code started early in `root`; whoever started it stops it if this fails before it is used."""
    from tcad.history import source_digest

    tree = load_design(root)
    source = source_digest(tree)
    judged = criteria(tree)
    digest = fingerprint(judged)
    if expect_requirements is not None and expect_requirements != digest:
        raise SchemaError(
            "requirements changed since the reference build: what the design is judged against (requirements, budgets, "
            "ratings, clearances, safety factors, loads, working figures or the printer) differs from --expect-requirements"
        )
    physics, manifest = physics_identity(any(r.scenario is not None for r in tree.spec.requirements),
                                         with_structures=bool(tree.spec.structural_cases))
    if expect_physics is not None and expect_physics != physics:
        raise SchemaError("physics changed since the reference build")
    report = Report(tree.spec.id, source_sha256=source, requirements_sha256=digest, physics_sha256=physics, physics_manifest=manifest)
    from tcad.calibration_evidence import approval_gaps, evidence_for

    report.calibration = evidence_for(tree)
    report.not_checked = _unchecked(tree)
    out = tree.root / BUILD_DIR
    out.mkdir(exist_ok=True)
    # The build directory is derived from the text files, so it stays out of checkpoints.
    (out / ".gitignore").write_text("*\n", encoding="utf-8")
    state_path = out / "state.json"
    try:
        previous = json.loads(state_path.read_text(encoding="utf-8")) if state_path.is_file() else {}
    except ValueError:
        previous = {}
        report.open.append("build/state.json could not be read, so this build has nothing to compare its requirements and pieces with.")

    reference_physics = expect_physics or previous.get("physics_sha256", physics)
    if reference_physics != physics:
        report.open.append("Physics changed since the reference build. Review the evaluator before accepting it.")
    record, changes = objectives.baseline(tree, previous, judged, expect_requirements is not None)
    report.objective_stamp = objectives.stamp(tree, record)
    report.objectives_sha256 = _file_digest(tree.root / ".tcad" / "objectives.json")
    if "criteria" not in previous and "requirements_sha256" in previous:
        report.open.append("This is the first build to record budgets and ratings. Review them once.")
    if changes:
        report.open.append(f"Requirements changed since the reference build (what the design is judged against): {'; '.join(changes)}. Review the change before accepting it.")
    if record.active.purpose != tree.spec.purpose:
        report.open.append("Design purpose changed. Review the saved objective before accepting the revision.")
    state = {**previous, "criteria": record.active.criteria, "physics_sha256": reference_physics,
             "objective_revision": record.revision}
    state.pop("requirements_sha256", None)

    # What the build is judged against and compares with is read before design code runs,
    # which can rewrite any file in the design folder.
    prints = _fingerprints(tree)
    # Every step after this point is the engine's or the design's code; whatever goes wrong in
    # it, the build still ends with a failed report rather than the last one left in place.
    stage = "rebuilding the geometry"
    exported = False
    stopped: BaseException | None = None
    try:
        built = _rebuild(tree, report, rebuild)
        stage = "measuring declared openings"
        _check_openings(tree, built, report)
        stage = "placing the pieces"
        snags, links = _place(tree, built, report)
        stage = "checking the mounts, connections, overlaps and fasteners"
        for item in built.values():
            for interface in item.node.spec.interfaces:
                report.checks.append(_check_mount(item, interface))
        overlaps: dict[tuple[str, str], tuple[float, str]] = {}
        _check_connections(tree, built, report, snags, overlaps)
        _check_interference(built, report, overlaps)
        _fasten(tree, built, report)
        from tcad.shaft_fit import shaft_checks
        report.checks.extend(shaft_checks(built))
        passed = {c.id for c in report.checks if c.status == "pass"}
        for connection in tree.spec.connections:
            if (connection.put and not (connection.hinge or connection.slide)
                    and f"connection:{connection.id}" in passed):
                report.checks.append(_resting_balance(connection, tree, built))
        stage = "checking the joints"
        joints = _check_joints(tree, built, report, snags, links, overlaps)
        stage = "checking whether it stands"
        _check_stand(tree, built, joints, report)
        stage = "adding up the budgets"
        metrics = _roll_up(tree, built, report)
        _review_envelopes(report, state)
        report.mass_g = metrics.get("mass_g")
        _propagate(tree, previous, prints, report)
        stage = "checking the drives and the plan"
        _check_attachments(tree, report)
        _check_work(tree, report)
        _check_plan(tree, report)
        _check_pieces(tree, built, report)

        stage = "writing model.glb"
        records = _export(tree, built, out, report.joints, report.pieces, report)
        report.model_sha256 = _file_digest(out / "model.glb")
        exported = True
        if tree.spec.structural_cases:
            stage = "simulating structural loads"
            _check_structures(tree, built, report, out)
        stage = "checking the requirements"
        _check_requirements(tree, built, metrics, report, joints)
        if any(req.insertion for req in tree.spec.requirements):
            from tcad.connector import uncovered_windows

            report.open.extend(uncovered_windows(tree, built))
        if record.move:
            status, detail = objectives.check_move(record, tree, report.requirements)
            report.checks.append(Check("revision:connector", "revision", record.move.requirement, status, detail))
            (report.summary if status == "pass" else report.open).append(detail)
        report.open.extend(approval_gaps(tree, report.calibration["inputs"], report.requirements))
        for row in report.requirements:
            for probe in row.get("input_sensitivity", []):
                # These illustrative variations have no design-specific tolerance evidence.
                # Keep them out of report.open, which controls selection and strict export.
                probe["advisory_only"] = True
                probe["basis"] = "hypothetical"
                if probe["status"] != "pass":
                    factor = f" x {probe['factor']:g}" if "factor" in probe else ""
                    report.not_checked.append(
                        f"{row['id']}: no verified margin for {probe['parameter']}. "
                        f"Hypothetical{factor} ({probe['status']}): {probe['detail']}")
        stable_now = sorted(record["id"] for record in records if record["stable"])
        if "stable_ids" in previous:
            report.ids_added = sorted(set(stable_now) - set(previous["stable_ids"]))
            report.ids_removed = sorted(set(previous["stable_ids"]) - set(stable_now))
        state.update(fingerprints=prints, stable_ids=stable_now)
    except BaseException as error:  # noqa: BLE001 - KeyboardInterrupt included, re-raised below
        stopped = error
        report.checks.append(
            Check("engine", "engine", tree.spec.id, "fail",
                  f"the build stopped with an error while {stage}, so the checks after that did not run: {type(error).__name__}: {error}")
        )
        if not exported:
            for name in ("model.glb", "entities.json"):
                (out / name).unlink(missing_ok=True)

    from tcad.coverage import coverage

    report.coverage = coverage(tree, report)
    report.open.extend(report.coverage["unresolved_limits"])
    if report.coverage["strict_mass_conflicts"]:
        report.open.append("Mass does not satisfy a strict upper bound: "
                           + ", ".join(report.coverage["strict_mass_conflicts"]))
    if report.coverage["unresolved_bores"]:
        report.open.append("Review slot or socket dimensions without matching requirements: "
                           + ", ".join(report.coverage["unresolved_bores"]))
    for mention in report.coverage["unmapped"]:
        report.not_checked.append(f"Review dimension in purpose (no direct check identified): {mention}")
    if source_digest(tree) != source:
        report.open.append("Design files changed during the build. Rebuild before using the results.")
        on_built = None
    (out / "report.json").write_text(json.dumps(report.to_json(), indent=2), encoding="utf-8")
    state_path.write_text(json.dumps(state, indent=2), encoding="utf-8")
    write_brief(tree)
    if isinstance(stopped, KeyboardInterrupt):
        raise stopped
    if stopped is None and on_built is not None:
        on_built(built)
    return report, tree
