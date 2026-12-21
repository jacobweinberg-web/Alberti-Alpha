"""Stable entity IDs for code-CAD geometry.

A geometry source names the faces it cares about with `Model.tag`. A tag is a name plus
the line that declared it, so a click on a face maps back to source.

OCCT rebuilds a face whenever a later operation touches it, so the object tagged
mid-build is usually gone by the end. A tag therefore remembers the surface the face lay
on and where, and is matched against the finished part.
"""

from __future__ import annotations

import hashlib
import re
import sys
from collections.abc import Iterable
from dataclasses import dataclass, field

from build123d import Face, GeomType, Part, Shape
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane

TAG_NAME = re.compile(r"^[a-z][a-z0-9_]*$")
_LENGTH_TOLERANCE_MM = 1e-4
_DIRECTION_TOLERANCE = 1e-6

Vec = tuple[float, float, float]


def xyz(vector) -> Vec:
    return (vector.X, vector.Y, vector.Z)


def _dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _close(a: Iterable[float], b: Iterable[float], tolerance: float) -> bool:
    return all(abs(x - y) <= tolerance for x, y in zip(a, b, strict=True))


@dataclass(frozen=True)
class Surface:
    """The unbounded surface a face lies on, in a form two faces can be compared by."""

    kind: str
    direction: Vec = (0.0, 0.0, 0.0)
    # Plane: signed distance from the origin along the outward normal.
    # Cylinder: the point of the axis closest to the origin.
    anchor: Vec = (0.0, 0.0, 0.0)
    radius: float = 0.0

    def matches(self, other: Surface) -> bool:
        return (
            self.kind == other.kind
            and _close(self.direction, other.direction, _DIRECTION_TOLERANCE)
            and _close(self.anchor, other.anchor, _LENGTH_TOLERANCE_MM)
            and abs(self.radius - other.radius) <= _LENGTH_TOLERANCE_MM
        )


def surface_of(face: Face) -> Surface:
    adaptor = BRepAdaptor_Surface(face.wrapped)
    kind = adaptor.GetType()
    if kind == GeomAbs_Plane:
        # The outward normal, not the surface's own, so the two sides of a thin wall differ.
        normal = xyz(face.normal_at())
        return Surface("plane", normal, (_dot(normal, xyz(face.center())), 0.0, 0.0))
    if kind == GeomAbs_Cylinder:
        cylinder = adaptor.Cylinder()
        axis = cylinder.Axis()
        direction = (axis.Direction().X(), axis.Direction().Y(), axis.Direction().Z())
        # An axis has no preferred sense; pick one so equal cylinders compare equal.
        if next((component for component in direction if abs(component) > _DIRECTION_TOLERANCE), 1.0) < 0:
            direction = (-direction[0], -direction[1], -direction[2])
        point = (axis.Location().X(), axis.Location().Y(), axis.Location().Z())
        along = _dot(point, direction)
        anchor = tuple(point[i] - along * direction[i] for i in range(3))
        return Surface("cylinder", direction, anchor, cylinder.Radius())  # type: ignore[arg-type]
    return Surface(face.geom_type.name.lower())


@dataclass(frozen=True)
class _Capture:
    surface: Surface
    box_min: Vec
    box_max: Vec
    center: Vec
    area: float

    @staticmethod
    def of(face: Face) -> _Capture:
        box = face.bounding_box()
        return _Capture(surface_of(face), xyz(box.min), xyz(box.max), xyz(face.center()), face.area)

    def claims(self, face: Face, surface: Surface) -> bool:
        if not self.surface.matches(surface):
            return False
        if surface.kind not in ("plane", "cylinder"):
            # No comparable surface, so only an untouched face still matches.
            return _close(self.center, xyz(face.center()), _LENGTH_TOLERANCE_MM) and (
                abs(self.area - face.area) <= _LENGTH_TOLERANCE_MM
            )
        # Later cuts only shrink a face, so what remains still sits inside the original's box.
        # This keeps a tag off an unrelated face that happens to share the surface.
        box = face.bounding_box()
        slack = 1e-3
        return all(
            xyz(box.min)[i] >= self.box_min[i] - slack and xyz(box.max)[i] <= self.box_max[i] + slack
            for i in range(3)
        )


@dataclass
class Tag:
    name: str
    file: str
    line: int
    captures: list[_Capture]


@dataclass
class Entity:
    """One face of a finished part, with the ID a selection refers to."""

    id: str
    face: Face
    surface: Surface
    tag: str | None = None
    aliases: list[str] = field(default_factory=list)
    file: str | None = None
    line: int | None = None

    @property
    def stable(self) -> bool:
        return self.tag is not None

    def record(self) -> dict:
        center = xyz(self.face.center())
        record: dict = {
            "id": self.id,
            "kind": "face",
            "tag": self.tag,
            "aliases": self.aliases,
            "stable": self.stable,
            "geom_type": self.face.geom_type.name,
            "area_mm2": round(self.face.area, 4),
            "center_mm": [round(value, 4) + 0.0 for value in center],
        }
        if self.surface.kind == "plane":
            record["normal"] = [round(value, 6) + 0.0 for value in self.surface.direction]
        if self.surface.kind == "cylinder":
            record["axis"] = [round(value, 6) + 0.0 for value in self.surface.direction]
            record["diameter_mm"] = round(2 * self.surface.radius, 4)
        if self.file is not None:
            record["source"] = {"file": self.file, "line": self.line}
        return record


class ModelError(Exception):
    """A geometry source broke the tagging rules."""


class Model:
    """What a geometry source's `build()` returns: the part and the tags declared on it."""

    def __init__(self) -> None:
        self.part: Part | None = None
        self.tags: list[Tag] = []

    def tag(self, name: str, faces: Face | Iterable[Face]) -> None:
        """Name one or more faces. Call it at the point in the source that creates them."""
        if not TAG_NAME.match(name):
            raise ModelError(f"tag '{name}' must be lowercase letters, digits and underscores")
        if any(tag.name == name for tag in self.tags):
            raise ModelError(f"tag '{name}' is declared twice")
        selected = [faces] if isinstance(faces, Shape) else list(faces)
        if not selected or not all(isinstance(face, Face) for face in selected):
            raise ModelError(f"tag '{name}' must name at least one face, and only faces")
        caller = sys._getframe(1)
        self.tags.append(Tag(name, caller.f_code.co_filename, caller.f_lineno, [_Capture.of(face) for face in selected]))

    def resolve(self, subsystem_id: str) -> tuple[list[Entity], list[str]]:
        """Match the tags against the finished part.

        Returns every face as an entity, and the names of tags that no longer match anything.
        """
        if self.part is None:
            raise ModelError("build() returned a model without a part")

        faces = list(self.part.faces())
        surfaces = [surface_of(face) for face in faces]
        claimed: dict[int, list[Tag]] = {index: [] for index in range(len(faces))}
        lost: list[str] = []
        for tag in self.tags:
            hits = [
                index
                for index, face in enumerate(faces)
                if any(capture.claims(face, surfaces[index]) for capture in tag.captures)
            ]
            if not hits:
                lost.append(tag.name)
            for index in hits:
                claimed[index].append(tag)

        # A face takes the first tag that claims it; any later ones become aliases.
        by_primary: dict[str, list[int]] = {}
        for index, tags in claimed.items():
            if tags:
                by_primary.setdefault(tags[0].name, []).append(index)

        entities: list[Entity] = []
        for index, face in enumerate(faces):
            tags = claimed[index]
            if not tags:
                entities.append(Entity(f"{subsystem_id}/face:~{_fingerprint(face, surfaces[index])}", face, surfaces[index]))
                continue
            primary = tags[0]
            siblings = sorted(by_primary[primary.name], key=lambda i: _rounded(xyz(faces[i].center())))
            suffix = f"[{siblings.index(index)}]" if len(siblings) > 1 else ""
            entities.append(
                Entity(
                    id=f"{subsystem_id}/face:{primary.name}{suffix}",
                    face=face,
                    surface=surfaces[index],
                    tag=primary.name,
                    aliases=[tag.name for tag in tags[1:]],
                    file=primary.file,
                    line=primary.line,
                )
            )
        return entities, lost


def _rounded(values: Vec) -> tuple[float, ...]:
    # `+ 0.0` folds -0.0 into 0.0 so it cannot change a sort order or a hash.
    return tuple(round(value, 3) + 0.0 for value in values)


def _fingerprint(face: Face, surface: Surface) -> str:
    """An ID for an untagged face. It holds only while the face does not move or change."""
    parts = (
        surface.kind,
        _rounded(surface.direction),
        _rounded(surface.anchor),
        round(surface.radius, 3),
        _rounded(xyz(face.center())),
        round(face.area, 2),
    )
    return hashlib.sha1(repr(parts).encode()).hexdigest()[:8]


def is_cylinder(entity: Entity) -> bool:
    return entity.face.geom_type == GeomType.CYLINDER
