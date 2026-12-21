"""Piece-local measurements of flat-bottom capsule slots opening along +Z."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

from build123d import Face, GeomType, Part, Solid

from tcad.bore import BoreMismatch, opening_solid
from tcad.model import surface_of

if TYPE_CHECKING:
    from tcad.schema import Slot


def measure_slot(part: Part, slot: Slot) -> tuple[dict, Face]:
    faces = part.faces()
    mouths = []
    for face in faces:
        if face.geom_type != GeomType.PLANE or face.normal_at().Z < 1 - 1e-9:
            continue
        for wire in face.inner_wires():
            edges = wire.edges()
            arcs = edges.filter_by(GeomType.CIRCLE)
            if len(arcs) != 2 or len(edges) != 4 or len(edges.filter_by(GeomType.LINE)) != 2:
                continue
            a, b = (arc.arc_center for arc in arcs)
            center = tuple((a + b) * 0.5)
            mouths.append((math.dist(center, slot.center_mm), face, wire, center))

    if not mouths:
        raise BoreMismatch("No capsule slot opening found")
    mouths.sort(key=lambda m: m[0])
    distance, top, wire, (x, y, z) = mouths[0]
    if len(mouths) > 1 and mouths[1][0] - distance < 1e-6:
        raise ValueError("Ambiguous slot opening")

    edges = wire.edges()
    arcs = edges.filter_by(GeomType.CIRCLE)
    a, b = (arc.arc_center for arc in arcs)
    span = (b - a).length
    radius = arcs[0].radius
    mouth = Face(wire)
    if (span < 1e-6 or abs(arcs[1].radius - radius) > 1e-6
            or any(abs(arc.length - math.pi * radius) > 1e-6 for arc in arcs)
            or any(abs(line.length - span) > 1e-6 for line in edges.filter_by(GeomType.LINE))
            or not math.isclose(mouth.area, math.pi * radius**2 + 2 * radius * span, rel_tol=1e-8)):
        raise BoreMismatch("Slot requires parallel sides and semicircular ends")
    if abs((b - a).Y if slot.axis == "x" else (b - a).X) > 1e-6:
        raise BoreMismatch(f"Slot is not aligned with {slot.axis}")

    # Follow all four edges to a common floor. A matching opening can hide a taper or a step.
    bottom = None
    sides = []
    for edge in edges:
        adjacent = [f for f in faces if f != top and edge in f.edges()]
        if len(adjacent) != 1:
            raise ValueError("Ambiguous slot wall")
        wall = adjacent[0]
        surface = surface_of(wall)
        if edge.geom_type == GeomType.LINE:
            if wall.geom_type != GeomType.PLANE or abs(surface.direction[2]) > 1e-9:
                raise ValueError("Expected a vertical flat slot side")
            sides.append(wall)
        elif wall.geom_type != GeomType.CYLINDER or math.hypot(*surface.direction[:2]) > 1e-9:
            raise ValueError("Expected vertical cylindrical slot ends")
        low = wall.bounding_box().min.Z
        base = [e for e in wall.edges() if abs(e.bounding_box().max.Z - low) < 1e-6]
        if len(wall.edges()) != 4 or len(base) != 1 or low >= z:
            raise ValueError("Interrupted slot wall")
        neighbors = [f for f in faces if f != wall and base[0] in f.edges()]
        if len(neighbors) != 1 or (bottom is not None and bottom != neighbors[0]):
            raise ValueError("Slot walls do not share a floor")
        bottom = neighbors[0]

    assert bottom is not None
    if bottom.geom_type != GeomType.PLANE:
        raise ValueError("Expected a flat slot floor")
    if bottom.normal_at().Z < 1 - 1e-9:
        raise BoreMismatch("Through slot or sloping floor")
    if bottom.inner_wires() or not math.isclose(bottom.area, mouth.area, rel_tol=1e-8):
        raise ValueError("Interrupted or stepped slot floor")

    bounds = part.bounding_box()
    base_z = bottom.center().Z
    opening = Solid.extrude(bottom, (0, 0, bounds.max.Z - base_z + 1))
    obstruction = opening & part
    if obstruction is not None and obstruction.solids():
        raise BoreMismatch("Solid material obstructs the slot")
    below = Solid.extrude(bottom, (0, 0, bounds.min.Z - base_z - 1))
    gaps = (below - opening_solid(part, bottom)).solids()
    if not gaps:
        raise ValueError("Could not determine slot floor thickness")
    floor = base_z - max(gap.bounding_box().max.Z for gap in gaps)
    side = min(sides, key=lambda f: f.center().Y if slot.axis == "x" else f.center().X)
    return {
        "x_mm": x, "y_mm": y, "z_mm": z, "length_mm": span + 2 * radius,
        "width_mm": 2 * radius, "depth_mm": z - base_z, "floor_mm": max(0.0, floor),
    }, side
