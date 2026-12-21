"""Piece-local measurements for straight, upward-opening cylindrical blind bores."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

from build123d import Align, Cylinder, Face, GeomType, Part, Pos, Solid

from tcad.model import surface_of

if TYPE_CHECKING:
    from tcad.schema import Bore


class BoreMismatch(ValueError):
    """Geometry directly contradicts the requested blind bore."""


def opening_solid(part: Part, wall: Face) -> Solid:
    # Touching solids can block insertion, but cannot supply a continuous floor or wall.
    owners = [solid for solid in part.solids() if any(face.is_same(wall) for face in solid.faces())]
    if len(owners) != 1:
        raise ValueError("Opening must belong to one identifiable solid")
    return owners[0]


def measure(part: Part, bore: Bore) -> tuple[dict, Face | None]:
    """Find the nearest axis independently of the specified diameter and depth."""
    cx, cy, _ = bore.center_mm
    faces = part.faces()
    candidates = []
    for face in faces:
        if face.geom_type != GeomType.CYLINDER:
            continue
        surface = surface_of(face)
        if math.hypot(*surface.direction[:2]) <= 1e-9:
            x, y, _ = surface.anchor
            candidates.append((math.hypot(x - cx, y - cy), face, surface))
    if not candidates:
        raise BoreMismatch("No vertical cylindrical wall found")
    candidates.sort(key=lambda item: item[0])
    distance, wall, surface = candidates[0]
    tied = [(f, s) for d, f, s in candidates if d - distance < 1e-6]
    if len(tied) > 1:
        # A recess from underneath can share the axis without touching the bore.
        tied.sort(key=lambda pair: pair[0].bounding_box().max.Z, reverse=True)
        wall, surface = tied[0]
        for other, axis in tied[1:]:
            if (math.dist(surface.anchor[:2], axis.anchor[:2]) > 1e-6
                    or other.bounding_box().max.Z >= wall.bounding_box().min.Z - 1e-6):
                raise ValueError("Ambiguous bore axis or stepped cylinder")

    x, y, _ = surface.anchor
    radius = surface.radius
    rings = sorted(wall.edges().filter_by(GeomType.CIRCLE), key=lambda edge: edge.arc_center.Z)
    if len(rings) != 2 or not all(edge.is_closed for edge in rings):
        raise ValueError("Expected two full circular edges on the bore")
    bottom, top = (edge.arc_center.Z for edge in rings)
    depth = top - bottom
    if depth <= 0 or not math.isclose(wall.area, math.tau * radius * depth, rel_tol=1e-8):
        raise ValueError("Interrupted cylindrical wall")
    for ring in rings:
        adjacent = [face for face in faces if face != wall and ring in face.edges()]
        if len(adjacent) != 1 or adjacent[0].geom_type != GeomType.PLANE:
            raise ValueError("Bore needs a flat opening and bottom without chamfers")
        plane = adjacent[0]
        if plane.normal_at().Z < 1 - 1e-9:
            raise BoreMismatch("Through hole or bore facing away from +Z")
        if ring == rings[0] and not math.isclose(plane.area, math.pi * radius**2, rel_tol=1e-8):
            raise ValueError("Bottom must be an uninterrupted flat disk")

    # Measure the whole cross-section. A centerline ray misses off-axis cavities and ledges.
    bounds = part.bounding_box()
    align = (Align.CENTER, Align.CENTER, Align.MIN)
    opening = Cylinder(radius, bounds.max.Z - bottom + 1, align=align).moved(Pos(x, y, bottom))
    if (opening & part).solids():
        raise BoreMismatch("Solid material obstructs the bore")
    owner = opening_solid(part, wall)
    if bore.min_wall_mm is not None:
        # A nearby recess can thin the wall at just one angle and height.
        outer = Cylinder(radius + bore.min_wall_mm, depth, align=align).moved(Pos(x, y, bottom))
        annulus = outer - opening
        if not annulus.solids():
            raise ValueError("Could not resolve the requested sidewall thickness")
        if (annulus - owner).solids():
            raise BoreMismatch(f"Radial sidewall thinner than {bore.min_wall_mm:g} mm over the bore depth")
    start = bounds.min.Z - 1
    below = Cylinder(radius, bottom - start, align=align).moved(Pos(x, y, start))
    gaps = (below - owner).solids()
    if not gaps:
        raise ValueError("Could not determine the floor thickness")
    floor = bottom - max(gap.bounding_box().max.Z for gap in gaps)
    values = {
        "x_mm": x, "y_mm": y, "z_mm": top, "diameter_mm": 2 * radius,
        "depth_mm": depth, "floor_mm": max(0.0, floor),
    }
    if bore.min_wall_mm is not None:
        values["wall_at_least_mm"] = bore.min_wall_mm
    return values, wall
