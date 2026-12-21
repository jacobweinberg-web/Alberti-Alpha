"""Straight axial pulls of a rigid hinge assembly at sampled, collision-free poses."""

from collections.abc import Sequence
from dataclasses import dataclass
from math import cos, hypot, isfinite, radians, sin

from build123d import Face, GeomType, Location, Part, Plane, Pos, Rot

# Numerical comparisons in nominal CAD space, not allowances for manufacture.
_EPS_MM = 1e-6
_EPS_DIRECTION = 1e-12
_MAX_FACES = 8192
_MAX_POSES = 128
_MAX_PAIRS = 2_000_000
_MAX_INTERSECTIONS = 512


@dataclass(frozen=True)
class _Boundary:
    face: Face
    flat: bool
    x0: float
    y0: float
    z0: float
    x1: float
    y1: float
    z1: float


def _boundaries(parts: Sequence[Part], local: Location):
    sides: dict[int, list[_Boundary]] = {1: [], -1: []}
    count = 0
    for part in parts:
        if not part.solids():
            raise ValueError("Need closed solids on both sides of the hinge")
        faces = (local * part).faces()
        count += len(faces)
        if count > _MAX_FACES:
            raise ValueError("Too many faces to check hinge retention")
        for face in faces:
            flat = False
            directions = (1, -1)
            if face.geom_type == GeomType.PLANE:
                normal = face.normal_at()
                if abs(normal.Z) < _EPS_DIRECTION:
                    continue
                directions = (1,) if normal.Z > 0 else (-1,)
                flat = hypot(normal.X, normal.Y) < _EPS_DIRECTION
            elif face.geom_type == GeomType.CYLINDER:
                axis = face.axis_of_rotation
                if axis and hypot(axis.direction.X, axis.direction.Y) < _EPS_DIRECTION:
                    continue  # A cylindrical journal parallel to the pull has no axial shoulder.
            box = face.bounding_box()
            boundary = _Boundary(face, flat, *box.min, *box.max)
            for side in directions:
                sides[side].append(boundary)
    # A shoulder proves obstruction even when curved faces could also intervene.
    # Check it before spending the pair budget on cosmetic detail.
    for boundaries in sides.values():
        boundaries.sort(key=lambda b: not b.flat)
    return sides


def hinge_retention(
    moving: Sequence[Part],
    still: Sequence[Part],
    axis: tuple[float, float, float],
    origin: tuple[float, float, float],
    positions: Sequence[float],
    max_play_mm: float | None,
) -> tuple[str, str]:
    """Check each direction from the built seat. Without a limit, only screen for escape.

    The motion check must first establish noninterference at the sampled angles. Freeze the
    other joints and pull all moving solids together, without tilting or further rotation.
    """
    if not moving or not still or not positions or len(positions) > _MAX_POSES:
        return "not_checked", "Need moving and stationary hinge solids and a bounded set of angles"
    if (not all(map(isfinite, (*axis, *origin, *positions))) or not hypot(*axis)
            or max_play_mm is not None and (not isfinite(max_play_mm) or max_play_mm < 0)):
        return "not_checked", "Need a finite hinge axis, origin, angles and nonnegative axial play"
    try:
        local = Plane(origin=origin, z_dir=axis).location.inverse()
        leading = _boundaries(moving, local)
        facing = _boundaries(still, local)
        angles = list(dict.fromkeys([0.0, *positions]))
        return _pulls(leading, facing, angles, max_play_mm)
    except Exception as exc:
        return "not_checked", f"Could not check hinge retention: {exc}"


def _pulls(leading, facing, angles, limit):
    pairs, intersections = _MAX_PAIRS, _MAX_INTERSECTIONS
    uncertain = None
    for angle in angles:
        turn = Rot(0, 0, angle)
        c, s = cos(radians(angle)), sin(radians(angle))
        for sign in (1, -1):
            direction = "+axis" if sign > 0 else "-axis"
            where = f"toward {direction} at {angle:g} degrees"
            blocked = ambiguous = False
            # On a line parallel to the pull, first interference must pair a moving exit
            # with a stationary entrance. Bound all such pairs over the entire translation.
            for a in leading[sign]:
                pairs -= len(facing[-sign])
                if pairs < 0:
                    return "not_checked", "Hinge retention exceeded the face pair budget"
                xs = (c * a.x0, c * a.x1)
                ys = (s * a.y0, s * a.y1)
                x0, x1 = min(xs) - max(ys), max(xs) - min(ys)
                xs = (s * a.x0, s * a.x1)
                ys = (c * a.y0, c * a.y1)
                y0, y1 = min(xs) + min(ys), max(xs) + max(ys)
                for b in facing[-sign]:
                    if (x0 > b.x1 + _EPS_MM or x1 < b.x0 - _EPS_MM
                            or y0 > b.y1 + _EPS_MM or y1 < b.y0 - _EPS_MM):
                        continue
                    near, far = ((b.z0 - a.z1, b.z1 - a.z0) if sign > 0
                                 else (a.z0 - b.z1, a.z1 - b.z0))
                    if far < -_EPS_MM or limit is not None and near > limit + _EPS_MM:
                        continue
                    if not (a.flat and b.flat):
                        ambiguous = True
                        continue
                    if not intersections:
                        return "not_checked", "Hinge retention exceeded the planar intersection budget"
                    intersections -= 1
                    common = (Pos(Z=b.z0 - a.z0) * turn * a.face) & b.face
                    if common is not None and any(f.area > _EPS_MM**2 for f in common.faces()):
                        blocked = True
                        break
                if blocked:
                    break
            if not blocked:
                if ambiguous:
                    uncertain = uncertain or where
                    continue
                if limit is None:
                    return "fail", f"Can slide completely off the hinge {where}. No axial stop blocks a straight pull."
                return "fail", f"Free to slide beyond {limit:g} mm {where}. No axial stop within the allowed play."
    if uncertain:
        return "not_checked", f"Curved or inclined faces may obstruct a straight pull {uncertain}. Check capture manually."
    if limit is None:
        return "pass", (f"Both straight pulls encounter planar stops at {len(angles)} sampled angles. "
                        "Maximum play, stop strength and assembly sequence unchecked.")
    return "pass", (f"Planar stops block both straight axial pulls within {limit:g} mm each at {len(angles)} sampled angles. "
                    "Assumes rigid stops and no tilt. Strength and assembly sequence unchecked.")
