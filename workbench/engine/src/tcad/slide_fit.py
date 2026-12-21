"""Total free travel between opposing planar guides at sampled slide positions."""

from collections.abc import Sequence

from build123d import Face, GeomType, Part, Plane, Pos, Vector

# Numerical comparisons only. The print process, if specified, supplies the fit target.
_EPS_MM = 1e-6
_MAX_PAIRS = 4096
_MAX_INTERSECTIONS = 512


def _planes(parts: Sequence[Part], axis: Vector) -> list[tuple[Face, Vector, Vector]]:
    planes = []
    for part in parts:
        for face in part.faces():
            if face.geom_type == GeomType.PLANE:
                normal = face.normal_at()
                if abs(normal.dot(axis)) < 1e-9:
                    planes.append((face, normal, face.center()))
    return planes


def slide_fit(
    moving: Sequence[Part],
    still: Sequence[Part],
    axis: tuple[float, float, float],
    positions: Sequence[float],
    minimum_mm: float | None = None,
) -> tuple[str, str] | None:
    """Use world-space parts. A single bearing surface can touch without pinching the slide."""
    try:
        return _measure(moving, still, Vector(*axis).normalized(), positions, minimum_mm)
    except Exception as exc:
        return "not_checked", f"Could not measure opposing planar guides: {exc}"


def _measure(
    moving: Sequence[Part],
    still: Sequence[Part],
    axis: Vector,
    positions: Sequence[float],
    minimum_mm: float | None,
) -> tuple[str, str] | None:
    sliders, guides = _planes(moving, axis), _planes(still, axis)
    if len(sliders) * len(guides) > _MAX_PAIRS:
        return "not_checked", "Too many planar face pairs to measure slide fit"

    pairs = []
    for face, normal, point in sliders:
        for guide, other, anchor in guides:
            if (normal + other).length > 1e-9:
                continue
            gap = normal.dot(anchor - point)
            if gap >= -_EPS_MM:
                pairs.append((max(0.0, gap), normal, face, guide))
    pairs.sort(key=lambda pair: pair[0])

    # Reject disjoint projected boxes before spending the face intersection
    # budget on long guides or individual rack teeth.
    boxes = {id(face): face.bounding_box() for face, _, _ in sliders + guides}
    best = None
    missing = None
    remaining = _MAX_INTERSECTIONS
    for position in positions:
        # Only the nearest overlapping patch in each direction limits rigid translation.
        sides = []
        measured = False
        for gap, normal, face, guide in pairs:
            if any((normal - direction).length < 1e-9 for direction, _ in sides):
                continue
            shift = axis * position + normal * gap
            a, b = boxes[id(face)], boxes[id(guide)]
            if any(hi + delta < start - _EPS_MM or lo + delta > end + _EPS_MM
                   for lo, hi, delta, start, end in zip(a.min, a.max, shift, b.min, b.max)):
                continue
            if not remaining:
                return "not_checked", "Slide fit exceeded the planar intersection budget"
            remaining -= 1
            projected = Pos(shift) * face
            common = projected & guide
            if common is None or not any(f.area > _EPS_MM**2 for f in common.faces()):
                continue
            for direction, opposite in sides:
                if (normal + direction).length < 1e-9:
                    measured = True
                    total = gap + opposite
                    if total <= _EPS_MM:
                        return "fail", f"Opposing planar guides leave no running clearance at {position:g} mm"
                    if minimum_mm is not None and total + _EPS_MM < minimum_mm:
                        return "fail", (f"Opposing planar guides leave {total:g} mm total clearance "
                                        f"at {position:g} mm, below the required {minimum_mm:g} mm")
                    if best is None or total < best[0]:
                        best = total, position
            sides.append((normal, gap))
        if not measured and missing is None:
            missing = position

    if best is None:
        if minimum_mm is None:
            return None
        return "not_checked", "No opposing planar guides found to measure the requested running clearance"
    if minimum_mm is not None and missing is not None:
        return "not_checked", f"No opposing planar guides to measure at {missing:g} mm"
    return "pass", (f"Smallest sampled total clearance between opposing planar guides is "
                    f"{best[0]:g} mm at {best[1]:g} mm")


def slide_retention(
    moving: Sequence[Part],
    still: Sequence[Part],
    axis: tuple[float, float, float],
    positions: Sequence[float],
    pull_axis: tuple[float, float, float],
    max_play_mm: float,
) -> tuple[str, str]:
    """Check straight pull-out against the declared guide at both outer edges of a slider."""
    if len(moving) != 1 or not still or not positions:
        return "not_checked", "Retention requires one slider, its guide and sampled positions"
    try:
        travel = Vector(*axis).normalized()
        pull = Vector(*pull_axis).normalized()
        if abs(travel.dot(pull)) > 1e-9:
            return "not_checked", "Retention pull must be perpendicular to travel"
        return _retention(moving[0], still, travel, positions, pull, max_play_mm)
    except Exception as exc:
        return "not_checked", f"Could not measure slide retention: {exc}"


def _retention(slider, still, travel, positions, pull, max_play_mm):
    frame = Plane(origin=(0, 0, 0), x_dir=travel, z_dir=pull)
    bounds = frame.to_local_coords(slider).bounding_box()
    limits = (bounds.min.Y, bounds.max.Y)

    def bearing_edges(face: Face) -> set[int]:
        # A patch at the centre or just a tangent point cannot establish two-sided capture.
        return {
            i for edge in face.edges()
            if edge.geom_type == GeomType.LINE and edge.length > _EPS_MM
            and abs(edge.tangent_at().dot(travel)) > 1 - 1e-9
            for i, limit in enumerate(limits)
            if abs(frame.y_dir.dot(edge.center()) - limit) <= _EPS_MM
        }

    faces = [(face, point) for face, normal, point in _planes([slider], travel)
             if (normal - pull).length < 1e-9 and bearing_edges(face)]
    if len(set().union(*(bearing_edges(face) for face, _ in faces))) != 2:
        return "not_checked", "Retention requires planar shoulders along both straight outer edges"
    guides = [(face, point) for face, normal, point in _planes(still, travel)
              if (normal + pull).length < 1e-9]
    if len(faces) * len(guides) > _MAX_PAIRS:
        return "not_checked", "Too many planar face pairs to measure slide retention"
    pairs = []
    for face, point in faces:
        for guide, anchor in guides:
            gap = pull.dot(anchor - point)
            if -_EPS_MM <= gap <= max_play_mm + _EPS_MM:
                pairs.append((face, guide, max(0.0, gap)))
    remaining = _MAX_INTERSECTIONS
    for position in positions:
        caught = set()
        for face, guide, gap in pairs:
            if not remaining:
                return "not_checked", "Slide retention exceeded the planar intersection budget"
            remaining -= 1
            common = (Pos(travel * position + pull * gap) * face) & guide
            if common is not None:
                for patch in common.faces():
                    if patch.area > _EPS_MM**2:
                        caught.update(bearing_edges(patch))
            if len(caught) == 2:
                break
        if len(caught) < 2:
            return "fail", (f"Only {len(caught)} of 2 slider edges captured within {max_play_mm:g} mm "
                            f"of pull at {position:g} mm of travel")
    return "pass", (f"Both slider edges captured within {max_play_mm:g} mm of straight pull "
                    f"at {len(positions)} sampled positions")
