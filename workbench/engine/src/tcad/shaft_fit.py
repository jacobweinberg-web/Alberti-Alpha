"""Static seating checks for catalog shafts and their cylindrical interfaces."""
from dataclasses import dataclass
from math import hypot

from tcad.pipeline import Built, Check, _apply
from tcad.shaft_catalog import recommendations

# Numerical coincidence in nominal CAD, not a manufacturing tolerance.
_EPS = 1e-5


@dataclass(frozen=True)
class Seat:
    piece: Built
    shaft: Built
    family: str
    end: str
    low: float
    high: float
    bore: float
    groove_float_mm: tuple[float, float] | None = None


def _cylinders(piece, tag):
    for entity in piece.tagged(tag):
        surface = entity.surface
        if (surface.kind != "cylinder" or hypot(*surface.direction[:2]) > 1e-9
                or hypot(*surface.anchor[:2]) > _EPS):
            continue
        box = entity.face.bounding_box()
        yield box.min.Z, box.max.Z, surface.radius * 2


def _ports(piece, family):
    if family != "coupler":
        yield "bore", list(_cylinders(piece, "bore"))
        return
    common = list(_cylinders(piece, "bore"))
    box = piece.part.bounding_box()
    middle = (box.min.Z + box.max.Z) / 2
    for end in ("input", "output"):
        faces = common or list(_cylinders(piece, end))
        spans = [(a, min(b, middle), d) if end == "input" else (max(a, middle), b, d) for a, b, d in faces]
        yield end, [(a, b, d) for a, b, d in spans if b - a > _EPS]


def _check(piece, family, end, spans, shafts, seated):
    def result(status, detail):
        return Check(f"shaft_fit:{piece.id}:{end}", "shaft_fit", f"{piece.id}.{end}", status, detail)

    if len(spans) != 1:
        return result("not_checked", "Need one continuous tagged cylindrical bore for this seat.")
    start, stop, bore = spans[0]
    candidates = []
    for shaft, matches, bounds in shafts:
        relative = shaft.world.inverse() * piece.world
        a, b = (_apply(relative, (0, 0, z)) for z in (start, stop))
        low, high = sorted((a[2], b[2]))
        offset = max(hypot(*a[:2]), hypot(*b[:2]))
        if offset <= _EPS and min(high, bounds.max.Z) - max(low, bounds.min.Z) > _EPS:
            candidates.append((shaft, matches, bounds, low, high, a, b))
    if len(candidates) != 1:
        return result("not_checked", f"Found {len(candidates)} coaxial catalog shafts reaching this seat. Check alignment and axial placement.")
    shaft, matches, bounds, low, high, a, b = candidates[0]
    match = matches.get(piece.node.spec.bought.catalog)
    if not match or (match["ends"] and end not in match["ends"]):
        return result("fail", f"{shaft.id} is incompatible with this {bore:g} mm seat. Check size, groove and coupler end.")
    dims = match["dimensions_mm"]
    expected = dims[f"{end}_bore"] if family == "coupler" else dims["bore"]
    depth = match.get("engagement_mm", dims["length"])
    if abs(bore - expected) > _EPS or abs(stop - start - depth) > _EPS:
        return result("fail", f"Rebuilt bore is {bore:g} x {stop-start:g} mm. Catalog seat is {expected:g} x {depth:g} mm.")
    groove = family == "retaining_ring"
    seats = list(_cylinders(shaft, "groove" if groove else "outer"))
    if not seats:
        return result("not_checked", f"Missing tagged {'groove' if groove else 'shaft surface'} on {shaft.id}.")
    for left, right, diameter in seats:
        if abs(diameter - bore) > _EPS or low < left - _EPS or high > right + _EPS:
            continue
        if family == "coupler":
            inner = b if end == "input" else a
            if min(abs(inner[2] - z) for z in (bounds.min.Z, bounds.max.Z)) > _EPS:
                return result("fail", f"{shaft.id} must terminate at the coupler midpoint, not cross it.")
        motion = (max(0.0, low-left), max(0.0, right-high)) if groove else None
        seated.append(Seat(piece, shaft, family, end, low, high, bore, motion))
        return result("pass", f"{shaft.id} seats across {high-low:g} mm at diameter {bore:g} mm, shaft Z {low:g} to {high:g} mm. "
                      "Nominal geometry only. Retention, tolerances and loads unchecked.")
    target = "groove" if groove else "full-diameter shaft"
    return result("fail", f"{shaft.id} needs continuous {bore:g} mm diameter over Z {low:g} to {high:g} mm. "
                  f"Measured {target} spans (start, end, diameter) in mm: {seats}.")


def shaft_checks(built):
    pieces = [(p, p.node.spec.bought.catalog.split('/')[0]) for p in built.values() if p.node.spec.bought]
    shafts = [(p, {row["id"]: row for row in recommendations(p.node.spec)["nominal_mates"]}, p.part.bounding_box())
              for p, family in pieces if family == "shaft" and p.part is not None]
    seated = []
    for piece, family in pieces:
        if family not in {"bearing", "linear_bearing", "bushing", "collar", "retaining_ring", "coupler"} or piece.part is None:
            continue
        for end, spans in _ports(piece, family):
            if shafts:
                yield _check(piece, family, end, spans, shafts, seated)
    yield from _axial_checks(built, seated)
    if shafts:
        from tcad.shaft_drive import drive_checks
        from tcad.shaft_sequence import sequence_checks

        yield from drive_checks(seated, built)
        for shaft, _, _ in shafts:
            on_shaft = [s for s in seated if s.shaft is shaft]
            if on_shaft:
                yield from sequence_checks(shaft, on_shaft, built)

_FREE = {"bearing", "bushing", "linear_bearing"}


def _axial_checks(built, seated):
    from build123d import Axis, Pos
    from tcad.pipeline import _shared_patch

    def faces(seat, z):
        local = (seat.shaft.world.inverse() * seat.piece.world) * seat.piece.part
        return [Pos(Z=-z) * f for f in local.faces().filter_by(Axis.Z) if abs(f.center().Z - z) <= _EPS]

    covered = set()
    for seat in seated:
        if seat.family not in _FREE:
            continue
        piece = seat.piece
        covered.add(piece.id)
        group = sorted((s for s in seated if s.shaft is seat.shaft), key=lambda s: s.low)
        i = group.index(seat)
        left = right = i
        while left and group[left-1].family in _FREE:
            left -= 1
        while right+1 < len(group) and group[right+1].family in _FREE:
            right += 1
        limits = piece.node.spec.axial_play
        key = f"shaft_retention:{piece.id}"
        subject = f"{piece.id} on {seat.shaft.id}"
        if not left or right+1 == len(group):
            missing = [side for side, absent in (("-Z", not left), ("+Z", right+1 == len(group))) if absent]
            yield Check(key, "shaft_retention", subject, "fail" if limits else "not_checked",
                        f"No seated catalog stop toward {', '.join(missing)}. Check slide-off or declare external restraint separately.")
            continue
        stack = group[left-1:right+2]
        lower, upper = stack[0], stack[-1]
        gaps = [b.low - a.high for a, b in zip(stack, stack[1:])]
        if any(g < -_EPS for g in gaps):
            yield Check(key, "shaft_retention", subject, "fail", "Overlapping axial seats. Resolve interference before checking play.")
            continue
        if not all(_shared_patch(faces(a, a.high), faces(b, b.low), (0, 0, 1)) for a, b in zip(stack, stack[1:])):
            yield Check(key, "shaft_retention", subject, "not_checked", "No verified annular stop contact across the stack.")
            continue
        play = sum(gaps)
        detail = (f"Between {lower.piece.id} and {upper.piece.id}, nominal total play {play:g} mm. "
                  f"Adjacent gaps -Z {seat.low-group[i-1].high:g} mm, +Z {group[i+1].low-seat.high:g} mm. "
                  "Assumes fixed stops. Holding force and external restraints unchecked.")
        status = "fail" if limits and not limits.min_mm-_EPS <= play <= limits.max_mm+_EPS else "not_checked"
        yield Check(key, "shaft_retention", subject, status, detail)
        if limits and limits.max_center_offset_mm is not None:
            # Compare to the immediate neighbors. Other free sleeves can share the stack.
            offset = ((seat.low - group[i-1].high) - (group[i+1].low - seat.high)) / 2
            limit = limits.max_center_offset_mm
            yield Check(f"shaft_centering:{piece.id}", "shaft_centering", subject,
                        "pass" if abs(offset) <= limit + _EPS else "fail",
                        f"Built center offset along shaft Z {round(offset, 6) + 0.0:g} mm from equal gaps "
                        f"between {group[i-1].piece.id} and {group[i+1].piece.id}. Maximum absolute offset {limit:g} mm.")
        yield _stack_check(piece, stack, play, limits)

    for piece in built.values():
        if piece.node.spec.axial_play and piece.id not in covered:
            yield Check(f"shaft_retention:{piece.id}", "shaft_retention", piece.id, "not_checked",
                        "Declared axial play needs a uniquely seated bearing or bushing.")


def _stack_check(piece, stack, play, limits):
    def result(status, detail):
        return Check(f"shaft_stack:{piece.id}", "shaft_stack", piece.id, status, detail)

    missing = []
    spread = 0
    for seat in stack:
        field = "width_tolerance_mm" if seat.family in _FREE else "stop_face_tolerance_mm"
        tolerance = getattr(seat.piece.node.spec, field)
        if tolerance is None:
            missing.append(f"{seat.piece.id}.{field}")
        elif seat.groove_float_mm and max(seat.groove_float_mm) > tolerance + _EPS:
            minus, plus = seat.groove_float_mm
            return result("fail", f"{seat.piece.id} has available groove travel of "
                          f"{round(minus, 6):g} mm toward -Z and {round(plus, 6):g} mm toward +Z. "
                          f"Declared stop_face_tolerance_mm of {tolerance:g} mm cannot cover that travel.")
        elif seat.family in _FREE and tolerance >= seat.high - seat.low:
            return result("fail", f"{seat.piece.id} width tolerance allows zero thickness.")
        else:
            spread += tolerance
    if missing:
        return result("not_checked", "Declare symmetric bounds for " + ", ".join(missing))
    low, high = play - spread, play + spread
    detail = (f"Worst-case total play {round(low, 6):g} to {round(high, 6):g} mm "
              f"(summed uncertainty +/-{spread:g} mm).")
    if not limits:
        return result("not_checked", detail + " Declare axial_play to judge this range.")
    ok = low >= limits.min_mm - _EPS and high <= limits.max_mm + _EPS
    return result("pass" if ok else "fail", detail + f" Allowed {limits.min_mm:g} to {limits.max_mm:g} mm.")
