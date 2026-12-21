"""Screen radial locking dependencies separately from nominal shaft seating."""
from math import hypot

from build123d import GeomType

from tcad.model import surface_of
from tcad.pipeline import Check, _apply

_EPS = 1e-5  # CAD coincidence only.


def _fasteners(built):
    for item in built.values():
        bought = item.node.spec.bought
        if item.part is not None and bought and bought.catalog.startswith(("screw/", "bolt/")):
            yield item.id, item.world, item.part, item
        for hardware in item.hardware:
            if hardware.kind in ("screw", "bolt"):
                yield hardware.connection, item.world * hardware.pose, hardware.shape, None


def _tips(built):
    # Both automatic and standalone catalog fasteners have the seat at local
    # Z=0 and the shank below it. Read the tip from rebuilt geometry.
    for name, pose, shape, standalone in _fasteners(built):
        for face in shape.faces().filter_by(GeomType.CYLINDER):
            span = face.bounding_box()
            if span.min.Z >= -_EPS or abs(span.max.Z) > _EPS:
                continue
            surface = surface_of(face)
            if hypot(*surface.direction[:2]) > _EPS or hypot(*surface.anchor[:2]) > _EPS:
                continue
            yield name, pose, span.min.Z, 2 * surface.radius, standalone


def _lock(piece, end, seat, tips):
    label = f"{piece.id}.{end}"

    def result(status, detail, standalone=None):
        return Check(f"shaft_dependency:{piece.id}:{end}", "shaft_dependency", label, status, detail), standalone

    if seat is None:
        return result("not_checked", f"Seat a shaft in {label} before checking the radial screw.")
    # These catalog holes enter from +X, one per supported bore.
    box = piece.part.bounding_box()
    middle = (box.min.Z + box.max.Z) / 2
    holes = []
    for entity in piece.tagged("screw_hole" if end == "bore" else "set_holes"):
        surface = entity.surface
        if surface.kind != "cylinder" or abs(surface.direction[0] - 1) > _EPS or abs(surface.anchor[1]) > _EPS:
            continue
        z = surface.anchor[2]
        if end == "bore" or (end == "input" and z < middle) or (end == "output" and z > middle):
            holes.append((z, surface.radius * 2))
    if len(holes) != 1:
        return result("not_checked", f"Cannot identify one radial screw hole on {label}.")
    z, hole = holes[0]
    aligned = []
    for name, pose, tip_z, diameter, standalone in tips:
        relative = piece.world.inverse() * pose
        head = _apply(relative, (0, 0, 0))
        tip = _apply(relative, (0, 0, tip_z))
        if head[0] > tip[0] and all(hypot(p[1], p[2] - z) <= _EPS for p in (head, tip)):
            aligned.append((name, head[0], tip[0], diameter, standalone))
    if not aligned:
        return result("fail", f"No aligned catalog screw in {label}'s {hole:g} mm radial hole at local Z={z:g} mm. "
                      f"The smooth bore alone cannot establish a lock on {seat.shaft.id}.")
    if len(aligned) != 1:
        return result("not_checked", f"Multiple fasteners line up with the radial hole on {label}.")
    name, head, tip, diameter, standalone = aligned[0]
    gap = tip - seat.bore / 2
    if abs(gap) > _EPS:
        problem = "stops short of" if gap > 0 else "penetrates"
        return result("fail", f"{name} {problem} {seat.shaft.id} by {abs(gap):g} mm at {label}.")
    # Coupler holes represent the M4 tap drill. Collar holes use nominal diameter.
    expected = hole if end == "bore" else 4
    if abs(diameter - expected) > _EPS:
        return result("fail", f"{name} has a {diameter:g} mm shank. The catalog lock on {label} requires M{expected:g}.")
    if head < box.max.X - _EPS:
        return result("fail", f"{name} has a buried head at {label}.")
    return result("not_checked", f"{name} reaches {seat.shaft.id} at {label}. Thread engagement, preload and holding force are unverified.", standalone)


def collar_locks(seats, built):
    """Only independently placed fasteners that reach the intended shaft may be deferred."""
    tips = None
    for seat in seats:
        if seat.family != "collar" or seat.piece.hardware:
            continue
        if tips is None:
            tips = list(_tips(built))
        _, screw = _lock(seat.piece, "bore", seat, tips)
        if screw is not None and not screw.hardware and not screw.node.spec.children:
            yield screw


def drive_checks(seats, built):
    indexed = {(s.piece.id, s.end): s for s in seats}
    tips = None
    for piece in built.values():
        bought = piece.node.spec.bought
        if not bought or not bought.catalog.startswith(("collar/", "coupler/")):
            continue
        if tips is None:
            tips = list(_tips(built))
        coupling = bought.catalog.startswith("coupler/")
        ends = ("input", "output") if coupling else ("bore",)
        checks = [_lock(piece, end, indexed.get((piece.id, end)), tips)[0] for end in ends]
        yield from checks
        if coupling:
            missing = [end for end, check in zip(ends, checks) if check.status == "fail"]
            detail = ("Missing radial lock at " + " and ".join(missing) + ". " if missing else "")
            yield Check(f"shaft_torque:{piece.id}", "shaft_torque", piece.id,
                        "fail" if missing else "not_checked",
                        detail + "Torque transfer requires two seated shafts, secure locks and verified torque capacity.")
