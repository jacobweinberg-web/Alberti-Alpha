"""Straight axial installation order with the shaft and surrounding structure fixed."""

from math import isfinite

from build123d import Align, Axis, Cylinder, Face, Pos, Solid

from tcad.pipeline import Check, _INTERFERENCE_TOLERANCE_MM3
from tcad.shaft_drive import collar_locks


def _volume(shape):
    volume = 0 if shape is None else shape.volume
    if not isfinite(volume) or volume < 0:
        raise ValueError("invalid solid volume")
    return volume


def _paths(seat, solids, bounds):
    """Enclose even a collar with a radial hole in its continuous annular sweep."""
    key = seat.piece.id
    radius = max(abs(v) for point in (bounds[key].min, bounds[key].max) for v in (point.X, point.Y))

    def envelope(start, stop):
        align = (Align.CENTER, Align.CENTER, Align.MIN)
        shell = Cylinder(radius, stop - start, align=align)
        return Pos(Z=start) * (shell - Cylinder(seat.bore / 2, stop - start, align=align))

    if _volume(solids[key] - envelope(seat.low, seat.high)) > _INTERFERENCE_TOLERANCE_MM3:
        raise ValueError(f"{key} extends outside the supported sleeve profile")
    for side, start, stop in (
        ("-Z", min(box.min.Z for box in bounds.values()), seat.high),
        ("+Z", seat.low, max(box.max.Z for box in bounds.values())),
    ):
        probe = envelope(start, stop)
        blockers = set()
        for name, box in bounds.items():
            if name == key or box.max.Z <= start or box.min.Z >= stop:
                continue
            if max(box.min.X, box.min.Y, -box.max.X, -box.max.Y) >= radius:
                continue
            if _volume(probe & solids[name]) > _INTERFERENCE_TOLERANCE_MM3:
                blockers.add(name)
        yield side, blockers


def _radial_blockers(screw, solids, local):
    """Sweep the filled tip and under-head profiles outward in the screw frame."""
    pose = local * screw.world
    inverse = pose.inverse()
    obstacles = {key: inverse * shape for key, shape in solids.items() if key != screw.id}
    reach = max([screw.part.bounding_box().max.Z, *(p.bounding_box().max.Z for p in obstacles.values())]) + 1
    planes = screw.part.faces().filter_by(Axis.Z)
    profiles = [face for face in planes if face.normal_at().Z < 0 and face.center().Z <= 1e-5]
    if len(profiles) != 2:
        raise ValueError(f"{screw.id} needs identifiable tip and head profiles")
    tip, head = (Solid.extrude(Face(f.outer_wire()), (0, 0, reach - f.center().Z)) for f in profiles)
    sweep = tip + head
    if _volume(screw.part - sweep) > _INTERFERENCE_TOLERANCE_MM3:
        raise ValueError(f"{screw.id} extends outside its radial sweep")
    return [key for key, shape in obstacles.items() if _volume(sweep & shape) > _INTERFERENCE_TOLERANCE_MM3]


def sequence_checks(shaft, seats, built):
    """Reverse a removal order. Removing a sleeve can only clear more paths."""
    def result(status, detail):
        return Check(f"shaft_sequence:{shaft.id}", "shaft_sequence", shaft.id, status, detail)

    if not seats:
        return
    if any(item.part is None and item.node.spec.source for item in built.values()):
        yield result("not_checked", "Missing geometry prevents checking axial access.")
        return
    movable = {}
    fixed = set()
    for seat in seats:
        if seat.family in {"bearing", "linear_bearing", "bushing", "collar"} and not seat.piece.hardware:
            movable[seat.piece.id] = seat
        else:
            fixed.add(seat.piece.id)
    scope = "Straight sleeve insertion along shaft-local Z, other parts fixed."
    if fixed:
        scope += f" Separate installation required for {', '.join(sorted(fixed))}."
    if not movable:
        yield result("not_checked", scope)
        return
    try:
        local = shaft.world.inverse()
        solids = {key: (local * item.world) * item.assembled()
                  for key, item in built.items() if item.part is not None}
        locks = set()
        for screw in collar_locks(seats, built):
            blockers = _radial_blockers(screw, solids, local)
            if blockers:
                yield result("fail", f"{', '.join(blockers)} blocks final straight radial insertion of {screw.id}.")
                return
            locks.add(screw.id)
        bounds = {key: part.bounding_box() for key, part in solids.items()}
        pending = {key: list(_paths(seat, solids, bounds)) for key, seat in movable.items()}
    except (ValueError, RuntimeError, ArithmeticError) as exc:
        yield result("not_checked", f"Could not resolve axial access: {exc}")
        return
    removed = {}
    deferred = set()
    while pending:
        next_step = next(((key, side) for key, paths in pending.items()
                          for side, blockers in paths if not blockers.difference(removed, deferred, locks)), None)
        if next_step is None:
            if not deferred:
                deferred = {s.piece.id for s in seats if s.family == "retaining_ring" and not s.piece.hardware}
                if deferred:
                    scope += f" Withhold {', '.join(sorted(deferred))} until after sleeve insertion."
                    continue
            reasons = [f"{key} from {side} blocked by {', '.join(sorted(blockers.difference(removed, deferred, locks)))}"
                       for key, paths in pending.items() for side, blockers in paths]
            yield result("not_checked" if fixed else "fail", scope + " " + "; ".join(reasons))
            return
        key, side = next_step
        removed[key] = side
        del pending[key]
    order = ", then ".join(f"{key} from {removed[key]}" for key in reversed(removed))
    if locks:
        order += f", then install {', '.join(sorted(locks))} radially last"
    yield result("not_checked" if fixed else "pass", f"{scope} Insert {order}. Tool access and fastening unchecked.")
