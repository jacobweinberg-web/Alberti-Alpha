"""Adaptive interference checks for the synchronized, rigid CAD assembly."""

import math
from collections import deque
from dataclasses import dataclass
from itertools import combinations

from build123d import Box, Compound, Cylinder, Pos, Rot
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from tcad.cycle_pose import CyclePose
from tcad.pipeline import (
    Check, _INTERFERENCE_TOLERANCE_MM3, _box, _box_gap, _collision_hint, _moved_box, _rows,
)

# Work caps bound refinement on persistent contacts and very high ratios.
# A cap can only turn an unresolved check into not_checked.
_MAX_NODES = 32768
_MAX_DISTANCES = 12000
_MAX_COMMONS = 256
_GUARD_MM = 1e-6


@dataclass(eq=False)
class Body:
    name: str
    solids: list
    bounds: tuple
    speed: float
    hardware: bool = False

    def at(self, pose):
        return [s.Moved(pose.wrapped) for s in self.solids] if pose else self.solids


def _body(item, shape, cycle, hardware=False):
    shape = item.world * shape
    solids = [s.wrapped for s in shape.solids()]
    if not solids:
        raise ValueError(f"No solid to sweep for {item.id}")
    return Body(item.id, solids, _box(shape.wrapped), cycle.speed(item.id, shape.bounding_box()), hardware)


def _common(left, right):
    # Use the actual solids, including fitted hardware, rather than the
    # collision proxies or a bounding box as a positive witness.
    solids = []
    for a in left:
        for b in right:
            op = BRepAlgoAPI_Common(a, b)
            if not op.IsDone():
                raise ValueError("CAD intersection did not finish")
            solids.extend(Compound(op.Shape()).solids())
    return Compound(solids) if solids else None


def _contains(outer, inner):
    return all(outer[0][i] <= inner[0][i] + _GUARD_MM and outer[1][i] >= inner[1][i] - _GUARD_MM
               for i in range(3))


def _distance(left, right):
    # OCC can report a positive surface gap even for nested solids.
    # Only accept it when the outer boundaries cannot enclose one another.
    gap = math.inf
    for a in left:
        for b in right:
            query = BRepExtrema_DistShapeShape(a, b)
            if not query.IsDone() or not math.isfinite(query.Value()):
                raise ValueError("CAD distance unavailable")
            if query.Value() > _GUARD_MM:
                first, second = _box(a), _box(b)
                if _contains(first, second) or _contains(second, first):
                    if _common([a], [b]) is not None:
                        return 0.
            gap = min(gap, query.Value())
    return gap


def _slide_clear(slider, fixed, cycle):
    if slider.name not in cycle.slide_ranges or fixed.name in cycle.groups:
        return False
    # The box swept over both extremes encloses all translated positions.
    # Its intersection can clear a guide in sliding contact but cannot fail it.
    shifts = cycle.slide_ranges[slider.name]
    lo, hi = [tuple(corner[i] + pick(s[i] for s in shifts) for i in range(2)) + (corner[2],)
              for corner, pick in zip(slider.bounds, (min, max))]
    if _box_gap((lo, hi), fixed.bounds) > _GUARD_MM:
        return True
    center = tuple((a + b) / 2 for a, b in zip(lo, hi))
    box = Pos(*center) * Box(*(b - a for a, b in zip(lo, hi)))
    return _common([box.solids()[0].wrapped], fixed.solids) is None


def _separate_z(a, b):
    # Planar motion preserves height and projected area. A thin bounding
    # box overlap at a shared horizontal face cannot exceed this volume.
    depth = min(a.bounds[1][2], b.bounds[1][2]) - max(a.bounds[0][2], b.bounds[0][2])
    area = min((hi[0] - lo[0]) * (hi[1] - lo[1]) for lo, hi in (a.bounds, b.bounds))
    return depth * area <= _INTERFERENCE_TOLERANCE_MM3


def _radius(solids, center):
    # Four bounding boxes give sixteen support directions. Every radial
    # vector lies within pi/16 of one, including points on curved faces.
    extent = 0.
    for angle in (0, 22.5, 45, 67.5):
        frame = Rot(0, 0, angle) * Pos(-center[0], -center[1], 0)
        for solid in solids:
            for corner in _box(solid.Moved(frame.wrapped)):
                extent = max(extent, abs(corner[0]), abs(corner[1]))
    return (extent + _GUARD_MM) / math.cos(math.pi / 16)


def _pivot_clear(rotor, other, center):
    # In the other body's frame the common pin is stationary. Bound all
    # material at shared heights by a cylinder about that pin. The head
    # of a shaft above a plate need not fit through its journal.
    lo, hi = rotor.bounds
    bottom = max(lo[2], other.bounds[0][2])
    top = min(hi[2], other.bounds[1][2])
    z = (bottom + top) / 2
    solids = rotor.solids
    if bottom > lo[2] or top < hi[2]:
        slab = Pos((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, z) * Box(
            hi[0] - lo[0] + 2, hi[1] - lo[1] + 2, top - bottom)
        clipped = _common(solids, [slab.solids()[0].wrapped])
        if not clipped:
            return False
        solids = [s.wrapped for s in clipped.solids()]
    # Intersect each body with the other's invariant cylinder in turn.
    # This retains every possible collision while trimming away e.g. a
    # distant post, then the flange above the remaining bearing surface.
    opposite = other.solids
    for _ in range(3):
        bounds = [_box(s) for s in solids]
        bottom = min(box[0][2] for box in bounds)
        top = max(box[1][2] for box in bounds)

        def cylinder(radius):
            return (Pos(*center, (bottom + top) / 2) * Cylinder(radius, top - bottom)).solids()[0].wrapped

        clipped = _common([cylinder(_radius(solids, center))], opposite)
        if clipped is None:
            return True
        # A belt touches its pulley throughout the cycle. Accept a tighter
        # cylinder only if subtracting it leaves no material outside it.
        tight = cylinder(max(abs(p[i] - center[i]) for box in bounds for p in box for i in range(2)))
        if _common([tight], opposite) is None:
            for solid in solids:
                cut = BRepAlgoAPI_Cut(solid, tight)
                if not cut.IsDone() or Compound(cut.Shape()).solids():
                    break
            else:
                return True
        solids, opposite = [s.wrapped for s in clipped.solids()], solids
    return False


def _pairs(spec, built, cycle, evidence):
    bodies = []
    for item in built.values():
        if item.part is None:
            if item.node.spec.source:
                raise ValueError(f"Missing geometry for {item.id}")
            continue
        bodies.append(_body(item, item.part, cycle))
        if item.hardware:
            # A declared gear mesh only exempts the two wheel solids. The
            # screws on one hub can still strike the opposite wheel.
            hardware = Compound([f.pose * f.shape for f in item.hardware])
            bodies.append(_body(item, hardware, cycle, hardware=True))
    missing = cycle.groups.keys() - {b.name for b in bodies}
    if missing:
        raise ValueError(f"Missing moving geometry for {sorted(missing)[0]}")
    meshes = {frozenset((e.driver, e.driven)) for e in spec.edges if e.kind == "gear"}
    evidence["excluded_meshes"] = [sorted(pair) for pair in sorted(meshes, key=sorted)]
    radii = {a: _radius(a.solids, cycle.axes[a.name]) for a in bodies if a.name in cycle.axes}
    pairs = []
    for a, b in combinations(bodies, 2):
        if cycle.groups.get(a.name) == cycle.groups.get(b.name):
            continue
        if not (a.hardware or b.hardware) and frozenset((a.name, b.name)) in meshes:
            continue
        evidence["pairs"] += 1
        if _separate_z(a, b) or _slide_clear(a, b, cycle) or _slide_clear(b, a, cycle):
            continue
        if a in radii and b in radii:
            if math.dist(cycle.axes[a.name], cycle.axes[b.name]) > radii[a] + radii[b]:
                continue
        if any(_clear_rotation(m, s, cycle, radii) for m, s in ((a, b), (b, a))):
            continue
        pairs.append((a, b))
    return pairs


def _clear_rotation(m, s, cycle, radii):
    if (m.name, s.name) in cycle.pins:
        return _pivot_clear(m, s, cycle.pins[m.name, s.name])
    if s.name not in cycle.groups and m in radii:
        x, y = cycle.axes[m.name]
        r = radii[m]
        box = ((x - r, y - r, m.bounds[0][2]), (x + r, y + r, m.bounds[1][2]))
        if _box_gap(box, s.bounds) > _GUARD_MM:
            return True
        return _pivot_clear(m, s, (x, y))
    return False


def _obstruction(cycle, a, b, hit, evidence):
    # The two stops are confirmed blocked poses approached from rest, not
    # a claim that every angle between them interferes. Stay on the hit
    # side of each bracket, even if a second contact lies along the path.
    period = math.tau * cycle.turns
    stop = dict(period_rad=period, low_rad=hit, high_rad=hit, pieces=[a.name, b.name])
    evidence["obstruction"] = stop
    evidence["stop_probes"] = 0

    def blocked(angle):
        evidence["stop_probes"] += 1
        poses = cycle.at(angle)
        common = _common(a.at(poses.get(a.name)), b.at(poses.get(b.name)))
        if common is None:
            return False
        volume = common.volume
        if not 0 < volume < math.inf:
            raise ValueError("Invalid obstruction volume")
        return volume > _INTERFERENCE_TOLERANCE_MM3

    def boundary(rest):
        inside = hit
        outside = rest
        # At most 35 halvings for the 256-turn cycle cap.
        for _ in range(35):
            if abs(inside - outside) < 1e-7:
                break
            mid = (inside + outside) / 2
            if blocked(mid):
                inside = mid
            else:
                outside = mid
        return inside

    try:
        if blocked(0):
            raise ValueError("Interference at the assembled pose")
        stop["low_rad"], stop["high_rad"] = boundary(0), boundary(period)
    except Exception as exc:
        # Refinement is optional. Never downgrade an established failure.
        evidence["stop_warning"] = f"Using the collision witness alone. {exc}"


def _sweep(cycle, pairs, evidence):
    # Breadth first, so a touching interface cannot starve the rest of
    # the cycle of coarse probes while refining its first contact.
    pending = deque([(0., math.tau * cycle.turns, pairs)])
    unresolved = set()
    while pending:
        low, high, candidates = pending.popleft()
        mid = (low + high) / 2
        poses = cycle.at(mid)
        evidence["poses"] += 1
        if evidence["poses"] > _MAX_NODES:
            raise ValueError("Cycle refinement budget exhausted")
        boxes = {}
        shapes = {}
        refine = []
        for a, b in candidates:
            ids = (a.name, b.name)
            for part in (a, b):
                if part not in boxes:
                    pose = poses.get(part.name)
                    boxes[part] = _moved_box(_rows(pose), part.bounds) if pose else part.bounds
            # The minimum distance changes by at most the sum of the two
            # travel bounds. A clear midpoint then clears the whole interval.
            bound = (a.speed + b.speed) * (high - low) / 2 + _GUARD_MM
            if _box_gap(boxes[a], boxes[b]) > bound:
                continue
            for part in (a, b):
                if part not in shapes:
                    shapes[part] = part.at(poses.get(part.name))
            evidence["distances"] += 1
            if evidence["distances"] > _MAX_DISTANCES:
                raise ValueError(f"Distance budget exhausted near {a.name} and {b.name}")
            gap = _distance(shapes[a], shapes[b])
            if gap > bound:
                continue
            if gap <= _GUARD_MM:
                evidence["intersections"] += 1
                if evidence["intersections"] > _MAX_COMMONS:
                    raise ValueError(f"Persistent contact near {a.name} and {b.name}")
                common = _common(shapes[a], shapes[b])
                if common is not None and not 0 < common.volume < math.inf:
                    raise ValueError(f"Invalid intersection volume near {a.name} and {b.name}")
                if common is not None and common.volume > _INTERFERENCE_TOLERANCE_MM3:
                    witness = dict(pieces=list(ids), input_deg=math.degrees(mid), overlap_mm3=common.volume)
                    witness["hardware_on"] = [p.name for p in (a, b) if p.hardware]
                    evidence["collision"] = witness
                    _obstruction(cycle, a, b, mid, evidence)
                    first, second = (f"hardware on {p.name}" if p.hardware else p.name for p in (a, b))
                    return ("fail", f"{first} and {second} overlap by {common.volume:.6g} mm3 "
                            f"at {math.degrees(mid):.6f} degrees of driven input rotation."
                            + _collision_hint(common, at_rest=False))
            if high - low < 1e-6:
                unresolved.add(ids)
            else:
                refine.append((a, b))
        if refine:
            pending.append((low, mid, refine))
            pending.append((mid, high, refine))
    if unresolved:
        a, b = min(unresolved)
        raise ValueError(f"Cannot exclude contact between {a} and {b}")
    turns = "turn" if cycle.turns == 1 else "turns"
    return ("pass", f"No interference over {cycle.turns} input {turns} across {evidence['pairs']} moving pairs."
            + (" Declared gear meshes excluded." if evidence["excluded_meshes"] else ""))


def check_cycle(spec, built, report):
    evidence = dict(pairs=0, poses=0, distances=0, intersections=0,
                    tolerance_mm3=_INTERFERENCE_TOLERANCE_MM3)
    report.gears["cycle"] = evidence
    try:
        cycle = CyclePose(spec, report.joints)
        evidence["input_turns"] = cycle.turns
        pairs = _pairs(spec, built, cycle, evidence)
        status, detail = _sweep(cycle, pairs, evidence)
    except Exception as exc:
        status, detail = "not_checked", f"Coordinated cycle incomplete. {exc}"
    evidence["status"] = status
    report.checks.append(Check("cycle_collision", "cycle_collision", "shaft network", status, detail))
    (report.summary if status == "pass" else report.open).append(detail)
