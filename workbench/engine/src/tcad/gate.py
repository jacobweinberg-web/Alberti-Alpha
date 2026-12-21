"""Check an assembled slide gate at two declared positions."""

from __future__ import annotations

from math import dist, isfinite

from build123d import Cylinder, GeomType, Pos

# Numerical noise only. These thresholds do not grant manufacturing clearance.
_LINEAR = 1e-6
_VOLUME = 1e-6


def _volume(shape):
    value = 0.0 if shape is None else shape.volume
    if not isfinite(value) or value < -_VOLUME:
        raise ValueError("Invalid solid volume")
    return 0.0 if value <= _VOLUME else value


def _opening(part, axis, gate):
    """Find the closest complete cylindrical wall with two coaxial circular rims."""
    candidates = []
    for face in part.faces().filter_by(GeomType.CYLINDER):
        rims = [edge for edge in face.edges().filter_by(GeomType.CIRCLE) if edge.is_closed]
        if len(rims) != 2:
            continue
        a, b = (tuple(edge.arc_center) for edge in rims)
        center = tuple((p + q) / 2 for p, q in zip(a, b))
        if abs(a[axis] - b[axis]) <= _LINEAR or any(abs(a[i] - b[i]) > _LINEAR for i in range(3) if i != axis):
            continue
        error = dist([v for i, v in enumerate(center) if i != axis],
                     [v for i, v in enumerate(gate.center_mm) if i != axis])
        diameter = rims[0].radius * 2
        candidates.append((max(error, abs(diameter - gate.hole_diameter_mm)), center, diameter, abs(a[axis] - b[axis])))
    if not candidates:
        return None
    error, center, diameter, depth = min(candidates)
    return dict(center_mm=center, diameter_mm=diameter, depth_mm=depth, error_mm=error)


def _measure(gate, connection, joint, built):
    from tcad.pipeline import _box, _lost

    axis = "xyz".index(gate.axis)
    if abs(joint.axis[axis]) > _LINEAR or _lost(list(built.values())):
        raise ValueError("Need complete geometry and slide travel perpendicular to the passage")
    fixed, moving = connection.still, connection.moving
    if fixed in joint.moves or moving not in joint.moves or any(built[k].part is None for k in (fixed, moving)):
        raise ValueError("Gate needs a solid on each side of the slide")

    def pose(key, position):
        world = built[key].world
        return joint.at(position) * world if key in joint.moves else world

    opened = {k: pose(k, gate.open_mm) * item.assembled() for k, item in built.items() if item.part is not None}
    boxes = [_box(part.wrapped) for part in opened.values()]
    low, high = min(box[0][axis] for box in boxes), max(box[1][axis] for box in boxes)
    rotation = [(0, 90, 0), (-90, 0, 0), (0, 0, 0)][axis]

    def cylinder(radius, height, middle):
        point = list(gate.center_mm)
        point[axis] = middle
        return Pos(*point) * Cylinder(radius, height, rotation=rotation)

    gauge = cylinder(gate.gauge_diameter_mm / 2, high - low + 2, (high + low) / 2)
    nominal = cylinder(gate.hole_diameter_mm / 2, high - low + 2, (high + low) / 2)
    blocked = {k: _volume(gauge & part) for k, part in opened.items()}
    holes = {}
    for key in (fixed, moving):
        part = pose(key, gate.open_mm) * built[key].part
        holes[key] = _opening(part, axis, gate)
        if holes[key]:
            holes[key]["obstruction_mm3"] = _volume(nominal & part)

    if hole := holes[moving]:
        if 2 * abs(hole["center_mm"][axis] - gate.center_mm[axis]) + gate.thickness_mm > hole["depth_mm"] + _LINEAR:
            raise ValueError("The moving cylindrical wall does not span the specified cover thickness")
    closed = pose(moving, gate.closed_mm) * built[moving].part
    plug = cylinder(gate.hole_diameter_mm / 2 + gate.margin_mm, gate.thickness_mm, gate.center_mm[axis])
    missing = _volume(plug - closed)
    return dict(open_holes=holes, gauge_overlap_mm3=blocked, missing_cover_mm3=missing)


def check_gate(requirement, tree, built, joints):
    gate = requirement.gate
    row = requirement.model_dump(mode="json", exclude_none=True)
    evidence = dict(method="assembled_slide_gate", physically_validated=False)
    joint = next((j for j in joints if j.id == gate.joint), None)
    try:
        if joint is None:
            raise ValueError("Slide could not be placed")
        connection = next(c for c in tree.spec.connections if c.id == gate.joint)
        evidence.update(_measure(gate, connection, joint, built))
    except (ArithmeticError, RuntimeError, ValueError, TypeError) as error:
        return dict(row, evidence=evidence, status="not_checked", value=None, detail=f"Gate unresolved: {error}")

    holes = evidence["open_holes"]
    blocked = sum(evidence["gauge_overlap_mm3"].values())
    missing = evidence["missing_cover_mm3"]
    detail = (f"At {gate.open_mm:g} mm gauge obstruction {blocked:.6g} mm3. "
              f"At {gate.closed_mm:g} mm missing cover {missing:.6g} mm3 including {gate.margin_mm:g} mm margin.")
    for key, hole in holes.items():
        if not hole:
            return dict(row, evidence=evidence, status="fail", value=None,
                        detail=f"{detail} No complete round opening on {key}.")
        detail += f" {key} centre {tuple(round(v, 6) for v in hole['center_mm'])} mm, diameter {hole['diameter_mm']:g} mm."
    value = max(blocked, missing, *(h["obstruction_mm3"] for h in holes.values()))
    aligned = all(h["error_mm"] <= _LINEAR for h in holes.values())
    if any(h["obstruction_mm3"] for h in holes.values()):
        detail += " Material obstructs the nominal through-hole."
    if not aligned:
        detail += " Hole position or diameter differs from the declared opening."
    return dict(row, evidence=evidence, value=value, status="pass" if aligned and not value else "fail", detail=detail)
