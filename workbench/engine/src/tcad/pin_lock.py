"""Rigid parallel removable pins across the two members of a hinge."""

from __future__ import annotations

from math import asin, degrees, dist, radians, sin

from build123d import Cylinder, Pos

from tcad.gate import _LINEAR, _opening, _volume


def check_pin_lock(requirement, tree, built, joints, checks):
    from tcad.pipeline import _box, _lost

    spec = requirement.pin_lock
    row = requirement.model_dump(mode="json", exclude_none=True)
    evidence = dict(method="parallel_pin", physically_validated=False)
    motion = next((c for c in checks if c.id == f"motion:{spec.joint}"), None)
    evidence["released_motion"] = motion.status if motion else "not_checked"

    def result(status, detail, value=None):
        return dict(row, status=status, detail=detail, value=value, evidence=evidence)

    joint = next((j for j in joints if j.id == spec.joint), None)
    connection = next(c for c in tree.spec.connections if c.id == spec.joint)
    fixed, moving = connection.still, connection.moving
    axis = "xyz".index(spec.entry[1])
    if (not joint or _lost(list(built.values())) or fixed in joint.moves or moving not in joint.moves
            or any(k not in built or built[k].part is None for k in (fixed, moving))):
        return result("not_checked", "Need complete geometry on both hinge members")
    if any(abs(v) > 1e-9 for i, v in enumerate(joint.axis) if i != axis):
        return result("not_checked", "Only a straight pin parallel to the hinge is supported")

    try:
        parts = {k: item.world * item.assembled() for k, item in built.items() if item.part is not None}
        boxes = [_box(part.wrapped) for part in parts.values()]
        center = spec.center_mm
        low, high = center[axis] - spec.length_mm / 2, center[axis] + spec.length_mm / 2
        start, end = low, high
        if spec.entry[0] == "+":
            end = max(high, max(b[1][axis] for b in boxes) + 1)
        else:
            start = min(low, min(b[0][axis] for b in boxes) - 1)

        def cylinder(diameter, a, b):
            point = list(center)
            point[axis] = (a + b) / 2
            rotation = [(0, 90, 0), (-90, 0, 0), (0, 0, 0)][axis]
            return Pos(*point) * Cylinder(diameter / 2, b - a, rotation=rotation)

        # Straight removal traverses the same volume in reverse.
        sweep = cylinder(spec.diameter_mm, start, end)
        clearance = cylinder(spec.hole_diameter_mm, start, end)
        blocked = {key: _volume(sweep & part) for key, part in parts.items()}
        tight = {key: _volume(clearance & part) for key, part in parts.items()}
        holes = {key: _opening(built[key].placed(), axis, spec) for key in (fixed, moving)}
        evidence.update(holes=holes, pin_overlap_mm3=blocked, clearance_overlap_mm3=tight)
        value = max(sum(blocked.values()), sum(tight.values()))
        issues = []
        for key, hole in holes.items():
            if not hole:
                issues.append(f"{key} needs a complete cylindrical eye")
                continue
            if hole["error_mm"] > _LINEAR:
                issues.append(f"{key} eye at {hole['center_mm']} mm, diameter {hole['diameter_mm']:g} mm. "
                              f"Align with {center} mm along {spec.entry[1]} and use diameter {spec.hole_diameter_mm:g} mm")
            if abs(hole["center_mm"][axis] - center[axis]) * 2 + hole["depth_mm"] > spec.length_mm + _LINEAR:
                issues.append(f"Seated pin must span the entire {key} eye")
        for key in parts:
            if blocked[key] or tight[key]:
                issues.append(f"{key} obstructs {spec.entry} insertion by {blocked[key]:.6g} mm3 "
                              f"({tight[key]:.6g} mm3 including clearance). Clear the path after joining the solids")
        if issues:
            return result("fail", ". ".join(issues), value)

        # At each cross-section the pin centre has half the diametral play.
        # Once the two allowed disks separate, even a floating parallel pin
        # cannot follow the moving eye. Also require actual solid interference.
        radius = dist([x for i, x in enumerate(center) if i != axis],
                      [x for i, x in enumerate(joint.origin) if i != axis])
        pin = cylinder(spec.diameter_mm, low, high)
        evidence["locked_trials"] = trials = []
        for limit in (joint.low, joint.high):
            if abs(limit) <= spec.max_play_deg:
                continue
            angle = spec.max_play_deg
            if radius:
                # Avoid stepping right through a small eye on a long lever.
                chord = spec.clearance_mm + spec.diameter_mm / 2
                angle = min(angle, degrees(2 * asin(min(1, chord / (2 * radius)))))
            separation = 2 * radius * sin(radians(angle) / 2)
            angle = angle if limit > 0 else -angle
            overlap = _volume(pin & (joint.at(angle) * built[moving].placed()))
            trials.append(dict(angle_deg=angle, separation_mm=separation, overlap_mm3=overlap))
            if separation <= spec.clearance_mm + _LINEAR or not overlap:
                return result("fail", f"Pin does not establish a stop within {spec.max_play_deg:g} degrees. "
                              "Move the clasp farther from the hinge or reduce play")
        if not trials:
            return result("not_checked", "No travel beyond the allowed play")
    except (ValueError, RuntimeError, ArithmeticError, TypeError) as error:
        return result("not_checked", f"Could not resolve pin geometry: {error}")

    if not motion or motion.status != "pass":
        return result(evidence["released_motion"], f"Pin seats and blocks lift. Released motion: "
                      f"{motion.detail if motion else 'unavailable'}")
    return result("pass", f"{spec.diameter_mm:g} mm pin clears {fixed} and {moving} from {spec.entry}, "
                  f"blocks travel within {spec.max_play_deg:g} deg and withdraws. "
                  f"Released motion passed sampled checks from {joint.low:g} to {joint.high:g} degrees", value)
