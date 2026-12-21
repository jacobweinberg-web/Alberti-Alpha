"""Axial insertion from outside a fixed assembly, with hardware at its final orientation."""

from __future__ import annotations

from itertools import combinations
from math import isfinite
from typing import TYPE_CHECKING

from build123d import Align, Axis, Box, Cylinder, Pos, Solid

from tcad import hardware

if TYPE_CHECKING:
    from tcad.pipeline import Built, Fastener, Joint
    from tcad.schema import Requirement


def _sweep(fastener: Fastener, reach: float):
    # The installed shank already passed the hole checks. Above the seat, the head
    # sweeps a full disk even though the final head has a recessed socket.
    if fastener.kind == "screw":
        name, _ = hardware.parse_screw(fastener.size)
        radius = hardware.SIZES[name].head_diameter / 2
        return Cylinder(radius, reach, align=(Align.CENTER, Align.CENTER, Align.MIN))
    if fastener.kind == "bolt":
        name, _ = hardware.parse_screw(fastener.size)
        return hardware.hex_head(name, reach)
    # Nuts and washers are constant sections with a clear central hole.
    base = fastener.shape.faces().filter_by(Axis.Z).sort_by(Axis.Z)[0]
    return Solid.extrude(base, (0, 0, reach))


def installed_conflicts(built: dict[str, Built]) -> dict[str, tuple[str, str]]:
    """Check separate fastener stacks in the final pose, across all connections."""
    from tcad.pipeline import _INTERFERENCE_TOLERANCE_MM3, _box, _box_gap, _point

    placed = []
    for holder in built.values():
        for fastener in holder.hardware:
            pose = holder.world * fastener.pose
            shape = pose * fastener.shape
            placed.append((fastener, shape, _box(shape.wrapped), tuple(pose.position)))
    conflicts = {}
    for (a, first, box_a, at), (b, second, box_b, bt) in combinations(placed, 2):
        if a.connection == b.connection and a.hole is not None and a.hole == b.hole:
            continue
        if _box_gap(box_a, box_b) > 0:
            continue
        pair = (f"{a.connection} {a.kind} at {_point(at)} mm and "
                f"{b.connection} {b.kind} at {_point(bt)} mm")
        try:
            shared = first & second
            volume = 0 if shared is None else shared.volume
            if not isfinite(volume) or volume < 0:
                raise ValueError("Invalid hardware intersection")
        except (RuntimeError, ValueError):
            for key in (a.connection, b.connection):
                conflicts.setdefault(key, ("not_checked", f"Could not check interference between {pair}"))
            continue
        if volume > _INTERFERENCE_TOLERANCE_MM3:
            for key in (a.connection, b.connection):
                conflicts[key] = ("fail", f"Installed {pair} overlap by {volume:.4g} mm3")
    return conflicts


def insertion_issue(connection: str, built: dict[str, Built]) -> str | None:
    """Find a blocker in the assembled parts. Assembly order and driver access remain open."""
    from tcad.pipeline import _INTERFERENCE_TOLERANCE_MM3, _box, _moved_box, _rows

    parts = [(item.id, item.part, _box(item.part.wrapped), item.world)
             for item in built.values() if item.part is not None]
    for holder in built.values():
        for fastener in holder.hardware:
            if fastener.connection != connection:
                continue
            seat = holder.world * fastener.pose
            local = seat.inverse()
            try:
                bounds = fastener.shape.bounding_box()
                reach = bounds.max.Z
                radius = max(bounds.size.X, bounds.size.Y) / 2
                candidates = []
                for name, part, box, world in parts:
                    pose = local * world
                    low, high = _moved_box(_rows(pose), box)
                    if high[2] <= 0 or any(low[i] > radius or high[i] < -radius for i in (0, 1)):
                        continue
                    candidates.append((name, pose, part))
                    reach = max(reach, high[2])
                if not candidates:
                    continue
                sweep = _sweep(fastener, reach + 1)
                for name, pose, part in candidates:
                    common = sweep & (pose * part)
                    if common is not None and common.volume > _INTERFERENCE_TOLERANCE_MM3:
                        point = ", ".join(f"{v:g}" for v in seat.position)
                        return (f"{name} blocks straight insertion of the {fastener.size} {fastener.kind} "
                                f"at [{point}] mm in the assembled pose. Check assembly order or change access.")
            except (RuntimeError, ValueError):
                return f"Could not resolve the axial insertion path for the {fastener.size} {fastener.kind}."
    return None


def check_insertion(requirement: Requirement, built: dict[str, Built], joints: list[Joint] | None = None) -> dict:
    """Sweep a box into a stationary receiver, then check the fit as the cover returns."""
    from tcad.pipeline import _SWEEP_STEPS, _box

    spec = requirement.insertion
    assert spec is not None
    evidence = {"method": "straight_box_sweep", "physically_validated": False,
                "insertion": spec.model_dump(mode="json", exclude_none=True)}

    def result(status, detail, value=None):
        return {"id": requirement.id, "statement": requirement.statement, "status": status,
                "detail": detail, "value": value, "evidence": evidence}

    missing = {spec.receiver, *spec.removed} - {key for key, item in built.items() if item.part is not None}
    if missing or any(item.part is None and item.node.spec.source for item in built.values()):
        return result("not_checked", f"Missing insertion geometry. Check receiver, covers and rebuilds: {sorted(missing)}")

    hinge = None
    if spec.open_joint is not None:
        hinge = next((j for j in joints or () if j.id == spec.open_joint), None)
        if hinge is None or hinge.kind != "hinge" or hinge.unweighed or not hinge.moves:
            return result("not_checked", f"Need a fully placed hinge for {spec.open_joint}")
        if spec.open_deg is None or not hinge.low <= spec.open_deg <= hinge.high:
            return result("not_checked", f"Opening angle outside {hinge.id} travel")
        if spec.receiver in hinge.moves or spec.removed:
            return result("not_checked", "Hinged insertion needs a stationary receiver and all covers installed")
        if any(key not in built or built[key].part is None for key in hinge.moves):
            return result("not_checked", f"Missing moving geometry for {hinge.id}")
        evidence.update(method="hinged_box_sweep", moving=hinge.moves, closure_steps=_SWEEP_STEPS)

    axis = "xyz".index(spec.entry[1])
    sign = 1 if spec.entry[0] == "+" else -1
    try:
        parts = {key: item.world * item.assembled() for key, item in built.items() if item.part is not None}
        if hinge:
            closed = {key: parts[key] for key in hinge.moves}
            opened = hinge.at(spec.open_deg)
            parts.update({key: opened * shape for key, shape in closed.items()})
        bounds = {key: _box(part.wrapped) for key, part in parts.items()}
        low = [c - size / 2 for c, size in zip(spec.center_mm, spec.size_mm)]
        high = [c + size / 2 for c, size in zip(spec.center_mm, spec.size_mm)]
        # Fasteners can block the path but cannot enlarge the seat.
        bottom, top = _box(built[spec.receiver].placed().wrapped)
        if any(low[i] < bottom[i] - 1e-7 or high[i] > top[i] + 1e-7 for i in range(3)):
            return result("fail", f"Seated payload lies outside the bounds of {spec.receiver}")
        for i in range(3):
            if i != axis:
                low[i] -= spec.side_clearance_mm
                high[i] += spec.side_clearance_mm
        entry_end = high if sign > 0 else low
        entry_end[axis] += sign * spec.headroom_mm

        def envelope():
            return Pos(*low) * Box(*(h - l for l, h in zip(low, high)), align=(Align.MIN,) * 3)

        seated = envelope()
        # Translation along a box axis has an exact rectangular swept volume.
        for lower, upper in bounds.values():
            if sign > 0:
                high[axis] = max(high[axis], upper[axis])
            else:
                low[axis] = min(low[axis], lower[axis])
        swept = envelope()
        worst = 0.0
        blocker = ""

        def measure(probe, part, reason):
            nonlocal worst, blocker
            common = probe & part
            volume = 0.0 if common is None else common.volume
            if not isfinite(volume) or volume < 0:
                raise ValueError(f"Invalid intersection volume checking {reason}")
            if volume > worst:
                worst = volume
                blocker = reason

        for key, part in parts.items():
            if key in spec.removed:
                measure(seated, part, f"{key} obstructs the seated envelope")
            else:
                measure(swept, part, f"{key} blocks insertion from {spec.entry}")
        if hinge:
            # A full turn covers all closure phases. The exact opening was checked above.
            sweep = max(-360.0, min(360.0, spec.open_deg))
            for step in range(_SWEEP_STEPS):
                angle = sweep * step / _SWEEP_STEPS
                pose = hinge.at(angle)
                for key, shape in closed.items():
                    measure(seated, pose * shape, f"{key} obstructs the seated envelope at {angle:g} degrees")
        if worst > 0:
            return result("fail", f"{blocker} including requested clearance ({worst:g} mm3 overlap)", worst)
        if hinge:
            return result("pass", f"Straight path from {spec.entry} at {spec.open_deg:g} degrees and sampled "
                          f"closure of {hinge.id} clear with declared margins", 0.0)
        return result("pass", f"Straight path from {spec.entry} and final fit clear with declared margins", 0.0)
    except (ValueError, RuntimeError, ArithmeticError) as error:
        return result("not_checked", f"Could not resolve insertion geometry: {error}")
