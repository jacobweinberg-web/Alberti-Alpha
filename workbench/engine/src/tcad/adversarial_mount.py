"""Paired plate-bracket mount and straight fastener insertion experiments."""

from math import sqrt
from random import Random
from types import SimpleNamespace

from build123d import Axis, Box, Cylinder, GeomType, Pos, Rot

from tcad import Model, hardware
from tcad.access import insertion_issue, installed_conflicts
from tcad.pipeline import Built, Fastener, _check_mount
from tcad.schema import MechanicalMount

FAMILIES = ("mount", "access", "installed_hardware")


def _piece(name, part, world):
    return Built(SimpleNamespace(spec=SimpleNamespace(id=name)), part=part, world=world)


def _mount(index, rng, defect):
    mode = ("buried", "post", "broken_rim", "duplicate", "shift", "diameter")[index % 6]
    pitch = rng.randint(24, 48)
    thickness = rng.randint(4, 10)
    diameter = rng.choice((2.2, 3.2, 4.2, 5.5))
    error = rng.randint(2, 8) / 10
    x = pitch / 2
    z = thickness / 2
    plate = Box(pitch + 20, 24, thickness)
    plate -= Cylinder(diameter / 2, thickness + 2).moved(Pos(-x, 0, 0))
    # Alter only the right-hand feature. The left hole remains a valid match.
    fault = mode if defect else None
    center = x + error if fault == "shift" else x
    size = diameter - error if fault == "diameter" else diameter
    height = {"post": thickness, "buried": -1 - error}.get(fault, 0)
    cutter = Cylinder(size / 2, thickness + 2).moved(Pos(center, 0, height))
    plate = plate + cutter if fault == "post" else plate - cutter
    if fault == "broken_rim":
        plate -= Box(12, diameter / 2, thickness + 2).moved(Pos(x + 6, 0, 0))

    model = Model()
    model.part = plate
    model.tag("top", next(f for f in plate.faces().filter_by(Axis.Z) if abs(f.center().Z - z) < 1e-7))
    model.tag("holes", plate.faces().filter_by(GeomType.CYLINDER))
    item = _piece("plate", plate, Pos(0, 0, 0))
    item.entities, _ = model.resolve("plate")
    target = -x if fault == "duplicate" else x
    mount = MechanicalMount(type="mechanical_mount", id="mount", face="top", bolt_pattern={
        "holes": "holes", "hole_diameter_mm": diameter, "positions_mm": [(-x, 0, z), (target, 0, z)],
    })
    result = _check_mount(item, mount)
    return result.status, result.detail, {
        "mode": mode, "pitch_mm": pitch, "thickness_mm": thickness, "diameter_mm": diameter,
        "right_x_mm": center, "right_target_x_mm": target, "right_diameter_mm": size,
        "tool_center_z_mm": height, "fault": fault,
    }


def _access(index, rng, defect):
    kind = ("screw", "washer", "nut")[index % 3]
    name = rng.choice(sorted(hardware.SIZES))
    size = hardware.SIZES[name]
    label = hardware.screw_name(name, 16) if kind == "screw" else name
    shape = hardware.screw(name, 16) if kind == "screw" else getattr(hardware, kind)(name)
    # A circular aperture must clear the hexagon's corners, not just its flats.
    radius = {"screw": size.head_diameter / 2, "washer": size.washer_diameter / 2,
              "nut": size.nut_width / sqrt(3)}[kind]
    margin = rng.randint(15, 45) / 100
    shift = 0 if kind == "nut" else rng.randint(0, 20) / 10
    aperture = radius + shift + (-margin if defect else margin)
    angles = [rng.randrange(-180, 180) for _ in range(3)]
    gap = rng.randint(10, 40)
    world = Pos(8, 20, 3) * Rot(*angles)
    plate = Box(24, 24, 4) - Cylinder(size.diameter / 2 + 0.2, 6)
    holder = _piece("plate", plate, world)
    holder.hardware.append(Fastener(kind, label, "joint", shape, Pos(0, 0, 2), 1))
    guard = Box(28, 28, 3) - Cylinder(aperture, 5).moved(Pos(shift, 0, 0))
    roof = _piece("guard", guard, world * Pos(0, 0, gap + 2))
    issue = insertion_issue("joint", {"plate": holder, "guard": roof})
    status = "pass" if issue is None else "not_checked" if issue.startswith("guard blocks straight insertion") else "error"
    return status, issue or "Straight path clear", {
        "kind": kind, "size": label, "rotation_deg": angles, "guard_z_mm": gap,
        "offset_mm": shift, "aperture_radius_mm": aperture, "fastener_radius_mm": radius,
        "radial_margin_mm": aperture - shift - radius,
    }


def _installed(index, rng, defect):
    # Equal circular heads (or washers) in a common seating plane touch
    # exactly at one outside diameter, regardless of the world frame.
    name = rng.choice(sorted(hardware.SIZES))
    size = hardware.SIZES[name]
    washers = index % 2 == 1
    separate = index % 4 >= 2
    diameter = size.washer_diameter if washers else size.head_diameter
    margin = rng.randint(15, 45) / 100
    pitch = diameter + (-margin if defect else margin)
    angles = [rng.randrange(-180, 180) for _ in range(3)]
    frame = Pos(8, -12, 4) * Rot(*angles)
    built = {"a": _piece("a", None, frame)}
    if separate:
        built["b"] = _piece("b", None, frame * Pos(pitch, 0, 0))
    for i in range(2):
        key, hole = ("b", 0) if separate and i else ("a", i)
        stack = built[key].hardware
        pose = Pos(hole * pitch, 0, 0)
        if washers:
            stack.append(Fastener("washer", name, key, hardware.washer(name), pose, 1, hole))
            pose = pose * Pos(Z=size.washer_thickness)
        stack.append(Fastener("screw", hardware.screw_name(name, 16), key,
                              hardware.screw(name, 16), pose, 1, hole))
    issues = installed_conflicts(built)
    status, detail = issues.get("a", ("pass", "Separate stacks clear"))
    if separate and issues.get("a") != issues.get("b"):
        status, detail = "error", "Hardware conflict did not reach both connections"
    return status, detail, {
        "size": name, "washers": washers, "separate_connections": separate, "rotation_deg": angles,
        "pitch_mm": pitch, "outer_diameter_mm": diameter, "gap_mm": pitch - diameter,
    }


def evaluate(family: str, index: int, seed: int, defect: bool) -> tuple[str, str, dict]:
    rng = Random(f"{seed}:{family}:{index}")
    return {"mount": _mount, "access": _access, "installed_hardware": _installed}[family](index, rng, defect)
