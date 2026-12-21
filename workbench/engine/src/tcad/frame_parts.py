"""Generic layout components. Dimensions are design choices, not supplier specifications."""

from build123d import Align, Axis, Box, Cylinder, GeomType, Pos, Rot

from tcad import Model

_UP = Align.CENTER, Align.CENTER, Align.MIN


def _pattern(pitch):
    return [[x, y, 0] for x in (-pitch / 2, pitch / 2) for y in (-pitch / 2, pitch / 2)]


def _holes(model, part, name, diameter):
    model.tag(name, [f for f in part.faces().filter_by(GeomType.CYLINDER) if abs(f.radius * 2 - diameter) < 1e-6])


def _extrusion(model, width, length, bore, slot, cavity, lip, depth):
    part = Box(width, width, length, align=_UP) - Cylinder(bore / 2, length, align=_UP)
    opening = Pos(0, width / 2 - lip / 2, 0) * Box(slot, lip, length, align=_UP)
    pocket = Pos(0, width / 2 - (lip + depth) / 2, 0) * Box(cavity, depth - lip, length, align=_UP)
    cutter = opening + pocket
    for angle in range(0, 360, 90):
        part -= Rot(Z=angle) * cutter
    _holes(model, part, "bore", bore)
    return part


def _tnut(model, width, length, thickness, neck, rise, bore):
    part = Box(width, length, thickness, align=_UP)
    part += Pos(Z=thickness) * Box(neck, length, rise, align=_UP)
    part -= Cylinder(bore / 2, thickness + rise, align=_UP)
    _holes(model, part, "bore", bore)
    model.tag("shoulders", [f for f in part.faces().filter_by(Axis.Z) if abs(f.center().Z - thickness) < 1e-6])
    return part


def _coupler(model, diameter, length, input_bore, output_bore, set_hole):
    part = Cylinder(diameter / 2, length, align=_UP)
    for index, bore in enumerate((input_bore, output_bore)):
        part -= Pos(Z=index * length / 2) * Cylinder(bore / 2, length / 2, align=_UP)
        part -= Pos(Z=(index + 0.5) * length / 2) * Rot(Y=90) * Cylinder(set_hole / 2, diameter / 2, align=_UP)
    _holes(model, part, "set_holes", set_hole)
    _holes(model, part, "bore" if input_bore == output_bore else "input", input_bore)
    if input_bore != output_bore:
        _holes(model, part, "output", output_bore)
    return part


def _motor(model, width, length, pilot, pilot_height, shaft, shaft_length, pitch, hole, hole_depth):
    part = Pos(Z=-length) * Box(width, width, length, align=_UP)
    part += Cylinder(pilot / 2, pilot_height, align=_UP)
    part += Cylinder(shaft / 2, shaft_length, align=_UP)
    for x, y, z in _pattern(pitch):
        part -= Pos(x, y, z - hole_depth) * Cylinder(hole / 2, hole_depth, align=_UP)
    _holes(model, part, "shaft", shaft)
    _holes(model, part, "mount_holes", hole)
    model.tag("mount", [f for f in part.faces().filter_by(Axis.Z) if abs(f.center().Z) < 1e-6])
    return part


def _bracket(model, width, thickness, pitch, hole, pilot, reach, foot_pitch, foot_hole):
    part = Box(width, width, thickness, align=_UP) - Cylinder(pilot / 2, thickness, align=_UP)
    part += Pos(width / 2 + thickness / 2, 0, -reach) * Box(thickness, width, reach + thickness, align=_UP)
    for x, y, z in _pattern(pitch):
        part -= Pos(x, y, z) * Cylinder(hole / 2, thickness, align=_UP)
    for y in (-foot_pitch / 2, foot_pitch / 2):
        part -= Pos(width / 2, y, -reach / 2) * Rot(Y=90) * Cylinder(foot_hole / 2, thickness, align=_UP)
    _holes(model, part, "mount_holes", hole)
    _holes(model, part, "foot_holes", foot_hole)
    _holes(model, part, "pilot", pilot)
    model.tag("foot", part.faces().filter_by(Axis.X).sort_by(Axis.X)[-1])
    model.tag("mount", [f for f in part.faces().filter_by(Axis.Z) if abs(f.center().Z) < 1e-6])
    return part


def make_part(family: str, **dims) -> Model:
    model = Model()
    builders = dict(extrusion=_extrusion, tnut=_tnut, coupler=_coupler, motor=_motor, bracket=_bracket)
    model.part = builders[family](model, **dims)
    if family != "bracket":
        model.tag("base", model.part.faces().filter_by(Axis.Z).sort_by(Axis.Z)[0])
    model.tag("top", model.part.faces().filter_by(Axis.Z).sort_by(Axis.Z)[-1])
    return model
