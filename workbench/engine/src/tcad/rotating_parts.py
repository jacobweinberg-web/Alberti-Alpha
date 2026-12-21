"""Nominal running gear. The Z axis runs from the base face toward the top."""

from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model


def make_part(family: str, **dims) -> Model:
    model = Model()
    length = dims["length"]
    up = (Align.CENTER, Align.CENTER, Align.MIN)
    if family == "shaft":
        outside = dims["diameter"]
        part = Cylinder(outside / 2, length, align=up)
        if "groove_diameter" in dims:
            width = dims["groove_width"]
            cutter = Cylinder(outside, width, align=up) - Cylinder(dims["groove_diameter"] / 2, width, align=up)
            part -= Pos(0, 0, dims["groove_start"]) * cutter
    else:
        outside = dims["outer_diameter"]
        part = Cylinder(outside / 2, length, align=up) - Cylinder(dims["bore"] / 2, length, align=up)
        if family == "retaining_ring":
            part -= Box(outside, dims["gap"], length, align=(Align.MIN, Align.CENTER, Align.MIN))
        elif family == "collar":
            part -= Pos(0, 0, length / 2) * Cylinder(dims["screw_diameter"] / 2, outside, rotation=(0, 90, 0), align=up)

    planes = part.faces().filter_by(Axis.Z).sort_by(Axis.Z)
    model.tag("base", planes[0])
    model.tag("top", planes[-1])
    cylinders = part.faces().filter_by(GeomType.CYLINDER)
    for tag, diameter in (("outer", outside), ("bore", dims.get("bore")),
                          ("groove", dims.get("groove_diameter")), ("screw_hole", dims.get("screw_diameter"))):
        if diameter is not None:
            model.tag(tag, [face for face in cylinders if abs(face.radius * 2 - diameter) < 1e-6])
    model.part = part
    return model
