"""Generic bought hardware for layout studies. Dimensions in millimetres."""
from build123d import Align, Axis, Box, Circle, Cylinder, GeomType, Helix, Plane, RegularPolygon, extrude, sweep

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)


def make_part(family, *, height, outer_diameter=None, bore=None, across_flats=None, depth=None, wire_diameter=None, pitch=None):
    model = Model()
    if family == "spring":
        curve = Helix(pitch, height, (outer_diameter - wire_diameter) / 2)
        section = Plane(origin=curve @ 0, z_dir=curve % 0) * Circle(wire_diameter / 2)
        part = sweep(section, path=curve, is_frenet=True) & Box(outer_diameter + 2, outer_diameter + 2, height, align=UP)
    else:
        if family == "standoff":
            part = extrude(RegularPolygon(across_flats / 2, 6, major_radius=False), height)
        elif family in ("seat", "insert"):
            part = Cylinder(outer_diameter / 2, height, align=UP)
        else:
            raise ValueError(f"Unknown hardware family {family}")
        part -= Cylinder(bore / 2, depth or height, align=UP).translate((0, 0, height - (depth or height)))
        model.tag("bore", [f for f in part.faces().filter_by(GeomType.CYLINDER) if abs(f.radius - bore / 2) < 1e-6])
    ends = part.faces().filter_by(Axis.Z).sort_by(Axis.Z)
    model.tag("base", ends[0])
    model.tag("top", ends[-1])
    if family == "seat":
        model.tag("seat", ends[1])
    model.part = part
    return model
