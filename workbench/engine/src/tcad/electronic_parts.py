"""Board layouts in the top view of the manufacturer's drawing, lower left at (0, 0)."""
from build123d import Align, Axis, Box, Cylinder, GeomType, Pos, RectangleRounded, extrude

from tcad import Model


# Major component blocks as center X/Y, footprint and height above the PCB.
_BLOCKS = {
    "raspberry_pi_4": [
        (32.5, 52.5, 50.8, 5.08, 8.5), (29, 32.5, 15, 15, 2.4),
        (77, 45.75, 22, 15.5, 13.5), (79, 27, 18, 13.5, 16), (79, 9, 18, 13.5, 16),
        (11.2, 3, 9, 8, 3.2), (26, 3, 7, 9, 3), (39.5, 3, 7, 9, 3), (54, 5, 6, 12, 5.6),
    ],
    "raspberry_pi_zero_2_w": [
        (27.3, 14, 15, 15, 2), (7.5, 17, 11.5, 12, 1.6),
        (12.4, 3, 11, 8, 3.3), (41.4, 1.8, 8, 6, 3), (54, 1.8, 8, 6, 3),
    ],
    "arduino_uno_r3": [
        (1.6, 38, 16, 12, 11), (5, 7.4, 13, 9, 11),
        (41, 50.8, 46, 2.54, 8.5), (46, 2.54, 38, 2.54, 8.5), (45, 15, 35, 10, 8),
    ],
}


def make_part(family, *, board, length, width, thickness, hole_diameter, mount_centers):
    if family != "board":
        raise ValueError(f"Unexpected board family {family}")
    corner = (Align.MIN, Align.MIN)
    if board == "arduino_uno_r3":
        part = Box(length, width, thickness, align=(*corner, Align.MIN))
    else:
        part = extrude(RectangleRounded(length, width, 3, align=corner), thickness)
    for x, y in mount_centers:
        part -= Pos(x, y, thickness / 2) * Cylinder(hole_diameter / 2, thickness + 2)
    for x, y, dx, dy, height in _BLOCKS[board]:
        part += Pos(x, y, thickness + height / 2) * Box(dx, dy, height)
    model = Model()
    planes = part.faces().filter_by(Axis.Z)
    model.tag("base", planes.sort_by(Axis.Z)[0])
    model.tag("pcb_top", [face for face in planes if abs(face.center().Z - thickness) < 1e-6])
    model.tag("mount_holes", [face for face in part.faces().filter_by(GeomType.CYLINDER)
                              if abs(face.radius - hole_diameter / 2) < 1e-6])
    model.part = part
    return model
