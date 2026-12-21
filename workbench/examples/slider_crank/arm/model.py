from build123d import Axis, Box, Cylinder, Pos
from tcad import Model


def collision_parts():
    return [
        Pos(0, 0, 2.5) * Cylinder(5.5, 5),
        Pos(7, 0, 3) * Box(14, 7, 4),
        Pos(14, 0, 3) * Cylinder(4, 4),
        Pos(14, 0, 8) * Cylinder(2, 6),
    ]


def build():
    hub, web, end, pin = collision_parts()
    model = Model()
    model.part = (hub + web + end + pin) - Pos(7.5, 0, 3) * Cylinder(1.75, 6)
    model.tag("bottom", model.part.faces().sort_by(Axis.Z)[0])
    return model
