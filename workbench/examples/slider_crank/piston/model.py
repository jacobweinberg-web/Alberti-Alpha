from build123d import Axis, Box, Cylinder, Pos, fillet
from tcad import Model


def collision_parts():
    return [Pos(0, 0, 3) * Box(18, 14.4, 6), Pos(0, 0, 9) * Cylinder(2, 6)]


def build():
    body, pin = collision_parts()
    model = Model()
    model.part = fillet(body.edges().filter_by(Axis.Z), radius=1.5) + pin
    model.tag("sole", model.part.faces().sort_by(Axis.Z)[0])
    return model
