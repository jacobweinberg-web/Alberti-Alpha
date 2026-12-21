from build123d import Axis, Box, Cylinder, Pos

from tcad import Model


def build():
    model = Model()
    body = Pos(0, 0, 2) * (Box(64, 38, 4) - Cylinder(8, 6))
    for side in (-1, 1):
        body += Pos(0, side * 17.5, 5.75) * Box(64, 3, 3.5)
        body += Pos(0, side * 17, 8.5) * Box(64, 4, 2)
    model.part = body
    model.tag("land", next(f for f in body.faces().filter_by(Axis.Z) if abs(f.center().Z - 4) < 1e-5))
    return model
