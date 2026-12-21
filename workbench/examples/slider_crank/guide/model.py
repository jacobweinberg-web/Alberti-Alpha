from build123d import Axis, Box, Pos
from tcad import Model


def collision_parts():
    return [
        Pos(0, 0, 4) * Box(54, 22, 8),
        *[Pos(0, y, 10.25) * Box(54, 3.4, 4.5) for y in (-9.3, 9.3)],
    ]


def build():
    floor, left, right = collision_parts()
    model = Model()
    model.part = floor + left + right
    model.tag("bed", next(f for f in model.part.faces().filter_by(Axis.Z) if abs(f.center().Z - 8) < 1e-5))
    return model
