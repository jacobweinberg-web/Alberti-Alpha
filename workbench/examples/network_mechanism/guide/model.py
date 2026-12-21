from build123d import Box, Pos
from tcad import Model


def collision_parts():
    # One convex hull would bridge the open guide and jam the lift.
    return [
        *[Pos(0, y, 0) * Box(3, 4, 45) for y in (-10, 10)],
        *[Pos(0, 0, z) * Box(3, 18, 3) for z in (-21, 21)],
        *[Pos(-3, y, 0) * Box(9, 2, 45) for y in (-12.5, 12.5)],
    ]


def build():
    model = Model()
    a, b, base, cap, left, right = collision_parts()
    model.part = base + a + b + cap + left + right
    return model
