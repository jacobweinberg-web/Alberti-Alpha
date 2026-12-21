from build123d import Box, Cylinder, Pos, Rot
from tcad import Model


def build():
    wheel = Pos(0, 0, 16) * (Cylinder(11, 4) - Cylinder(9, 5))
    for angle in range(0, 360, 120):
        wheel += Rot(0, 0, angle) * Pos(5.5, 0, 16) * Box(9, 2, 3)
    wheel += Pos(0, 0, 15.5) * Cylinder(4, 7)
    wheel += Pos(0, 0, 6) * Cylinder(2.4, 14)
    model = Model()
    model.part = wheel
    return model
