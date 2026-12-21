from build123d import Box, Cylinder, Pos, Rot
from tcad import Model


def build():
    wheel = Pos(0, 0, 15.5) * Cylinder(4, 7)
    for angle in range(0, 360, 72):
        blade = Pos(7, 0, 16) * Rot(27, 0, 0) * Box(9.5, 5.5, 1.6)
        wheel += Rot(0, 0, angle) * blade
    wheel += Pos(0, 0, 6) * Cylinder(2.4, 14)
    model = Model()
    model.part = wheel
    return model
