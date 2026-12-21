from build123d import Box, Cylinder, Pos, Rot
from tcad import Model


def build():
    wheel = Pos(0, 0, 16.5) * (Cylinder(12, 3) - Cylinder(10, 4))
    for angle in [0, 120, 240]:
        wheel += Rot(0, 0, angle) * Pos(6, 0, 16.5) * Box(10, 2.4, 3)
    wheel += Pos(0, 0, 16) * Cylinder(4, 6)
    # The stem runs through both gears and ends 0.5 mm above the bench.
    wheel += Pos(0, 0, 6.5) * Cylinder(2.5, 15)
    model = Model()
    model.part = wheel
    return model
