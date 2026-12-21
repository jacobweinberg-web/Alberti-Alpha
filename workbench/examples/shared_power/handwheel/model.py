from build123d import Cylinder, Pos, Rot
from tcad import Model


def build():
    wheel = Pos(0, 0, 16.5) * Cylinder(13, 3)
    for angle in range(0, 360, 60):
        wheel -= Rot(0, 0, angle) * Pos(8, 0, 16.5) * Cylinder(2.8, 4)
    wheel += Pos(0, 0, 16) * Cylinder(4, 6)
    wheel += Pos(0, 0, 6.5) * Cylinder(2.5, 15)
    model = Model()
    model.part = wheel
    return model
