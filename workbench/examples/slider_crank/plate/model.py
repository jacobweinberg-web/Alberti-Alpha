from build123d import Axis, Box, Cylinder, Pos, fillet
from tcad import Model


def build():
    base = Box(132, 52, 3)
    base = Pos(22, 0, 0) * fillet(base.edges().filter_by(Axis.Z), radius=6)
    for x in (-27, 0):
        base += Pos(x, 0, 1) * Cylinder(5, 2)
        base -= Pos(x, 0, 0) * Cylinder(2.75, 6)
    for x in (-37, 81):
        for y in (-19, 19):
            base -= Pos(x, y, 0) * Cylinder(2.25, 5)
    model = Model()
    model.part = base
    return model
