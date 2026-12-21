from build123d import Axis, Cylinder, Pos
from tcad import Model


def build():
    model = Model()
    model.part = Pos(0, 0, 2.75) * Cylinder(2.5, 8.5) + Pos(0, 0, 8.75) * Cylinder(4, 3.5)
    model.tag("seat", model.part.faces().sort_by(Axis.Z)[-1])
    return model
