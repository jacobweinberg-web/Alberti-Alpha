from build123d import Axis, Cylinder, Pos
from tcad import Model


def build():
    model = Model()
    model.part = Pos(0, 0, 6) * Cylinder(2.4, 14) + Pos(0, 0, 13) * Cylinder(4, 2)
    model.tag("top", model.part.faces().sort_by(Axis.Z)[-1])
    return model
