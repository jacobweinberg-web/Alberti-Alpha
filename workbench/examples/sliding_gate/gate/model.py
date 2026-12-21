from build123d import Axis, Box, Cylinder, Pos

from tcad import Model


def build():
    model = Model()
    plate = Box(64, 31.6, 3) - Pos(-20, 0, 0) * Cylinder(8, 5)
    model.part = plate + Pos(23, 0, 5.5) * Box(6, 14, 8)
    model.tag("under", model.part.faces().filter_by(Axis.Z).sort_by(Axis.Z)[0])
    return model
