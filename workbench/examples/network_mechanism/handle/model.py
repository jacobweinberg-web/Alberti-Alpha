from build123d import Axis, Box, Cylinder, Pos
from tcad import Model


def build():
    hub = Pos(0, 0, 3) * Cylinder(5, 6)
    arm = Pos(8, 0, 4.5) * Box(16, 6, 3)
    boss = Pos(16, 0, 4.5) * Cylinder(3, 3)
    knob = Pos(16, 0, 10) * Cylinder(2, 10) + Pos(16, 0, 13) * Cylinder(3, 5)
    model = Model()
    model.part = (hub + arm + boss + knob) - Pos(8, 0, 5) * Cylinder(1.5, 5)
    model.tag("seat", model.part.faces().sort_by(Axis.Z)[0])
    return model
