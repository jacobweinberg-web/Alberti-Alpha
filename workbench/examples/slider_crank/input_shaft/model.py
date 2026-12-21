from build123d import Cylinder, Pos, RegularPolygon, extrude
from tcad import Model


def build():
    model = Model()
    head = Pos(0, 0, 8.5) * Cylinder(4, 3)
    shaft = Pos(0, 0, 2.75) * Cylinder(2.5, 8.5)
    model.part = (head + shaft) - Pos(0, 0, 8) * extrude(RegularPolygon(2, 6), amount=3)
    return model
