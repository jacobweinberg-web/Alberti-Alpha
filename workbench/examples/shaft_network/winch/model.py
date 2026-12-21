from build123d import Cylinder, Pos, Rot
from tcad import Model


def build():
    drum = Pos(0, 0, 17) * Cylinder(7, 6)
    for z in (14.75, 19.25):
        drum += Pos(0, 0, z) * Cylinder(11, 1.5)
    for angle in range(0, 360, 45):
        drum -= Rot(0, 0, angle) * Pos(8.8, 0, 17) * Cylinder(1.3, 8)
    drum += Pos(0, 0, 16.5) * Cylinder(4, 9)
    drum += Pos(0, 0, 6) * Cylinder(2.4, 14)
    model = Model()
    model.part = drum
    return model
