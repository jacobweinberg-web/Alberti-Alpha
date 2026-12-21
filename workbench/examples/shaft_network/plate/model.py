from build123d import Axis, Box, Cylinder, Pos, fillet
from tcad import Model


def build():
    plate = Box(78, 90, 3)
    plate = fillet(plate.edges().filter_by(Axis.Z), radius=7)
    offset = 22.016235249636
    for x in (-13.5, 13.5):
        for y, height in [(-offset, 2), (offset, 7)]:
            plate += Pos(x, y, height / 2) * Cylinder(5, height)
            if x < 0 and y < 0:
                # Fixed post passes through the motor gear and pulley.
                plate += Pos(x, y, 6.5) * Cylinder(2.4, 13)
            else:
                plate -= Pos(x, y, 3) * Cylinder(2.7, 12)
    for x in (-32, 32):
        for y in (-38, 38):
            plate -= Pos(x, y, 0) * Cylinder(2.25, 5)
    model = Model()
    model.part = plate
    return model
