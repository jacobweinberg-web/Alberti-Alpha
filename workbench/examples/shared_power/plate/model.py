from build123d import Axis, Box, Cylinder, Pos, fillet
from tcad import Model


def build():
    plate = Box(94, 40, 3)
    plate = fillet(plate.edges().filter_by(Axis.Z), radius=6)
    # Seats reach the lower and upper gear faces at z = 2 and 8 mm.
    for x, height in [(-27, 2), (0, 2), (27, 8)]:
        plate += Pos(x, 0, height / 2) * Cylinder(5, height)
    plate += Pos(-27, 0, 4) * Cylinder(2.3, 8)
    for x in [0, 27]:
        plate -= Pos(x, 0, 3) * Cylinder(2.7, 12)
    model = Model()
    model.part = plate
    return model
