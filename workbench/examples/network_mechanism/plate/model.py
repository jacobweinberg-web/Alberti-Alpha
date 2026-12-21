from build123d import Axis, Box, Cylinder, Pos, fillet
from tcad import Model


def collision_parts():
    # Keep the raised journals separate from the deck beneath the lift.
    offset = 22.016235249636
    return [
        Pos(6, 0, 0) * Box(94, 96, 3),
        Pos(-13.5, -offset, 6.5) * Cylinder(2.4, 13),
        Pos(-13.5, -offset, 1) * Cylinder(5, 2),
        Pos(13.5, -offset, 1) * Cylinder(5, 2),
        Pos(-13.5, offset, 3.5) * Cylinder(5, 7),
    ]


def build():
    plate = Box(94, 96, 3)
    plate = Pos(6, 0, 0) * fillet(plate.edges().filter_by(Axis.Z), radius=7)
    offset = 22.016235249636
    for x, y, height in [(-13.5, -offset, 2), (13.5, -offset, 2), (-13.5, offset, 7)]:
        plate += Pos(x, y, height / 2) * Cylinder(5, height)
        if x < 0 and y < 0:
            plate += Pos(x, y, 6.5) * Cylinder(2.4, 13)
        else:
            plate -= Pos(x, y, 3) * Cylinder(2.7, 12)
    for x in (-34, 46):
        for y in (-41, 41):
            plate -= Pos(x, y, 0) * Cylinder(2.25, 5)
    model = Model()
    model.part = plate
    return model
