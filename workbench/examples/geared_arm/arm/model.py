from build123d import Axis, Box, Cylinder, Pos

from tcad import Model


def build() -> Model:
    model = Model()
    hub = Cylinder(5, 6)
    link = Box(32, 8, 3).moved(Pos(16, 0, 1.5))
    tip = Cylinder(4, 3).moved(Pos(32, 0, 1.5))
    model.part = (hub + link + tip) - Cylinder(2.5, 8) - Cylinder(1.5, 8).moved(Pos(32, 0, 0))
    model.tag("seat", model.part.faces().sort_by(Axis.Z)[0])
    return model
