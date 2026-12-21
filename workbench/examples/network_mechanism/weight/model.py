from build123d import Axis, Box, fillet
from tcad import Model


def build():
    blank = Box(18, 18, 16)
    model = Model()
    model.part = fillet(blank.edges().filter_by(Axis.Z), radius=2)
    model.tag("base", model.part.faces().sort_by(Axis.Z)[0])
    return model
