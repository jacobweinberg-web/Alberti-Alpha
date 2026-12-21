from build123d import Axis, Box
from tcad import Model


def build():
    model = Model()
    model.part = Box(8, 16, 8.5)
    model.tag("top", model.part.faces().sort_by(Axis.Z)[-1])
    return model
