from build123d import Axis, Box

from tcad import Model


def build():
    model = Model()
    model.part = Box(80, 25, 250)
    model.tag("seam", model.part.faces().sort_by(Axis.Y)[-1])
    return model
