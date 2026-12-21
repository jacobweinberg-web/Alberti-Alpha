from build123d import Align, Axis, Box
from tcad import Model


def build():
    model = Model()
    lid = Box(56, 33.4, 2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    model.tag("underside", lid.faces().sort_by(Axis.Z)[0])
    model.part = lid
    return model
