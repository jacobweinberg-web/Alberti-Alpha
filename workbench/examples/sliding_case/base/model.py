from build123d import Align, Axis, Box, Pos
from tcad import Model


def build():
    model = Model()
    align = (Align.CENTER, Align.CENTER, Align.MIN)
    body = Box(56, 38, 15, align=align) - Pos(0, 0, 2) * Box(52, 32.4, 14, align=align)
    body -= Pos(-27, 0, 4.5) * Box(4, 13, 7, align=align)
    for side in (-1, 1):
        body += Pos(0, side * 18, 15) * Box(56, 2, 2.4, align=align)
        body += Pos(0, side * 17.5, 17.4) * Box(56, 3, 2, align=align)
    model.part = body
    rim, = (face for face in body.faces().filter_by(Axis.Z) if abs(face.center().Z - 15) < 1e-6)
    model.tag("rim", rim)
    return model
