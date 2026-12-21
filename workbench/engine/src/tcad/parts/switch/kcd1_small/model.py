from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)

# A small KCD1 rocker switch (Jinghan KCD1-101): a 15 x 10.5 mm bezel 1.5 thick on a 13.7 x 8.5
# body 10.2 deep. The back of the bezel, at Z = 0, sits on the panel; the body goes through a
# 14 x 9 mm hole. Terminals are left out.
BEZEL_X, BEZEL_Y, BEZEL = 15.0, 10.5, 1.5
BODY_X, BODY_Y, BODY = 13.7, 8.5, 10.2


def build() -> Model:
    model = Model()
    switch = Box(BEZEL_X, BEZEL_Y, BEZEL, align=UP) + Box(BODY_X, BODY_Y, BODY, align=(Align.CENTER, Align.CENTER, Align.MAX))
    model.tag("bezel_back", [face for face in switch.faces().filter_by(Axis.Z) if abs(face.center().Z - (0)) < 1e-6 and face.normal_at().Z * -1 > 0])
    model.tag("front", [face for face in switch.faces().filter_by(Axis.Z) if abs(face.center().Z - (BEZEL)) < 1e-6 and face.normal_at().Z * 1 > 0])
    model.part = switch
    return model
