from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

LENGTH, WIDTH, THICKNESS = 100, 70, 8
# The shoulder stands toward the back, so the cup reaches out over the front.
SHOULDER_X = -25
HOLE_X, HOLE_Y = 15, 8
PILOT_DIAMETER = 2.5


def build() -> Model:
    model = Model()
    base = Box(LENGTH, WIDTH, THICKNESS, align=(Align.CENTER, Align.CENTER, Align.MIN))
    model.tag("top", base.faces().sort_by(Axis.Z)[-1])
    for x in (SHOULDER_X - HOLE_X, SHOULDER_X + HOLE_X):
        for y in (-HOLE_Y, HOLE_Y):
            base -= Cylinder(PILOT_DIAMETER / 2, THICKNESS, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(x, y, 0))
    model.tag("mount_holes", base.faces().filter_by(GeomType.CYLINDER))
    model.part = base
    return model
