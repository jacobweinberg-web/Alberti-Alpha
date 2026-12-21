from build123d import Align, Axis, Box, Cylinder, Pos

from tcad import Model


def build() -> Model:
    model = Model()
    hub = Cylinder(5, 5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    arm = Box(26, 5, 2, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(Pos(0, 0, 3))
    pointer = hub + arm
    model.tag("hub", pointer.faces().sort_by(Axis.Z)[0])
    model.part = pointer
    return model
