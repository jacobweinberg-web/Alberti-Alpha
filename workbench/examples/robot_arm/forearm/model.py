from build123d import Align, Axis, Box, Cylinder, Pos

from tcad import Model

# Built like the upper arm, from the elbow (x = 0) to a square pad on top of its far end that
# the cup stands on.
LENGTH, WIDTH, THICKNESS = 55, 12, 5
HUB = 1
PAD, PAD_THICKNESS = 30, 3


def across_y(radius: float, thickness: float, x: float, y: float):
    return Cylinder(radius, thickness, rotation=(90, 0, 0)).moved(Pos(x, y + thickness / 2, 0))


def collision_parts():
    # Separate the overhanging pad so its hull cannot extend down to the hub.
    # The hinge constraint represents the flush bearing interface. Keep hub mass in CAD.
    bar = Box(LENGTH, THICKNESS, WIDTH, align=(Align.MIN, Align.MIN, Align.CENTER)).moved(Pos(0, HUB, 0))
    for x in (0, LENGTH):
        bar += across_y(WIDTH / 2, THICKNESS, x, HUB)
    pad = Box(PAD, PAD, PAD_THICKNESS, align=(Align.CENTER, Align.CENTER, Align.MIN))
    pad = pad.moved(Pos(LENGTH, HUB + THICKNESS / 2, WIDTH / 2))
    return [bar.solid(), pad.solid()]


def build() -> Model:
    model = Model()
    hub = across_y(WIDTH / 2, HUB, 0, 0)
    model.tag("hub", hub.faces().sort_by(Axis.Y)[0])
    arm = hub + Box(LENGTH, THICKNESS, WIDTH, align=(Align.MIN, Align.MIN, Align.CENTER)).moved(Pos(0, HUB, 0))
    for x in (0, LENGTH):
        arm += across_y(WIDTH / 2, THICKNESS, x, HUB)
    pad = Box(PAD, PAD, PAD_THICKNESS, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(LENGTH, HUB + THICKNESS / 2, WIDTH / 2))
    arm += pad
    model.tag("cup_pad", arm.faces().sort_by(Axis.Z)[-1])
    model.part = arm
    return model
