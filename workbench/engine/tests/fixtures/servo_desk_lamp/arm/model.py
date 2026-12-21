from build123d import Axis, Box, Cylinder, Pos, Rot
from tcad import Model

REACH = 120
PAD_RADIUS = 22
HUB_RADIUS = 16
HUB_THICKNESS = 5
ARM_WIDTH = 8
ARM_DEPTH = 12
SLOT_RADIUS = 1.15
SLOT_START = 8
SLOT_END = 13


def across_y(radius, length, x, y, z):
    return Pos(x, y, z) * Rot(90, 0, 0) * Cylinder(radius, length)


def build():
    model = Model()
    hub = across_y(HUB_RADIUS, HUB_THICKNESS, 0, HUB_THICKNESS / 2, 0)
    beam = Pos(REACH / 2, 7, 0) * Box(REACH, ARM_WIDTH, ARM_DEPTH)
    pad = Pos(REACH, 7, -4.5) * Cylinder(PAD_RADIUS, 4)
    arm = hub + beam + pad
    arm -= across_y(3.5, 30, 0, 5, 0)
    for side in (-1, 1):
        middle = side * (SLOT_START + SLOT_END) / 2
        slot = Pos(middle, 5, 0) * Box(SLOT_END - SLOT_START, 30, 2 * SLOT_RADIUS)
        for radius in (SLOT_START, SLOT_END):
            slot += across_y(SLOT_RADIUS, 30, side * radius, 5, 0)
        arm -= slot
    model.tag("horn", [f for f in arm.faces().filter_by(Axis.Y)
                       if abs(f.center().Y) < 1e-6 and f.normal_at().Y < 0])
    model.tag("puck_pad", [f for f in arm.faces().filter_by(Axis.Z)
                           if abs(f.center().Z + 6.5) < 1e-6])
    model.part = arm
    return model
