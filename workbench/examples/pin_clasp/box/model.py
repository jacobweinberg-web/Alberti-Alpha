from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

WIDTH, DEPTH, HEIGHT = 60, 40, 18
WALL = 2

# Print-in-place hinge behind the back wall: knuckles take turns along it (box, lid, box, lid,
# box) and the box's pin runs through the lid's. PLAY is the gap left on every side.
KNUCKLE_R, PIN_R, PLAY = 3, 1.25, 0.4
HINGE_Y, HINGE_Z = DEPTH / 2 + PLAY + KNUCKLE_R, HEIGHT
SEGMENT = WIDTH / 5
BRIDGE_HEIGHT = 2  # joins each knuckle to the wall, kept below the rim


def along_x(shape, x: float):
    return shape.moved(Pos(x, HINGE_Y, HINGE_Z))


def build() -> Model:
    model = Model()
    box = Box(WIDTH, DEPTH, HEIGHT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    box -= Pos(0, 0, HEIGHT / 2 + WALL) * Box(WIDTH - 2 * WALL, DEPTH - 2 * WALL, HEIGHT)
    model.tag("rim", box.faces().sort_by(Axis.Z)[-1])
    box += Pos(-5, -24, 14) * Box(8, 10, 7)
    box -= Pos(-5, -25, 14) * Cylinder(1.7, 10, rotation=(0, 90, 0))
    for index in (0, 2, 4):
        x = -WIDTH / 2 + (index + 0.5) * SEGMENT
        box += along_x(Cylinder(KNUCKLE_R, SEGMENT, rotation=(0, 90, 0)), x)
        bridge_depth = HINGE_Y - DEPTH / 2 + 0.5
        box += Box(SEGMENT, bridge_depth, BRIDGE_HEIGHT, align=(Align.CENTER, Align.MAX, Align.MAX)).moved(
            Pos(x, HINGE_Y, HINGE_Z - 1)
        )
    pin = along_x(Cylinder(PIN_R, WIDTH, rotation=(0, 90, 0)), 0)
    box += pin
    model.tag("hinge_pin", pin.faces().filter_by(GeomType.CYLINDER))
    model.part = box
    return model
