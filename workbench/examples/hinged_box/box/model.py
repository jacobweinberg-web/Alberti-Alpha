from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

WIDTH, DEPTH, HEIGHT = 60, 40, 40
WALL = 2
BAY_FLOOR, BAY_TOP = 2, 14  # the drawer bay, open at the front
SHELF = 2  # between the bay and the compartment above it

# Print-in-place hinge behind the back wall: knuckles take turns along it (box, lid, box, lid,
# box) and the box's pin runs through the lid's. PLAY is the gap left on every side.
KNUCKLE_R, PIN_R, PLAY = 3, 1.25, 0.4
HINGE_Y, HINGE_Z = DEPTH / 2 + PLAY + KNUCKLE_R, HEIGHT
SEGMENT = WIDTH / 5
BRIDGE_HEIGHT = 2  # joins each knuckle to the wall, kept below the rim


def along_x(shape, x: float):
    return shape.moved(Pos(x, HINGE_Y, HINGE_Z))


def collision_parts():
    # A single convex hull would seal the drawer bay and the upper compartment.
    parts = [
        Box(WIDTH, DEPTH, BAY_FLOOR).moved(Pos(0, 0, BAY_FLOOR / 2)),
        Box(WIDTH, DEPTH, SHELF).moved(Pos(0, 0, BAY_TOP + SHELF / 2)),
        Box(WIDTH, WALL, HEIGHT).moved(Pos(0, (DEPTH - WALL) / 2, HEIGHT / 2)),
        Box(WIDTH, WALL, HEIGHT - BAY_TOP).moved(Pos(0, (WALL - DEPTH) / 2, (HEIGHT + BAY_TOP) / 2)),
        along_x(Cylinder(PIN_R, WIDTH, rotation=(0, 90, 0)), 0),
    ]
    for side in (-1, 1):
        parts.append(Box(WALL, DEPTH, HEIGHT).moved(Pos(side * (WIDTH - WALL) / 2, 0, HEIGHT / 2)))
    for index in (0, 2, 4):
        x = -WIDTH / 2 + (index + 0.5) * SEGMENT
        parts.append(along_x(Cylinder(KNUCKLE_R, SEGMENT, rotation=(0, 90, 0)), x))
        parts.append(Box(SEGMENT, HINGE_Y - DEPTH / 2 + 0.5, BRIDGE_HEIGHT,
                         align=(Align.CENTER, Align.MAX, Align.MAX)).moved(Pos(x, HINGE_Y, HINGE_Z - 1)))
    return parts


def build() -> Model:
    model = Model()
    box = Box(WIDTH, DEPTH, HEIGHT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    compartment_height = HEIGHT - BAY_TOP - SHELF
    box -= Box(WIDTH - 2 * WALL, DEPTH - 2 * WALL, compartment_height + 1, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Pos(0, 0, BAY_TOP + SHELF)
    )
    model.tag("rim", box.faces().sort_by(Axis.Z)[-1])
    bay_depth = DEPTH - WALL
    box -= Box(WIDTH - 2 * WALL, bay_depth + 1, BAY_TOP - BAY_FLOOR, align=(Align.CENTER, Align.MAX, Align.MIN)).moved(
        Pos(0, DEPTH / 2 - WALL, BAY_FLOOR)
    )
    model.tag("bay_floor", box.faces().filter_by(Axis.Z).filter_by(lambda face: abs(face.center().Z - BAY_FLOOR) < 1e-6)[0])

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
