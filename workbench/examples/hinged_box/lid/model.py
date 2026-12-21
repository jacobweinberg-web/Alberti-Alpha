from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

WIDTH, DEPTH, THICKNESS = 60, 40, 3

# The lid's half of the hinge: knuckles in the second and fourth of five places along the back
# edge, bored to turn on the box's pin with PLAY all round. These match box/model.py.
KNUCKLE_R, PIN_R, PLAY = 3, 1.25, 0.4
HINGE_Y = DEPTH / 2 + PLAY + KNUCKLE_R
SEGMENT = WIDTH / 5
BRIDGE_BOTTOM = 1  # above the underside, so the underside stays one flat rectangle


def collision_parts():
    # Five sectors per knuckle keep the convex chords outside the physical pin.
    parts = [Box(WIDTH, DEPTH, THICKNESS, align=(Align.CENTER, Align.CENTER, Align.MIN))]
    length = SEGMENT - 2 * PLAY
    bore = Cylinder(PIN_R + PLAY, length + 2)
    wedge = Cylinder(KNUCKLE_R, length, arc_size=72, align=None).moved(Pos(0, 0, -length / 2)) - bore
    depth = HINGE_Y - DEPTH / 2 + 0.5
    radius = PIN_R + PLAY
    for index in (1, 3):
        x = -WIDTH / 2 + (index + 0.5) * SEGMENT
        for angle in range(0, 360, 72):
            parts.append(wedge.rotate(Axis.Z, angle).rotate(Axis.Y, 90).moved(Pos(x, HINGE_Y, 0)))
        # Two strips cover the bridge outside the sectors without filling the pin bore.
        parts.append(Box(length, depth - radius, THICKNESS - BRIDGE_BOTTOM,
                         align=(Align.CENTER, Align.MAX, Align.MAX)).moved(Pos(x, HINGE_Y - radius, THICKNESS)))
        parts.append(Box(length, depth, THICKNESS - radius,
                         align=(Align.CENTER, Align.MAX, Align.MAX)).moved(Pos(x, HINGE_Y, THICKNESS)))
    return parts


def build() -> Model:
    model = Model()
    lid = Box(WIDTH, DEPTH, THICKNESS, align=(Align.CENTER, Align.CENTER, Align.MIN))
    model.tag("underside", lid.faces().sort_by(Axis.Z)[0])
    for index in (1, 3):
        x = -WIDTH / 2 + (index + 0.5) * SEGMENT
        length = SEGMENT - 2 * PLAY
        lid += Cylinder(KNUCKLE_R, length, rotation=(0, 90, 0)).moved(Pos(x, HINGE_Y, 0))
        lid += Box(length, HINGE_Y - DEPTH / 2 + 0.5, THICKNESS - BRIDGE_BOTTOM, align=(Align.CENTER, Align.MAX, Align.MAX)).moved(
            Pos(x, HINGE_Y, THICKNESS)
        )
    bore = Cylinder(PIN_R + PLAY, WIDTH, rotation=(0, 90, 0)).moved(Pos(0, HINGE_Y, 0))
    lid -= bore
    model.tag("knuckle_bores", bore.faces().filter_by(GeomType.CYLINDER))
    model.part = lid
    return model
