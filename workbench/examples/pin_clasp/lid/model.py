from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

WIDTH, DEPTH, THICKNESS = 60, 40, 3

# The lid's half of the hinge: knuckles in the second and fourth of five places along the back
# edge, bored to turn on the box's pin with PLAY all round. These match box/model.py.
KNUCKLE_R, PIN_R, PLAY = 3, 1.25, 0.4
HINGE_Y = DEPTH / 2 + PLAY + KNUCKLE_R
SEGMENT = WIDTH / 5
BRIDGE_BOTTOM = 1  # above the underside, so the underside stays one flat rectangle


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
    lid += Pos(5, -22.5, 2) * Box(8, 7, 2)
    lid += Pos(5, -25, -3) * Box(8, 8, 10)
    lid -= Pos(5, -25, -4) * Cylinder(1.7, 10, rotation=(0, 90, 0))
    model.part = lid
    return model
