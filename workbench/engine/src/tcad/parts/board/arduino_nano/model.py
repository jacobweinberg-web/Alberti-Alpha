from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)

# Arduino Nano (Arduino's datasheet): a 43.2 x 18 mm board 1.6 thick, 1.8 mm holes on a
# 40.64 x 15.24 mm rectangle, and pin headers 2.5 mm thick under it, 15 pins a side at 2.54 mm.
LENGTH, WIDTH, BOARD = 43.2, 18.0, 1.6
HOLE, HOLE_XY = 1.8, [(x, y) for x in (-20.32, 20.32) for y in (-7.62, 7.62)]
PITCH, PINS, HEADER = 2.54, 15, 2.5
# Not on the drawing, so assumed (listed in `unconfirmed`): the holes centred on the board, and
# the parts on top drawn as one block.
TOP = 4.0


def build() -> Model:
    model = Model()
    board = Box(LENGTH, WIDTH, BOARD, align=UP)
    board += Box(LENGTH - 6, WIDTH - 4, TOP, align=UP).moved(Pos(0, 0, BOARD))
    for y in (-7.62, 7.62):
        board += Box(PINS * PITCH, PITCH, HEADER, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Pos(0, y, 0))
    for x, y in HOLE_XY:
        board -= Cylinder(HOLE / 2, BOARD, align=UP).moved(Pos(x, y, 0))
    model.tag("mount", [face for face in board.faces().filter_by(Axis.Z) if abs(face.center().Z - (0)) < 1e-6 and face.normal_at().Z * -1 > 0])
    model.tag("mount_holes", [face for face in board.faces().filter_by(GeomType.CYLINDER) if any(abs(face.bounding_box().center().X - x) < 1e-6 and abs(face.bounding_box().center().Y - y) < 1e-6 for x, y in HOLE_XY)])
    model.part = board
    return model
