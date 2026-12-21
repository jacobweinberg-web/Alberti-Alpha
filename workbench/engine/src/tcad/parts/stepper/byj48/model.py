from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)

# 28BYJ-48 (Kiatronics drawing), shaft up along Z with the can's front face at Z = 0: a 28 mm can
# 19 deep, a strip of tabs with 4.2 mm holes 35 mm apart, and the shaft 8 mm off the can's centre.
CAN, CAN_DEPTH = 28.0, 19.0
HOLE, HOLE_XY, TAB_WIDTH = 4.2, [(-17.5, 0), (17.5, 0)], 7.0
SHAFT_Y, BOSS, BOSS_HEIGHT = 8.0, 9.0, 1.5
SHAFT, FLATS, SHAFT_LENGTH = 5.0, 3.0, 10.0
WIRES_WIDTH, WIRES_REACH = 14.6, 17.0
# Not on the drawing, so assumed (listed in `unconfirmed`).
TAB, WIRES_DEPTH = 0.8, 17.0


def build() -> Model:
    model = Model()
    motor = Cylinder(CAN / 2, CAN_DEPTH, align=(Align.CENTER, Align.CENTER, Align.MAX))
    strip = Box(35.0, TAB_WIDTH, TAB, align=(Align.CENTER, Align.CENTER, Align.MAX))
    for x, _ in HOLE_XY:
        strip += Cylinder(TAB_WIDTH / 2, TAB, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Pos(x, 0, 0))
    motor += strip
    motor += Box(WIRES_WIDTH, WIRES_REACH, WIRES_DEPTH, align=(Align.CENTER, Align.MAX, Align.MAX))
    motor += Cylinder(BOSS / 2, BOSS_HEIGHT, align=UP).moved(Pos(0, SHAFT_Y, 0))
    shaft = Cylinder(SHAFT / 2, SHAFT_LENGTH, align=UP)
    for side in (-1, 1):
        shaft -= Box(SHAFT, SHAFT, 6.0, align=(Align.CENTER, Align.MIN if side > 0 else Align.MAX, Align.MAX)).moved(Pos(0, side * FLATS / 2, SHAFT_LENGTH))
    motor += shaft.moved(Pos(0, SHAFT_Y, 0))
    for x, y in HOLE_XY:
        motor -= Cylinder(HOLE / 2, TAB, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Pos(x, y, 0))
    model.tag("mount", [face for face in motor.faces().filter_by(Axis.Z) if abs(face.center().Z - (0)) < 1e-6 and face.normal_at().Z * 1 > 0])
    model.tag("mount_holes", [face for face in motor.faces().filter_by(GeomType.CYLINDER) if any(abs(face.bounding_box().center().X - x) < 1e-6 and abs(face.bounding_box().center().Y - y) < 1e-6 for x, y in HOLE_XY)])
    model.tag("shaft", [face for face in motor.faces().filter_by(GeomType.CYLINDER) if face.center().Z > BOSS_HEIGHT and abs(face.center().Y - SHAFT_Y) < 1e-6])
    model.part = motor
    return model
