from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)

# Pololu's drawing, shaft up along Z with the gearbox face at Z = 0: gearbox face WIDTH x HEIGHT,
# gearbox GEARBOX long, motor can CAN long, rear boss, a 3 mm D shaft and M1.6 holes 9 mm apart.
WIDTH, HEIGHT, GEARBOX, CAN = 12.0, 10.0, 9.0, 15.0
BOSS, BOSS_LENGTH = 5.0, 1.2
SHAFT, FLAT, SHAFT_LENGTH = 3.0, 2.5, 10.0
BUSHING, BUSHING_LENGTH = 4.0, 0.7
HOLE, HOLE_XY = 1.25, [(-4.5, 0), (4.5, 0)]  # M1.6, drawn at its tap-drill size
# Not on the drawing, so assumed (listed in `unconfirmed`).
HOLE_DEPTH = 3.0


def build() -> Model:
    model = Model()
    motor = Box(WIDTH, HEIGHT, GEARBOX + CAN, align=(Align.CENTER, Align.CENTER, Align.MAX))
    motor += Cylinder(BOSS / 2, BOSS_LENGTH, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Pos(0, 0, -GEARBOX - CAN))
    motor += Cylinder(BUSHING / 2, BUSHING_LENGTH, align=UP)
    shaft = Cylinder(SHAFT / 2, SHAFT_LENGTH, align=UP) - Box(SHAFT, SHAFT, SHAFT_LENGTH, align=(Align.CENTER, Align.MIN, Align.MIN)).moved(Pos(0, FLAT - SHAFT / 2, 0))
    motor += shaft
    for x, y in HOLE_XY:
        motor -= Cylinder(HOLE / 2, HOLE_DEPTH, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Pos(x, y, 0))
    model.tag("mount", [face for face in motor.faces().filter_by(Axis.Z) if abs(face.center().Z - (0)) < 1e-6 and face.normal_at().Z * 1 > 0])
    model.tag("mount_holes", [face for face in motor.faces().filter_by(GeomType.CYLINDER) if any(abs(face.bounding_box().center().X - x) < 1e-6 and abs(face.bounding_box().center().Y - y) < 1e-6 for x, y in HOLE_XY)])
    model.tag("shaft", [face for face in motor.faces().filter_by(GeomType.CYLINDER) if face.center().Z > BUSHING_LENGTH])
    model.part = motor
    return model
