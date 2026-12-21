from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)

# NEMA 17 (17HS4401), shaft up along Z with the front face at Z = 0: a SQUARE face, BODY long,
# a pilot boss, a 5 mm shaft, and M3 holes on a 31 mm square, 4.5 mm deep.
SQUARE, BODY = 42.3, 40.0
PILOT, PILOT_HEIGHT = 22.0, 2.0
SHAFT, SHAFT_LENGTH = 5.0, 24.0
HOLE, HOLE_DEPTH = 2.5, 4.5  # M3, drawn at its tap-drill size so a screw grips
HOLE_XY = [(x, y) for x in (-15.5, 15.5) for y in (-15.5, 15.5)]


def build() -> Model:
    model = Model()
    motor = Box(SQUARE, SQUARE, BODY, align=(Align.CENTER, Align.CENTER, Align.MAX))
    motor += Cylinder(PILOT / 2, PILOT_HEIGHT, align=UP)
    motor += Cylinder(SHAFT / 2, SHAFT_LENGTH, align=UP)
    for x, y in HOLE_XY:
        motor -= Cylinder(HOLE / 2, HOLE_DEPTH, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Pos(x, y, 0))
    model.tag("mount", [face for face in motor.faces().filter_by(Axis.Z) if abs(face.center().Z - (0)) < 1e-6 and face.normal_at().Z * 1 > 0])
    model.tag("mount_holes", [face for face in motor.faces().filter_by(GeomType.CYLINDER) if any(abs(face.bounding_box().center().X - x) < 1e-6 and abs(face.bounding_box().center().Y - y) < 1e-6 for x, y in HOLE_XY)])
    model.tag("shaft", [face for face in motor.faces().filter_by(GeomType.CYLINDER) if face.center().Z > PILOT_HEIGHT])
    model.part = motor
    return model
