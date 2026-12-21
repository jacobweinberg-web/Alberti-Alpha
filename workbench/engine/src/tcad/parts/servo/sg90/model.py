from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)


def round_faces(shape, x, y, diameter):
    """The round faces on the line through (x, y) along Z, of this diameter."""
    found = []
    for face in shape.faces().filter_by(GeomType.CYLINDER):
        box = face.bounding_box()
        if abs(box.center().X - x) < 1e-6 and abs(box.center().Y - y) < 1e-6 and abs(max(box.size.X, box.size.Y) - diameter) < 1e-3:
            found.append(face)
    return found

# TowerPro's drawing: case length B, width D, length over the tabs E, and from the bottom: F to the
# underside of the tabs, C to the top of the gear boss, A to the top of the output spline.
B, D, E, F, C, A = 22.7, 12.2, 32.3, 17.0, 27.0, 30.3
# Not on the drawing, so assumed (listed in `unconfirmed`).
CASE_TOP, TAB, SPLINE, HOLE = 22.5, 2.5, 4.8, 2.2
SHAFT_X = B / 2 - D / 2
HOLE_X = B / 2 + (E - B) / 4
HOLE_XY = [(-HOLE_X, 0), (HOLE_X, 0)]
# The horn's centre screw goes into a hole down the spline. Assumed, like the spline.
SCREW, SCREW_DEPTH = 1.6, 4.0  # M2, drawn at its tap-drill size so a screw grips


def build() -> Model:
    model = Model()
    servo = Box(B, D, CASE_TOP, align=UP)
    servo += Box(E, D, TAB, align=UP).moved(Pos(0, 0, F))
    servo += Cylinder(D / 2, C - CASE_TOP, align=UP).moved(Pos(SHAFT_X, 0, CASE_TOP))
    servo += Cylinder(SPLINE / 2, A - C, align=UP).moved(Pos(SHAFT_X, 0, C))
    for x, y in HOLE_XY:
        servo -= Cylinder(HOLE / 2, TAB, align=UP).moved(Pos(x, y, F))
    servo -= Cylinder(SCREW / 2, SCREW_DEPTH, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Pos(SHAFT_X, 0, A))
    model.tag("mount", [face for face in servo.faces().filter_by(Axis.Z) if abs(face.center().Z - (F)) < 1e-6 and face.normal_at().Z * -1 > 0])
    model.tag("mount_holes", [face for face in servo.faces().filter_by(GeomType.CYLINDER) if any(abs(face.bounding_box().center().X - x) < 1e-6 and abs(face.bounding_box().center().Y - y) < 1e-6 for x, y in HOLE_XY)])
    model.tag("shaft", [face for face in round_faces(servo, SHAFT_X, 0, SPLINE) if face.center().Z > C])
    model.tag("screw_hole", round_faces(servo, SHAFT_X, 0, SCREW))
    model.tag("output", [face for face in servo.faces().filter_by(Axis.Z) if abs(face.center().Z - (A)) < 1e-6 and face.normal_at().Z * 1 > 0])
    model.tag("bottom", [face for face in servo.faces().filter_by(Axis.Z) if abs(face.center().Z - (0)) < 1e-6 and face.normal_at().Z * -1 > 0])
    model.part = servo
    return model
