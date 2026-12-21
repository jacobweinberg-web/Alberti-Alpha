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

# A one-arm horn for a 21-tooth micro servo spline, hub down with the socket's open end at Z = 0.
# The arm screws to the top; the centre screw goes down through the middle into the servo's
# spline. Sizes measured from typical horns, not a maker's drawing (see `unconfirmed`).
HUB, HUB_HEIGHT = 7.0, 4.0
SOCKET, SOCKET_DEPTH = 4.8, 2.8
SCREW = 2.4
ARM_LENGTH, ARM_WIDTH, ARM_THICKNESS = 16.0, 5.5, 3.0
ARM_HOLE, ARM_XY = 1.8, [(10, 0), (14, 0)]


def build() -> Model:
    model = Model()
    horn = Cylinder(HUB / 2, HUB_HEIGHT, align=UP)
    horn += Box(ARM_LENGTH, ARM_WIDTH, ARM_THICKNESS, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(Pos(0, 0, HUB_HEIGHT - ARM_THICKNESS))
    horn += Cylinder(ARM_WIDTH / 2, ARM_THICKNESS, align=UP).moved(Pos(ARM_LENGTH, 0, HUB_HEIGHT - ARM_THICKNESS))
    horn -= Cylinder(SOCKET / 2, SOCKET_DEPTH, align=UP)
    horn -= Cylinder(SCREW / 2, HUB_HEIGHT - SOCKET_DEPTH, align=UP).moved(Pos(0, 0, SOCKET_DEPTH))
    for x, y in ARM_XY:
        horn -= Cylinder(ARM_HOLE / 2, ARM_THICKNESS, align=UP).moved(Pos(x, y, HUB_HEIGHT - ARM_THICKNESS))
    model.tag("hub", [face for face in horn.faces().filter_by(Axis.Z) if abs(face.center().Z - (SOCKET_DEPTH)) < 1e-6 and face.normal_at().Z * -1 > 0])
    model.tag("socket", round_faces(horn, 0, 0, SOCKET))
    model.tag("screw_hole", round_faces(horn, 0, 0, SCREW))
    model.tag("arms", [face for face in horn.faces().filter_by(Axis.Z) if abs(face.center().Z - (HUB_HEIGHT)) < 1e-6 and face.normal_at().Z * 1 > 0])
    model.tag("arm_holes", [face for face in horn.faces().filter_by(GeomType.CYLINDER) if any(abs(face.bounding_box().center().X - x) < 1e-6 and abs(face.bounding_box().center().Y - y) < 1e-6 for x, y in ARM_XY)])
    model.part = horn
    return model
