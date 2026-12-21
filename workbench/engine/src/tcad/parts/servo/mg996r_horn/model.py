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

# A round disc horn for a 25-tooth servo spline, lying with its hub down and the socket's open end
# at Z = 0. The arm screws to the top; the centre screw goes down through the middle into the
# servo's spline. Sizes measured from typical horns, not a maker's drawing (see `unconfirmed`).
HUB, HUB_HEIGHT = 10.0, 6.0
DISC, DISC_THICKNESS = 24.0, 3.0
SOCKET, SOCKET_DEPTH = 5.8, 4.0
SCREW = 3.4
ARM_HOLE, ARM_XY = 1.8, [(10, 0), (-10, 0), (0, 10), (0, -10)]


def build() -> Model:
    model = Model()
    horn = Cylinder(HUB / 2, HUB_HEIGHT, align=UP) + Cylinder(DISC / 2, DISC_THICKNESS, align=UP).moved(Pos(0, 0, HUB_HEIGHT - DISC_THICKNESS))
    horn -= Cylinder(SOCKET / 2, SOCKET_DEPTH, align=UP)
    horn -= Cylinder(SCREW / 2, HUB_HEIGHT - SOCKET_DEPTH, align=UP).moved(Pos(0, 0, SOCKET_DEPTH))
    for x, y in ARM_XY:
        horn -= Cylinder(ARM_HOLE / 2, DISC_THICKNESS, align=UP).moved(Pos(x, y, HUB_HEIGHT - DISC_THICKNESS))
    model.tag("hub", [face for face in horn.faces().filter_by(Axis.Z) if abs(face.center().Z - (SOCKET_DEPTH)) < 1e-6 and face.normal_at().Z * -1 > 0])
    model.tag("socket", round_faces(horn, 0, 0, SOCKET))
    model.tag("screw_hole", round_faces(horn, 0, 0, SCREW))
    model.tag("arms", [face for face in horn.faces().filter_by(Axis.Z) if abs(face.center().Z - (HUB_HEIGHT)) < 1e-6 and face.normal_at().Z * 1 > 0])
    model.tag("arm_holes", [face for face in horn.faces().filter_by(GeomType.CYLINDER) if any(abs(face.bounding_box().center().X - x) < 1e-6 and abs(face.bounding_box().center().Y - y) < 1e-6 for x, y in ARM_XY)])
    model.part = horn
    return model
