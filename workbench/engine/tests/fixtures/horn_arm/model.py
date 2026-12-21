from build123d import Align, Box, Cylinder, GeomType, Pos

from tcad import Model

UP = (Align.CENTER, Align.CENTER, Align.MIN)
THICKNESS, HUB, REACH, WIDTH = 3.0, 30.0, 120.0, 8.0
HOLE, HOLE_XY, HEAD_CLEARANCE = 2.2, [(10, 0), (-10, 0), (0, 10), (0, -10)], 8.0


def build() -> Model:
    model = Model()
    arm = Cylinder(HUB / 2, THICKNESS, align=UP) + Box(REACH, WIDTH, THICKNESS, align=(Align.MIN, Align.CENTER, Align.MIN))
    arm -= Cylinder(HEAD_CLEARANCE / 2, THICKNESS, align=UP)
    for x, y in HOLE_XY:
        arm -= Cylinder(HOLE / 2, THICKNESS, align=UP).moved(Pos(x, y, 0))
    model.tag("horn", [face for face in arm.faces() if face.center().Z < 1e-6 and face.normal_at().Z < 0])
    model.tag("horn_holes", [face for face in arm.faces().filter_by(GeomType.CYLINDER)
                             if any(abs(face.bounding_box().center().X - x) < 1e-6 and abs(face.bounding_box().center().Y - y) < 1e-6 for x, y in HOLE_XY)])
    model.part = arm
    return model
