from build123d import Align, Axis, Box, Cylinder, GeomType, Pos

from tcad import Model

FOOT_LENGTH, FOOT_WIDTH, FOOT_THICKNESS = 44, 30, 4
HOLE_X, HOLE_Y = 15, 8
CLEARANCE_DIAMETER = 3.4
# An upright cheek along the back edge; the upper arm turns against its front face.
CHEEK_WIDTH, CHEEK_THICKNESS, CHEEK_TOP = 20, 4, 62


def collision_parts():
    # Keep the recess in front of the cheek open. The screw holes stay filled.
    foot = Box(FOOT_LENGTH, FOOT_WIDTH, FOOT_THICKNESS, align=(Align.CENTER, Align.CENTER, Align.MIN))
    cheek = Box(CHEEK_WIDTH, CHEEK_THICKNESS, CHEEK_TOP - FOOT_THICKNESS, align=(Align.CENTER, Align.MIN, Align.MIN))
    return [foot.solid(), cheek.moved(Pos(0, -FOOT_WIDTH / 2, FOOT_THICKNESS)).solid()]


def build() -> Model:
    model = Model()
    foot = Box(FOOT_LENGTH, FOOT_WIDTH, FOOT_THICKNESS, align=(Align.CENTER, Align.CENTER, Align.MIN))
    model.tag("foot", foot.faces().sort_by(Axis.Z)[0])
    back = -FOOT_WIDTH / 2
    cheek = Box(CHEEK_WIDTH, CHEEK_THICKNESS, CHEEK_TOP - FOOT_THICKNESS, align=(Align.CENTER, Align.MIN, Align.MIN)).moved(
        Pos(0, back, FOOT_THICKNESS)
    )
    shoulder = foot + cheek
    model.tag("arm_side", shoulder.faces().filter_by(Axis.Y).filter_by(lambda face: abs(face.center().Y - (back + CHEEK_THICKNESS)) < 1e-6))
    for x in (-HOLE_X, HOLE_X):
        for y in (-HOLE_Y, HOLE_Y):
            shoulder -= Cylinder(CLEARANCE_DIAMETER / 2, FOOT_THICKNESS, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(x, y, 0))
    model.tag("mount_holes", shoulder.faces().filter_by(GeomType.CYLINDER))
    model.part = shoulder
    return model
