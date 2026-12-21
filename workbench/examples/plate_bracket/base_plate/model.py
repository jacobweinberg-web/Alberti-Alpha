from build123d import Align, Axis, Box, BuildPart, GeomType, Hole, Locations, Pos, Rot, Select, fillet

from tcad import Model

LENGTH, WIDTH, THICKNESS = 80, 60, 6
HOLE_SPACING = 40
TAP_DRILL_DIAMETER = 4.2

# Launch pad dressing: rounded corners and a row of slanted warning stripes cut into
# the strips in front of and behind the bracket's foot.
CORNER_RADIUS = 4
STRIPE_LENGTH, STRIPE_WIDTH, STRIPE_DEPTH = 9, 1.5, 0.8
STRIPE_PITCH = 8
STRIPE_ROW_Y = 22.5
STRIPES_PER_ROW = 9


def build() -> Model:
    model = Model()
    with BuildPart() as plate:
        Box(LENGTH, WIDTH, THICKNESS, align=(Align.CENTER, Align.CENTER, Align.MIN))
        model.tag("top", plate.faces().sort_by(Axis.Z)[-1])
        with Locations((-HOLE_SPACING / 2, 0, THICKNESS), (HOLE_SPACING / 2, 0, THICKNESS)):
            Hole(TAP_DRILL_DIAMETER / 2)
        model.tag("mount_holes", plate.faces(Select.LAST).filter_by(GeomType.CYLINDER))
        fillet(plate.edges().filter_by(Axis.Z).filter_by(lambda edge: edge.length > THICKNESS - 0.01), CORNER_RADIUS)
    part = plate.part
    for side in (-1, 1):
        for index in range(STRIPES_PER_ROW):
            x = (index - (STRIPES_PER_ROW - 1) / 2) * STRIPE_PITCH
            stripe = Box(STRIPE_LENGTH, STRIPE_WIDTH, 2 * STRIPE_DEPTH)
            part = part - stripe.moved(Pos(x, side * STRIPE_ROW_Y, THICKNESS) * Rot(0, 0, side * 45))
    model.part = part
    return model
