from build123d import Align, Axis, Box, BuildPart, Cylinder, Locations, Mode, fillet

from tcad import Model

LENGTH, WIDTH = 58, 38
HEIGHT = 21
CORNER_RADIUS = 5
ON_BASE = (Align.CENTER, Align.CENTER, Align.MIN)

# Local x, y, diameter and depth in mm. Targets live independently in design.yaml.
SOCKETS = [
    (-20, -10, 8.6, 18),
    (0, -10, 8.6, 18),
    (20, -10, 8.6, 18),
    (-20, 10, 12.6, 18),
    (0, 10, 12.6, 18),
    (20, 10, 12.6, 18),
]


def build() -> Model:
    model = Model()
    with BuildPart() as holder:
        Box(LENGTH, WIDTH, HEIGHT, align=ON_BASE)
        fillet(holder.edges().filter_by(Axis.Z), radius=CORNER_RADIUS)
        for x, y, diameter, depth in SOCKETS:
            with Locations((x, y, HEIGHT - depth)):
                Cylinder(diameter / 2, depth, align=ON_BASE, mode=Mode.SUBTRACT)
        model.tag("top", holder.faces().sort_by(Axis.Z)[-1])
        model.tag("base", holder.faces().sort_by(Axis.Z)[0])
    model.part = holder.part
    return model
