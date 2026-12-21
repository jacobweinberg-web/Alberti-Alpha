from build123d import Axis, Box, Cylinder, GeomType, Pos, Rot, fillet

from tcad import Model

FOOT_LENGTH, FOOT_WIDTH, FOOT_THICKNESS = 200, 100, 7
FOOT_CENTER_X = 55
FRAME_WIDTH, FRAME_THICKNESS, FRAME_HEIGHT = 66, 4, 72
WINDOW_WIDTH, WINDOW_HEIGHT = 41.7, 20.8
SHAFT_LEVEL = 55
BOLT_X, BOLT_LEVELS, BOLT_RADIUS = 23.725, (50, 60), 2.25


def build():
    model = Model()
    foot = Box(FOOT_LENGTH, FOOT_WIDTH, FOOT_THICKNESS)
    foot = fillet(foot.edges().filter_by(Axis.Z), radius=15)
    foot = Pos(FOOT_CENTER_X, 0, FOOT_THICKNESS / 2) * foot

    frame = Box(FRAME_WIDTH, FRAME_THICKNESS, FRAME_HEIGHT)
    frame = fillet(frame.edges().filter_by(Axis.Y), radius=5)
    frame = Pos(0, -FRAME_THICKNESS / 2, FRAME_HEIGHT / 2) * frame
    frame -= Pos(0, -2, SHAFT_LEVEL) * Box(WINDOW_WIDTH, 10, WINDOW_HEIGHT)
    for x in (-BOLT_X, BOLT_X):
        for z in BOLT_LEVELS:
            frame -= Pos(x, -2, z) * Rot(90, 0, 0) * Cylinder(BOLT_RADIUS, 10)

    part = foot + frame
    model.tag("mount", [f for f in part.faces().filter_by(Axis.Y)
                        if abs(f.center().Y) < 1e-6 and f.normal_at().Y > 0])
    model.tag("holes", [f for f in part.faces().filter_by(GeomType.CYLINDER)
                        if abs(f.radius - BOLT_RADIUS) < 1e-6])
    model.tag("top", [f for f in part.faces().filter_by(Axis.Z)
                      if abs(f.center().Z - FOOT_THICKNESS) < 1e-6])
    model.part = part
    return model
