from build123d import Align, Axis, Box, Cylinder, Pos

from tcad import Model

# A flat bar from the shoulder (x = 0) to the elbow (x = LENGTH), rounded at both ends. A thin
# hub at the shoulder end bears on the shoulder bracket and keeps the bar HUB clear of it.
LENGTH, WIDTH, THICKNESS = 70, 12, 5
HUB = 1


def across_y(radius: float, thickness: float, x: float, y: float):
    return Cylinder(radius, thickness, rotation=(90, 0, 0)).moved(Pos(x, y + thickness / 2, 0))


def collision_parts():
    # The rounded bar is convex on its own. Joining the hub would fill its clearance.
    # The hinge constraint represents the flush bearing interface. Keep hub mass in CAD.
    bar = Box(LENGTH, THICKNESS, WIDTH, align=(Align.MIN, Align.MIN, Align.CENTER)).moved(Pos(0, HUB, 0))
    for x in (0, LENGTH):
        bar += across_y(WIDTH / 2, THICKNESS, x, HUB)
    return [bar.solid()]


def build() -> Model:
    model = Model()
    hub = across_y(WIDTH / 2, HUB, 0, 0)
    model.tag("hub", hub.faces().sort_by(Axis.Y)[0])
    arm = hub + Box(LENGTH, THICKNESS, WIDTH, align=(Align.MIN, Align.MIN, Align.CENTER)).moved(Pos(0, HUB, 0))
    for x in (0, LENGTH):
        arm += across_y(WIDTH / 2, THICKNESS, x, HUB)
    model.tag("elbow_side", arm.faces().filter_by(Axis.Y).sort_by(Axis.Y)[-1])
    model.part = arm
    return model
