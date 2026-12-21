from build123d import Align, Axis, Box, BuildPart, Cylinder, GeomType, Hole, Locations, Plane, Polyline, Pos, Rot, Select, Sphere, extrude, make_face, revolve

from tcad import Model

WIDTH = 60
FOOT_DEPTH, FOOT_THICKNESS = 30, 5
UPRIGHT_HEIGHT, UPRIGHT_THICKNESS = 40, 5
HOLE_SPACING = 40
CLEARANCE_DIAMETER = 5.5


def build() -> Model:
    model = Model()
    with BuildPart() as bracket:
        Box(WIDTH, FOOT_DEPTH, FOOT_THICKNESS, align=(Align.CENTER, Align.CENTER, Align.MIN))
        model.tag("foot", bracket.faces().sort_by(Axis.Z)[0])
        with Locations((0, (FOOT_DEPTH - UPRIGHT_THICKNESS) / 2, FOOT_THICKNESS)):
            Box(WIDTH, UPRIGHT_THICKNESS, UPRIGHT_HEIGHT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        model.tag("upright_front", bracket.faces(Select.LAST).filter_by(Axis.Y).sort_by(Axis.Y)[0])
        with Locations((-HOLE_SPACING / 2, 0, FOOT_THICKNESS), (HOLE_SPACING / 2, 0, FOOT_THICKNESS)):
            Hole(CLEARANCE_DIAMETER / 2)
        model.tag("mount_holes", bracket.faces(Select.LAST).filter_by(GeomType.CYLINDER))
    # The upright becomes a launch tower, and a rocket with a monkey pilot stands on the foot.
    model.part = bracket.part - tower_windows() + rocket() + swing_arm() - engine_bore()
    return model


# Launch tower: the upright keeps its outline and gets cross-braced openings.
TOWER_COLUMNS = 3
TOWER_RAIL = 3  # solid strip left around every opening
TOWER_BRACE = 2.2
TOWER_ROW_HEIGHT = 18  # rows are added as the upright gets taller

# Rocket, standing on the foot in front of the tower.
ROCKET_Y = -3
ROCKET_TOP = 45
# Outline from the pad upwards as (radius, height above the underside of the foot).
ROCKET_OUTLINE = [(0, 5), (5.5, 5), (4, 8), (6.5, 9), (8, 15), (8, 29), (6.8, 35), (4.5, 40), (2, 43.5), (0, ROCKET_TOP)]
BAND_HEIGHTS = ((16, 8.6), (33, 7.8))  # (height, radius) of the raised stripes
BAND_THICKNESS = 1.4
FIN_OUTLINE = [(6, 5), (12.5, 5), (12.5, 9), (7, 22), (6, 22)]
FIN_THICKNESS = 1.6
ENGINE_BORE_R, ENGINE_BORE_TOP = 3.5, 17

# Cockpit: a round window scooped out of the front, with the monkey's head inside.
COCKPIT_Z = 27
COCKPIT_R = 5.6
HEAD_R = 4
SNOUT_R = 1.8
EAR_R, EAR_THICKNESS = 1.5, 0.8

ARM_Z, ARM_WIDTH, ARM_HEIGHT = 36, 4, 2.5


def at(shape, x: float, y: float, z: float, rx: float = 0, ry: float = 0, rz: float = 0):
    return shape.moved(Pos(x, y, z) * Rot(rx, ry, rz))


def tower_windows():
    rows = max(1, round(UPRIGHT_HEIGHT / TOWER_ROW_HEIGHT))
    bay_w = (WIDTH - TOWER_RAIL * (TOWER_COLUMNS + 1)) / TOWER_COLUMNS
    bay_h = (UPRIGHT_HEIGHT - TOWER_RAIL * (rows + 1)) / rows
    depth = UPRIGHT_THICKNESS + 2
    y = (FOOT_DEPTH - UPRIGHT_THICKNESS) / 2
    diagonal = (bay_w**2 + bay_h**2) ** 0.5
    windows = None
    for column in range(TOWER_COLUMNS):
        for row in range(rows):
            x = -WIDTH / 2 + TOWER_RAIL + bay_w / 2 + column * (bay_w + TOWER_RAIL)
            z = FOOT_THICKNESS + TOWER_RAIL + bay_h / 2 + row * (bay_h + TOWER_RAIL)
            window = Box(bay_w, depth, bay_h)
            for lean in (-1, 1):
                brace = Box(diagonal, depth, TOWER_BRACE)
                window = window - brace.moved(Rot(0, lean * _degrees(bay_h, bay_w), 0))
            window = at(window, x, y, z)
            windows = window if windows is None else windows + window
    return windows


def _degrees(rise: float, run: float) -> float:
    from math import atan2, degrees

    return degrees(atan2(rise, run))


def rocket():
    body = revolve(make_face(Plane.XZ * Polyline(*ROCKET_OUTLINE, close=True)), Axis.Z)
    for z, radius in BAND_HEIGHTS:
        body = body + at(Cylinder(radius, BAND_THICKNESS), 0, 0, z)
    fin = extrude(make_face(Plane.XZ * Polyline(*FIN_OUTLINE, close=True)), FIN_THICKNESS / 2, both=True)
    for quarter in range(4):
        body = body + fin.moved(Rot(0, 0, 45 + 90 * quarter))
    body = body - at(Sphere(COCKPIT_R), 0, -3.5, COCKPIT_Z)
    body = body + at(Sphere(HEAD_R), 0, -1.5, COCKPIT_Z - 0.5)
    body = body + at(Sphere(SNOUT_R), 0, -1.5 - HEAD_R + 0.4, COCKPIT_Z - 1.3)
    for side in (-1, 1):
        body = body + at(Cylinder(EAR_R, EAR_THICKNESS), side * (HEAD_R + 0.1), -1.2, COCKPIT_Z + 1, 0, 90, 0)
    return body.moved(Pos(0, ROCKET_Y, 0))


def swing_arm():
    tower_y = (FOOT_DEPTH - UPRIGHT_THICKNESS) / 2
    length = tower_y - ROCKET_Y
    return at(Box(ARM_WIDTH, length, ARM_HEIGHT), 0, ROCKET_Y + length / 2, ARM_Z)


def engine_bore():
    return at(Cylinder(ENGINE_BORE_R, ENGINE_BORE_TOP), 0, ROCKET_Y, ENGINE_BORE_TOP / 2)
