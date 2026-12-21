from build123d import Align, Axis, Box, Pos

from tcad import Model

# Sized to the box's bay (56 x 38 x 12) less PLAY on the sides and top; it rests on the bay
# floor and fills the bay's depth, so the front panel closes against the box.
PLAY = 0.5
WIDTH, DEPTH, HEIGHT = 56 - 2 * PLAY, 38, 12 - PLAY
WALL = 1.5
PANEL_WIDTH, PANEL_THICKNESS = 59, 2
PANEL_DROP, PANEL_TOP = 1.5, 12  # the panel hangs below the drawer's floor to cover the bay's edge
PULL_WIDTH, PULL_DEPTH, PULL_HEIGHT = 16, 4, 3


def collision_parts():
    # Keep the overhanging panel and pull separate from the sliding envelope.
    return [
        Box(WIDTH, DEPTH, WALL, align=(Align.CENTER, Align.CENTER, Align.MIN)),
        *(Box(WALL, DEPTH, HEIGHT).moved(Pos(side * (WIDTH - WALL) / 2, 0, HEIGHT / 2)) for side in (-1, 1)),
        *(Box(WIDTH, WALL, HEIGHT).moved(Pos(0, side * (DEPTH - WALL) / 2, HEIGHT / 2)) for side in (-1, 1)),
        Box(PANEL_WIDTH, PANEL_THICKNESS, PANEL_TOP + PANEL_DROP,
            align=(Align.CENTER, Align.MAX, Align.MIN)).moved(Pos(0, -DEPTH / 2, -PANEL_DROP)),
        Box(PULL_WIDTH, PULL_DEPTH, PULL_HEIGHT, align=(Align.CENTER, Align.MAX, Align.CENTER)).moved(
            Pos(0, -DEPTH / 2 - PANEL_THICKNESS, (PANEL_TOP - PANEL_DROP) / 2)),
    ]


def build() -> Model:
    model = Model()
    drawer = Box(WIDTH, DEPTH, HEIGHT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    model.tag("bottom", drawer.faces().sort_by(Axis.Z)[0])
    drawer -= Box(WIDTH - 2 * WALL, DEPTH - 2 * WALL, HEIGHT, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(0, 0, WALL))
    front = -DEPTH / 2
    drawer += Box(PANEL_WIDTH, PANEL_THICKNESS, PANEL_TOP + PANEL_DROP, align=(Align.CENTER, Align.MAX, Align.MIN)).moved(
        Pos(0, front, -PANEL_DROP)
    )
    pull_z = (PANEL_TOP - PANEL_DROP) / 2
    drawer += Box(PULL_WIDTH, PULL_DEPTH, PULL_HEIGHT, align=(Align.CENTER, Align.MAX, Align.CENTER)).moved(
        Pos(0, front - PANEL_THICKNESS, pull_z)
    )
    model.part = drawer
    return model
