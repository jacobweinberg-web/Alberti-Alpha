import json
from pathlib import Path

from build123d import Align, Axis, Box, Pos
from tcad import Model

DEPTH, BASE, WALL, RIM = 50, 3, 2, 8


def build() -> Model:
    params = Path(__file__).resolve().parents[1] / "params.json"
    width = json.loads(params.read_text(encoding="utf-8"))["width_mm"]
    align = (Align.CENTER, Align.CENTER, Align.MIN)
    outside = Box(width, DEPTH, BASE + RIM, align=align)
    pocket = Box(width - 2 * WALL, DEPTH - 2 * WALL, RIM + 1, align=align)
    model = Model()
    model.part = outside - pocket.moved(Pos(0, 0, BASE))
    horizontal = model.part.faces().filter_by(Axis.Z).sort_by(Axis.Z)
    model.tag("underside", horizontal[0])
    model.tag("floor", horizontal[1])
    model.tag("rim", horizontal[2])
    return model
