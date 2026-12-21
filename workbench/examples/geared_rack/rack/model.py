import math

from build123d import Polygon, Pos, extrude

from tcad import Model


def build() -> Model:
    model = Model()
    pitch = math.pi
    slope = math.tan(math.radians(20))
    half = pitch / 4 - 0.1 / 4
    tip = half - slope
    root = half + 1.25 * slope
    end = 10.5 * pitch
    profile = [(-end, -5.5), (end, -5.5), (end, -1.25)]
    for i in range(10, -11, -1):
        x = i * pitch
        profile.extend([(x + root, -1.25), (x + tip, 1), (x - tip, 1), (x - root, -1.25)])
    profile.append((-end, -1.25))
    model.part = Pos(0, 0, -2.5) * extrude(Polygon(*profile, align=None), amount=5)
    return model
