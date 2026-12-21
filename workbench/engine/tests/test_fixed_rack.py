"""Exercise the actual example solids, including the finite ends of the rack."""

import math
from pathlib import Path
import runpy

from build123d import Pos, Rot
import yaml


EXAMPLE = Path(__file__).parents[2] / "examples" / "geared_rack"


def _part(name):
    return runpy.run_path(str(EXAMPLE / name / "model.py"))["build"]().part


def test_fixed_rack_backlash_at_both_stops_and_through_one_tooth_pitch():
    design = yaml.safe_load((EXAMPLE / "design.yaml").read_text(encoding="utf8"))
    connections = {row["id"]: row for row in design["connections"]}
    assert connections["travel"]["put"] == "carriage/face:seat"
    low, high = connections["travel"]["slide"]["range_mm"]
    gear = design["gear_train"]
    link = gear["coupling"]
    assert link["fixed_rack"] and link["rack_sign"] == -1
    radius = link["rack_radius_mm"]
    pitch = math.pi * gear["module_mm"]
    play = gear["backlash_mm"] / 2
    origin = yaml.safe_load((EXAMPLE / "rack/subsystem.yaml").read_text(encoding="utf8"))["placement"]
    rack = Pos(*origin["translate_mm"]) * _part("rack")
    wheel = _part("wheel")
    x, y, _ = connections["wheel_seat"]["offset_mm"]
    z = _part("plate").bounding_box().max.Z

    def interference(distance, flank):
        angle = math.degrees((link["rack_sign"] * distance + flank) / radius)
        overlap = rack & (Pos(x + distance, y, z) * Rot(0, 0, angle) * wheel)
        return overlap.volume if overlap else 0

    for distance in (low, high, *(i * pitch / 8 for i in range(-4, 5))):
        for flank in (-play, 0, play):
            assert interference(distance, flank) < 1e-6, (distance, flank)
    # A disengaged rack would also have zero overlap. Cross each flank by
    # five microns to prove that both faces actually engage throughout travel.
    for distance in (low, 0, high):
        for sign in (-1, 1):
            assert interference(distance, sign * (play + 0.005)) > 1e-3
