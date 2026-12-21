"""Generic metric fasteners: socket head cap screws, hex bolts, hex nuts and plain washers.

Plain shapes without threads, sized from the standards' tables:

- ISO 4762:2004 socket head cap screws: head diameter dk max, head height k max, hex socket
  width s nominal and depth t min, and the lengths the standard lists for each size.
- ISO 4032:2012 hex nuts, style 1: width across flats s nominal, height m max.
- ISO 7089:2000 plain washers, normal series: hole d1 min, outside d2 max, thickness h nominal.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from functools import cache

from build123d import Align, Cylinder, Part, Pos, RegularPolygon, extrude

STEEL_G_CM3 = 7.85
# A screw passes freely through a hole at least this much wider than it.
CLEARANCE_MM = 0.2
# Threaded into the far piece with no nut, a screw grips over at least this many diameters.
ENGAGEMENT_DIAMETERS = 1.5


@dataclass(frozen=True)
class Size:
    diameter: float
    head_diameter: float
    head_height: float
    socket_width: float
    socket_depth: float
    nut_width: float
    nut_height: float
    washer_hole: float
    washer_diameter: float
    washer_thickness: float
    lengths: tuple[float, ...]


SIZES = {
    "M2": Size(2, 3.8, 2, 1.5, 1.0, 4, 1.6, 2.2, 5, 0.3, (3, 4, 5, 6, 8, 10, 12, 16, 20)),
    "M2.5": Size(2.5, 4.5, 2.5, 2, 1.1, 5, 2, 2.7, 6, 0.5, (4, 5, 6, 8, 10, 12, 16, 20, 25)),
    "M3": Size(3, 5.5, 3, 2.5, 1.3, 5.5, 2.4, 3.2, 7, 0.5, (5, 6, 8, 10, 12, 16, 20, 25, 30)),
    "M4": Size(4, 7, 4, 3, 2, 7, 3.2, 4.3, 9, 0.8, (6, 8, 10, 12, 16, 20, 25, 30, 35, 40)),
    "M5": Size(5, 8.5, 5, 4, 2.5, 8, 4.7, 5.3, 10, 1, (8, 10, 12, 16, 20, 25, 30, 35, 40, 45, 50)),
}


# ISO 4017 nominal k. Across flats equals nut_width for these sizes. The shared length
# menu describes modeled options, without implying supplier availability.
# https://www.ugatu.com/media/uploads/pdf/fichas-tecnicas/ISO_4017_DIN_933.pdf
HEX_HEIGHT = {"M3": 2, "M4": 2.8, "M5": 3.5}


def parse_screw(text: str) -> tuple[str, float | None]:
    """`M3` or `M3x12` as its size and length, or a ValueError saying what is on offer."""
    match = re.fullmatch(r"(M\d+(?:\.\d+)?)(?:x(\d+(?:\.\d+)?))?", text)
    if match is None or match.group(1) not in SIZES:
        raise ValueError(f"`screw` takes a size such as M3, or a size and length such as M3x12; sizes are {', '.join(SIZES)}")
    name, length = match.group(1), match.group(2)
    if length is None:
        return name, None
    lengths = SIZES[name].lengths
    if float(length) not in lengths:
        raise ValueError(f"{text} is not a standard length; {name} screws come {', '.join(f'{value:g}' for value in lengths)} mm long")
    return name, float(length)


def screw_name(size: str, length: float) -> str:
    return f"{size}x{length:g}"


def _hexagon(width: float, height: float) -> Part:
    return extrude(RegularPolygon(width / 2, 6, major_radius=False), height)


def hex_head(size: str, height: float) -> Part:
    return _hexagon(SIZES[size].nut_width, height)


@cache
def hex_bolt(size: str, length: float) -> Part:
    """Hex head above the seating plane, with the shank pointing down."""
    return hex_head(size, HEX_HEIGHT[size]) + Cylinder(
        SIZES[size].diameter / 2, length, align=(Align.CENTER, Align.CENTER, Align.MAX)
    )


@cache
def screw(size: str, length: float) -> Part:
    """Head on top of z = 0, shank down to z = -length."""
    s = SIZES[size]
    head = Cylinder(s.head_diameter / 2, s.head_height, align=(Align.CENTER, Align.CENTER, Align.MIN))
    head -= _hexagon(s.socket_width, s.socket_depth).moved(Pos(0, 0, s.head_height - s.socket_depth))
    return head + Cylinder(s.diameter / 2, length, align=(Align.CENTER, Align.CENTER, Align.MAX))


@cache
def nut(size: str) -> Part:
    """From z = 0 up."""
    s = SIZES[size]
    return _hexagon(s.nut_width, s.nut_height) - Cylinder(s.diameter / 2, s.nut_height, align=(Align.CENTER, Align.CENTER, Align.MIN))


@cache
def washer(size: str) -> Part:
    """From z = 0 up."""
    return spacer(size, SIZES[size].washer_thickness)


def spacer(size: str, height: float) -> Part:
    """Plain clearance sleeve with the washer's bore and outside diameter."""
    s = SIZES[size]
    up = (Align.CENTER, Align.CENTER, Align.MIN)
    return Cylinder(s.washer_diameter / 2, height, align=up) - Cylinder(s.washer_hole / 2, height, align=up)
