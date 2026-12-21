"""A lead change must invalidate the old shaft, even if its outer diameter still fits."""

import math

import pytest
from build123d import Pos

from tcad.screw_cad import part, validate_thread
from tcad.transmission import calculate
from tcad.transmission_specs import ScrewSpec


@pytest.mark.parametrize(("hand", "direction"), [("right", -1), ("left", 1)])
def test_screw_crest_agrees_with_nut_travel_and_rejects_stale_geometry(hand, direction):
    spec = ScrewSpec(kind="lead_screw", diameter_mm=10, length_mm=60, lead_mm=4,
                     travel_mm=40, hand=hand, backlash_mm=0.1,
                     drive={"no_load_rpm": 240, "stall_n_mm": 30, "load_n_mm": 0, "efficiency": 0.35})
    screw = Pos(0, 0, 32) * part(spec, "screw").part
    assert screw.is_valid and len(screw.solids()) == 1
    validate_thread(screw, spec)
    # A restrained nut sees the point one quarter turn *behind* the spinning shaft.
    crest = max(screw.edges(), key=lambda edge: edge.length)
    first, last = crest.position_at(0), crest.position_at(1)
    quarter = crest.position_at(1 / (4 * 14))
    dz = (quarter.Z - first.Z) * -math.copysign(1, quarter.Y - first.Y)
    assert abs(last.Z - first.Z) == pytest.approx(56)
    assert dz == pytest.approx(direction, abs=1e-4)
    assert calculate(spec)["travel_per_rad"] * (math.pi / 2) * 1000 == pytest.approx(dz, abs=1e-4)
    with pytest.raises(ValueError, match="handedness"):
        validate_thread(screw, spec.model_copy(update={"hand": "left" if hand == "right" else "right"}))
    with pytest.raises(ValueError, match="lead"):
        validate_thread(screw, spec.model_copy(update={"lead_mm": 5}))
