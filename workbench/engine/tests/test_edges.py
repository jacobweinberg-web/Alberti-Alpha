import math

import pytest

from alberti_physics.edges import edge_variation
from alberti_physics.support import Support


def test_effective_edge_bounds_include_independent_deformation_and_tolerance():
    body = Support(1, -.025, .025, .1, .005)
    report = edge_variation(body, math.radians(2), negative_edge={"setback_mm": .5,
                            "inward_deformation_mm": 1}, uniform_compression_mm=2,
                            negative_setback_mm=(-.1, .3), height_mm=(-1, 1))
    assert report["classification"] == "complete"
    expected = math.degrees(math.atan(23.2/101)), math.degrees(math.atan(25.1/97))
    assert report["ranges"]["first_barrier_deg"] == pytest.approx(expected)
    assert report["offsets"]["negative_setback_mm"] == pytest.approx((-.1, 1.8))
    assert report["edge_inputs"]["uniform_compression_mm"] == 2


def test_edge_retreat_can_remove_the_support():
    body = Support(1, -.025, .025, .1, .005)
    report = edge_variation(body, math.radians(2), positive_edge={"inward_deformation_mm": 26})
    assert report["classification"] == "unresolved"
    assert "invalid" in report["outcomes"]
    assert "peak_deg" not in report["ranges"]


def test_invalid_deformation_cannot_be_hidden_by_other_bounds():
    body = Support(1, -.025, .025, .1, .005)
    with pytest.raises(ValueError, match="bracketing zero"):
        edge_variation(body, .03, uniform_compression_mm=3, height_mm=(1, 2))
