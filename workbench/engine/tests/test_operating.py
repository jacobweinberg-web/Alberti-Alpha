from types import SimpleNamespace

import pytest
from build123d import Box, Pos

from tcad.operating import check_dimension, operating_envelope
from tcad.schema import Requirement
from tcad.pipeline import Built, Fastener, Joint


def block(name, length=64, x=0):
    return Built(SimpleNamespace(spec=SimpleNamespace(id=name)), part=Box(length, 4, 2), world=Pos(x, 0, 0))


def slide(name, moves, low, high):
    return Joint(name, "slide", name, moves, (0, 0, 0), (1, 0, 0), low, high, 0, None, None, None, [])


def test_operating_length_and_swept_clearance_are_distinct():
    parts = {name: block(name) for name in ("base", "gate")}
    motion = slide("gate", ["gate"], 0, 30)
    result = operating_envelope(parts, [motion])
    assert result["span_mm"] == pytest.approx((94, 4, 2))
    motion.low = -30
    result = operating_envelope(parts, [motion])
    assert result["span_mm"][0] == 94
    assert result["swept_mm"][0] == 124
    parts["gate"].hardware.append(Fastener("washer", "M4", "gate", Box(2, 2, 2), Pos(35, 0, 0), 1))
    assert operating_envelope(parts, [motion])["span_mm"][0] == 98


def test_nested_and_opposing_slide_extremes_cancel_shared_motion():
    parts = {name: block(name, 10) for name in ("base", "first", "other", "tip")}
    joints = [slide("first", ["first", "tip"], -10, 20), slide("tip", ["tip"], 0, 15),
              slide("other", ["other"], -30, 0)]
    assert operating_envelope(parts, joints)["span_mm"][0] == 75
    joints[0].moves = list(parts)
    result = operating_envelope(parts, joints)
    assert result["span_mm"][0] == 55
    assert result["swept_mm"][0] == 85


def test_diagonal_slide_projects_onto_world_axes_and_requires_all_pieces():
    parts = {"base": block("base", 10), "gate": block("gate", 10, x=-5)}
    motion = slide("gate", ["gate"], 0, 10)
    motion.axis = (-0.6, 0.8, 0)
    assert operating_envelope(parts, [motion])["span_mm"] == pytest.approx((21, 12, 2))
    motion.unweighed.append("missing")
    assert operating_envelope(parts, [motion])["method"] == "unavailable"


def test_rotating_arm_bounds_mid_stroke_and_refuses_unknown_compound_rotation():
    parts = {"arm": block("arm", 10, x=5)}
    joint = Joint("pivot", "hinge", "arm", ["arm"], (0, 0, 0), (0, 0, 1), 0, 180, 0, None, None, None, [])
    result = operating_envelope(parts, [joint])
    assert result["method"] == "conservative"
    assert result["span_lower_mm"][1] == pytest.approx(4)
    assert result["span_mm"][1] == pytest.approx((10**2 + 4**2)**0.5)
    assert result["swept_mm"][1] == pytest.approx((10**2 + 2**2)**0.5 + 2)
    for limit, expected in [(3, "fail"), (6, "not_checked"), (11, "pass")]:
        req = Requirement(id="height", statement="Limit arm height", metric="operating_envelope_y_mm", max=limit)
        assert check_dimension(req, result)["status"] == expected
    swept = Requirement(id="space", statement="Limit installation space", metric="swept_envelope_y_mm", max=11)
    assert check_dimension(swept, result)["status"] == "not_checked"
    assert operating_envelope(parts, [joint, slide("arm", ["arm"], 0, 10)])["span_mm"] is None
