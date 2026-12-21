from types import SimpleNamespace

import pytest
from build123d import Box, Pos

from tcad.pipeline import Built, Joint, Report, _check_stand, _holding, _check_drive
from tcad.schema import Design, Drive


def cube(key, z):
    spec = SimpleNamespace(id=key, material=SimpleNamespace(density_g_cm3=1))
    return Built(SimpleNamespace(spec=spec), part=Box(20, 20, 20), world=Pos(0, 0, z))


def slide(key):
    return Joint(key, "slide", key, [key], (0, 0, 0), (1, 0, 0), 0, 20, 0, None, None, None, [])


def test_combined_slide_reach_tips_a_stable_single_axis_design():
    tree = SimpleNamespace(spec=Design(schema="tcad/design@0", id="trial", name="Trial", subsystems=["base", "a", "b"], connections=[
        dict(id=key, put=key, onto="base", slide=dict(axis=[1, 0, 0], range_mm=[0, 20])) for key in "ab"
    ]))
    pieces = {key: cube(key, z) for key, z in [("base", 10), ("a", 40), ("b", 70)]}
    a, b = slide("a"), slide("b")
    for joints in ([a], [b], [a, b]):
        report = Report("trial")
        _check_stand(tree, pieces, joints, report)
        check, = report.checks
        assert check.status == ("pass" if len(joints) == 1 else "fail")
    assert "a at 20 mm, b at 20 mm" in check.detail


def test_nested_slide_changes_parent_moment_and_rotates_with_parent():
    pieces = {"arm": cube("arm", 0), "tip": cube("tip", 0)}
    arm = Joint("pivot", "hinge", "arm", ["arm", "tip"], (0, 0, 0), (0, 1, 0),
                0, 90, 0, Drive(name="servo", torque_n_mm=1), None, None, [])
    tip = slide("tip")
    for joints in ([tip, arm], [arm, tip]):
        torque = _holding(arm, pieces, [], joints)
        assert torque[0] == pytest.approx(0.008 * 9.81 * 20)
        assert _check_drive(arm, torque).status == "fail"
        force = _holding(tip, pieces, [], joints)
        assert force[0] == pytest.approx(0.008 * 9.81)


def test_beyond_grid_capacity_never_claims_complete_coverage():
    tree = SimpleNamespace(spec=SimpleNamespace(id="trial", mounted=None, shaft_network=None))
    pieces = {"base": cube("base", 10), **{k: cube(k, 40+30*i) for i, k in enumerate("abcd")}}
    report = Report("trial")
    _check_stand(tree, pieces, [slide(k) for k in "abcd"], report)
    assert report.to_json()["verdict"] == "incomplete"


def test_parent_torque_accounts_for_simultaneous_descendant_extension():
    pieces = {k: cube(k, 0) for k in ("arm", "a", "b")}
    arm = Joint("pivot", "hinge", "arm", list(pieces), (0, 0, 0), (0, 1, 0),
                0, 90, 0, Drive(name="servo", torque_n_mm=3), None, None, [])
    a, b = slide("a"), slide("b")
    for axis in (a, b):
        assert _check_drive(arm, _holding(arm, pieces, [], [arm, axis])).status == "pass"
    held = _holding(arm, pieces, [], [a, b, arm])
    assert held[0] == pytest.approx(2 * 0.008 * 9.81 * 20)
    assert _check_drive(arm, held).status == "fail"
