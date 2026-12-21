"""A kinematic hinge and the physical stops that retain it are independent."""

import pytest
from build123d import Box, Cylinder, Plane, Pos, Sphere

from tcad.hinge_fit import hinge_retention
from tcad.retention_repair import diagnose_retention, verify_retention
from tcad.schema import Connection, Design, DesignTree
from tcad.slide_fit import slide_retention

_Z = (0, 0, 1)
_ORIGIN = (0, 0, 0)


def test_gravity_seated_pin_can_be_removed_even_in_a_deep_blind_socket():
    # A 5 mm pin protrudes 5 mm below the resting shoulder. Making the hole
    # deeper cannot prevent withdrawal, even if the angular sweep is perfect.
    head = Pos(Z=1) * Cylinder(4.8, 2) + Pos(Z=-2.5) * Cylinder(2.5, 5)
    base = Pos(Z=-4) * Cylinder(7, 8) - Pos(Z=-2.5) * Cylinder(2.75, 6.2)
    for axis, pull in [(_Z, "+axis"), ((0, 0, -1), "-axis")]:
        status, detail = hinge_retention([head], [base], axis, _ORIGIN, [-35, 35], None)
        assert status == "fail" and pull in detail and "completely off" in detail
        assert hinge_retention([head], [base], axis, _ORIGIN, [0], 0.5)[0] == "fail"


def test_annular_stops_check_play_in_each_direction_and_preserve_world_pose():
    # End faces at +/-4.5 mm bracket an 8 mm sleeve. Each gap is 0.5 mm.
    axle = Cylinder(2.5, 10) + Pos(Z=-5) * Cylinder(5, 1) + Pos(Z=5) * Cylinder(5, 1)
    sleeve = Cylinder(6, 8) - Cylinder(2.75, 10)
    origin, axis = (13, -2, 7), (1, 2, 3)
    pose = Plane(origin=origin, z_dir=axis).location

    def check(offset, limit):
        return hinge_retention([pose * axle], [pose * Pos(Z=offset) * sleeve], axis,
                               origin, [-75, 0, 13, 42], limit)

    assert check(0, 0.5)[0] == "pass"
    for shift in (-0.01, 0.01):
        status, detail = check(shift, 0.5)
        assert status == "fail" and "beyond 0.5 mm" in detail
        assert "completely off" not in detail
    status, detail = check(0.01, None)
    assert status == "pass" and "Maximum play, stop strength and assembly sequence unchecked" in detail


def test_offset_tab_must_be_caught_at_each_turn_including_zero():
    origin, axis = (14, 31, 7), (0, -1, 0)
    pose = Plane(origin=origin, z_dir=axis).location
    tab = pose * Pos(X=5) * Box(2, 2, 2)
    floor = pose * Pos(Z=-1.5) * Box(16, 16, 1)
    lip = pose * Pos(5, 0, 1.8) * Box(2, 2, 1)
    second = pose * Pos(0, 5, 1.8) * Box(2, 2, 1)

    def check(*stops):
        return hinge_retention([tab], [floor, *stops], axis, origin, [90], 0.3)

    assert check(lip, second)[0] == "pass"
    for stop, angle in [(lip, 90), (second, 0)]:
        status, detail = check(stop)
        assert status == "fail" and f"at {angle} degrees" in detail


def test_thin_keeper_catches_a_carried_flange_before_the_end_of_the_pull():
    shaft = Cylinder(0.8, 1.8)
    flange = Pos(Z=0.95) * Cylinder(3, 0.1)
    base = Pos(Z=-1.4) * Cylinder(4, 1)
    keeper = Pos(Z=1.17) * (Cylinder(4, 0.04) - Cylinder(1, 1))

    def check(*parts):
        return hinge_retention(parts, [base, keeper], _Z, _ORIGIN, [0, 90], 1)[0]

    # The flange meets the ring after 0.15 mm but is entirely past it after 1 mm.
    assert check(shaft, flange) == "pass"
    assert check(shaft) == "fail"


def test_no_help_from_tangency_and_no_false_escape_past_a_curved_obstacle():
    rotor = Box(2, 2, 2)
    floor = Pos(Z=-1.5) * Box(4, 4, 1)
    tangent = Pos(2, 0, 1.5) * Box(2, 2, 1)
    dome = Pos(Z=2.2) * Sphere(1)

    def check(obstacle, limit):
        return hinge_retention([rotor], [floor, obstacle], _Z, _ORIGIN, [0], limit)[0]

    assert check(tangent, 0.3) == "fail"
    assert check(dome, 0.3) == "not_checked"
    assert check(dome, None) == "not_checked"
    assert check(dome, 0.1) == "fail"  # The dome cannot be reached within the allowance.


@pytest.mark.parametrize("axis,angles,play", [
    (_ORIGIN, [0], 1), (_Z, [], 1), (_Z, [float("inf")], None), (_Z, [0], float("nan")),
    (_Z, list(range(1000)), 1),
])
def test_degenerate_or_over_budget_inputs_are_not_checked(axis, angles, play):
    assert hinge_retention([Box(1, 1, 1)], [Pos(Z=-1) * Box(1, 1, 1)],
                           axis, _ORIGIN, angles, play)[0] == "not_checked"


def _revision(tmp_path, connection, pull):
    design = Design(schema="tcad/design@0", id="test", name="Capture", subsystems=["part", "base"],
                    connections=[connection])
    tree = DesignTree(root=tmp_path, spec=design, subsystems=[])
    kind = "hinge" if connection.hinge else "slide"
    joint = connection.hinge or connection.slide
    record = dict(id="test", kind=kind, piece="part", moves=["part"], origin_mm=_ORIGIN, axis=joint.axis,
                  range=joint.range_deg if connection.hinge else joint.range_mm)
    checks = [dict(id="motion:test", kind="motion", status="pass"),
              dict(id=f"{kind}_retention:test", kind=f"{kind}_retention",
                   subject="test", status=pull[0], detail=pull[1])]
    return tree, dict(checks=checks, joints=[record], requirements_sha256="limits",
                      objective_stamp="objectives", physics_sha256="engine")


def test_unchanged_hinge_target_needs_a_confirmed_pull_failure_then_a_measured_pass(tmp_path):
    connection = Connection(id="test", put="part", onto="base",
                            hinge=dict(axis=_Z, at_mm=_ORIGIN, range_deg=[0, 90], max_axial_play_mm=0.5))
    floor = Pos(Z=-1.5) * Box(4, 4, 1)

    def revision(*stops):
        pull = hinge_retention([Box(2, 2, 2)], [floor, *stops], _Z, _ORIGIN, [0, 90], 0.5)
        return _revision(tmp_path, connection, pull)

    check_id = "hinge_retention:test"
    before = revision()
    after = revision(Pos(Z=2) * Box(4, 4, 1))
    result = verify_retention(before, after, check_id)
    assert result["recovered"] and not result["engineering_verification"]
    assert result["original"]["status"] == "fail" and "+axis" in result["original"]["detail"]
    assert "keeper" in result["original"]["guidance"]
    assert result["candidate"]["target"] == {"max_axial_play_mm": 0.5}

    ambiguous = revision(Pos(Z=2.2) * Sphere(1))
    result = verify_retention(before, ambiguous, check_id)
    assert not result["recovered"] and result["candidate"]["status"] == "not_checked"
    with pytest.raises(ValueError, match="no confirmed retention failure"):
        verify_retention(ambiguous, after, check_id)
    after[1]["joints"][0]["origin_mm"] = (0, 0, 1)
    with pytest.raises(ValueError, match="joint geometry"):
        verify_retention(before, after, check_id)
    after[0].spec.connections = [connection.model_copy(deep=True)]
    after[0].spec.connections[0].hinge.max_axial_play_mm = 1
    with pytest.raises(ValueError, match="target"):
        verify_retention(before, after, check_id)


def test_missing_or_unbounded_pull_evidence_cannot_confirm_retention(tmp_path):
    connection = Connection(id="test", put="part", onto="base",
                            hinge=dict(axis=_Z, at_mm=_ORIGIN, range_deg=[0, 90]))
    tree, report = _revision(tmp_path, connection, ("pass", "Found stops of unknown play."))
    screen, = diagnose_retention(tree, report)
    assert screen["status"] == "not_checked" and screen["target"] is None
    connection.hinge.max_axial_play_mm = 0.5
    report["checks"][0]["status"] = "fail"
    assert diagnose_retention(tree, report)[0]["status"] == "not_checked"
    report["checks"][0]["status"] = "pass"
    report["checks"].append(dict(report["checks"][1], status="fail"))
    assert diagnose_retention(tree, report)[0]["status"] == "missing"
    report["checks"] = report["checks"][:1]
    assert diagnose_retention(tree, report)[0]["status"] == "missing"


def test_slide_repair_keeps_the_pull_direction_and_both_edges(tmp_path):
    connection = Connection(id="test", put="part", onto="base",
                            slide=dict(axis=(1, 0, 0), range_mm=[0, 4],
                                       retention=dict(pull_axis=_Z, max_play_mm=0.5)))
    lip = Box(12, 2, 1)
    left, right = Pos(0, -5, 2) * lip, Pos(0, 5, 2) * lip

    def revision(*guides):
        pull = slide_retention([Box(10, 10, 2)], guides, (1, 0, 0), [0, 4], _Z, 0.5)
        return _revision(tmp_path, connection.model_copy(deep=True), pull)

    before, after = revision(left), revision(left, right)
    check_id = "slide_retention:test"
    result = verify_retention(before, after, check_id)
    assert result["recovered"] and "both outer edges" in result["original"]["guidance"]
    assert result["original"]["moving"] == "part" and result["original"]["fixed"] == "base"
    after[0].spec.connections[0].slide.retention.pull_axis = (0, 0, -1)
    with pytest.raises(ValueError, match="target"):
        verify_retention(before, after, check_id)
