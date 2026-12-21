"""Joint work must be possible at one operating point, with compatible units."""

from pathlib import Path

import pytest
from pydantic import ValidationError

from tcad.pipeline import Report, _check_work
from tcad.schema import Bearing, Bought, Drive, Hinge, Slide, Working, load_design


@pytest.mark.parametrize("fields", [
    {"force_n": 1}, {"speed_mm_s": 5}, {"torque_n_mm": 10, "force_n": 1},
    {"speed_rpm": 15, "speed_deg_s": 90},
])
def test_hinge_rejects_mixed_working_units(fields):
    with pytest.raises(ValidationError, match="working load|not both"):
        Hinge(at_mm=(0, 0, 0), axis=(0, 0, 1), range_deg=(0, 90), drive=Drive(name="motor"),
              working=Working(against="load", basis="fixture", **fields))


@pytest.mark.parametrize("fields", [{"torque_n_mm": 1}, {"speed_rpm": 5}, {"speed_deg_s": 5}])
def test_slide_rejects_angular_work(fields):
    with pytest.raises(ValidationError, match="working load"):
        Slide(axis=(1, 0, 0), range_mm=(0, 10), drive=Drive(name="motor"),
              working=Working(against="load", basis="fixture", **fields))


def test_work_cannot_be_ignored_on_an_undriven_joint():
    with pytest.raises(ValidationError, match="requires a drive"):
        Slide(axis=(1, 0, 0), range_mm=(0, 10), working=Working(against="load", basis="fixture"))
    with pytest.raises(ValidationError, match="not both"):
        Bought(catalog="motor/test", datasheet="fixture", speed_deg_s=600, speed_rpm=100)


def check(*, work, gravity=0, rated=60, free=600, measured=True, slide=False, **losses):
    tree = load_design(Path(__file__).parents[2] / "examples/hinged_box")
    connection = tree.spec.connections[int(slide)]
    joint = connection.slide if slide else connection.hinge
    drive = {"force_n": 100, "speed_mm_s": free} if slide else {"torque_n_mm": 100, "speed_deg_s": free}
    tree.by_id()["box"].spec.bought = Bought(catalog="motor/test", datasheet="fixture",
                                              rated_torque_n_mm=rated, **drive)
    joint.drive = Drive(part="box").model_copy(update=drive)
    joint.working = Working(against="load", measured=measured, basis="fixture", **work)
    for key, value in losses.items():
        setattr(joint, key, value)
    report = Report(tree.spec.id, joints=[{"id": connection.id, "piece": connection.moving,
                                          "range": [0, 90], "needs": gravity}])
    _check_work(tree, report)
    row, = report.checks
    assert row.id == f"work:{connection.id}"
    assert bool(report.open) == (row.status != "pass")
    return row.status


def test_work_needs_speed_and_torque_at_the_same_time():
    assert check(work={"torque_n_mm": 10, "speed_deg_s": 600}) == "fail"
    assert check(work={"torque_n_mm": 10, "speed_rpm": 90}) == "fail"  # 10 available, 15 required
    assert check(work={"torque_n_mm": 10, "speed_rpm": 80}) == "pass"
    assert check(work={"torque_n_mm": 10, "speed_rpm": 80}, rated=14) == "fail"
    assert check(work={"torque_n_mm": 10}, rated=14) == "fail"


def test_losses_use_radians_on_a_hinge_and_millimetres_on_a_slide():
    work = {"torque_n_mm": 10, "speed_deg_s": 90}
    # 1.5 * (10 + 5 + 2 + pi/2) = 27.856 N mm.
    losses = dict(gravity=5, friction_n_mm=2, damping_n_mm_s_per_rad=1)
    assert check(work=work, rated=28, **losses) == "pass"
    assert check(work=work, rated=27, **losses) == "fail"
    slide = dict(slide=True, work={"force_n": 10, "speed_mm_s": 50}, free=100, rated=None)
    assert check(**slide, damping_n_s_per_mm=1) == "fail"
    assert check(**slide, friction_n=45) == "fail"


def test_incomplete_operating_point_is_not_approved():
    work = {"torque_n_mm": 10, "speed_deg_s": 90}
    assert check(work={"torque_n_mm": 10}) == "not_checked"
    bearing = Bearing(radius_mm=3, friction_coefficient=0.1, radial_clearance_mm=0.1, span_mm=5, overhang_mm=1)
    for case in ({"free": None}, {"gravity": None}, {"measured": False}, {"rated": None}, {"bearing": bearing}):
        assert check(work=work, **case) == "not_checked"
