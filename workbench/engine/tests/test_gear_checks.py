import json
import math

import pytest

from tcad.gear_checks import check_bending, check_mesh
from tcad.gears import SpurPair


def pair(driver=18, driven=36, module=1, backlash=0.1):
    return SpurPair(driver=driver, driven=driven, module_mm=module, face_mm=5, bore_mm=3, backlash_mm=backlash)


@pytest.mark.parametrize("driver,driven,internal,distance,ratio", [
    (18, 36, False, 27, 1.6111060668),
    (36, 18, False, 27, 1.6111060668),
    (24, 72, True, 24, 1.9305748106),
])
def test_mesh_contact_and_phase_limits(driver, driven, internal, distance, ratio):
    p = pair(driver, driven)
    limit = math.degrees(0.1 / driven)

    def mesh(angle):
        return check_mesh(p, center_distance_mm=distance, phase_error_deg=angle, internal=internal, samples=64)

    result = mesh(0)
    json.dumps(result, allow_nan=False)
    assert result["status"] == "pass"
    e = result["evidence"]
    assert e["samples"] == 64
    assert 0 <= e["worst_sample_input_deg"] < 360 / driver
    assert e["contact_ratio"] == pytest.approx(ratio)
    assert e["min_tip_clearance_mm"] == pytest.approx(0.25)
    assert e["min_signed_clearance_mm"] == pytest.approx(0.05 * math.cos(math.radians(20)))
    assert mesh(360 / driven)["status"] == "pass"
    for direction in (-1, 1):
        assert mesh(direction * limit)["evidence"]["min_signed_clearance_mm"] == 0
        jam = mesh(direction * limit * 1.01)
        assert jam["status"] == "fail"
        assert jam["evidence"]["min_signed_clearance_mm"] < 0


def test_unloaded_clearance_is_not_enough_for_a_continuous_mesh():
    loose = check_mesh(pair(), center_distance_mm=27.8)
    assert loose["status"] == "fail"
    assert loose["evidence"]["min_signed_clearance_mm"] > 0
    assert 0 < loose["evidence"]["contact_ratio"] < 1
    ring = check_mesh(pair(50, 60), center_distance_mm=4.75, internal=True)
    assert ring["status"] == "fail"
    assert ring["evidence"]["sampled_flank_margin_mm"] > 0
    assert ring["evidence"]["sampled_take_up_margin_mm"] < 0


def test_internal_roll_interference_and_trochoid_exclusions():
    result = check_mesh(pair(18, 54), center_distance_mm=18, internal=True)
    assert result["status"] == "fail"
    assert result["evidence"]["driver_roll_margin_mm"] < 0
    assert check_mesh(pair(18, 32), center_distance_mm=7, internal=True)["status"] == "fail"
    assert check_mesh(pair(50, 59), center_distance_mm=4.5, internal=True)["status"] == "not_checked"
    assert check_mesh(pair(40, 44), center_distance_mm=2, internal=True)["status"] == "fail"


def test_opposite_center_distance_effects_and_scale_invariance():
    assert check_mesh(pair(), center_distance_mm=26.7)["evidence"]["min_tip_clearance_mm"] < 0
    assert check_mesh(pair(backlash=0.25), center_distance_mm=26.75)["status"] == "fail"
    assert check_mesh(pair(24, 72), center_distance_mm=24.3, internal=True)["status"] == "fail"
    assert check_mesh(pair(24, 72), center_distance_mm=24.15, internal=True)["status"] == "fail"
    assert check_mesh(pair(24, 72), center_distance_mm=23.85, internal=True)["status"] == "pass"
    scaled = check_mesh(pair(module=2, backlash=0.2), center_distance_mm=54)
    assert scaled["evidence"]["contact_ratio"] == pytest.approx(1.6111060668)
    assert scaled["evidence"]["min_tip_clearance_mm"] == pytest.approx(0.5)
    assert check_mesh(pair(backlash=0), center_distance_mm=27)["status"] == "pass"


@pytest.mark.parametrize("kwargs", [{"samples": True}, {"samples": 0}, {"samples": 721},
                                    {"phase_error_deg": math.inf}, {"center_distance_mm": math.nan},
                                    {"internal": "false"}, {"center_distance_mm": -1}])
def test_invalid_mesh_input(kwargs):
    with pytest.raises(ValueError):
        check_mesh(pair(), **{"center_distance_mm": 27, **kwargs})
    with pytest.raises(ValueError):
        check_mesh(pair(36, 18), center_distance_mm=9, internal=True)


def bend(**kwargs):
    return check_bending(pair(), **{"torque_n_mm": 90, "driver_form_factor": 0.25, "driven_form_factor": 0.4,
                                   "driver_allowable_mpa": 16, "driven_allowable_mpa": 10,
                                   "safety_factor": 2, **kwargs})


def test_lewis_stress_on_both_members_and_rated_limit():
    result = bend()
    assert result["status"] == "pass"
    assert result["evidence"]["pitch_force_n"] == 10
    assert result["evidence"]["driver"]["stress_mpa"] == 8
    assert result["evidence"]["driven"]["stress_mpa"] == 5
    assert bend(internal=True, driven_allowable_mpa=9.99)["status"] == "fail"
    assert bend(driver_allowable_mpa=15.99, driven_form_factor=None)["status"] == "fail"
    assert bend(torque_n_mm=90.01)["status"] == "fail"
    assert bend(safety_factor=None)["status"] == "not_checked"
    assert bend(driver_allowable_mpa=None)["status"] == "not_checked"
    assert bend(torque_n_mm=0)["status"] == "not_checked"
    assert check_bending(pair())["status"] == "not_checked"


@pytest.mark.parametrize("kwargs", [{"torque_n_mm": -1}, {"safety_factor": 0.99}, {"driver_form_factor": 0},
                                    {"driven_form_factor": float("inf")}, {"driver_allowable_mpa": True},
                                    {"driven_allowable_mpa": 0}, {"torque_n_mm": float("nan")}])
def test_bending_refuses_bad_ratings(kwargs):
    with pytest.raises(ValueError):
        bend(**kwargs)
