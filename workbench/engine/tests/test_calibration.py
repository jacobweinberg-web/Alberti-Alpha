import json
import math
from pathlib import Path

import numpy as np
import pytest
from pydantic import ValidationError

from alberti_physics import calibration, speed_check
from alberti_physics.__main__ import main
from alberti_physics.follower import contact_travel, cycloidal, follower_travel
from alberti_physics.rocking import Arc, free_swing
from alberti_physics.startup import lift_step

EXAMPLE = Path(__file__).parents[2] / "examples" / "actuator_calibration" / "synthetic_servo.json"
DRIVE_TS = Path(__file__).parents[3] / "packages" / "workbench-viewer" / "src" / "drive.ts"


def measurements(**override) -> dict:
    # Exactly linear slide: stall 40 N, no-load 50 mm/s.
    line = lambda load: 50 * (1 - load / 40)  # noqa: E731
    data = {
        "protocol": "alberti.calibration/1",
        "actuator": {"kind": "slide", "name": "test slide", "conditions": "test"},
        "source": {"synthetic": True, "description": "exact line", "instrument": "none", "recorded": "2026-12-14"},
        "units": {"load": "N", "speed": "mm/s"},
        "held_out_tolerance_speed": 0.5,
        "traces": [
            {"id": "fit", "role": "fit", "samples": [{"load": x, "speed": line(x)} for x in (0.0, 10.0, 20.0)]},
            {"id": "check", "role": "held_out", "samples": [{"load": 30.0, "speed": line(30.0) + 2}, {"load": 45.0, "speed": 0.0}]},
        ],
    }
    return {**data, **override}


def test_exact_line_recovers_ratings_and_reports_held_out_error_separately():
    result = calibration.fit(calibration.Measurements.model_validate(measurements()))
    assert result["stall_si"] == pytest.approx(40)
    assert result["no_load_speed_si"] == pytest.approx(0.05)
    assert result["design_drive_fields"] == pytest.approx({"force_n": 40, "speed_mm_s": 50})
    assert result["fit_traces"]["fit"]["max_abs_speed_si"] == pytest.approx(0, abs=1e-12)
    held = result["held_out_traces"]["check"]
    # The clamp predicts zero speed beyond stall, so only the shifted sample is wrong.
    assert held["max_abs_speed"] == pytest.approx(2)
    assert held["outside_fit_loads"] and not held["within_tolerance"]
    assert not result["held_out_within_tolerance"]


@pytest.mark.parametrize("tolerance,status", [(0.5, "outside"), (2.25, "unresolved"), (2.75, "within")])
def test_held_out_measurement_bounds_leave_fit_and_nominal_score_intact(tolerance, status):
    data = measurements(held_out_tolerance_speed=tolerance)
    data["source"]["synthetic"] = False
    original = calibration.fit(calibration.Measurements.model_validate(data))
    assert original["physical_evidence"]["status"] == "missing_bounds"
    data["held_out_uncertainty"] = {"load": 0.4, "speed": 0.25, "reference": "test fixture"}
    result = calibration.fit(calibration.Measurements.model_validate(data))
    assert result["regression"] == original["regression"]
    assert result["held_out_within_tolerance"] == original["held_out_within_tolerance"]
    assert result["physical_evidence"]["status"] == status
    error = result["held_out_traces"]["check"]["bounded_error"]
    assert error["max_abs_speed"] == pytest.approx([1.25, 2.75])
    assert error["max_abs_speed_si"] == pytest.approx([0.00125, 0.00275])


def test_bounded_error_straddles_stall_without_negative_speed():
    data = measurements(held_out_uncertainty={"load": 1, "speed": 0.1, "reference": "fixture"})
    data["traces"][1]["samples"] = [{"load": 40, "speed": 0}]
    result = calibration.fit(calibration.Measurements.model_validate(data))
    assert result["physical_evidence"]["status"] == "synthetic"
    error = result["held_out_traces"]["check"]["bounded_error"]
    assert error["max_abs_speed"] == pytest.approx([0, 1.25])
    assert error["status"] == "unresolved"


def test_held_out_samples_never_change_the_fit():
    base = measurements()
    moved = json.loads(json.dumps(base))
    moved["traces"][1]["samples"][0]["speed"] = 0.0
    fits = [calibration.fit(calibration.Measurements.model_validate(d)) for d in (base, moved)]
    assert fits[0]["stall_si"] == fits[1]["stall_si"]
    assert fits[0]["no_load_speed_si"] == fits[1]["no_load_speed_si"]


def test_load_coverage_separates_replication_interpolation_and_extrapolation():
    data = measurements()
    data["traces"][1]["samples"] = [
        {"load": 20, "speed": 24}, {"load": 20, "speed": 26},
        {"load": 15, "speed": 31.25}, {"load": 25, "speed": 20},
    ]
    result = calibration.fit(calibration.Measurements.model_validate(data))
    coverage = result["load_coverage"]
    assert coverage["fit_load_range"] == [0, 20]
    assert coverage["distinct_fit_loads"] == 3
    repeat = coverage["at_fit_load"]
    assert repeat["samples"] == 2 and repeat["over_tolerance"] == 2
    assert repeat["bias_speed"] == 0 and repeat["rms_speed"] == 1
    assert coverage["interpolation"]["rms_speed"] == 0
    assert coverage["extrapolation"]["bias_speed"] == -1.25
    assert result["held_out_traces"]["check"]["outside_fit_loads"]


@pytest.mark.parametrize("speed,bound,tolerance,nominal,status", [
    (25.05, 0, 0.05, True, "within"),
    (25.050000000000004, 0, 0.05, False, "outside"),
    (25, 0.05, 0.05, True, "within"),
    (25, 1e-15, 5e-16, True, "unresolved"),
])
def test_decisions_preserve_decimal_limits_and_smaller_than_ulp_bounds(speed, bound, tolerance, nominal, status):
    data = measurements(held_out_tolerance_speed=tolerance,
                        held_out_uncertainty=dict(load=0, speed=bound, reference="fixture"))
    data["source"]["synthetic"] = False
    data["traces"][1]["samples"] = [dict(load=20, speed=speed)]
    result = calibration.fit(calibration.Measurements.model_validate(data))
    assert result["held_out_within_tolerance"] == nominal
    assert result["physical_evidence"]["status"] == status


@pytest.mark.parametrize("load,speed,bound,passes,status", [
    # 11 mm/s at 31.2 N. The percent limit uses the measured speed at each endpoint.
    (31.2, 10, 0, True, "within"),
    (31.2, 10, 0.1, True, "unresolved"),
    (31.2, 9, 0.5, False, "outside"),
    (31.2, 9, 1, False, "unresolved"),
    (31.2, 13, 0.1, False, "outside"),
    (31.2, 11, 0.5, True, "within"),
    (40, 0, 0, True, "within"),
    (40, 0, 0.1, True, "unresolved"),
    (39, 0, 0, False, "outside"),
])
def test_percent_screen_also_applies_to_slow_motion_and_uncertainty(load, speed, bound, passes, status):
    data = measurements(held_out_tolerance_speed=40, held_out_tolerance_pct=10,
                        held_out_uncertainty=dict(load=0, speed=bound, reference="fixture"))
    data["source"]["synthetic"] = False
    data["traces"][1]["samples"] = [dict(load=load, speed=speed)]
    result = calibration.fit(calibration.Measurements.model_validate(data))
    assert result["held_out_within_tolerance"] == passes
    assert result["physical_evidence"]["status"] == status
    row = result["held_out_traces"]["check"]
    assert row["over_absolute"] == 0 and row["over_percent"] == int(not passes)


def test_tolerance_is_inclusive_after_conversion_and_applies_to_every_trace():
    data = measurements()
    check = data["traces"][1]
    check["samples"][0]["speed"] = 13.0  # prediction 12.5 mm/s, tolerance 0.5 mm/s
    data["traces"].append({**check, "id": "repeat", "samples": [{"load": 30, "speed": 13.00001}]})
    result = calibration.fit(calibration.Measurements.model_validate(data))
    assert result["held_out_traces"]["check"]["within_tolerance"]
    assert not result["held_out_traces"]["repeat"]["within_tolerance"]
    assert not result["held_out_within_tolerance"]


def test_declared_units_convert_to_si():
    rotary = measurements(actuator={"kind": "hinge", "name": "s", "conditions": "c"},
                          units={"load": "kgf cm", "speed": "rpm"})
    result = calibration.fit(calibration.Measurements.model_validate(rotary))
    assert result["stall_si"] == pytest.approx(40 * 0.0980665)
    assert result["no_load_speed_si"] == pytest.approx(50 * math.pi / 30)
    assert result["design_drive_fields"]["torque_n_mm"] == pytest.approx(40 * 98.0665)
    assert result["design_drive_fields"]["speed_deg_s"] == pytest.approx(50 * 6)


@pytest.mark.parametrize("override", [
    {"units": {"load": "N m", "speed": "mm/s"}},  # a hinge unit on a slide
    {"traces": measurements()["traces"][:1]},  # no held-out trace
    {"traces": [measurements()["traces"][0], {**measurements()["traces"][0], "role": "held_out"}]},  # duplicate id
    {"traces": [{"id": "fit", "role": "fit", "samples": [{"load": 5.0, "speed": 1.0}] * 3},
                measurements()["traces"][1]]},  # one load only
    {"traces": [{"id": "fit", "role": "fit", "samples": [{"load": 0.0, "speed": 50.0}, {"load": 10.0, "speed": 37.5},
                                                         {"load": 45.0, "speed": 0.0}]}, measurements()["traces"][1]]},
    {"held_out_tolerance_speed": math.nan},
    {"held_out_tolerance_pct": 0},
    {"held_out_uncertainty": {"load": -1, "speed": 0, "reference": "fixture"}},
    {"held_out_uncertainty": {"load": 0, "speed": 1, "reference": " "}},
    {"score": 1},
])
def test_refuses_invalid_measurements(override):
    with pytest.raises(ValidationError):
        calibration.Measurements.model_validate(measurements(**override))


def test_refuses_data_the_law_cannot_describe():
    rising = measurements(traces=[{"id": "fit", "role": "fit", "samples": [{"load": x, "speed": 1 + x} for x in (0.0, 1.0, 2.0)]},
                                  measurements()["traces"][1]])
    with pytest.raises(ValueError, match="does not describe"):
        calibration.fit(calibration.Measurements.model_validate(rising))
    for sample in rising["traces"][0]["samples"]:
        sample["load"] *= 1e-200
    with pytest.raises(ValueError, match="load variance"):
        calibration.fit(calibration.Measurements.model_validate(rising))


def test_synthetic_example_archives_replays_and_never_passes_engineering(tmp_path, capsys):
    folder = tmp_path / "servo"
    assert main(["calibrate", "fit", str(EXAMPLE), "--out", str(folder)]) == 0
    summary = json.loads(capsys.readouterr().out)
    assert summary["engineering_verification"] is False and summary["synthetic"] is True
    assert set(summary["held_out_error"]) == {"sweep-c", "heavy"}
    assert set(summary["fit_error"]) == {"sweep-a", "sweep-b"}
    assert summary["load_coverage"]["extrapolation"]["samples"] > 0
    assert any("synthetic" in note for note in summary["notes"])
    archive = (folder / "calibration.json").read_bytes()
    assert main(["calibrate", "replay", str(folder), "--expect-sha256", summary["evidence_sha256"]]) == 0
    assert json.loads(capsys.readouterr().out)["reproduced"] is True
    assert (folder / "calibration.json").read_bytes() == archive
    assert main(["calibrate", "fit", str(EXAMPLE), "--out", str(folder)]) == 2

    # A self-consistent digest cannot turn a calibration into engineering evidence.
    bundle = json.loads(archive)
    bundle["evidence"]["engineering_verification"] = True
    bundle["evidence_sha256"] = calibration._hash(calibration._bytes(bundle["evidence"]))
    (folder / "calibration.json").write_text(json.dumps(bundle))
    assert main(["calibrate", "replay", str(folder)]) == 2

    bundle = json.loads(archive)
    bundle["evidence"]["fit"]["stall_si"] *= 2
    (folder / "calibration.json").write_text(json.dumps(bundle))
    assert main(["calibrate", "replay", str(folder)]) == 2


def test_tolerance_failure_exits_1(tmp_path):
    path = tmp_path / "m.json"
    path.write_text(json.dumps(measurements()))
    assert main(["calibrate", "fit", str(path), "--out", str(tmp_path / "out")]) == 1


def test_percent_only_miss_survives_archive_and_replay(tmp_path, capsys):
    path = tmp_path / "run.json"
    path.write_text(json.dumps(measurements(held_out_tolerance_speed=40, held_out_tolerance_pct=10)))
    folder = tmp_path / "out"
    assert main(["calibrate", "fit", str(path), "--out", str(folder)]) == 1
    report = json.loads(capsys.readouterr().out)
    assert report["held_out_error"]["check"]["over_absolute"] == 0
    assert report["held_out_error"]["check"]["over_percent"] == 1
    assert main(["calibrate", "replay", str(folder), "--expect-sha256", report["evidence_sha256"]]) == 1
    assert json.loads(capsys.readouterr().out)["load_coverage"] == report["load_coverage"]


@pytest.mark.skipif(not DRIVE_TS.is_file(), reason="viewer sources not present")
def test_fitted_law_is_the_viewers_drive_version():
    assert f"LINEAR_DRIVE_VERSION = {calibration.DRIVE_LAW_VERSION};" in DRIVE_TS.read_text(encoding="utf-8")


def test_drum_pickup_preserves_momentum_and_separates_winding_from_lift():
    # A 1 kg equivalent rotor accelerates halfway to 2 m/s. Capturing an
    # equal stationary load halves its speed and dissipates half its energy.
    pickup = math.log(2) / 10
    later = math.log(2) / 5  # twice the mass, twice the half-time
    settings = dict(stall_n=20, free_m_s=2, payload_kg=1, gravity_m_s2=10, pickup_s=pickup)
    times = [0, pickup / 2, pickup, pickup + later, 10]
    for radius, inertia in [(0.1, 0.01), (0.2, 0.04)]:
        step = lift_step(times, radius_m=radius, inertia_kg_m2=inertia, **settings)
        assert step.speed_m_s == pytest.approx([0, 2 - math.sqrt(2), 0.5, 0.75, 1])
        assert step.pickup_loss_j == pytest.approx(0.25)
        assert step.takeup_m == pytest.approx(2 * pickup - 0.1)
        assert step.height_m[:4] == pytest.approx([0, 0, 0, later - 0.05])
        assert step.payout_m[2:] - step.height_m[2:] == pytest.approx([step.takeup_m] * 3)


def test_taut_start_has_newtonian_acceleration_and_no_gravitating_rotor():
    settings = dict(free_m_s=2, radius_m=0.1, payload_kg=1, gravity_m_s2=10)
    dt = 1e-12
    for inertia, acceleration in [(0, 10), (0.01, 5)]:
        path = lift_step([dt, 10], stall_n=20, inertia_kg_m2=inertia, **settings)
        assert path.payout_m[0] == pytest.approx(0.5 * acceleration * dt**2, rel=1e-10, abs=0)
        assert path.speed_m_s[-1] == pytest.approx(1)
        assert path.pickup_loss_j == path.takeup_m == 0
    assert lift_step([1], stall_n=10, inertia_kg_m2=0, **settings).payout_m[0] == 0
    with pytest.raises(ValueError, match="Overhauling"):
        lift_step([1], stall_n=9, inertia_kg_m2=0, **settings)
    with pytest.raises(ValueError, match="inertia"):
        lift_step([1], stall_n=20, inertia_kg_m2=0, pickup_s=0.1, **settings)


def pulse_test():
    # One output turn per second, a 17:1 reduction and a quadrature rotor encoder.
    return dict(protocol="alberti.speed_check/1", source="two counters", synthetic=True,
                scale_inferred=False, tolerance_rpm=0.2, duration_error_s=0.01,
                encoder=dict(instrument="rotor", pulses_per_rev=1800, counts_per_pulse=4,
                             turns_per_output_rev=17, frequency_limit_hz=31000),
                tachometer=dict(instrument="shaft", pulses_per_rev=60, counts_per_pulse=1,
                                turns_per_output_rev=1),
                windows=[dict(id="a", duration_s=10, encoder_counts=1224000, tachometer_counts=600)])


def test_independent_speed_cli_uses_a_common_clock_and_separates_bandwidth(tmp_path, capsys):
    data = pulse_test()
    path = tmp_path / "pulses.json"

    def check(status):
        path.write_text(json.dumps(data))
        assert main(["calibrate", "speed-check", str(path)]) == status
        result = json.loads(capsys.readouterr().out)
        assert result["engineering_verification"] is False
        return result["windows"][0]

    row = check(0)
    assert row["agreement"] == "within" and row["encoder_rpm"] == row["tachometer_rpm"] == 60
    assert row["abs_error_rpm"] == pytest.approx([0, (1 + 1/2040) / 9.99])
    data["windows"][0]["encoder_peak_hz"] = 32000
    flagged = check(1)
    assert flagged["agreement"] == "within" and flagged["range_or_motion_flags"] == ["rotor"]
    del data["windows"][0]["encoder_peak_hz"]
    data["tolerance_rpm"] = 0.1
    assert check(1)["agreement"] == "unresolved"
    data["encoder"]["counts_per_pulse"] = 2
    mismatch = check(1)
    assert mismatch["difference_rpm"] == 60 and mismatch["agreement"] == "outside"
    assert mismatch["range_or_motion_flags"] == ["rotor"]
    data["windows"][0].update(encoder_counts=0, tachometer_counts=0)
    assert check(1)["range_or_motion_flags"] == ["missing_motion"]
    data["encoder"]["counts_per_pulse"] = True
    path.write_text(json.dumps(data))
    assert main(["calibrate", "speed-check", str(path)]) == 2


def test_speed_check_rejects_shared_sensor_duplicate_window_and_unbounded_clock():
    data = pulse_test()
    for override in [dict(encoder={**data["encoder"], "instrument": " Shaft "}),
                     dict(windows=data["windows"] * 2), dict(duration_error_s=10)]:
        with pytest.raises(ValidationError):
            speed_check.SpeedCheck.model_validate(data | override)


def test_asymmetric_rocking_reconstructs_a_circular_arc_and_dissipates_energy():
    from scipy.integrate import solve_ivp

    # Evolve the freely moving COM about the first edge. The acceleration
    # is set by the horizontal distance to the plumb line through the pivot.
    a, b, h, width = 0.028, 0.022, 0.20, 0.05
    theta = 0.05
    radius = math.hypot(a, h)
    initial = math.atan2(a, h) - theta
    central = (width**2 + 4*h*h) / 12
    t = np.linspace(0, 0.10, 101)
    solution = solve_ivp(lambda _, x: (x[1], 9.81 * radius * math.sin(x[0]) / (central + radius**2)),
                         (0., t[-1]), [initial, 0.], t_eval=t, rtol=1e-12, atol=1e-14)
    arc = math.atan2(a, h) - solution.y[0]
    for sign in (-1, 1):
        fit = Arc.measure(sign * arc, 1000)
        assert fit.arm_m(height_m=2*h, width_m=width) == pytest.approx(a, abs=1e-7)
    with pytest.raises(ValueError):
        Arc.measure([0.01, 0.02, 0.01, -0.01, -0.02], 145)

    result = free_swing(width_m=width, height_m=2*h, angle_rad=theta, initial_arm_m=a, opposite_arm_m=b)
    peak = math.radians(result["peak_deg"])
    assert peak > theta
    after = math.hypot(b, h) * math.cos(math.atan2(b, h) - peak) - h
    before = radius * math.cos(initial) - h
    assert 0 < after < before
    # A plastic support switch removes the velocity component normal to
    # the new allowed motion in mass-weighted (horizontal, vertical, spin) space.
    old = np.array([h, -a, math.sqrt(central)])
    new = np.array([h, b, math.sqrt(central)])
    projection = (old @ new) / (np.linalg.norm(old) * np.linalg.norm(new))
    assert after / before == pytest.approx(projection**2, abs=1e-12)


def test_rocking_near_tipping_barriers_and_length_scaling():
    critical = math.atan2(0.025, 0.1)

    def solve(angle, scale=1, other=0.025):
        return free_swing(width_m=0.05*scale, height_m=0.2*scale, angle_rad=angle,
                          initial_arm_m=0.025*scale, opposite_arm_m=other*scale)

    assert solve(critical)["status"] == "at_or_above_first_barrier"
    assert solve(0.15, other=0.01)["status"] == "at_or_above_opposite_barrier"
    near = solve(math.nextafter(critical, 0))
    assert near["duration_s"] > solve(critical - 1e-6)["duration_s"]
    assert solve(0.1, scale=4)["duration_s"] == pytest.approx(2*solve(0.1)["duration_s"])


def test_follower_rotational_wrap_free_flight_recapture_and_guide_resistance():
    beta = math.pi/2
    phase = np.array([0, beta/2, beta, beta + 0.75*math.pi, math.tau])
    for shift in (0, -math.tau, 4*math.tau):
        assert cycloidal(phase+shift, 0.070, beta) == pytest.approx([0, 0.035, 0.070, 0.035, 0])
    # 0.4 m/s between the first samples. Centered differences integrate
    # constant acceleration exactly until a rising cam recaptures the mass.
    t = np.arange(10)*0.01
    expected = 0.1 + 0.45*t - 5*t*t
    surface = [0.1, 0.104] + [0.]*8 + [0.13, 0.17]
    y = follower_travel(surface, 0.01, 1, gravity_m_s2=10)
    assert y[:10] == pytest.approx(expected, abs=1e-14)
    assert y[10:] == pytest.approx([0.13, 0.17])
    # The guide exactly balances weight at the static threshold. At
    # -0.5 m/s, 2 N dry and 16 N s/m viscous drag balance 10 N weight.
    assert follower_travel([1, 1, 0, 0], 0.01, 1, friction_n=10, gravity_m_s2=10) == pytest.approx([1]*4)
    steady = follower_travel([1, 0.995]+[0]*98, 0.01, 1, friction_n=2, damping_ns_m=16, gravity_m_s2=10)
    assert steady == pytest.approx(1 - 0.005*np.arange(100), abs=1e-13)


def test_continuous_follower_leaves_and_recaptures_between_knots():
    # Subtract a cubic from a ballistic path. Its curvature first requires
    # tension at 13 ms. The gap closes when t-.013 = 2*(t-.05), at 87 ms.
    samples = np.linspace(0, 0.1, 1001)
    for intervals in (2, 10, 100):
        t = np.linspace(0, 0.1, intervals + 1)
        z, w = t - .013, np.maximum(t - .05, 0)
        cam = .08 + .5*z - 5*z*z - 20*z**3 + 160*w**3
        velocity = .5 - 10*z - 60*z*z + 480*w*w
        result = contact_travel(t, cam, velocity, 1, gravity_m_s2=10, sample_s=samples)
        assert result.release_s == pytest.approx((.013,), abs=1e-12)
        assert result.capture_s == pytest.approx((.087,), abs=1e-12)
        z = samples - .013
        ballistic = .08 + .5*z - 5*z*z
        gap = 20*z**3 - 160*np.maximum(samples - .05, 0)**3
        assert result.travel_m == pytest.approx(ballistic - np.minimum(gap, 0), abs=1e-13)


def test_follower_detects_hidden_collision_and_immediate_relaunch():
    # Without the impact, the gap from the ballistic trajectory is
    # 6t² - 50t³, then .01 - .3u + 2u² where u=t-.1. Both endpoints
    # are clear. At .15 s the cam catches up with .1 m/s excess speed
    # but accelerates down faster than gravity, so support cannot last.
    t = np.array([0., .1, .3])
    cam = 1 - 5*t*t - [0, .01, .03]
    velocity = -10*t - [0, -.3, .5]
    result = contact_travel(t, cam, velocity, 1., gravity_m_s2=10)
    assert result.release_s == pytest.approx((0., .15), abs=1e-13)
    assert result.capture_s == pytest.approx((.15,), abs=1e-13)
    assert result.travel_m == pytest.approx([1., .95, .55 + .1*.15], abs=1e-13)


def test_follower_guide_reverses_at_apex_or_sticks_under_static_friction():
    # Upward flight starts at 1 m/s. Force balance gives v=2*exp(-12t)-1
    # until rest. On descent the terminal speed is -2/3 m/s.
    apex = math.log(2)/12
    top = 1 + 1/12 - apex
    result = contact_travel([0, .2], [1, .2], [1, -9], 1, gravity_m_s2=10,
                            friction_n=2, damping_ns_m=12, sample_s=[apex, apex*2])
    assert result.travel_m == pytest.approx([top, top - (2/3)*(apex - 1/24)], abs=1e-13)
    # A falling follower with stronger friction stops after 0.1 s, having
    # lost 50 mm. Dry friction cannot accelerate it back up the guide.
    held = contact_travel([0, .2], [1, 0], [-1, -9], 1, gravity_m_s2=10,
                          friction_n=20, sample_s=[.05, .1, .15, .2])
    assert held.travel_m == pytest.approx([.9625, .95, .95, .95], abs=1e-13)
    # Zero normal at terminal speed is neutral contact, even when forming
    # a cubic from rounded samples perturbs the second derivative.
    t = np.linspace(0., .1, 11)
    neutral = contact_travel(t, .1 - .5*t, np.full_like(t, -.5), 1,
                             gravity_m_s2=10, friction_n=2, damping_ns_m=16)
    assert neutral.release_s == neutral.capture_s == ()
