import math

import pytest
from scipy.integrate import quad

from alberti_physics.compliance import Interface, swing


def test_unilateral_strip_matches_local_traction_and_work_even_when_only_part_closes():
    bed = Interface(0.05, 0.15, 15e9, 1e5)

    def local(y):
        depth, closing = -1e-4 - 0.01*y, 0.02 + y
        if depth <= 0:
            return 0., 0., 0., 0.
        pressure = 15e9 * depth + 1e5 * max(0., closing)
        heat = (pressure - 15e9 * depth) * closing
        return pressure, y * pressure, 0.5 * 15e9 * depth**2, heat

    # Compression ends at -10 mm. The opposite part of the strip is
    # unloading at y < -20 mm, where a two-way dashpot would pull.
    expected = [0.15 * quad(lambda y: local(y)[i], -0.025, 0.025, points=[-0.02, -0.01])[0]
                for i in range(4)]
    assert bed.reaction(-1e-4, 0.01, 0.02, -1) == pytest.approx(expected, rel=1e-11)
    reflected = [expected[0], -expected[1], *expected[2:]]
    assert bed.reaction(-1e-4, -0.01, 0.02, 1) == pytest.approx(reflected, rel=1e-11)
    assert bed.reaction(0, 0, 1, 0) == (0, 0, 0, 0)
    assert bed.reaction(1e-6, 0, -1, 0) == pytest.approx((112.5, 0, 56.25e-6, 0))


def test_gravity_scaling_and_energy_through_support_transfer():
    def solve(scale, **kwargs):
        return swing(6.714 * scale**3, 0.05 * scale, 0.15 * scale, 0.4 * scale, 0.05,
                     stiffness_n_m3=15e9, slip_scale_m_s=1e-4 * math.sqrt(scale),
                     tolerance=1e-8, **kwargs)

    # At fixed density and foundation stiffness per area, doubling every
    # length doubles pressure and quadruples the area. Acceleration is unchanged.
    base, large = (solve(s, damping_ratio=0.01) for s in (1, 2))
    assert base["status"] == large["status"] == "complete"
    assert 0 < base["new_edge_contact_s"] < base["old_edge_release_s"] < base["duration_s"]
    assert 0 < base["peak_deg"] < math.degrees(0.05)
    assert base["normal_loss_j"] > 0 and base["slip_loss_j"] > 0
    assert abs(base["energy_residual_fraction"]) < 1e-6
    assert large["duration_s"] == pytest.approx(base["duration_s"] * math.sqrt(2), rel=1e-5)
    assert large["peak_deg"] == pytest.approx(base["peak_deg"], rel=1e-5)
    assert large["initial_energy_j"] == pytest.approx(16 * base["initial_energy_j"], rel=1e-12)

    conservative = solve(1, damping_ratio=0, friction=0)
    assert conservative["normal_loss_j"] == conservative["slip_loss_j"] == 0
    assert conservative["initial_energy_j"] == pytest.approx(conservative["final_energy_j"], rel=1e-6)


def test_asymmetric_tilt_can_clear_the_point_barrier_but_lose_restoring_torque():
    # At release the weight compresses a triangular strip of width L.
    # Its centroid lies L/3 inside the starting support, changing the barrier.
    first, opposite, height = 0.022, 0.028, 0.4
    angle = math.atan((first - 0.0001) / (height / 2))
    strip = math.sqrt(2 * 6.714 * 9.81 / (0.15 * 15e9 * math.sin(angle)))
    projected = height / 2 * math.tan(angle)
    assert first - strip / 3 < projected < first
    settings = dict(stiffness_n_m3=15e9, damping_ratio=0.01)
    state = swing(6.714, 0.05, 0.15, height, angle, arms_m=(first, opposite), **settings)
    assert state["status"] == "non_restoring_initial_contact"
    # Interchanging supports places the same tilt on the stable side.
    state = swing(6.714, 0.05, 0.15, height, angle, arms_m=(opposite, first), **settings)
    assert state["status"] == "overturned"


def test_camera_clock_continues_through_two_transfers_without_resetting_the_state():
    block = (6.714, .05, .15, .4)
    settings = dict(stiffness_n_m3=15e9, damping_ratio=.1, tolerance=1e-8)
    peak = swing(*block, .05, **settings)
    t = peak["duration_s"]
    clock = [0., .032, .14, t, 1.25*t, 2*t]
    left, right = [swing(*block, angle, sample_times_s=clock, **settings) for angle in (.05, -.05)]
    assert left["status"] == right["status"] == "complete"
    assert left["angle_rad"][3] == pytest.approx(-math.radians(peak["peak_deg"]), abs=1e-7)
    assert 0 < left["angle_rad"][-1] < -left["angle_rad"][3]
    assert left["displacement_y_m"][3] > 0
    assert left["displacement_z_m"][2] < 0
    for name in ("displacement_y_m", "angle_rad"):
        assert left[name] == pytest.approx(-right[name])
    for name in ("displacement_z_m", "loss_j"):
        assert left[name] == pytest.approx(right[name])
        assert left[name][0] == 0
    assert left["loss_j"][-1] > left["loss_j"][3] > 0
    assert left["max_relative_energy_residual"] < 1e-6
    with pytest.raises(ValueError, match="increasing"):
        swing(*block, .05, sample_times_s=[0., .01, .01], **settings)
