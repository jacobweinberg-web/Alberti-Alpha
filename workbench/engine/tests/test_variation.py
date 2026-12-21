import math

import pytest
from scipy.integrate import quad

from alberti_physics.support import Support
from alberti_physics.variation import analyze


def test_negative_release_encloses_interior_peak_and_time_from_potential_energy():
    body = Support(1, -0.028, 0.022, 0.2, 0.01)
    trial = analyze(body, math.radians(-3), com_y_mm=(-1, 2), positive_setback_mm=(0, 0.4),
                    negative_setback_mm=(0, 0.2), height_mm=(-1, 1),
                    gyration_mm=(-1, 1), angle_deg=(-0.2, 0.1))
    assert trial["classification"] == "complete"
    assert not trial["engineering_verification"]
    ranges = trial["ranges"]
    # The +Y pivot carries the release. A +Y mass shift shortens this arm.
    assert ranges["first_barrier_deg"] == pytest.approx(
        [-math.degrees(math.atan(23/199)), -math.degrees(math.atan(19.6/201))])
    assert ranges["opposite_barrier_deg"] == pytest.approx(
        [math.degrees(math.atan(26.8/201)), math.degrees(math.atan(30/199))])
    assert ranges["amplitude_change_deg"][1] < 0
    assert (trial["contributors"]["com_y_mm"]["spans"]["peak_deg"]
            > trial["contributors"]["gyration_mm"]["spans"]["peak_deg"])

    # Interior offsets in mm, +1.5 COM, 0.3 / 0.1 inward, +0.5 height, -0.5 gyration.
    a, b, h, radius = 0.0202, 0.0294, 0.2005, 0.0995
    q = math.radians(3.1)
    alpha, beta = math.atan(a/h), math.atan(b/h)
    k = h*h + radius**2
    retained = math.cos(math.atan(a/math.sqrt(k)) + math.atan(b/math.sqrt(k)))**2
    target = retained * (math.hypot(a, h) * math.cos(alpha - q) - h)
    peak = beta - math.acos((target + h) / math.hypot(b, h))

    def flight(arm, tilt):
        def inverse_speed(x):
            drop = arm * (math.sin(tilt) - math.sin(x)) + h * (math.cos(tilt) - math.cos(x))
            return math.sqrt((k + arm**2) / (2 * 9.81 * drop))
        return quad(inverse_speed, 0, tilt)[0]

    for name, actual in [("retained_energy_fraction", retained), ("peak_deg", math.degrees(peak)),
                         ("duration_s", flight(a, q) + flight(b, peak))]:
        low, high = ranges[name]
        assert low < actual < high


def test_transfer_can_fail_inside_the_range_even_when_every_sample_returns():
    # k is 620 mm². The arm product is at most 616 mm² at the nominal
    # and endpoints, but 625 mm² for the interior +3 mm COM shift.
    body = Support(1, -0.022, 0.028, 0.02, 0.00022)
    report = analyze(body, 0.05, com_y_mm=(-1, 7))
    assert report["outcomes"] == {"complete": 3}
    assert report["classification"] == "unresolved"
    assert "peak_deg" not in report["ranges"]
    middle = Support(1, -0.025, 0.025, 0.02, 0.00022)
    assert analyze(middle, 0.05, angle_deg=(-1, 1))["classification"] == "no_transfer"


def test_sticking_pivot_cannot_pull_a_weighted_arm_down():
    # At upright, angular acceleration and centripetal acceleration together
    # would pull the COM down faster than gravity. A free edge must detach.
    a, h, central = .3, .1, .001
    body = Support(1., -a, .025, h, central)
    inertia = central + a*a + h*h
    drop = math.hypot(a, h)*math.cos(math.atan2(a, h) - .5) - h
    omega_sq = 2*9.81*drop/inertia
    alpha = 9.81*a/inertia
    assert a*alpha + h*omega_sq > 9.81
    assert body.swing(.5)["status"] == "loss_of_support"
    trial = analyze(body, .5, angle_deg=(-.1, .1))
    assert trial["classification"] == "unresolved"
    assert "peak_deg" not in trial["ranges"]

    # A higher release can lose support above upright even though both
    # endpoint reactions are positive. Sample the vertical acceleration.
    h, central = .05, .0185
    body = Support(1., -a, .02, h, central)
    z0 = .25
    radius = math.hypot(a, h)
    angle = math.asin(z0/radius) - math.atan2(h, a)

    def down_g(z):
        return (radius**2 - z*z + 2*z*(z0 - z)) / (central + radius**2)

    assert max(down_g(z0), down_g(h)) < 1 < down_g(.08)
    assert body.swing(angle)["status"] == "loss_of_support"


def test_mixed_results_keep_both_barriers_and_invalid_supports_visible():
    body = Support(1, -0.028, 0.022, 0.2, 0.013)
    mixed = analyze(body, 0.05, angle_deg=(-1, 1), negative_setback_mm=(0, 24))
    assert mixed["classification"] == "unresolved"
    assert set(mixed["outcomes"]) == {"complete", "at_or_above_first_barrier",
                                      "at_or_above_opposite_barrier"}
    assert "duration_s" in mixed["sampled_ranges"] and "duration_s" not in mixed["ranges"]
    invalid = analyze(body, 0.05, gyration_mm=(-120, 0))
    assert invalid["classification"] == "unresolved"
    assert invalid["examples"]["invalid"]["offsets"]["gyration_mm"] == -120
    assert analyze(body, 0.05, angle_deg=(-4, 0))["classification"] == "unresolved"
    assert analyze(body, 0.05)["classification"] == "nominal_only"


@pytest.mark.parametrize("bounds", [(False, True), [-1, math.inf], (1, 2), (-1,), "01"])
def test_invalid_limits_cannot_be_interpreted_as_manufacturing_data(bounds):
    with pytest.raises(ValueError, match="com_y_mm"):
        analyze(Support(1, -0.025, 0.025, 0.2, 0.01), 0.05, com_y_mm=bounds)
