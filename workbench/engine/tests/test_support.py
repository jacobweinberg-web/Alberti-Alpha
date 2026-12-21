import math
from pathlib import Path

import pytest
from build123d import Box, Cylinder, Pos
from scipy.integrate import solve_ivp

from alberti_physics.rocking import _pivot_swing
from alberti_physics.support import from_design, from_solids

EXAMPLES = Path(__file__).parents[2] / "examples"


def _integrate(y, h, central, initial, stop_index):
    # Integrate the signed gravitational torque about one fixed X edge.
    def rhs(_, state):
        theta, omega = state
        lever = y*math.cos(theta) - h*math.sin(theta)
        return omega, -9.81*lever/(central + y*y + h*h)

    def stop(_, state):
        return state[stop_index]

    stop.terminal = True
    solution = solve_ivp(rhs, (0, 1), initial, events=stop, rtol=1e-11, atol=1e-13)
    assert solution.status == 1
    return solution.t[-1], solution.y[:, -1]


def test_bonded_cad_prediction_matches_independent_signed_dynamics():
    body, _ = from_design(EXAMPLES / "tipping" / "weighted_block")
    # Both halves have the same raw second moment about the geometric centre.
    offset = 0.0125 * (7.85 - 1.24) / (7.85 + 1.24)
    central = (0.250**2 + 0.050**2)/12 - offset**2
    a, b, h = 0.025 + offset, 0.025 - offset, 0.125
    assert body.mass_kg == pytest.approx(4.545)
    assert (body.negative_arm_m, body.positive_arm_m, body.height_m) == pytest.approx((-a, b, h))
    assert body.inertia_per_kg_m2 == pytest.approx(central)

    for angle, first, other in [(math.radians(2), a, -b), (math.radians(-2), -b, a)]:
        t1, (_, incoming) = _integrate(first, h, central, (angle, 0.), 0)
        vy, vz = -h * incoming, first * incoming
        momentum = central * incoming + other * vz - h * vy
        outgoing = momentum / (central + other**2 + h**2)
        t2, (peak, _) = _integrate(other, h, central, (0., outgoing), 1)
        result = body.swing(angle)
        assert result["first_barrier_rad"] == pytest.approx(math.atan(first/h))
        assert result["opposite_barrier_rad"] == pytest.approx(math.atan(other/h))
        assert result["peak_deg"] == pytest.approx(math.degrees(peak), abs=1e-8)
        assert result["duration_s"] == pytest.approx(t1 + t2, abs=1e-8)
        assert 0 < result["retained_energy_fraction"] < 1
    assert body.swing(math.radians(2))["peak_deg"] < -2
    assert body.swing(math.radians(5))["status"] == "at_or_above_opposite_barrier"
    assert body.swing(math.radians(-8))["status"] == "at_or_above_first_barrier"


def test_floor_contacts_exclude_overhangs_and_check_clearance_through_each_barrier():
    def assembly(gap):
        return from_solids([(Box(40, 24, gap), 1.),
                            (Pos(0, 0, gap/2 + 60)*Box(40, 60, 120), 1.)])

    block = assembly(10)
    assert (block.negative_arm_m, block.positive_arm_m) == pytest.approx((-0.012, 0.012))
    with pytest.raises(ValueError, match="touch the floor"):
        assembly(1)
    with pytest.raises(ValueError, match="straight X edges"):
        from_solids([(Cylinder(20, 200), 1.)])


def test_unsupported_impact_and_movable_design_cannot_produce_a_return():
    block = from_solids([(Box(60, 100, 20), 1.)])
    result = block.swing(-0.01)
    assert result["status"] == "no_transfer" and "peak_deg" not in result
    with pytest.raises(ValueError, match="joints"):
        from_design(EXAMPLES / "hinged_box")


def test_rocking_friction_catches_mid_arc_and_impact_slip():
    a, b, h, k, q = .010, .025, .100, .012, .05
    result = _pivot_swing(a, b, h, k, q, 9.81, static_friction=.08)
    assert result["status"] == "slip_required"
    assert result["slip_phase"] == "initial_arc"
    tilt = result["slip_angle_rad"]
    assert 0 < tilt < q
    horizontal = a*math.cos(tilt) - h*math.sin(tilt)
    vertical = a*math.sin(tilt) + h*math.cos(tilt)
    start_height = a*math.sin(q) + h*math.cos(q)
    speed_squared = 2*9.81*(start_height - vertical)/(k+a*a)
    alpha = -9.81*horizontal/(k+a*a)
    fx = -vertical*alpha - horizontal*speed_squared
    fz = 9.81 + horizontal*alpha - vertical*speed_squared
    assert fx/fz == pytest.approx(.08, abs=1e-10)
    assert "peak_deg" not in result

    result = _pivot_swing(a, b, h, k, q, 9.81, static_friction=.1)
    assert result["slip_phase"] == "impact"
    rho = (k - a*b)/(k + b*b)
    assert result["impact_friction_required"] == pytest.approx(h*(1-rho)/(a+b*rho))
    assert _pivot_swing(a, b, h, k, q, 9.81, static_friction=.3)["status"] == "complete"
