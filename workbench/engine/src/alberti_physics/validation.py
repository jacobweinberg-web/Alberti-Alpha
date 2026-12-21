"""Fixed numerical references. Neither observations nor design verification."""

import math

from . import Simulation

ANGLE_TOLERANCE_RAD = 1e-5
SPEED_TOLERANCE_RAD_S = 1e-4


def _reference_substeps(sim: Simulation) -> int:
    if sim.damping.model == "linear" or sim.damping.coefficient == 0:
        return 0
    # Kutta 3 loses roughly (frequency * h)^4 / 24 of harmonic amplitude per step.
    # A phase step <= 1/256 keeps that loss below 7e-7 over 30 s even at sqrt(80) rad/s.
    frequency = math.sqrt(sim.gravity_m_s2 / sim.length_m)
    return max(16, math.ceil(256 * frequency / sim.hz))


def _reference(sim: Simulation):
    x, v = sim.initial.angle_rad, sim.initial.velocity_rad_s
    k, c = sim.gravity_m_s2 / sim.length_m, sim.damping.coefficient
    substeps = _reference_substeps(sim)
    yield x, v
    if not substeps:
        # Exact underdamped solution and its critical limit at k = (c/2)^2.
        decay = c / 2
        freq = math.sqrt(k - decay**2)
        for index in range(1, sim.hz * sim.duration_s + 1):
            t = index / sim.hz
            attenuation = math.exp(-decay * t)
            a = attenuation * math.cos(freq * t)
            b = attenuation * (math.sin(freq * t) / freq if freq else t)
            yield a*x + b*(v + decay*x), a*v - b*(k*x + decay*v)
    else:
        h = 1 / (substeps * sim.hz)
        for _ in range(sim.hz * sim.duration_s):
            for _ in range(substeps):
                a = -k*x - c*v*abs(v)
                mid = v + h*a/2
                b = -k*(x + h*v/2) - c*mid*abs(mid)
                end = v + h*(2*b - a)
                d = -k*(x + h*(2*mid - v)) - c*end*abs(end)
                x += h*(v + 4*mid + end)/6
                v += h*(a + 4*b + d)/6
            yield x, v


def validate(sim: Simulation, trajectory: dict) -> dict:
    angles, speeds = trajectory["angle_rad"], trajectory["velocity_rad_s"]
    energies = trajectory["energy_j"]
    substeps = _reference_substeps(sim)
    reference = f"kutta3_{substeps}x" if substeps else "closed_form"
    angle_error = speed_error = growth = energy_error = 0.0
    previous = energies[0]
    for i, (t, angle, speed, energy, (x, v)) in enumerate(zip(
        trajectory["time_s"], angles, speeds, energies, _reference(sim), strict=True
    )):
        if t != i / sim.hz or not all(map(math.isfinite, (angle, speed, energy))) or energy < 0:
            raise ValueError("invalid trajectory or sampling grid")
        angle_error = max(angle_error, abs(angle - x))
        speed_error = max(speed_error, abs(speed - v))
        kinetic = sim.mass_kg * (sim.length_m * speed)**2 / 2
        potential = sim.mass_kg * sim.gravity_m_s2 * sim.length_m * angle**2 / 2
        energy_error = max(energy_error, abs(energy - (kinetic + potential)))
        growth = max(growth, energy - previous)
        previous = energy
    drift = max(abs(e - energies[0]) for e in energies)
    conservative = sim.damping.coefficient == 0
    energy_limit = max(1e-14, 1e-6 * energies[0])
    return {
        "reference": reference,
        "max_angle_error_rad": angle_error, "angle_limit_rad": ANGLE_TOLERANCE_RAD,
        "max_velocity_error_rad_s": speed_error, "velocity_limit_rad_s": SPEED_TOLERANCE_RAD_S,
        "energy_check": "conservation" if conservative else "dissipation",
        "max_energy_error_j": drift if conservative else growth, "energy_limit_j": energy_limit,
        "max_energy_identity_error_j": energy_error,
        "within_tolerance": angle_error <= ANGLE_TOLERANCE_RAD and speed_error <= SPEED_TOLERANCE_RAD_S
                            and max(energy_error, drift if conservative else growth) <= energy_limit,
    }
