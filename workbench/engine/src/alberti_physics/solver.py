"""Compile a scalar pendulum into numeric coefficients and parallel time columns."""

import math
from time import perf_counter_ns

from . import Simulation


def integrate(sim: Simulation) -> dict:
    started = perf_counter_ns()
    n = sim.duration_s * sim.hz
    dt = 1 / sim.hz
    k = sim.gravity_m_s2 / sim.length_m
    inertia = sim.mass_kg * sim.length_m**2
    linear, quadratic = sim.damping.coefficients()
    theta, omega = sim.initial.angle_rad, sim.initial.velocity_rad_s
    angles, speeds = [theta], [omega]
    if sim.integrator == "rk4":
        half = dt / 2
        for _ in range(n):
            a = -k * theta - (linear + quadratic * abs(omega)) * omega
            v = omega + half * a
            b = -k * (theta + half * omega) - (linear + quadratic * abs(v)) * v
            w = omega + half * b
            c = -k * (theta + half * v) - (linear + quadratic * abs(w)) * w
            z = omega + dt * c
            d = -k * (theta + dt * w) - (linear + quadratic * abs(z)) * z
            theta += dt * (omega + 2 * (v + w) + z) / 6
            omega += dt * (a + 2 * (b + c) + d) / 6
            angles.append(theta)
            speeds.append(omega)
    else:
        # Strang splitting. Exact half drag, exact harmonic motion, exact half drag.
        frequency = math.sqrt(k)
        cosine, sine = math.cos(frequency * dt), math.sin(frequency * dt)
        decay, drag = math.exp(-linear * dt / 2), quadratic * dt / 2
        for _ in range(n):
            omega *= decay / (1 + drag * abs(omega))
            theta, omega = (cosine * theta + sine * omega / frequency,
                            cosine * omega - frequency * sine * theta)
            omega *= decay / (1 + drag * abs(omega))
            angles.append(theta)
            speeds.append(omega)
    trajectory = {
        "time_s": [i / sim.hz for i in range(n + 1)],
        "angle_rad": angles,
        "velocity_rad_s": speeds,
        "energy_j": [0.5 * inertia * (v*v + k*x*x) for x, v in zip(angles, speeds, strict=True)],
    }
    return {
        "model": sim.damping.model, "configuration": sim.model_dump(),
        "trajectory": trajectory, "integration_ns": perf_counter_ns() - started,
    }
