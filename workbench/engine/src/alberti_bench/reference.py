"""Bench's own reference answers. Imports nothing from a candidate or from alberti_physics."""

import math

# Dormand-Prince 5(4), fifth-order weights, used at a fixed step. The pendulum is autonomous,
# so the stage times are not needed.
_A = ((), (1/5,), (3/40, 9/40), (44/45, -56/15, 32/9),
      (19372/6561, -25360/2187, 64448/6561, -212/729),
      (9017/3168, -355/33, 46732/5247, 49/176, -5103/18656))
_B = (35/384, 0, 500/1113, 125/192, -2187/6784, 11/84)


def closed_form(case: dict, hz: int, duration_s: int) -> list[tuple[float, float]]:
    """Linear drag at or below the critical limit: x'' = -k x - c x', k = g/L."""
    k, c = case["gravity_m_s2"] / case["length_m"], case["damping"]["coefficient"]
    x, v = case["angle_rad"], case["velocity_rad_s"]
    decay = c / 2
    if k < decay**2:
        raise ValueError("overdamped linear drag has no closed form in this version")
    freq = math.sqrt(k - decay**2)
    samples = []
    for index in range(hz * duration_s + 1):
        t = index / hz
        attenuation = math.exp(-decay * t)
        a = attenuation * math.cos(freq * t)
        b = attenuation * (math.sin(freq * t) / freq if freq else t)
        samples.append((a*x + b*(v + decay*x), a*v - b*(k*x + decay*v)))
    return samples


def dormand_prince(case: dict, hz: int, duration_s: int, substeps: int) -> list[tuple[float, float]]:
    """Fixed-step fifth-order Runge-Kutta with `substeps` steps per sample, either damping law."""
    k, c = case["gravity_m_s2"] / case["length_m"], case["damping"]["coefficient"]
    quadratic = case["damping"]["model"] == "quadratic"

    def rate(x, v):
        return v, -k*x - c * (abs(v) if quadratic else 1) * v

    x, v = case["angle_rad"], case["velocity_rad_s"]
    h = 1 / (hz * substeps)
    samples = [(x, v)]
    for _ in range(hz * duration_s):
        for _ in range(substeps):
            stages = []
            for row in _A:
                stages.append(rate(x + h * sum(a * s[0] for a, s in zip(row, stages)),
                                   v + h * sum(a * s[1] for a, s in zip(row, stages))))
            x += h * sum(b * s[0] for b, s in zip(_B, stages))
            v += h * sum(b * s[1] for b, s in zip(_B, stages))
        samples.append((x, v))
    return samples


def energy(case: dict, x: float, v: float) -> float:
    """The contract's linearized energy in joules: m L^2 (v^2 + (g/L) x^2) / 2."""
    length = case["length_m"]
    return case["mass_kg"] * length**2 * (v*v + case["gravity_m_s2"] / length * x*x) / 2


def trajectory(case: dict, reference: dict, hz: int, duration_s: int) -> list[tuple[float, float]]:
    if reference["kind"] == "closed_form":
        return closed_form(case, hz, duration_s)
    return dormand_prince(case, hz, duration_s, reference["substeps"])
