"""Forward step of a constant-radius lifting drum under linear drive v1."""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class LiftStep:
    payout_m: np.ndarray
    height_m: np.ndarray
    speed_m_s: np.ndarray
    takeup_m: float
    pickup_loss_j: float


def _response(t, initial, terminal, tau):
    """Integrate a first-order speed response, preserving small displacement near rest."""
    if tau == 0:
        return terminal * t, np.full_like(t, terminal)
    x = t / tau
    rise = -np.expm1(-x)
    ramp = x - rise
    small = x < 1e-4
    u = x[small]
    ramp[small] = u**2 * (0.5 - u / 6 + u**2 / 24)
    return tau * (initial * rise + terminal * ramp), initial + (terminal - initial) * rise


def lift_step(times_s, *, stall_n: float, free_m_s: float, radius_m: float,
              payload_kg: float, inertia_kg_m2: float, pickup_s: float = 0.0,
              gravity_m_s2: float = 9.81) -> LiftStep:
    """Start from rest. Before pickup the payload rests on a support.

    Inertia is referred to the drum. Pickup time is a prescribed change of
    load, equivalent to a particular free cable length for this step only.
    After pickup a taut cable enforces equal drum surface and payload speeds.
    """
    t = np.asarray(times_s, dtype=float)
    if t.ndim != 1 or not t.size or not np.all(np.isfinite(t)) or np.any(t < 0):
        raise ValueError("Expected finite, nonnegative sample times")
    if (not all(math.isfinite(x) and x > 0 for x in (stall_n, free_m_s, radius_m, payload_kg, gravity_m_s2))
            or not all(math.isfinite(x) and x >= 0 for x in (inertia_kg_m2, pickup_s))):
        raise ValueError("Invalid pulley step parameters")
    if pickup_s and not inertia_kg_m2:
        raise ValueError("Free motion before pickup needs positive drum inertia")
    mass = inertia_kg_m2 / radius_m / radius_m
    drag = stall_n / free_m_s
    weight = payload_kg * gravity_m_s2
    if weight == 0:
        raise ValueError("Unresolvable payload weight")
    if weight > stall_n:
        raise ValueError("Overhauling loads require a backdrive or brake model")
    tau = (mass + payload_kg) / drag if drag else math.inf
    if not math.isfinite(tau) or tau <= 0 or (inertia_kg_m2 and mass / drag == 0):
        raise ValueError("Unresolvable lift time constant")
    # F = stall - drag*v. Only the payload contributes gravitational force.
    with np.errstate(over="raise", invalid="raise", divide="raise"):
        before, rate = _response(np.append(np.minimum(t, pickup_s), pickup_s), 0, free_m_s, mass / drag)
        gap, incoming = float(before[-1]), float(rate[-1])
        # An inelastic pickup shares the shaft momentum with the stationary mass.
        outgoing = incoming * (mass / (mass + payload_kg))
        loss = 0.5 * payload_kg * incoming * outgoing if pickup_s else 0.0
        if not math.isfinite(loss):
            raise ValueError("Unresolvable pickup energy")
        travel, loaded = _response(np.maximum(0, t - pickup_s), outgoing, (stall_n - weight) / drag, tau)
        speed = np.where(t < pickup_s, rate[:-1], loaded)
        return LiftStep(before[:-1] + travel, travel, speed, gap, loss)
