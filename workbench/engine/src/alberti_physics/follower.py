"""Vertical follower on a prescribed cam. Experimental SI reference models."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.interpolate import CubicHermiteSpline
from scipy.optimize import brentq


def cycloidal(theta_rad, lift_m, rise_rad):
    """One full rise followed by a full return, with no dwell."""
    if (not 0 < rise_rad < math.tau or not math.isfinite(lift_m) or lift_m <= 0
            or not np.isfinite(theta_rad).all()):
        raise ValueError("Invalid cam dimensions")
    phase = np.remainder(theta_rad, math.tau)
    u = np.where(phase < rise_rad, phase/rise_rad, (math.tau - phase)/(math.tau - rise_rad))
    return lift_m * (u - np.sin(math.tau*u)/math.tau)


def follower_travel(surface_m, step_s, mass_kg, *, friction_n=0., damping_ns_m=0., gravity_m_s2=9.81):
    """Unilateral support on a uniform time grid. Assume initial contact for two samples."""
    floor = np.asarray(surface_m, dtype=float)
    if (floor.ndim != 1 or len(floor) < 3 or not np.isfinite(floor).all()
            or not all(math.isfinite(x) and x > 0 for x in (step_s, gravity_m_s2, mass_kg))
            or not all(math.isfinite(x) and x >= 0 for x in (friction_n, damping_ns_m))):
        raise ValueError("Invalid cam trajectory")
    drop = gravity_m_s2 * step_s * step_s
    brake = friction_n / mass_kg * step_s**2
    drag = 1 + damping_ns_m * step_s / mass_kg
    if not 0 < drop < math.inf or not math.isfinite(brake + drag):
        raise ValueError("Unresolvable follower step")
    # A positive normal impulse may prevent penetration. A retreating
    # surface cannot pull the mass down. Solve Coulomb and viscous resistance
    # implicitly on the displacement, then apply the moving lower bound.
    y = floor.tolist()
    for i in range(2, len(y)):
        free = y[i-1] - y[i-2] - drop
        delta = math.copysign(max(0., abs(free) - brake) / drag, free)
        y[i] = max(y[i], y[i-1] + delta)
    if not np.isfinite(y).all():
        raise ValueError("Nonfinite follower response")
    return np.asarray(y)


@dataclass(frozen=True)
class ContactTrace:
    travel_m: np.ndarray
    release_s: tuple[float, ...]
    capture_s: tuple[float, ...]


def _roots(f, cuts):
    """Interior zeros on intervals partitioned at extrema."""
    roots = []
    left = cuts[0]
    a = f(left)
    for right in cuts[1:]:
        b = f(right)
        if a == 0 and left > 0:
            roots.append(left)
        elif a < 0 < b or b < 0 < a:
            roots.append(brentq(f, left, right, xtol=1e-15))
        left, a = right, b
    return roots


def _release(v, a, jerk, end, g, dry, drag, tolerance):
    """First time tracking the cubic would require a tensile normal force."""
    def speed(t):
        return v + t*(a + jerk*t/2)

    def normal(t):
        return a + jerk*t + g + drag*speed(t)

    turning = -a/jerk if jerk else 0.
    cuts = [0., turning, end] if 0 < turning < end else [0., end]
    # Split both at friction reversals and at extrema of the required force.
    points = _roots(speed, cuts) if dry else []
    vertex = turning - 1/drag if jerk and drag else 0.
    if 0 < vertex < end:
        points.append(vertex)
    left = 0.
    for right in sorted(points) + [end]:
        if left == right:
            continue
        friction = -dry if speed((left + right)/2) < 0 else dry
        lo, hi = normal(left) + friction, normal(right) + friction
        if min(lo, hi) < -tolerance:
            if lo <= 0:
                return left
            return brentq(lambda t: normal(t) + friction, left, right, xtol=1e-15)
        left = right
    return None


def _integrals(t, drag):
    """First and second integrals of exp(-drag*t), including the ballistic limit."""
    x = drag*t
    if x < 1e-4:
        second = t*t*(0.5 - x*(1/6 - x*(1/24 - x/120)))
        return t - drag*second, second
    first = -math.expm1(-x)/drag
    return first, (t - first)/drag


def _intercept(gap, relative_speed, cam_a, jerk, free_a, drag, end, roundoff):
    """First closing root. A cam can overtake and retreat inside one interval."""
    def distance(t):
        _, second = _integrals(t, drag)
        return gap + relative_speed*t + free_a*second - t*t*(cam_a/2 + jerk*t/6)

    def speed(t):
        first, _ = _integrals(t, drag)
        return relative_speed + free_a*first - t*(cam_a + jerk*t/2)

    def acceleration(t):
        return free_a*math.exp(-drag*t) - cam_a - jerk*t

    # Between guide reversals the third derivative is a monotone exponential
    # minus a constant. Its zeros partition the derivative one order down.
    cuts = [0., end]
    if drag and free_a:
        cuts[1:1] = _roots(lambda t: -drag*free_a*math.exp(-drag*t) - jerk, cuts)
    extrema = _roots(acceleration, cuts)
    left = 0.
    for right in _roots(speed, [0., *extrema, end]) + [end]:
        gap_end = distance(right)
        if gap_end < -roundoff:
            if distance(left) <= 0:
                return left
            return brentq(distance, left, right, xtol=1e-15)
        if right == end and gap_end <= roundoff and speed(right) < 0 and distance(left) > roundoff:
            return right
        left = right
    return None


def contact_travel(time_s, surface_m, velocity_m_s, mass_kg, *, sample_s=None,
                   friction_n=0., damping_ns_m=0., gravity_m_s2=9.81):
    """Continuous unilateral contact with a prescribed C1 cubic Hermite path.

    Start in contact at the given surface speed. Positive is up. Impacts
    remove relative speed without rebound. Output times do not drive stepping.
    """
    times, floor, speeds = (np.asarray(x, dtype=float) for x in (time_s, surface_m, velocity_m_s))
    samples = times if sample_s is None else np.asarray(sample_s, dtype=float)
    if (times.ndim != 1 or len(times) < 2 or times[0] != 0
            or floor.shape != times.shape or speeds.shape != times.shape
            or samples.ndim != 1 or not len(samples) or not np.isfinite(samples).all()
            or samples[0] < 0 or samples[-1] > times[-1] or np.any(np.diff(samples) < 0)
            or not all(math.isfinite(x) and x > 0 for x in (mass_kg, gravity_m_s2))
            or not all(math.isfinite(x) and x >= 0 for x in (friction_n, damping_ns_m))):
        raise ValueError("Invalid follower inputs")
    g, dry, drag = gravity_m_s2, friction_n/mass_kg, damping_ns_m/mass_kg
    cam = CubicHermiteSpline(times, floor, speeds)
    travel = cam(samples)
    dt = np.diff(times)
    jerk = 6*cam.c[0]
    accel = 2*cam.c[1]
    # Bernstein control values bound the cubic height and quadratic speed.
    # Most panels can be ruled out without locating any polynomial roots.
    ceiling = np.maximum(floor[:-1] + np.maximum(speeds[:-1], 0)*dt/3,
                         floor[1:] - np.minimum(speeds[1:], 0)*dt/3)
    slowest = np.minimum(np.minimum(speeds[:-1], speeds[1:]), speeds[:-1] + accel*dt/2)
    least = np.minimum(accel, accel + jerk*dt) + g + drag*slowest + np.where(slowest < 0, -dry, dry)
    # Hermite curvature magnifies position roundoff by order 1/dt².
    # A neutral normal at terminal speed must not produce phantom launches.
    scale = np.maximum(abs(floor[:-1]), abs(floor[1:]))
    speed_scale = np.maximum(abs(speeds[:-1]), abs(speeds[1:]))
    eps = 32 * np.finfo(float).eps
    tolerance = eps * (g + dry + (scale/dt + speed_scale)*(1/dt + drag))
    if not math.isfinite(g + dry + drag) or not np.isfinite([least, ceiling, jerk, tolerance]).all():
        raise ValueError("Unresolvable cam trajectory")
    roundoff = float(2*eps*np.max(scale + dt*speed_scale))
    releases, captures = [], []
    flying = False
    y = v = 0.
    for i in range(len(dt)):
        if not flying and least[i] >= -tolerance[i]:
            continue
        start, duration = float(times[i]), float(dt[i])
        h, u, a, j = float(floor[i]), float(speeds[i]), float(accel[i]), float(jerk[i])
        s = 0.
        transitions = 0
        while s < duration:
            if transitions > 32:
                raise ValueError("Unresolved contact transitions")
            if not flying:
                loss = _release(u + s*(a + j*s/2), a + j*s, j, duration - s, g, dry, drag,
                                float(tolerance[i]))
                if loss is None:
                    break
                s += loss
                y, v = h + s*(u + s*(a/2 + j*s/6)), u + s*(a + j*s/2)
                releases.append(start + s)
                flying = True
            # The guide law changes sign at the apex. If static friction
            # can carry the weight, hold there until the cam catches up.
            load = g + dry if v > 0 else g - dry if v < 0 else max(0., g - dry)
            free_a = -load - drag*v
            stop = math.inf
            if (v > 0 and load > 0) or (v < 0 and load < 0):
                stop = math.log1p(drag*(v/load))/drag if drag else v/load
            end = min(stop, duration - s)
            first, second = _integrals(end, drag)
            final = y + v*first - load*second
            hit = None
            if min(y, final) <= ceiling[i] + roundoff:
                hit = _intercept(y - (h + s*(u + s*(a/2 + j*s/6))),
                                 v - (u + s*(a + j*s/2)), a + j*s, j, free_a, drag, end, roundoff)
            span = end if hit is None else hit
            lo, hi = np.searchsorted(samples, [start + s, start + s + span])
            for k in range(lo, hi):
                t = float(samples[k]) - (start + s)
                integral, double = _integrals(t, drag)
                travel[k] = y + v*integral - load*double
            s += span
            transitions += 1
            if hit is not None:
                captures.append(start + s)
                flying = False
            else:
                y, v = final, 0. if end == stop else v*math.exp(-drag*end) - load*first
                if end != stop:
                    break
    if flying and samples[-1] == times[-1]:
        travel[samples == times[-1]] = y
    if not np.isfinite(travel).all():
        raise ValueError("Nonfinite follower response")
    return ContactTrace(travel, tuple(releases), tuple(captures))
