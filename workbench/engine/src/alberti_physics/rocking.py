"""Planar free rocking about two effective supports on a horizontal floor."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.integrate import quad


@dataclass(frozen=True)
class Arc:
    """Weighted measurements on one uninterrupted side of a swing."""

    inward_rad_s2: float
    mean_cos: float
    mean_sin: float

    @classmethod
    def measure(cls, angles_rad, sample_hz):
        """Fit away from impacts, giving most weight to mid-arc curvature."""
        angle = np.asarray(angles_rad, dtype=float)
        if (angle.ndim != 1 or len(angle) < 5 or not np.isfinite(angle).all()
                or not (np.all(angle > 0) or np.all(angle < 0))
                or np.max(np.abs(angle)) >= math.pi / 2
                or not math.isfinite(sample_hz) or sample_hz <= 0):
            raise ValueError("Expected a uniformly sampled, single-sided rocking arc")
        angle = np.abs(angle)
        weights = np.sin(math.pi * np.arange(1, len(angle) - 1) / (len(angle) - 1)) ** 2
        weights /= weights.sum()
        return cls(-float(weights @ np.diff(angle, n=2)) * sample_hz**2,
                   float(weights @ np.cos(angle[1:-1])), float(weights @ np.sin(angle[1:-1])))

    def arm_m(self, *, height_m, width_m, gravity_m_s2=9.81):
        """Infer a restoring lever with nominal cuboid central inertia."""
        if (not all(math.isfinite(v) and v > 0 for v in (height_m, width_m, gravity_m_s2,
                                                        self.inward_rad_s2, self.mean_cos, self.mean_sin))
                or self.mean_cos**2 + self.mean_sin**2 > 1 + 1e-12):
            raise ValueError("Invalid rocking measurements")
        # Averaging (K + a²) θ'' = g (h sin θ − a cos θ) gives a quadratic.
        h = height_m / 2
        k = (height_m**2 + width_m**2) / 12 + h**2
        accel = self.inward_rad_s2 / gravity_m_s2
        n = accel * k + h * self.mean_sin
        disc = self.mean_cos**2 - 4 * accel * n
        if not disc > 0:
            raise ValueError("No distinct real rocking arms")
        denom = self.mean_cos + math.sqrt(disc)
        small = 2 * n / denom
        if not 0 < small < width_m or denom / (2 * accel) < width_m:
            raise ValueError("Expected one admissible support arm inside a block width")
        return small


def _flight(arm, h, peak, inertia_per_kg, g):
    # Integrate dt = dθ / sqrt(2 g Δheight / (I/m)). A square change
    # of variable removes the turning-point singularity at the upper limit.
    clearance = math.atan2(arm, h) - peak
    diameter = 2 * math.hypot(arm, h)
    if clearance <= 0:
        raise ValueError("Unresolved rocking barrier")

    def integrand(u):
        half = 0.5 * peak * u * u
        drop = diameter * math.sin(half) * math.sin(clearance + half)
        return 2 * peak * u * math.sqrt(inertia_per_kg / (2 * g * drop))

    result = quad(integrand, 0, 1, full_output=1)
    if len(result) != 3 or not math.isfinite(result[0]):
        raise ValueError("Rocking flight time did not converge")
    return result[0]


def free_swing(*, width_m, height_m, angle_rad, initial_arm_m, opposite_arm_m, gravity_m_s2=9.81):
    """Sticking pivots, instantaneous plastic impact and no rolling losses.

    The arms are unsigned distances to the mass centre in the upright pose.
    The caller orders them by the starting side, regardless of sign.
    """
    a, b = initial_arm_m, opposite_arm_m
    if (not all(math.isfinite(v) and v > 0 for v in
                (width_m, height_m, angle_rad, a, b, gravity_m_s2))
            or max(a, b) >= width_m or angle_rad >= math.pi/2):
        raise ValueError("Invalid rocking geometry or initial state")
    h = height_m / 2
    k = (height_m**2 + width_m**2) / 12 + h**2
    if k <= a * b:
        raise ValueError("Impact cannot transfer rotation to the opposite pivot")
    return _pivot_swing(a, b, h, k, angle_rad, gravity_m_s2)


def _retained(a, b, k):
    # Angular momentum about the new contact is continuous at impact.
    # Squaring the angular speed ratio alone would ignore the inertia change.
    return (k - a * b)**2 / ((k + a*a) * (k + b*b))


def _rise(a, h, angle_rad):
    return a * math.sin(angle_rad) - 2 * h * math.sin(angle_rad/2)**2


def _normal_cost(h, rise):
    # At COM elevation h+d, the normal divided by weight and multiplied
    # by pivot inertia per kg is k - 2h*rise + (4h-2*rise)d + 3d².
    # Minimize over d >= 0. Impact can only reduce the next rise.
    return 2*h*rise + max(0., rise - 2*h)**2/3


def _turn(b, h, target):
    discriminant = b*b - target * (2*h + target)
    return None if discriminant <= 0 else 2 * math.atan2(target, b + math.sqrt(discriminant))


def _arc_slip(arm, h, k, rise, end_rise, mu, *, returning=False):
    """First angle magnitude where the fixed-pivot force leaves the Coulomb cone."""
    from numpy.polynomial import Polynomial
    from scipy.optimize import brentq

    radius = math.hypot(arm, h)
    y0 = h/radius
    top = (h + end_rise)/radius
    release = (h + rise)/radius
    span = top - y0
    z = Polynomial([y0, span])
    normal = k/radius**2 - y0*y0 + 3*z*z - 2*release*z
    tangent_squared = (1 - z*z) * (3*z - 2*release)**2
    # Multiplying by the smaller of 1 and 1/mu avoids squaring large mu.
    margin = (min(1., mu)*normal)**2 - tangent_squared*(1/max(1., mu))**2
    cuts = [0., *(float(r.real) for r in margin.deriv().roots()
                   if abs(r.imag) < 1e-9 and 0 < r.real < 1), 1.]
    cuts.sort(reverse=not returning)
    left = cuts[0]
    tolerance = 64 * math.ulp(max(abs(margin.coef)))
    for right in cuts:
        if margin(right) < -tolerance:
            crossing = left if margin(left) <= 0 else brentq(margin, min(left, right), max(left, right))
            return max(0., math.asin(min(1., y0 + span*crossing)) - math.atan2(h, arm))
        left = right
    return None


def _pivot_swing(a, b, h, k, angle_rad, gravity_m_s2, *, static_friction=None):
    """Positive arms in travel order, k = central moment per kg + h²."""
    if static_friction is not None and (type(static_friction) not in (int, float)
                                        or not 0 <= static_friction < math.inf):
        raise ValueError("Expected a finite nonnegative static friction coefficient")
    if angle_rad >= math.atan2(a, h):
        return dict(status="at_or_above_first_barrier")
    rise = _rise(a, h, angle_rad)
    if k - _normal_cost(h, rise) <= 32 * math.ulp(k):
        return dict(status="loss_of_support")
    if static_friction is not None:
        slip = _arc_slip(a, h, k, rise, rise, static_friction)
        if slip is not None:
            return dict(status="slip_required", slip_phase="initial_arc", slip_angle_rad=slip)
    if k <= a * b:
        return dict(status="no_transfer")
    retained = _retained(a, b, k)
    target = rise * retained
    peak = _turn(b, h, target)
    if static_friction is not None:
        # Project the incoming angular velocity onto the new pivot.
        # The resulting COM impulse ratio h(1-rho)/(a+b*rho) is h*b/k.
        impulse_ratio = h*b/k
        if static_friction < impulse_ratio:
            return dict(status="slip_required", slip_phase="impact", slip_angle_rad=0.,
                        impact_friction_required=impulse_ratio)
        barrier = b*b/(math.hypot(b, h) + h)
        slip = _arc_slip(b, h, k, target, min(target, barrier), static_friction, returning=True)
        if slip is not None:
            return dict(status="slip_required", slip_phase="opposite_arc", slip_angle_rad=slip)
    if peak is None:
        return dict(status="at_or_above_opposite_barrier", retained_energy_fraction=retained)
    duration = (_flight(a, h, angle_rad, k + a*a, gravity_m_s2)
                + _flight(b, h, peak, k + b*b, gravity_m_s2))
    return dict(status="complete", peak_deg=math.degrees(peak), duration_s=duration,
                retained_energy_fraction=retained)
