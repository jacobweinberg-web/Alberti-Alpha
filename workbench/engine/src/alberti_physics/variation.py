"""Declared manufacturing and release variation for a planar rocking body."""
from collections import Counter
from dataclasses import replace
from itertools import product
from math import atan2, degrees, hypot, inf, radians, sqrt, ulp

from .rocking import _flight, _normal_cost, _retained, _rise, _turn
from .support import Support


def _span(values):
    values = list(values)
    return [min(values), max(values)]


def _case(body, angle_rad, offsets):
    com, neg, pos, height, gyration, angle = offsets
    try:
        radius = sqrt(body.inertia_per_kg_m2) + gyration / 1000
        theta = angle_rad + radians(angle)
        if radius <= 0:
            raise ValueError("Nonpositive radius of gyration")
        varied = replace(body, negative_arm_m=body.negative_arm_m + (neg - com) / 1000,
                         positive_arm_m=body.positive_arm_m - (pos + com) / 1000,
                         height_m=body.height_m + height / 1000,
                         inertia_per_kg_m2=radius**2 if gyration else body.inertia_per_kg_m2)
        result = varied.swing(theta)
    except (ValueError, ArithmeticError) as error:
        return None, dict(status="invalid", reason=str(error))
    a, b = -varied.negative_arm_m, varied.positive_arm_m
    if theta < 0:
        a, b = b, a
    result["first_margin_deg"] = degrees(abs(result["first_barrier_rad"]) - abs(theta))
    return (a, b, varied.height_m, varied.inertia_per_kg_m2, abs(theta)), result


def _below(low, high):
    # Leave decisions close to floating-point cancellation unresolved.
    return high - low > 32 * ulp(max(abs(low), abs(high)))


def _enclose(states, sign, ranges):
    (a0, a1), (b0, b1), (h0, h1), (i0, i1), (q0, q1) = map(_span, zip(*states))
    first = atan2(a0, h1), atan2(a1, h0)
    opposite = atan2(b0, h1), atan2(b1, h0)
    ranges.update(first_barrier_deg=sorted(sign * degrees(x) for x in first),
                  opposite_barrier_deg=sorted(-sign * degrees(x) for x in opposite),
                  first_margin_deg=[degrees(first[0] - q1), degrees(first[1] - q0)])
    if _below(first[1], q0):
        return "at_or_above_first_barrier"
    if not _below(q1, first[0]):
        raise ValueError("Release and first barrier ranges overlap or nearly touch")
    k0, k1 = h0*h0 + i0, h1*h1 + i1
    rise_max = _rise(a1, h0, q1)
    # Cost increases with height and rise, even when the minimum normal
    # occurs above the upright position.
    if not _below(_normal_cost(h1, rise_max), k0):
        raise ValueError("Cannot establish positive floor reaction throughout the swing")
    if _below(k1, a0*b0):
        return "no_transfer"
    if not _below(a1*b1, k0):
        raise ValueError("Possible loss of angular momentum transfer")

    # With positive transfer, retention decreases with either arm and
    # increases with k. Bound the release rise separately before multiplying.
    r0, r1 = _retained(a1, b1, k0), _retained(a0, b0, k1)
    ranges["retained_energy_fraction"] = [r0, r1]
    z0, z1 = r0 * _rise(a0, h1, q0), r1 * rise_max
    top0 = b0*b0 / (hypot(b0, h1) + h1)
    top1 = b1*b1 / (hypot(b1, h0) + h0)
    ranges["opposite_margin_mm"] = [1000 * (top0 - z1), 1000 * (top1 - z0)]
    if _below(top1, z0):
        return "at_or_above_opposite_barrier"
    if not _below(z1, top0):
        raise ValueError("Retained energy and opposite barrier ranges overlap or nearly touch")

    p0, p1 = _turn(b1, h0, z0), _turn(b0, h1, z1)
    if p0 is None or p1 is None:
        raise ValueError("Unresolved opposite barrier")
    ranges["peak_deg"] = sorted((-sign * degrees(p0), -sign * degrees(p1)))
    # At fixed pivot inertia, flight time increases with peak and height
    # and decreases with arm. Bound pivot inertia independently.
    ranges["duration_s"] = [
        _flight(a1, h0, q0, k0 + a0*a0, 9.81) + _flight(b1, h0, p0, k0 + b0*b0, 9.81),
        _flight(a0, h1, q1, k1 + a1*a1, 9.81) + _flight(b0, h1, p1, k1 + b1*b1, 9.81)]
    ranges["amplitude_change_deg"] = [degrees(p0 - q1), degrees(p1 - q0)]
    return "complete"


def analyze(support: Support, angle_rad: float, *, com_y_mm=(0, 0), negative_setback_mm=(0, 0),
            positive_setback_mm=(0, 0), height_mm=(0, 0), gyration_mm=(0, 0), angle_deg=(0, 0)):
    """Bound one swing with independent low/high deviations bracketing zero.

    Positive setbacks move the respective edges inwards. Height and radius
    of gyration refer to the mass centre. Release offsets are signed about X.
    """
    if type(angle_rad) not in (int, float) or not -inf < angle_rad < inf:
        raise ValueError("Expected finite nominal release in radians")
    limits = dict(com_y_mm=com_y_mm, negative_setback_mm=negative_setback_mm,
                  positive_setback_mm=positive_setback_mm, height_mm=height_mm,
                  gyration_mm=gyration_mm, angle_deg=angle_deg)
    for name, pair in limits.items():
        if (not isinstance(pair, (tuple, list)) or len(pair) != 2
                or not all(type(x) in (int, float) and -inf < x < inf for x in pair)
                or not pair[0] <= 0 <= pair[1]):
            raise ValueError(f"Expected two finite deviations bracketing zero for {name}")

    origin = (0,) * len(limits)
    axes = {name: [origin[:i] + (x,) + origin[i+1:] for x in pair if x]
            for i, (name, pair) in enumerate(limits.items()) if any(pair)}
    points = [origin, *product(*limits.values()), *(p for axis in axes.values() for p in axis)]
    cases = {p: _case(support, angle_rad, p) for p in dict.fromkeys(points)}
    states, samples = zip(*cases.values())
    outcomes = Counter(row["status"] for row in samples)
    examples = {}
    for p, (_, result) in cases.items():
        examples.setdefault(result["status"], dict(offsets=dict(zip(limits, p)), result=result))

    ranges = {}
    reason = None
    try:
        if "invalid" in outcomes:
            raise ValueError("Some inputs are outside the model or failed to solve")
        if angle_rad + radians(angle_deg[0]) <= 0 <= angle_rad + radians(angle_deg[1]):
            raise ValueError("Release interval includes the upright pose")
        classification = "nominal_only"
        if axes:
            classification = _enclose(states, 1 if angle_rad > 0 else -1, ranges)
            if set(outcomes) != {classification}:
                raise ValueError("Sampled outcomes disagree with the enclosure")
    except (ValueError, ArithmeticError) as error:
        classification = "unresolved"
        reason = str(error)

    def spans(rows):
        return {key: _span(row[key] for row in rows if key in row)
                for key in ("first_margin_deg", "peak_deg", "duration_s", "retained_energy_fraction")
                if any(key in row for row in rows)}

    contributors = {}
    for name, points in axes.items():
        rows = [samples[0], *(cases[p][1] for p in points)]
        contributors[name] = dict(outcomes=sorted({row["status"] for row in rows}),
                                  spans={k: hi - lo for k, (lo, hi) in spans(rows).items()
                                         if all(k in row for row in rows)})
    return dict(status="experimental", engineering_verification=False,
                scope="Independent deviations under the sticking, plastic impact model. "
                      "Sample counts are diagnostic only. Model error is excluded.",
                offsets=limits, angle_rad=angle_rad, nominal=samples[0],
                classification=classification, reason=reason, ranges=ranges, outcomes=dict(outcomes),
                examples=examples, sampled_ranges=spans(samples), contributors=contributors)
