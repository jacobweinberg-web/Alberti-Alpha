"""World-axis dimensions over joint travel, including installed hardware."""

from __future__ import annotations

from itertools import product
from math import atan2, cos, hypot, isfinite, pi, radians, sin
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from tcad.pipeline import Built, Joint


def _slides(boxes, joints):
    # The span is the largest difference of two extremes at the SAME pose.
    # Shared slide ancestors cancel in that difference. Each remaining joint
    # contributes independently at one end of its interval.
    groups = {}
    moving = [set(j.moves) for j in joints]
    for name, box in boxes.items():
        key = frozenset(i for i, pieces in enumerate(moving) if name in pieces)
        groups.setdefault(key, []).append(box)
    if len(groups) ** 2 * len(joints) > 1_000_000:
        raise ValueError("Too many distinct slide combinations to bound")

    def axis_bounds(axis):
        low, high = {}, {}
        for key, group in groups.items():
            low[key] = min(box[0][axis] for box in group)
            high[key] = max(box[1][axis] for box in group)
        limits = [sorted((j.axis[axis] * j.low, j.axis[axis] * j.high)) for j in joints]
        swept = (max(high[g] + sum(limits[i][1] for i in g) for g in groups)
                 - min(low[g] + sum(limits[i][0] for i in g) for g in groups))
        span = max(high[g] - low[h] + sum(limits[i][1] for i in g - h)
                   - sum(limits[i][0] for i in h - g) for g in groups for h in groups)
        return span, swept

    return tuple(zip(*(axis_bounds(axis) for axis in range(3))))


def _hinge(boxes, shapes, joint):
    from tcad.pipeline import _box

    moving = set(joint.moves)
    stationary = [box for name, box in boxes.items() if name not in moving]
    carried = [boxes[name] for name in moving]
    corners = list(product(*[(min(b[0][i] for b in carried), max(b[1][i] for b in carried)) for i in range(3)]))
    samples = [list(boxes.values())]
    for angle in (joint.low, joint.high):
        pose = joint.at(angle)
        samples.append(stationary + [_box((pose * shapes[name]).wrapped) for name in moving])
    start, end = radians(joint.low), radians(joint.high)

    def bounds(i):
        # Rodrigues' rotation formula gives each corner coordinate as c + a*cos + b*sin.
        # The only possible interior maxima are phase + 2*k*pi.
        def maximum(coeff):
            c, a, b = coeff
            if (atan2(b, a) - start) % (2 * pi) <= end - start:
                return c + hypot(a, b)
            return c + max(a * cos(t) + b * sin(t) for t in (start, end))

        coefficients = []
        u = joint.axis
        for corner in corners:
            p = [x - origin for x, origin in zip(corner, joint.origin)]
            parallel = u[i] * sum(a * b for a, b in zip(p, u))
            coefficients.append((joint.origin[i] + parallel, p[i] - parallel,
                                 u[i - 2] * p[i - 1] - u[i - 1] * p[i - 2]))
        if stationary:
            coefficients.extend([(min(b[0][i] for b in stationary), 0, 0),
                                 (max(b[1][i] for b in stationary), 0, 0)])
        span = max(maximum(tuple(x - y for x, y in zip(a, b))) for a in coefficients for b in coefficients)
        swept = max(map(maximum, coefficients)) + max(maximum((-c, -a, -b)) for c, a, b in coefficients)
        measured = [(min(b[0][i] for b in pose), max(b[1][i] for b in pose)) for pose in samples]
        span_lower = max(high - low for low, high in measured)
        swept_lower = max(high for _, high in measured) - min(low for low, _ in measured)
        return max(span, span_lower), max(swept, swept_lower), span_lower, swept_lower

    return tuple(zip(*(bounds(axis) for axis in range(3))))


def operating_envelope(built: dict[str, Built], joints: list[Joint]) -> dict:
    """Independent slide strokes or one hinge. Caller must supply every joint, placed."""
    from tcad.pipeline import _box, _lost

    try:
        if _lost(list(built.values())):
            raise ValueError("A piece did not rebuild")
        shapes = {key: item.world * item.assembled() for key, item in built.items() if item.part is not None}
        if not shapes or any(not j.moves or j.unweighed or not set(j.moves) <= shapes.keys() for j in joints):
            raise ValueError("Missing geometry for the operating envelope")
        boxes = {name: _box(shape.wrapped) for name, shape in shapes.items()}
        if all(j.kind == "slide" for j in joints):
            span, swept = _slides(boxes, joints)
            lower, swept_lower = span, swept
            method = "exact"
            detail = "All slide combinations including both stroke limits" if joints else "Fixed assembly"
        elif len(joints) == 1 and joints[0].kind == "hinge":
            span, swept, lower, swept_lower = _hinge(boxes, shapes, joints[0])
            method = "conservative"
            detail = "Continuous rotating box bound measured at rest and both hinge limits"
        else:
            raise ValueError("Combined rotation with other joints is not supported")
        if not all(isfinite(v) for v in (*span, *swept, *lower, *swept_lower)):
            raise ValueError("Nonfinite operating envelope")
        return dict(method=method, detail=detail, span_mm=span, swept_mm=swept,
                    span_lower_mm=lower, swept_lower_mm=swept_lower)
    except (ValueError, RuntimeError, ArithmeticError) as error:
        return dict(method="unavailable", detail=str(error), span_mm=None, swept_mm=None,
                    span_lower_mm=None, swept_lower_mm=None)


def check_dimension(requirement, motion):
    scope, _, axis, _ = requirement.metric.split("_")
    key = "span" if scope == "operating" else "swept"
    row = requirement.model_dump(exclude_none=True)
    evidence = {**motion, "physically_validated": False}
    if motion["method"] == "unavailable":
        return dict(row, evidence=evidence, status="not_checked", value=None, detail=motion["detail"])
    index = "xyz".index(axis)
    lower = motion[f"{key}_lower_mm"][index]
    upper = motion[f"{key}_mm"][index]
    status = "pass" if upper <= requirement.max + 1e-7 else "fail" if lower > requirement.max + 1e-7 else "not_checked"
    measurement = f"{upper:g}" if upper == lower else f"between {lower:g} and {upper:g}"
    detail = f"{scope.capitalize()} {axis} {measurement} mm, limit {requirement.max:g} mm. {motion['detail']}."
    return dict(row, evidence=evidence, status=status, value=upper, detail=detail)
