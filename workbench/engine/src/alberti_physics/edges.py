"""Propagate measured or specified bounds on effective rocking edges."""

import math

from .variation import analyze


def _nonnegative(value, field):
    if type(value) not in (int, float) or not 0 <= value < math.inf:
        raise ValueError(f"Expected a finite nonnegative {field}")
    return value


def _edge(spec):
    fields = ("setback_mm", "inward_deformation_mm")
    if spec is None:
        spec = {}
    if not isinstance(spec, dict) or spec.keys() - set(fields):
        raise ValueError("Expected setback_mm and/or inward_deformation_mm for each edge")
    return {field: _nonnegative(spec.get(field, 0), field) for field in fields}


def _expand(offsets, field, lower, upper):
    pair = offsets.get(field, (0, 0))
    if (not isinstance(pair, (list, tuple)) or len(pair) != 2
            or not all(type(v) in (int, float) for v in pair)
            or not -math.inf < pair[0] <= 0 <= pair[1] < math.inf):
        raise ValueError(f"Expected two finite deviations bracketing zero for {field}")
    offsets[field] = (pair[0] + lower, pair[1] + upper)


def edge_variation(support, angle_rad, *, negative_edge=None, positive_edge=None,
                   uniform_compression_mm=0, **offsets):
    """Bound one swing for fixed effective edges and common height change.

    Setback bounds describe unloaded imperfections. Inward deformation
    bounds describe additional retreat under load. Uniform compression
    is the common reduction in COM height above both effective edges.
    Supply bounds covering the intended load range.
    """
    negative = _edge(negative_edge)
    positive = _edge(positive_edge)
    compression = _nonnegative(uniform_compression_mm, "uniform_compression_mm")
    for side, edge in (("negative", negative), ("positive", positive)):
        _expand(offsets, f"{side}_setback_mm", 0, sum(edge.values()))
    _expand(offsets, "height_mm", -compression, 0)
    report = analyze(support, angle_rad, **offsets)
    report["edge_inputs"] = {
        "negative_edge": negative,
        "positive_edge": positive,
        "uniform_compression_mm": compression,
        "scope": "One fixed pair of effective edges per case and a common height change. "
                 "Rolling contact, differential settlement and transient elastic effects "
                 "require a separate contact model.",
    }
    return report
