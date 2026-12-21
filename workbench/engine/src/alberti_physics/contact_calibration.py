"""Identify one contact pair from imposed motion and independently measured forces."""
import hashlib
import json
import math
from typing import Annotated, Literal

import numpy as np
from pydantic import Field, model_validator
from scipy.optimize import nnls

from .calibration import Source, Spec, Text
from .dynamic_rocking import normal_force, sliding_force


class Compression(Spec):
    indentation_mm: float = Field(description="Compression relative to the trial's preload datum, positive inward.")
    rate_mm_s: float | None = Field(default=None, description="Positive when closing. Required for Kelvin-Voigt.")
    normal_n: float = Field(ge=0)


class Sliding(Spec):
    speed_mm_s: float = Field(description="Signed relative slip speed.")
    normal_n: float = Field(ge=0)
    tangent_n: float = Field(description="Signed force on the sliding body, opposing slip.")


class Paired(Compression, Sliding):
    """Both force components sampled at the same time."""


class Breakaway(Spec):
    normal_n: float = Field(gt=0)
    threshold_n: float = Field(ge=0)


class Trial(Spec):
    id: str = Field(pattern=r"^[A-Za-z0-9_.-]{1,80}$")
    run_id: str | None = Field(default=None, pattern=r"^[A-Za-z0-9_.-]{1,80}$",
                               description="Use the same ID for all traces from one physical run.")
    role: Literal["fit", "held_out"]


class CompressionTrial(Trial):
    kind: Literal["compression"]
    preload_n: float = Field(default=0., ge=0)
    samples: list[Compression] = Field(min_length=1, max_length=5000)


class PairedTrial(Trial):
    kind: Literal["paired"]
    preload_n: float = Field(default=0., ge=0)
    samples: list[Paired] = Field(min_length=1, max_length=5000)


class SlidingTrial(Trial):
    kind: Literal["sliding"]
    samples: list[Sliding] = Field(min_length=1, max_length=5000)


class BreakawayTrial(Trial):
    kind: Literal["breakaway"]
    samples: list[Breakaway] = Field(min_length=1, max_length=5000)


Trace = Annotated[CompressionTrial | SlidingTrial | PairedTrial | BreakawayTrial, Field(discriminator="kind")]


class Measurements(Spec):
    protocol: Literal["alberti.contact/1"]
    source: Source
    interface: str = Text
    conditions: str = Text
    normal_model: Literal["kelvin_voigt", "spring"] = "kelvin_voigt"
    friction_speed_m_s: float = Field(default=.001, gt=0)
    traces: list[Trace] = Field(min_length=2, max_length=64)

    @model_validator(mode="after")
    def split(self):
        if len({t.id for t in self.traces}) != len(self.traces):
            raise ValueError("Use unique trial IDs")
        runs = {}
        for t in self.traces:
            if runs.setdefault(t.run_id or t.id, t.role) != t.role:
                raise ValueError("Keep all channels of a run on the same side of the split")
            if (self.normal_model == "kelvin_voigt" and isinstance(t, (CompressionTrial, PairedTrial))
                    and any(s.rate_mm_s is None for s in t.samples)):
                raise ValueError("Kelvin-Voigt compression requires rate_mm_s at each sample")
        for channel, kinds in (("compression", {"compression", "paired"}),
                               ("sliding", {"sliding", "paired"}), ("breakaway", {"breakaway"})):
            roles = {t.role for t in self.traces if t.kind in kinds}
            if roles and roles != {"fit", "held_out"}:
                raise ValueError(f"Supply fit and held_out trials for {channel}")
        return self


def _errors(residuals):
    if not all(map(math.isfinite, residuals)):
        raise ValueError("Nonfinite contact force")
    return dict(samples=len(residuals), bias_n=math.fsum(residuals)/len(residuals),
                rms_n=math.hypot(*residuals)/math.sqrt(len(residuals)), max_abs_n=max(map(abs, residuals)))


def _ratio(x, y, *, clamp=False):
    scale = math.hypot(*x)
    if not 0 < scale < math.inf:
        raise ValueError("No resolvable load or motion for this coefficient")
    ratio = math.fsum(a/scale*b for a, b in zip(x, y, strict=True))/scale
    if not math.isfinite(ratio) or (ratio < 0 and not clamp):
        raise ValueError("Check force direction and units. Expected a passive contact")
    return max(0., ratio)


def _normal_parameters(loaded, model):
    # Positive normal forces identify the linear branch. A clipped zero
    # constrains a force inequality and is scored, never treated as equality.
    if len(loaded) < 3:
        raise ValueError("Need at least three loaded compression observations")
    displacement, rates, response = zip(*loaded, strict=True)
    spring = _ratio(displacement, response, clamp=True)
    if model == "spring":
        if spring <= 0:
            raise ValueError("Expected positive stiffness")
        return dict(stiffness_n_m=spring, loaded_samples=len(loaded))
    x = np.column_stack((displacement, rates))
    y = np.asarray(response)
    scale = np.array([math.hypot(*column) for column in x.T])
    if not (np.isfinite(scale).all() and (scale > 0).all()):
        raise ValueError("Need resolvable displacement and rate variation")
    # Rank after scaling is independent of the chosen length and time units.
    condition = float(np.linalg.cond(x/scale))
    if not condition < 1/math.sqrt(np.finfo(float).eps):
        raise ValueError("Compression and rate cannot be distinguished in the loaded data")
    try:
        coefficients, _ = nnls(x/scale, y)
    except RuntimeError as exc:
        raise ValueError("Contact regression failed to converge") from exc
    stiffness, damping = map(float, coefficients/scale)
    if not 0 < stiffness < math.inf or not math.isfinite(damping):
        raise ValueError("Expected positive stiffness and finite damping")
    return dict(stiffness_n_m=stiffness, damping_ns_m=damping,
                spring_only_n_m=spring, scaled_condition=condition,
                loaded_samples=len(loaded))


def _elastic(preload, stiffness, indentation_mm):
    force = preload + stiffness*(indentation_mm/1000)
    if not math.isfinite(force):
        raise ValueError("Nonfinite elastic force")
    # Cancellation at the preloaded contact boundary must not disable the dashpot.
    return 0. if preload and abs(force) <= 16*math.ulp(preload) else force


def _score(trial, params, speed_scale):
    result = dict(id=trial.id, run_id=trial.run_id or trial.id, role=trial.role, kind=trial.kind)
    if isinstance(trial, (CompressionTrial, PairedTrial)):
        elastic = [_elastic(trial.preload_n, params["stiffness_n_m"], s.indentation_mm) for s in trial.samples]
        normal = [normal_force(f, s.rate_mm_s/1000 if s.rate_mm_s is not None else 0., params.get("damping_ns_m", 0.))
                  for f, s in zip(elastic, trial.samples, strict=True)]
        result.update(preload_n=trial.preload_n, loaded_samples=sum(s.normal_n > 0 for s in trial.samples),
                      open_gap_conflicts=sum(f < 0 < s.normal_n for f, s in zip(elastic, trial.samples, strict=True)),
                      normal=_errors([n-s.normal_n for n, s in zip(normal, trial.samples, strict=True)]))
        if "spring_only_n_m" in params:
            result["spring_only"] = _errors([
                max(0., _elastic(trial.preload_n, params["spring_only_n_m"], s.indentation_mm)) - s.normal_n
                for s in trial.samples])
    if isinstance(trial, (SlidingTrial, PairedTrial)):
        def error(n, s):
            return sliding_force(n, s.speed_mm_s/1000, params["friction"], speed_scale) - s.tangent_n

        result["moving_loaded_samples"] = sum(s.normal_n > 0 and s.speed_mm_s != 0 for s in trial.samples)
        result["tangent_given_normal"] = _errors([error(s.normal_n, s) for s in trial.samples])
        if isinstance(trial, PairedTrial):
            result["tangent"] = _errors([error(n, s) for n, s in zip(normal, trial.samples, strict=True)])
    if isinstance(trial, BreakawayTrial):
        result["breakaway"] = _errors([params["static_friction"]*s.normal_n - s.threshold_n
                                        for s in trial.samples])
    return result


def fit(spec: Measurements):
    """Pool only fit samples. Force errors are prediction minus observation."""
    fit_trials = [t for t in spec.traces if t.role == "fit"]
    compression = [t for t in fit_trials if isinstance(t, (CompressionTrial, PairedTrial))]
    sliding = [s for t in fit_trials if isinstance(t, (SlidingTrial, PairedTrial)) for s in t.samples]
    thresholds = [s for t in fit_trials if isinstance(t, BreakawayTrial) for s in t.samples]
    params, coverage = {}, {}
    if compression:
        loaded = [(s.indentation_mm/1000, s.rate_mm_s/1000 if s.rate_mm_s is not None else None, s.normal_n-t.preload_n)
                  for t in compression for s in t.samples if s.normal_n > 0]
        if any(s.indentation_mm < 0 and s.normal_n > 0 for t in compression
               if t.preload_n == 0 for s in t.samples):
            raise ValueError("Positive force across an open gap in fit data")
        params.update(_normal_parameters(loaded, spec.normal_model))
        for i, name in enumerate(("indentation_m", "rate_m_s")):
            values = [row[i] for row in loaded if row[i] is not None]
            if values:
                coverage[name] = [min(values), max(values)]
    if sliding:
        unit = [sliding_force(s.normal_n, s.speed_mm_s/1000, 1., spec.friction_speed_m_s) for s in sliding]
        params["friction"] = _ratio(unit, [s.tangent_n for s in sliding])
        speeds = [abs(s.speed_mm_s) for s in sliding if s.normal_n > 0 and s.speed_mm_s]
        coverage["absolute_sliding_speed_mm_s"] = [min(speeds), max(speeds)]
    if thresholds:
        params["static_friction"] = _ratio([s.normal_n for s in thresholds], [s.threshold_n for s in thresholds])
    for kind in sorted({t.kind for t in fit_trials}):
        loads = [s.normal_n for t in fit_trials if t.kind == kind for s in t.samples]
        coverage[f"{kind}_normal_n"] = [min(loads), max(loads)]
    raw = json.dumps(spec.model_dump(), allow_nan=False, sort_keys=True, separators=(",", ":")).encode()
    result = dict(protocol=spec.protocol, measurements_sha256=hashlib.sha256(raw).hexdigest(),
                  source=spec.source.model_dump(), interface=spec.interface, conditions=spec.conditions,
                  parameters=params, fit_ranges=coverage, normal_model=spec.normal_model,
                  friction_speed_m_s=spec.friction_speed_m_s,
                  traces=[_score(t, params, spec.friction_speed_m_s) for t in spec.traces],
                  engineering_verification=False)
    keys = ("stiffness_n_m", "damping_ns_m", "friction")
    if all(k in params for k in keys) and all(t.preload_n == 0 for t in compression):
        result["dynamic_edge"] = {k: params[k] for k in keys}
    return result
