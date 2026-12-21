"""Fit linear drive v1 ratings to measured load and speed. Data only; never an engineering pass."""

import hashlib
import json
import math
import platform
from fractions import Fraction
from html import escape
from pathlib import Path
from typing import Literal

import pydantic
from pydantic import BaseModel, ConfigDict, Field, model_validator

PROTOCOL = "alberti.calibration/1"
# Must match LINEAR_DRIVE_VERSION in packages/workbench-viewer/src/drive.ts.
DRIVE_LAW_VERSION = 1
MAX_INPUT_BYTES = 262144

# Factors to SI: N m and rad/s for a hinge, N and m/s for a slide.
UNITS = {
    "hinge": {"load": {"N m": 1.0, "N mm": 1e-3, "kgf cm": 0.0980665, "ozf in": 0.00706155183333},
              "speed": {"rad/s": 1.0, "deg/s": math.pi / 180, "rpm": math.pi / 30}},
    "slide": {"load": {"N": 1.0, "kgf": 9.80665},
              "speed": {"m/s": 1.0, "mm/s": 1e-3}},
}
SI = {"hinge": {"load": "N m", "speed": "rad/s"}, "slide": {"load": "N", "speed": "m/s"}}


class Spec(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", strict=True, allow_inf_nan=False)


Text = Field(min_length=1, max_length=512)


class Actuator(Spec):
    kind: Literal["hinge", "slide"]
    name: str = Text
    # Supply voltage, gearing, temperature: anything the ratings depend on.
    conditions: str = Text


class Source(Spec):
    synthetic: bool
    description: str = Text
    instrument: str = Text
    recorded: str = Field(min_length=1, max_length=64)


class Units(Spec):
    load: str
    speed: str


class Sample(Spec):
    load: float = Field(ge=0)
    speed: float = Field(ge=0)


class Trace(Spec):
    id: str = Field(pattern=r"^[A-Za-z0-9_.-]{1,64}$")
    role: Literal["fit", "held_out"]
    note: str | None = Field(default=None, max_length=512)
    samples: list[Sample] = Field(min_length=1, max_length=2000)


class HeldOutUncertainty(Spec):
    """Absolute instrument bounds in the declared units, common to all held-out samples."""
    load: float = Field(ge=0)
    speed: float = Field(ge=0)
    reference: str = Field(min_length=1, max_length=512, pattern=r"\S")


class Measurements(Spec):
    protocol: Literal["alberti.calibration/1"]
    actuator: Actuator
    source: Source
    units: Units
    # Declared before fitting, in the declared speed unit.
    held_out_tolerance_speed: float = Field(gt=0)
    held_out_tolerance_pct: float | None = Field(default=None, gt=0)
    held_out_uncertainty: HeldOutUncertainty | None = None
    traces: list[Trace] = Field(min_length=2, max_length=64)

    @model_validator(mode="after")
    def consistent(self):
        table = UNITS[self.actuator.kind]
        for key in ("load", "speed"):
            if getattr(self.units, key) not in table[key]:
                raise ValueError(f"a {self.actuator.kind}'s {key} unit must be one of {sorted(table[key])}")
        ids = [trace.id for trace in self.traces]
        if len(set(ids)) != len(ids):
            raise ValueError("trace ids must be unique")
        roles = {trace.role for trace in self.traces}
        if roles != {"fit", "held_out"}:
            raise ValueError("give at least one fit trace and at least one held_out trace")
        fit = [s for t in self.traces if t.role == "fit" for s in t.samples]
        if any(s.speed == 0 for s in fit):
            raise ValueError("a stalled fit sample does not say its load beyond stall; keep stalls in held_out traces")
        if len(fit) < 3 or len({s.load for s in fit}) < 2:
            raise ValueError("fitting needs at least three fit samples at two or more loads")
        return self


def _bytes(data) -> bytes:
    return json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def _hash(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def predict(load: float, stall: float, no_load: float) -> float:
    """Steady speed under linear drive v1: effort = stall * clamp(1 - v / no_load, 0, 1)."""
    return no_load * min(1, max(0, 1 - load / stall))


def _decimal(value: float) -> Fraction:
    # Compare in the declared units. SI rounding can move a sample across an
    # inclusive limit, or swallow an instrument bound smaller than one ULP.
    return Fraction(str(value))


def _regress(points, lf, vf):
    n = len(points)
    mean_x = sum(x for x, _ in points) / n
    mean_y = sum(y for _, y in points) / n
    sxx = sum((x - mean_x) ** 2 for x, _ in points)
    sxx_si = float(sxx) * lf**2
    if not math.isfinite(sxx_si) or sxx_si <= 0:
        raise ValueError("load variance cannot be resolved in SI units")
    sxy = sum((x - mean_x) * (y - mean_y) for x, y in points)
    slope = sxy / sxx
    intercept = mean_y - slope * mean_x
    if intercept <= 0 or slope >= 0:
        raise ValueError("fit speed does not fall with load from a positive no-load speed; linear drive v1 does not describe these measurements")
    residual = sum((y - intercept - slope * x) ** 2 for x, y in points)
    sigma2 = residual / (n - 2)
    line = {"slope": float(slope) * vf / lf, "intercept": float(intercept) * vf, "n": n,
            "residual_std": math.sqrt(sigma2) * vf, "slope_se": math.sqrt(sigma2 / sxx) * vf / lf,
            "intercept_se": math.sqrt(sigma2 * (Fraction(1, n) + mean_x**2 / sxx)) * vf}
    return -intercept / slope, intercept, line


def _limit(measured, absolute, relative):
    return absolute if relative is None else min(absolute, relative * measured)


def _errors(residuals, absolute, relative):
    if not residuals:
        return {"samples": 0}
    errors = [error for error, _ in residuals]
    result = {"samples": len(errors), "rms_speed": math.sqrt(sum(e * e for e in errors) / len(errors)),
              "max_abs_speed": float(max(map(abs, errors))), "bias_speed": float(sum(errors) / len(errors))}
    if absolute is not None:
        result.update(over_tolerance=sum(abs(e) > _limit(y, absolute, relative) for e, y in residuals),
                      over_absolute=sum(abs(e) > absolute for e in errors),
                      over_percent=None if relative is None else sum(abs(e) > y * relative for e, y in residuals))
    return result


def _bounded_error(samples, stall, no_load, vf, bounds, absolute, relative):
    if bounds is None:
        return {"status": "missing_bounds"}
    dx, dy = _decimal(bounds.load), _decimal(bounds.speed)
    minimum = maximum = 0
    impossible = uncertain = False
    for x, y in samples:
        # The largest overprediction is at the lowest measured speed and vice
        # versa. If the intervals overlap, exact agreement is possible.
        low_y, high_y = max(0, y - dy), y + dy
        lo = predict(x + dx, stall, no_load) - high_y
        hi = predict(max(0, x - dx), stall, no_load) - low_y
        at_low = _limit(low_y, absolute, relative)
        at_high = _limit(high_y, absolute, relative)
        impossible |= lo > at_high or -hi > at_low
        uncertain |= hi > at_low or -lo > at_high
        minimum = max(minimum, lo, -hi)
        maximum = max(maximum, abs(lo), abs(hi))
    status = "outside" if impossible else "unresolved" if uncertain else "within"
    return {"status": status, "max_abs_speed_si": [float(minimum) * vf, float(maximum) * vf],
            "max_abs_speed": [float(minimum), float(maximum)]}


def fit(spec: Measurements) -> dict:
    kind = spec.actuator.kind
    lf = UNITS[kind]["load"][spec.units.load]
    vf = UNITS[kind]["speed"][spec.units.speed]
    points = {t.id: [(_decimal(s.load), _decimal(s.speed)) for s in t.samples] for t in spec.traces}
    pooled = [p for t in spec.traces if t.role == "fit" for p in points[t.id]]
    stall, no_load, line = _regress(pooled, lf, vf)
    fit_loads = {x for x, _ in pooled}
    fit_min, fit_max = min(fit_loads), max(fit_loads)
    tolerance = _decimal(spec.held_out_tolerance_speed)
    relative = None if spec.held_out_tolerance_pct is None else _decimal(spec.held_out_tolerance_pct) / 100
    groups = {"at_fit_load": [], "interpolation": [], "extrapolation": []}
    traces = {}
    for trace in spec.traces:
        samples = points[trace.id]
        residuals = [(predict(x, stall, no_load) - y, y) for x, y in samples]
        limit = tolerance if trace.role == "held_out" else None
        row = {"role": trace.role, **_errors(residuals, limit, relative)}
        for key in ("rms_speed", "max_abs_speed", "bias_speed"):
            row[key + "_si"] = row[key] * vf
        low, high = min(x for x, _ in samples), max(x for x, _ in samples)
        row["load_range_si"] = [float(low) * lf, float(high) * lf]
        row["outside_fit_loads"] = high > fit_max or low < fit_min
        if trace.role == "held_out":
            for (load, _), residual in zip(samples, residuals, strict=True):
                group = ("at_fit_load" if load in fit_loads else
                         "interpolation" if fit_min < load < fit_max else "extrapolation")
                groups[group].append(residual)
            row["within_tolerance"] = row["over_tolerance"] == 0
            row["bounded_error"] = _bounded_error(samples, stall, no_load, vf, spec.held_out_uncertainty,
                                                  tolerance, relative)
        traces[trace.id] = row
    held = [t for t in traces.values() if t["role"] == "held_out"]
    statuses = {t["bounded_error"]["status"] for t in held}
    physical_status = "synthetic" if spec.source.synthetic else next(
        state for state in ("outside", "missing_bounds", "unresolved", "within") if state in statuses)
    notes = []
    if stall <= fit_max:
        notes.append("the clamped curve predicts stall at a moving fit sample. Check the model and load range.")
    else:
        notes.append(f"stall is extrapolated: {float(stall) * lf:.6g} {SI[kind]['load']} against fit loads up to {float(fit_max) * lf:.6g}")
    if fit_min > 0:
        notes.append("no-load speed is extrapolated below the measured fit loads")
    if any(t["outside_fit_loads"] for t in held):
        notes.append("a held_out trace reaches loads outside the fit range; its error tests extrapolation")
    if spec.source.synthetic:
        notes.append("synthetic data: these numbers demonstrate the procedure and describe no real actuator")
    coverage = {"units": spec.units.model_dump(), "distinct_fit_loads": len(fit_loads),
                "fit_load_range": [float(fit_min), float(fit_max)],
                **{name: _errors(residuals, tolerance, relative) for name, residuals in groups.items()}}
    stall, no_load = float(stall) * lf, float(no_load) * vf
    design = ({"torque_n_mm": stall * 1000, "speed_deg_s": no_load * 180 / math.pi} if kind == "hinge"
              else {"force_n": stall, "speed_mm_s": no_load * 1000})
    if not all(math.isfinite(v) and v > 0 for v in (stall, no_load, *design.values())):
        raise ValueError("fit ratings are outside the supported numeric range")
    return {
        "law": {"name": "linear drive", "version": DRIVE_LAW_VERSION,
                "equation": "steady speed = no_load_speed * clamp(1 - load / stall, 0, 1)",
                "method": "ordinary least squares of speed on load over pooled fit samples; held_out traces never enter the fit"},
        "si_units": SI[kind],
        "stall_si": stall, "no_load_speed_si": no_load,
        "regression": line,
        "design_drive_fields": design,
        "held_out_tolerance_speed_si": spec.held_out_tolerance_speed * vf,
        "held_out_tolerance_pct": spec.held_out_tolerance_pct,
        "load_coverage": coverage,
        "fit_traces": {k: v for k, v in traces.items() if v["role"] == "fit"},
        "held_out_traces": {k: v for k, v in traces.items() if v["role"] == "held_out"},
        "held_out_within_tolerance": all(t["within_tolerance"] for t in held),
        "physical_evidence": {"status": physical_status, "scope": "fixed fit at held-out samples only",
                              "bounds": spec.held_out_uncertainty.model_dump() if spec.held_out_uncertainty else None},
        "notes": notes,
    }


def identity() -> dict:
    here = Path(__file__)
    return {"protocol": PROTOCOL, "python": platform.python_version(), "pydantic": pydantic.__version__,
            "source_sha256": {name: _hash(here.with_name(name).read_bytes()) for name in ("calibration.py",)}}


def _read(path: Path, limit: int) -> bytes:
    if not path.is_file():
        raise ValueError(f"expected a regular file at {path}")
    with path.open("rb") as stream:
        data = stream.read(limit + 1)
    if len(data) > limit:
        raise ValueError("calibration input exceeds size limit")
    return data


def _evidence(spec: Measurements, input_sha256: str) -> dict:
    evidence = {"status": "experimental", "engineering_verification": False,
                "calibration": identity(), "input_sha256": input_sha256,
                "measurements": spec.model_dump(), "fit": fit(spec)}
    return {"evidence": evidence, "evidence_sha256": _hash(_bytes(evidence))}


def _summary(bundle: dict, folder: Path) -> dict:
    evidence, result = bundle["evidence"], bundle["evidence"]["fit"]
    pick = ("rms_speed", "max_abs_speed", "bias_speed", "rms_speed_si", "max_abs_speed_si", "samples", "outside_fit_loads")
    return {
        "status": "experimental", "engineering_verification": False,
        "synthetic": evidence["measurements"]["source"]["synthetic"],
        "actuator": evidence["measurements"]["actuator"], "source": evidence["measurements"]["source"],
        "evidence_sha256": bundle["evidence_sha256"], "input_sha256": evidence["input_sha256"],
        "units": {"declared": evidence["measurements"]["units"], "si": result["si_units"]},
        "stall_si": result["stall_si"], "no_load_speed_si": result["no_load_speed_si"],
        "design_drive_fields": result["design_drive_fields"],
        "held_out_tolerance_speed": evidence["measurements"]["held_out_tolerance_speed"],
        "held_out_tolerance_pct": result["held_out_tolerance_pct"],
        "load_coverage": result["load_coverage"],
        "fit_error": {k: {f: v[f] for f in pick} for k, v in result["fit_traces"].items()},
        "held_out_error": {k: {f: v[f] for f in (*pick, "within_tolerance", "over_absolute", "over_percent", "bounded_error")}
                           for k, v in result["held_out_traces"].items()},
        "physical_evidence": result["physical_evidence"],
        "held_out_within_tolerance": result["held_out_within_tolerance"], "notes": result["notes"],
        "archive": str(folder / "calibration.json"), "plot": (folder / "calibration.svg").as_posix(),
    }


def render(evidence: dict) -> str:
    """Speed against load in SI: fit samples, held-out samples and the fitted line."""
    spec, result = evidence["measurements"], evidence["fit"]
    kind = spec["actuator"]["kind"]
    lf, vf = UNITS[kind]["load"][spec["units"]["load"]], UNITS[kind]["speed"][spec["units"]["speed"]]
    stall, no_load = result["stall_si"], result["no_load_speed_si"]
    points = [(t["role"], s["load"] * lf, s["speed"] * vf) for t in spec["traces"] for s in t["samples"]]
    x_max = max(stall, *(x for _, x, _ in points)) * 1.05
    y_max = max(no_load, *(y for _, _, y in points)) * 1.05

    def at(x: float, y: float) -> tuple[str, str]:
        return f"{80 + 760 * x / x_max:.2f}", f"{460 - 400 * y / y_max:.2f}"

    color = {"fit": "#2f6f9f", "held_out": "#b5452f"}
    line = " ".join(",".join(at(x, y)) for x, y in ((0, no_load), (stall, 0), (x_max, 0)))
    units = SI[kind]
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 540" role="img">',
           f'<title>{escape(spec["actuator"]["name"])}: linear drive v1 calibration</title>',
           '<desc>Measured steady speed against load with the fitted line. Experimental; not an engineering pass.</desc>',
           '<rect width="900" height="540" fill="#fafcfb"/>',
           '<g font-family="system-ui, sans-serif" font-size="15" fill="#425565">',
           '<path d="M80 60 V460 H840" fill="none" stroke="#9aa9b5"/>',
           f'<text x="460" y="505" text-anchor="middle">load ({units["load"]}), stall {stall:.4g}</text>',
           f'<text x="24" y="260" transform="rotate(-90 24 260)" text-anchor="middle">speed ({units["speed"]}), no-load {no_load:.4g}</text>',
           f'<text x="80" y="36">{"SYNTHETIC DATA. " if spec["source"]["synthetic"] else ""}Fit samples blue, held-out samples red.</text>',
           f'<polyline points="{line}" fill="none" stroke="#425565" stroke-width="2"/>']
    for role, x, y in points:
        cx, cy = at(x, y)
        svg.append(f'<circle cx="{cx}" cy="{cy}" r="4" fill="{color[role]}"/>')
    svg += ["</g>", "</svg>"]
    return "\n".join(svg) + "\n"


def run(config: Path, folder: Path) -> dict:
    folder = folder.resolve()
    if {part.casefold() for part in folder.parts} & {"build", ".history", ".git"}:
        raise ValueError("keep calibration output outside design builds and history")
    raw = _read(config, MAX_INPUT_BYTES)
    bundle = _evidence(Measurements.model_validate_json(raw), _hash(raw))
    svg = render(bundle["evidence"])
    folder.mkdir(parents=True, exist_ok=False)
    with (folder / "calibration.json").open("xb") as archive:
        archive.write(_bytes(bundle))
    with (folder / "calibration.svg").open("xb") as plot:
        plot.write(svg.encode("utf-8"))
    return _summary(bundle, folder)


def replay(folder: Path, expected: str | None = None) -> dict:
    folder = folder.resolve()
    bundle = json.loads(_read(folder / "calibration.json", 8_000_000))
    evidence = bundle["evidence"]
    digest = _hash(_bytes(evidence))
    if digest != bundle["evidence_sha256"] or (expected is not None and digest != expected):
        raise ValueError("calibration evidence digest mismatch")
    if evidence["calibration"] != identity():
        raise ValueError("calibration source or runtime differs from the archived fit")
    fresh = _evidence(Measurements.model_validate(evidence["measurements"]), evidence["input_sha256"])
    if fresh["evidence_sha256"] != digest:
        raise ValueError("fit did not reproduce")
    if _read(folder / "calibration.svg", 1_000_000) != render(evidence).encode("utf-8"):
        raise ValueError("plot differs from reproduced evidence")
    return {**_summary(fresh, folder), "reproduced": True}
