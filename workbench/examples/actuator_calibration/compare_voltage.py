"""Compare forecasts and sensor-conditioned estimates on the published motor lifts."""

import hashlib
import json
import math
from pathlib import Path
import re

import numpy as np

from alberti_physics.calibration import Measurements, fit, predict


def trial(trace):
    # The pinned importer records a single full-duty window and its mean voltage.
    match = re.search(r"mean terminal voltage ([0-9]+\.[0-9]{4}) V$", trace.note or "")
    if not match or len(trace.samples) != 1:
        raise ValueError(f"Missing full-duty trial data for {trace.id}")
    sample = trace.samples[0]
    volts = float(match[1])
    if not math.isfinite(volts) or volts <= 0 or sample.speed <= 0:
        raise ValueError("Expected powered forward motion")
    return sample.load, volts, sample.speed


def coefficients(training):
    load, volts, rpm = np.array([trial(t) for t in training]).T
    if len(np.unique(load)) < 2:
        raise ValueError("Need distinct fit loads")
    # Constant-flux DC motor at steady speed, with fixed gearing. No breakaway offset.
    motor = np.column_stack((volts, -load))
    supply = np.column_stack((np.ones_like(load), -load))
    (gain, loss), _, rank, _ = np.linalg.lstsq(motor, rpm, rcond=None)
    (open_v, droop), _, supply_rank, _ = np.linalg.lstsq(supply, volts, rcond=None)
    if rank != 2 or supply_rank != 2 or min(gain, loss, open_v) <= 0 or droop < 0:
        raise ValueError("Cannot identify a forward motor with passive supply droop")
    return dict(rpm_per_v=float(gain), rpm_per_nm=float(loss),
                intercept_v=float(open_v), droop_v_per_nm=float(droop))


def compare(spec):
    if (spec.actuator.kind, spec.units.load, spec.units.speed) != ("hinge", "N m", "rpm"):
        raise ValueError("Expected torque in N m and speed in rpm")
    training = [t for t in spec.traces if t.role == "fit"]
    model = coefficients(training)
    baseline = fit(spec)
    rows = []
    for trace in spec.traces:
        if trace.role != "held_out":
            continue
        load, volts, rpm = trial(trace)
        forecast_v = model["intercept_v"] - model["droop_v_per_nm"] * load
        if forecast_v <= 0:
            raise ValueError("Supply estimate outside powered operating range")
        loss = model["rpm_per_nm"] * load
        speed = predict(load, baseline["stall_si"], baseline["no_load_speed_si"])
        rows.append(dict(
            id=trace.id, load_nm=load, measured_v=volts, forecast_v=forecast_v,
            measured_rpm=rpm, baseline_rpm=math.degrees(speed) / 6,
            forecast_rpm=max(0.0, model["rpm_per_v"] * forecast_v - loss),
            sensor_conditioned_rpm=max(0.0, model["rpm_per_v"] * volts - loss),
        ))
    summary = {}
    for key in ("baseline_rpm", "forecast_rpm", "sensor_conditioned_rpm"):
        errors = [r[key] - r["measured_rpm"] for r in rows]
        summary[key] = dict(
            rms_rpm=math.sqrt(math.fsum(e**2 for e in errors) / len(rows)),
            bias_rpm=math.fsum(errors) / len(rows),
            max_abs_rpm=max(map(abs, errors)),
            misses_over_10_pct=sum(abs(e) > 0.1 * r["measured_rpm"]
                                   for e, r in zip(errors, rows, strict=True)),
            misses_over_tolerance=sum(abs(e) > spec.held_out_tolerance_speed for e in errors),
        )
    return dict(motor=spec.actuator.name, fit_count=len(training), held_out_count=len(rows),
                tolerance_rpm=spec.held_out_tolerance_speed, coefficients=model, summary=summary,
                held_out=rows)


if __name__ == "__main__":
    motors = {}
    for name in ("A", "B"):
        raw = Path(__file__).with_name(f"motor_{name}.json").read_bytes()
        motors[name] = compare(Measurements.model_validate_json(raw))
        motors[name]["input_sha256"] = hashlib.sha256(raw).hexdigest()
    print(json.dumps(dict(engineering_verification=False, motors=motors,
                          source="https://doi.org/10.17632/2rkpsss6fd.2",
                          sensor_conditioned_uses_held_out_voltage=True),
                     indent=2, allow_nan=False))
