"""Compare one independently recorded cup trace with two archived TCAD runs."""

import argparse
import hashlib
import json
import math
import re
import sys
from pathlib import Path


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("Expected a finite number. Missing observations cannot be scored.")
    return value


def evaluate(trace, samples, hz, dx, dt):
    # The worker records the first step at 1/hz. The rest pose is exactly zero rise.
    positions = [0.0] + [number(x) / 1000 for x in trace]
    last = len(trace)

    def predict(t):
        tick = min(last, max(0, t * hz))
        index = int(tick)
        return positions[index] + (tick - index) * (positions[min(index + 1, last)] - positions[index])

    rows = []
    for t, rise in samples:
        # Vertex extrema include reversals inside the timestamp uncertainty window.
        lo = max(0.0, t - dt)
        hi = min(last / hz, t + dt)
        envelope = [predict(lo), predict(hi), *positions[math.ceil(lo * hz): math.floor(hi * hz) + 1]]
        predicted = predict(t)
        residual = predicted - rise
        excess = max(0.0, min(envelope) - rise - dx, rise - max(envelope) - dx)
        rows.append(dict(t_s=t, rise_m=rise, predicted_m=predicted, residual_m=residual,
                         excess_m=excess))
    errors = [row["residual_m"] for row in rows]
    return dict(hz=hz, iterations=8, bias_m=math.fsum(errors) / len(errors),
                rmse_m=math.sqrt(math.fsum(x*x for x in errors) / len(errors)),
                max_abs_m=max(map(abs, errors)),
                outside_bounds=sum(row["excess_m"] > 1e-12 for row in rows), samples=rows)


def compare(archive, trial):
    if archive["schema"] != "tcad.accuracy/1" or archive["errors"] != []:
        raise ValueError("Expected a complete tcad.accuracy/1 sweep")
    pin = trial["model_sha256"]
    if not re.fullmatch("[0-9a-f]{64}", pin) or pin != archive["model_sha256"]:
        raise ValueError("Model hash mismatch")
    if trial["source"] not in ("measured", "synthetic"):
        raise ValueError("Set source to measured or synthetic")
    duration = {"arm_cycle": 0.5, "arm_hold": 1.5}[trial["scenario"]]
    metadata = {key: trial[key] for key in ("trial", "setup", "instrument", "raw_recording")}
    if not all(isinstance(v, str) and v.strip() for v in metadata.values()):
        raise ValueError("Provide trial ID, setup, instrument and raw recording reference")
    metre = {"m": 1, "mm": 0.001}[trial["length_unit"]]
    second = {"s": 1, "ms": 0.001}[trial["time_unit"]]
    trigger = number(trial["trigger_time"])
    dx = number(trial["rise_uncertainty"]) * metre
    dt = number(trial["time_uncertainty"]) * second
    if dx <= 0 or not 0 < dt < duration:
        raise ValueError("Specify positive rise and timing uncertainties shorter than the trial")
    raw = trial["samples"]
    if not isinstance(raw, list) or not 3 <= len(raw) <= 10000:
        raise ValueError("Expected a trigger sample and 2 to 9999 subsequent observations")
    if number(raw[0]["time"]) != trigger:
        raise ValueError("First sample must mark the independent drive trigger")
    start = number(raw[0]["height"])
    samples = []
    previous = 0
    for row in raw[1:]:
        t = number((number(row["time"]) - trigger) * second)
        rise = number((number(row["height"]) - start) * metre)
        if not previous < t <= duration + 1e-12:
            raise ValueError("Observations must increase strictly within the scenario")
        previous = t
        samples.append((min(t, duration), rise))
    if duration - previous > dt:
        raise ValueError("Trace ends before the scenario finishes")
    comparisons = []
    for hz in (240, 480):
        traces = [r["rise_mm"] for r in archive["armTraces"] if r["name"] == trial["scenario"]
                  and r["solverIterations"] == 8 and r["stepHz"] == hz]
        if len(traces) != 1 or not isinstance(traces[0], list) or len(traces[0]) != duration * hz:
            raise ValueError(f"Expected exactly one complete {hz} Hz trace")
        comparisons.append(evaluate(traces[0], samples, hz, dx, dt))
    return dict(schema="tcad.arm-comparison/1", engineering_verification=False, **metadata,
                source=trial["source"], scenario=trial["scenario"], model_sha256=pin,
                rise_uncertainty_m=dx, time_uncertainty_s=dt, comparisons=comparisons)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("trial", type=Path)
    args = parser.parse_args()
    try:
        archive, trial = args.archive.read_bytes(), args.trial.read_bytes()
        result = compare(json.loads(archive), json.loads(trial))
        result.update(archive_sha256=hashlib.sha256(archive).hexdigest(),
                      trial_sha256=hashlib.sha256(trial).hexdigest())
        print(json.dumps(result, indent=2, allow_nan=False))
    except (ValueError, TypeError, OSError, KeyError, OverflowError) as exc:
        parser.error(str(exc))
    return int(any(r["outside_bounds"] for r in result["comparisons"]))


if __name__ == "__main__":
    sys.exit(main())
