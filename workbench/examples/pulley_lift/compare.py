"""Score the production slider against encoder-inferred travel at 90% duty."""
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
from statistics import mean


def fit(rows):
    # With two distinct torques the least-squares line joins their two mean speeds.
    low, high = (mean(r["rpm"] for r in rows if r["mass_kg"] == kg) for kg in (1, 2))
    free = 2 * low - high
    if not low > high > 0:
        raise ValueError("Expected falling speed with load")
    return dict(speed=free * math.tau * 6.1 / 60, effort=9.81 * free / (low - high))


def score(samples, travel, hz):
    errors = []
    for time, measured in samples:
        tick = time * hz
        i = math.floor(tick)
        if not 0 <= i < len(travel) - 1:
            raise ValueError("Sample beyond simulation")
        errors.append(travel[i] + (tick - i) * (travel[i+1] - travel[i]) - measured)
    return dict(rms_mm=math.sqrt(mean(e*e for e in errors)), endpoint_error_mm=errors[-1],
                absolute_endpoint_pct=100 * abs(errors[-1]) / samples[-1][1])


def simulate(drives):
    command = ["vp", "exec", "node"] if shutil.which("vp") else ["node"]
    return json.loads(subprocess.check_output(
        [*command, "packages/workbench-viewer/src/pulleyBench.ts", json.dumps(drives)],
        cwd=Path(__file__).resolve().parents[3], timeout=90))


def summarize(trials):
    summary = {}
    for hz in (240, 480):
        errors = [t["scores"][hz]["absolute_endpoint_pct"] for t in trials]
        summary[hz] = dict(mean_abs_endpoint_pct=mean(errors), max_abs_endpoint_pct=max(errors),
                           over_10_pct=sum(e > 10 for e in errors),
                           mean_trace_rms_mm=mean(t["scores"][hz]["rms_mm"] for t in trials))
    return summary


def load_data(name, expected):
    # Recreate the extractor's serialization after checkout or JSON formatting.
    data = json.loads(Path(__file__).with_name(name).read_bytes())
    if hashlib.sha256(json.dumps(data, allow_nan=False).encode()).hexdigest() != expected:
        raise ValueError("Unexpected pulley data, regenerate from the pinned workbook")
    return data | dict(data_sha256=expected)


def compare():
    data = load_data("pulley.json", "149d13ed7a019485b205115ce42ee4240cc49e9abcd1a82309429cf96a9cd958")
    motors = data["motors"]
    drives = [fit(motors[key]) for key in ("A", "B")]
    predictions = simulate(drives)
    trials = []
    for motor, curves in zip(("A", "B"), predictions, strict=True):
        for r in motors[motor]:
            kg = r["mass_kg"]
            if kg <= 2:
                continue
            samples = r["samples"]
            scores = {hz: score(samples, curves[kg-3][str(hz)], hz) for hz in (240, 480)}
            trials.append(dict(id=r["id"], mass_kg=kg, measured_payout_mm=samples[-1][1], scores=scores))
    return dict(source=data["source"], workbook_sha256=data["sha256"],
                data_sha256=data["data_sha256"], engineering_verification=False,
                observable="encoder-inferred cable travel", drives_mm_s_and_n=drives,
                fit_count=sum(map(len, motors.values()))-len(trials), held_out_count=len(trials),
                summary=summarize(trials), trials=trials)


if __name__ == "__main__":
    print(json.dumps(compare(), allow_nan=False, indent=2))
