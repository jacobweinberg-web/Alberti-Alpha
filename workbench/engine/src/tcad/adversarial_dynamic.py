"""Mounted mechanism experiments against simple gravitational load thresholds."""

from functools import lru_cache
import json
import math
from random import Random
import shutil
import subprocess
import sys

from tcad.lift import _VIEWER, _stop

FAMILIES = ("slide_speed", "hinge_hold")
_BATCH = 36


def _inputs(family, index, seed, defect):
    rng = Random(f"{family}/{seed}/{index}")
    mass = rng.randint(30, 180)
    length = rng.randint(35, 90)
    weight = mass * 0.00981
    data = dict(family=family, mass_g=mass, length_mm=length)
    if family == "slide_speed":
        # Linear drive at equilibrium: v/v0 = 1 - weight/stall.
        ratio = rng.uniform(0.60, 0.80) if defect else rng.uniform(0.25, 0.40)
        data.update(speed_mm_s=rng.randint(90, 220), effort_n=weight / ratio)
    elif family == "hinge_hold":
        # The horizontal arm starts at rest with gravity acting at half its length.
        ratio = rng.uniform(0.4, 0.85) if defect else rng.uniform(1.1, 1.6)
        data.update(friction_n_mm=weight * length / 2 * ratio)
    else:
        raise ValueError(f"Unknown dynamic family {family}")
    return data


@lru_cache(maxsize=4)
def _batch(family, start, seed):
    # Cache a failed launch too, so a missing runtime or timeout costs one attempt per batch.
    try:
        return _run(family, start, seed)
    except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as exc:
        return f"{type(exc).__name__}: {exc}"


def _run(family, start, seed):
    cases = [_inputs(family, i, seed, fault) for i in range(start, start + _BATCH) for fault in (False, True)]
    command = ["vp", "exec", "node"] if shutil.which("vp") else ["node"]
    process = subprocess.Popen([*command, "adversarial.ts"], cwd=_VIEWER, stdin=subprocess.PIPE,
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, start_new_session=sys.platform != "win32")
    try:
        stdout, stderr = process.communicate(json.dumps(cases).encode(), timeout=60)
    except subprocess.TimeoutExpired:
        _stop(process)
        raise
    if process.returncode:
        raise RuntimeError(stderr.decode(errors="replace")[:400])
    results = json.loads(stdout)
    if len(results) != len(cases):
        raise ValueError("Incomplete dynamics batch")
    return results


def evaluate(family: str, index: int, seed: int, defect: bool) -> tuple[str, str, dict]:
    data = _inputs(family, index, seed, defect)
    batch, offset = divmod(index, _BATCH)
    results = _batch(family, batch * _BATCH, seed)
    if isinstance(results, str):
        return "error", results, data
    values = results[2 * offset + int(defect)]
    if len(values) != 2 or not all(math.isfinite(v) for v in values):
        raise ValueError("Invalid dynamics measurements")
    if family == "slide_speed":
        speed = data["speed_mm_s"]
        expected = speed * (1 - data["mass_g"] * 0.00981 / data["effort_n"])
        data.update(analytic_mm_s=expected, minimum_mm_s=speed / 2)
        passed = [v >= speed / 2 for v in values]
        units = "mm/s"
        plausible = all(abs(v - expected) <= speed * 0.01 for v in values)
    else:
        data.update(gravity_n_mm=data["mass_g"] * 0.00981 * data["length_mm"] / 2, max_drop_deg=1)
        passed = [abs(v) <= 1 for v in values]
        units = "deg"
        plausible = all(-45.1 <= v <= 0.1 for v in values)
    detail = f"240/480 Hz: {values[0]:.6g}/{values[1]:.6g} {units}"
    if not plausible or passed[0] != passed[1]:
        return "error", f"Implausible or conflicting measurements at {detail}", data
    return ("pass" if passed[0] else "fail"), detail, data
