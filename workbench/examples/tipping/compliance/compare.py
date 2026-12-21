"""Fixed interface sensitivity study on all free rocking histories in BED 92."""

import argparse
import csv
import hashlib
import io
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from math import acos, atan, cos, degrees, hypot, sin, sqrt
from pathlib import Path
from statistics import mean, median

from scipy.integrate import quad

from alberti_physics.compliance import swing
from alberti_physics.rocking import free_swing

CSV = Path(__file__).resolve().parents[1] / "rocking_peaks.csv"
SHA256 = "342e8304ec52cdd0170ee29a24b729f9c4ebe803954f237a238448e2fe5b8d92"
CASES = {f"k{k}_d{d}": dict(stiffness_n_m3=k*1e9, damping_ratio=d/100)
         for k in (15, 100) for d in (1, 10)}


def rigid(width_m, height_m, angle_rad):
    """Sharp edges. Conserve energy on each arc and angular momentum at contact."""
    a = abs(angle_rad)
    alpha = atan(width_m / height_m)
    if not 0 < a < alpha:
        raise ValueError("Expected a restoring tilt")
    radius = hypot(width_m, height_m) / 2
    p = sqrt(3 * 9.81 / (4 * radius))
    retained = 1 - 1.5 * sin(alpha)**2
    peak = alpha - acos(cos(alpha) + retained**2 * (cos(alpha - a) - cos(alpha)))

    def arc(limit):
        # theta = limit - x^2 removes the turning point singularity.
        def dt(x):
            half = x*x/2
            return x / (p * sqrt(sin(alpha - limit + half) * sin(half)))
        return quad(dt, 0, sqrt(limit), epsabs=1e-12)[0]

    first = arc(a)
    return dict(status="complete", peak_deg=degrees(peak), duration_s=first + arc(peak),
                new_edge_contact_s=first, energy_loss_fraction=1-retained**2)


def trial(args):
    row, refine, arms = args
    m, width, height, length, a = (float(row[key]) for key in
                                  ("mass_kg", "width_m", "height_m", "length_m", "first_rad"))
    models = dict(rigid=rigid(width, height, a) if arms is None else
                  free_swing(width_m=width, height_m=height, angle_rad=abs(a),
                             initial_arm_m=arms[0], opposite_arm_m=arms[1]))
    for name, settings in CASES.items():
        def run(**options):
            try:
                return swing(m, width, length, height, a, arms_m=arms, **settings, **options)
            except (ValueError, ArithmeticError, RuntimeError) as error:
                return dict(status="refused", detail=str(error))
        models[name] = run()
        if refine:
            models[name + "_fine"] = run(tolerance=1e-8)
    measured = degrees(abs(float(row["second_rad"])))
    seconds = (int(row["second_frame"]) - int(row["first_frame"])) / 145
    for obs in models.values():
        if obs["status"] == "complete":
            obs["peak_error_deg"] = obs["peak_deg"] - measured
            obs["duration_error_ms"] = 1000 * (obs["duration_s"] - seconds)
    return dict(test=row["test"], start_deg=degrees(abs(a)), measured_deg=measured,
                measured_s=seconds, arms_m=arms, models=models)


def summary(rows, name):
    pairs = [(r["start_deg"], r["models"][name]) for r in rows if r["models"][name]["status"] == "complete"]
    result = dict(complete=len(pairs), incomplete=len(rows) - len(pairs))
    if not pairs:
        return result
    values = [p for _, p in pairs]
    result["larger_opposite"] = sum(p["peak_deg"] > start for start, p in pairs)
    for key in ("peak_error_deg", "duration_error_ms"):
        errors = [p[key] for p in values]
        result[key] = dict(rms=sqrt(mean(e*e for e in errors)), bias=mean(errors))
    if name != "rigid":
        result.update(
            median_transfer_ms=median(p["transfer_ms"] for p in values),
            gaps=sum(bool(p["transfer_ms"] < 0) for p in values),
            max_indentation_mm=max(p["max_indentation_mm"] for p in values),
            max_relative_energy_residual=max(abs(p["energy_residual_fraction"]) for p in values),
            median_normal_loss_fraction=median(p["normal_loss_j"]/p["initial_energy_j"] for p in values),
            median_slip_loss_fraction=median(p["slip_loss_j"]/p["initial_energy_j"] for p in values),
        )
    return result


def paired_control(rows, name):
    pairs = [(r["models"]["rigid"], r["models"][name]) for r in rows]
    common = [(a, b) for a, b in pairs if a["status"] == b["status"] == "complete"]
    result = dict(paired=len(common),
                  recovered=[r["test"] for r, (a, b) in zip(rows, pairs, strict=True)
                             if a["status"] != "complete" and b["status"] == "complete"],
                  lost=[r["test"] for r, (a, b) in zip(rows, pairs, strict=True)
                        if a["status"] == "complete" and b["status"] != "complete"])
    if common:
        for key in ("peak_error_deg", "duration_error_ms"):
            result[key] = dict(rigid_rms=sqrt(mean(a[key]**2 for a, b in common)),
                               compliant_rms=sqrt(mean(b[key]**2 for a, b in common)))
    return result


def convergence(rows, name):
    pairs = [(r["models"][name], r["models"][name + "_fine"]) for r in rows]
    matched = [(a, b) for a, b in pairs if a["status"] == b["status"] == "complete"]
    fields = ("peak_deg", "duration_s", "new_edge_contact_s", "transfer_ms", "max_indentation_mm")
    return dict(paired=len(matched), status_changes=sum(a["status"] != b["status"] for a, b in pairs),
                max_change={key: max((abs(a[key] - b[key]) for a, b in matched), default=None)
                            for key in fields})


def compare(workers=1, refine=False, arms=False):
    table = CSV.read_text(encoding="ascii")
    if hashlib.sha256(table.encode()).hexdigest() != SHA256:
        raise ValueError("Input differs from the pinned BED 92 excerpt")
    estimates = {}
    if arms:
        sys.path.insert(0, str(CSV.parent))
        from compare_arms import load_table, prepare, TABLE_SHA256
        from compare_rocking import observations
        arcs = load_table(None)
        estimates = {t["test"]: tuple(x/1000 for x in prepare(t, arcs, 1)["arms_mm"]) for t in observations()}
    jobs = [(row, refine, estimates[row["test"]] if arms else None) for row in csv.DictReader(io.StringIO(table))]
    if workers == 1:
        rows = list(map(trial, jobs))
    else:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            rows = list(pool.map(trial, jobs))
    results = {name: summary(rows, name) for name in rows[0]["models"]}
    return dict(engineering_verification=False, source="https://doi.org/10.60756/uminho-jh25",
                study="https://doi.org/10.1007/s10518-025-02224-8",
                interface="https://doi.org/10.1016/j.conbuildmat.2023.130880",
                csv_lf_sha256=SHA256, duplicate=["BlockGroup_1_n7", "BlockGroup_1_n13"],
                arcs_sha256=TABLE_SHA256 if arms else None, cases=CASES, summary=results,
                paired={name: paired_control(rows, name) for name in CASES},
                convergence={name: convergence(rows, name) for name in CASES} if refine else None,
                trials=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, choices=range(1, 9), default=1)
    parser.add_argument("--refine", action="store_true", help="also tighten integrator tolerances tenfold")
    parser.add_argument("--arms", action="store_true", help="use first-peak effective supports in every model")
    print(json.dumps(compare(**vars(parser.parse_args())), indent=2, allow_nan=False))
