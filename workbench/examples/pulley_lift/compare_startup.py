"""Retrospective startup diagnostics on the same held-out lifts as compare_sweep."""
import json
import math
from statistics import mean

import numpy as np
from scipy.optimize import least_squares

from alberti_physics.startup import lift_step
from compare import load_data, score, simulate
from compare_sweep import DATA, RADIUS_M, ratings

STARTUP = "85896fc75a943a293eaf311fb0860f689fa0c34e09b7847b2310ef95a4ddfe6c"
MM_PER_COUNT = 1000 * RADIUS_M * math.tau / (1800 * 17)
GROUPS = [(d, kg) for d in ("50", "80") for kg in (3, 4)]


def samples(r):
    return [(t * 1e-6, c * MM_PER_COUNT) for t, c in zip(r["time_us"], r["counts"], strict=True)]


def trajectory(t, drive, kg, reflected, pickup=0.0):
    return lift_step(t, stall_n=drive["effort"], free_m_s=drive["speed"] / 1000, payload_kg=kg,
                     inertia_kg_m2=reflected * RADIUS_M**2, radius_m=RADIUS_M, pickup_s=pickup)


def identify(drives, training, release):
    # One physical rotor per motor, shared across masses and commands. The optional
    # release event belongs to a fixture condition and is never fitted per test run.
    points = [np.asarray(training[key]).T for key in GROUPS]
    end = [min(t[19::20]) for t, _ in points]

    def residual(x):
        errors = []
        for i, ((duty, kg), (t, mm)) in enumerate(zip(GROUPS, points, strict=True)):
            path = trajectory(t, drives[duty], kg, x[0], x[i+1] if release else 0)
            errors.append(1000 * path.payout_m - mm)
        return np.concatenate(errors)

    # Multi-start avoids relying on one side of the discontinuous pickup velocity.
    candidates = []
    for fraction in ([0.2, 0.5, 0.8] if release else [0]):
        seed = [mean(kg for _, kg in GROUPS)]
        if release:
            seed.extend(fraction * t for t in end)
        fit = least_squares(residual, seed, bounds=(0, [np.inf] + (end if release else [])), x_scale="jac")
        if fit.success and np.isfinite(fit.cost):
            candidates.append(fit)
    if not candidates:
        raise ValueError("Startup identification failed")
    best = min(candidates, key=lambda fit: fit.cost)
    mass = 0.0 if best.active_mask[0] == -1 else float(best.x[0])
    if release and mass == 0:
        raise ValueError("Pickup is not identifiable with zero rotating inertia")
    result = dict(reflected_kg=mass, effective_inertia_kg_m2=mass * RADIUS_M**2,
                  training_rms_mm=float(np.sqrt(np.mean(best.fun**2))), inertia_at_zero=bool(best.active_mask[0]))
    if release:
        events = {}
        for i, (duty, kg) in enumerate(GROUPS, 1):
            time = float(best.x[i])
            path = trajectory([time], drives[duty], kg, mass, time)
            events[f"{duty}-{kg}"] = dict(time_s=time, inferred_takeup_mm=path.takeup_m * 1000,
                                          loss_j=path.pickup_loss_j, at_window_limit=bool(best.active_mask[i]))
        result["events"] = events
    return result


def summarize(rows):
    return dict(trials=len(rows),
                mean_abs_sample_20_mm=mean(abs(r["error_at_sample_20_mm"]) for r in rows),
                mean_trace_rms_mm=mean(r["rms_mm"] for r in rows),
                mean_abs_endpoint_pct=mean(r["absolute_endpoint_pct"] for r in rows),
                over_10_pct=sum(1 for r in rows if r["absolute_endpoint_pct"] > 10))


def compare():
    data = load_data("sweep.json", DATA)
    raw = load_data("startup.json", STARTUP)
    if data["sha256"] != raw["sha256"]:
        raise ValueError("Training and evaluation workbooks differ")
    fits, drives = {}, {}
    for m, blocks in data["motors"].items():
        drives[m] = {d: ratings(m, blocks, d)["full_range"] for d in ("50", "80")}
        lookup = {r["id"]: r for r in raw["motors"][m]}
        training = {}
        for d, kg in GROUPS:
            rows = [lookup.pop(r["id"]) for r in blocks[d] if r["role"] == "fit" and r["mass_kg"] == kg]
            if not rows or any(len(r["counts"]) != 20 for r in rows):
                raise ValueError("Incomplete training window")
            training[d, kg] = [sample for r in rows for sample in samples(r)]
        if lookup:
            raise ValueError("Unassigned training data")
        fits[m] = dict(taut=identify(drives[m], training, False), pickup=identify(drives[m], training, True))

    results = {}
    for duty in ("50", "80"):
        nominal = [drives[m][duty] for m in ("A", "B")]
        original = simulate(nominal)
        # Isolate the added inertia by applying the pickup fit's rotor with
        # the mass already engaged. The independent taut fit can reach zero.
        coupled = simulate([drives[m][duty] | dict(reflectedKg=fits[m]["pickup"]["reflected_kg"])
                            for m in ("A", "B")])
        rates = {}
        for hz in (240, 480):
            time = np.arange(hz + 3) / hz
            numerical = {}
            trials = []
            for i, m in enumerate(("A", "B")):
                for kg in (3, 4):
                    drive = nominal[i]
                    pickup = fits[m]["pickup"]
                    gap = pickup["events"][f"{duty}-{kg}"]["time_s"]
                    candidate = trajectory(time, drive, kg, pickup["reflected_kg"], gap)
                    exact = trajectory(time, drive, kg, pickup["reflected_kg"])
                    taut = trajectory(time, drive, kg, fits[m]["taut"]["reflected_kg"])
                    rapier = coupled[i][kg-3][str(hz)]
                    numerical[f"{m}-{kg}"] = float(np.max(abs(rapier - 1000 * exact.payout_m)))
                    paths = dict(original=original[i][kg-3][str(hz)], inertia_rapier=rapier,
                                 inertia_exact=1000 * exact.payout_m, taut_fit=1000 * taut.payout_m,
                                 pickup=1000 * candidate.payout_m,
                                 no_rotor=1000 * trajectory(time, drive, kg, 0).payout_m)
                    for row in data["motors"][m][duty]:
                        if row["role"] != "held_out" or row["mass_kg"] != kg:
                            continue
                        measured = samples(row)
                        scores = {name: score(measured, path, hz) | dict(
                            error_at_sample_20_mm=score(measured[:20], path, hz)["endpoint_error_mm"])
                            for name, path in paths.items()}
                        trials.append(dict(id=row["id"], motor=m, mass_kg=kg, scores=scores))
            summary = {g: {k: summarize([t["scores"][k] for t in trials if g == "all" or t["motor"] == g])
                           for k in trials[0]["scores"]} for g in ("A", "B", "all")}
            rates[hz] = dict(inertia_max_solver_error_mm=numerical, summary=summary, trials=trials)
        results[duty] = rates
    return dict(source=data["source"], workbook_sha256=data["sha256"], sweep_sha256=DATA,
                startup_sha256=STARTUP, engineering_verification=False,
                observable="encoder-inferred winding only, scale unresolved",
                scope="Retrospective. Neither physical slack nor payload height was measured.",
                fits=fits, results=results)


if __name__ == "__main__":
    print(json.dumps(compare(), indent=2, allow_nan=False))
