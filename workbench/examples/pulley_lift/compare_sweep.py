"""Compare calibration policies at 80% PWM and repeat the heavy-load check at 50%."""
import argparse
import json
import math
from pathlib import Path
from statistics import mean

from alberti_physics.calibration import Measurements, fit, predict
from compare import load_data, score, simulate, summarize

RADIUS_M = 0.0061
TORQUE_PER_KG = 9.81 * RADIUS_M
DATA = "e681b1bc7454c632cad942bc0c57f8e61f9bb5027b9a0a3d85df3731c562d759"
ENCODER_HZ = 100_000  # E6B2-CWZ6C nominal response, assuming the published x1 counter setup.


def measurements(motor, rows, duty):
    pwm = {"50": 127, "80": 204}[duty]
    return Measurements.model_validate(dict(
        protocol="alberti.calibration/1",
        actuator=dict(kind="hinge", name=f"A58-555-1280 motor {motor}",
                      conditions=f"{duty}% PWM ({pwm}/255), clockwise lift, nominal 12 V, 6.1 mm pulley arm"),
        source=dict(synthetic=False, recorded="published 2021, trial dates unknown",
                    description="dos Reis, Couto and Morandin Junior, doi:10.17632/2rkpsss6fd.2, CC BY 4.0. "
                                "StepLoaded, mean 0.50 to 1.25 s. IDs give motor, header column and row.",
                    instrument="Arduino Mega 2560, encoder velocity at 100 Hz. Counts exceed the encoder "
                               "response specification under x1 counting in some trials. Scale unverified."),
        units=dict(load="N m", speed="rpm"), held_out_tolerance_speed=40, held_out_tolerance_pct=10,
        traces=[dict(id=r["id"], role=r["role"],
                     samples=[dict(load=r["mass_kg"] * TORQUE_PER_KG, speed=r["rpm"])]) for r in rows],
    ))


def shared_slope(target, adjacent):
    # Center within each duty so a different intercept cannot masquerade as torque loss.
    xy, xx = [], []
    for group in (target, adjacent):
        x = mean(r["mass_kg"] for r in group)
        y = mean(r["rpm"] for r in group)
        xy.extend((r["mass_kg"] - x) * (r["rpm"] - y) for r in group)
        xx.extend((r["mass_kg"] - x)**2 for r in group)
    slope = math.fsum(xy) / math.fsum(xx)
    free = mean(r["rpm"] - slope * r["mass_kg"] for r in target)
    if slope >= 0 or free <= 0:
        raise ValueError("Nonphysical shared fit")
    return dict(no_load_speed_si=free * math.pi / 30, stall_si=-free * TORQUE_PER_KG / slope)


def ratings(motor, groups, duty):
    rows = groups[duty]
    models = dict(full_range=fit(measurements(motor, rows, duty)))
    if duty == "80":
        light = [r for r in rows if r["role"] == "fit" and r["mass_kg"] <= 2]
        supplemental = groups["70"]
        if any(r["role"] != "fit" or r["mass_kg"] > 2 for r in supplemental):
            raise ValueError("Expected only supplemental light training trials")
        checks = [r for r in rows if r["role"] == "held_out"]
        models.update(light=fit(measurements(motor, light + checks, duty)),
                      shared=shared_slope(light, supplemental))
    return {name: dict(speed=m["no_load_speed_si"] * RADIUS_M * 1000,
                       effort=m["stall_si"] / RADIUS_M) for name, m in models.items()}


def speed_errors(rows):
    errors = [r["predicted_rpm"] - r["measured_rpm"] for r in rows]
    return dict(n=len(rows), rms_rpm=math.sqrt(mean(e*e for e in errors)), bias_rpm=mean(errors),
                max_abs_rpm=max(map(abs, errors)), over_40_rpm=sum(abs(e) > 40 for e in errors),
                over_10_pct=sum(abs(e) > r["measured_rpm"] * 0.1 for e, r in zip(errors, rows, strict=True)))


def evaluate(motors, duty):
    fits = {m: ratings(m, motors[m], duty) for m in ("A", "B")}
    results = {}
    for policy in fits["A"]:
        drives = [fits[m][policy] for m in ("A", "B")]
        curves = simulate(drives)
        trials = []
        for m, drive, paths in zip(("A", "B"), drives, curves, strict=True):
            for r in motors[m][duty]:
                if r["role"] != "held_out":
                    continue
                kg = r["mass_kg"]
                rpm = predict(kg * 9.81, drive["effort"], drive["speed"]) * 60 / (math.tau * RADIUS_M * 1000)
                row = dict(id=r["id"], motor=m, mass_kg=kg, measured_rpm=r["rpm"], predicted_rpm=rpm)
                if kg >= 3:
                    samples = [(us / 1e6, c * math.tau * RADIUS_M * 1000 / (1800 * 17))
                               for us, c in zip(r["time_us"], r["counts"], strict=True)]
                    row["measured_payout_mm"] = samples[-1][1]
                    row["scores"] = {hz: score(samples, paths[kg-3][str(hz)], hz) for hz in (240, 480)}
                    # A speed fit after startup cannot reveal excess travel during spin-up.
                    for hz, scores in row["scores"].items():
                        early = score(samples[:20], paths[kg-3][str(hz)], hz)["endpoint_error_mm"]
                        scores.update(error_at_sample_20_mm=early,
                                      subsequent_error_mm=scores["endpoint_error_mm"] - early)
                trials.append(row)
        heavy = [t for t in trials if t["mass_kg"] >= 3]
        per_motor = {}
        for motor in ("A", "B"):
            subset = [t for t in heavy if t["motor"] == motor]
            per_motor[motor] = dict(speed=speed_errors(subset), encoder_travel=summarize(subset))
        results[policy] = dict(drives_mm_s_and_n=dict(zip(("A", "B"), drives, strict=True)),
                               heavy_by_motor=per_motor,
                               heavy_speed=speed_errors(heavy), all_speed=speed_errors(trials),
                               heavy_encoder_travel=summarize(heavy), trials=trials)
    return results


def compare():
    data = load_data("sweep.json", DATA)
    motors = data["motors"]
    screen = {}
    for duty in ("50", "70", "80"):
        rows = [r for groups in motors.values() for r in groups[duty]]
        screen[duty] = dict(trials=len(rows), fit=sum(r["role"] == "fit" for r in rows),
                            over_limit=[r["id"] for r in rows if r["peak_counts_per_s"] > ENCODER_HZ])
    return dict(source=data["source"], workbook_sha256=data["sha256"], data_sha256=data["data_sha256"],
                engineering_verification=False,
                split="First floor(n/2) per motor and load at 50% and 80% is fit. 70% light trials only assist shared.",
                encoder_screen=dict(x1_limit_hz=ENCODER_HZ, by_duty=screen,
                                    scope="Interval mean count rates. Encoder-derived speed and payout scale unverified."),
                results=evaluate(motors, "80"), lower_duty=evaluate(motors, "50"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inputs", type=Path, help="write full-range calibration inputs to a new directory")
    args = parser.parse_args()
    if args.inputs:
        data = load_data("sweep.json", DATA)
        args.inputs.mkdir(exist_ok=False, parents=True)
        for motor in ("A", "B"):
            for duty in ("50", "80"):
                spec = measurements(motor, data["motors"][motor][duty], duty)
                (args.inputs / f"motor_{motor}_{duty}.json").write_text(
                    spec.model_dump_json(indent=2, exclude_none=True) + "\n", encoding="utf8", newline="\n")
    else:
        print(json.dumps(compare(), allow_nan=False, indent=2))
