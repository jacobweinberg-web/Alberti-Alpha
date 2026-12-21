"""Predict vertical follower travel from angular encoder data on 20 physical cams."""
import argparse
import hashlib
import io
import json
import math
from pathlib import Path
from statistics import mean
import zipfile

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d

from alberti_physics.follower import contact_travel, cycloidal, follower_travel

REVISION = "5b6285493bf00c14dddd19a520fe947615290ed7"
DATA_SHA256 = "8a641ef9258f271223b4460cc7fc77c70e9a3134310eff7b646beb2a34e08674"
SOURCE = f"https://github.com/wannesdegroote/cam-follower-dataset/tree/{REVISION}"
ROOT = f"cam-follower-dataset-{REVISION}/Dataset/"
RATES = (240, 480, 960)
HARMONICS = 12
GUIDE = dict(friction_n=0.5, damping_ns_m=12)
# One fixed encoder bandwidth for all rates. At the coarsest Nyquist
# frequency the centred Gaussian's amplitude response is exp(-1/2).
SIGMA_S = 1 / (math.tau * 120)


def verify(book):
    digest = hashlib.sha256()
    files = ["parameters.csv", *(f"experiments/exp{i}.csv" for i in range(1, 1601))]
    for name in files:
        entry = book.getinfo(ROOT + name)
        if entry.file_size > 4_000_000:
            raise ValueError("Unexpected cam recording size")
        digest.update(hashlib.sha256(book.read(entry)).digest())
    if digest.hexdigest() != DATA_SHA256:
        raise ValueError("Expected the original Ghent cam measurements")


def measurements(book, number):
    src = io.BytesIO(book.read(ROOT + f"experiments/exp{number}.csv"))
    # The archive stores variables by row. Exclude derived rates, reported
    # nominal motion and processed detachment labels from both fit and test.
    t, angle, travel = (np.loadtxt(io.BytesIO(line), delimiter=",")
                        for i, line in enumerate(src) if i in (0, 1, 4))
    if (not np.isfinite([t, angle, travel]).all() or np.any(np.diff(t) < 0)
            or t[0] != 0 or t[-1] <= 0):
        raise ValueError(f"Invalid acquisition in experiment {number}")
    # Four long records contain repeated printed times past 10 s. Keep all
    # samples in acquisition order on the reported interval and record drift.
    grid = np.linspace(0, t[-1], len(t))
    return grid, np.unwrap(angle), travel, dict(repeated_times=int(np.sum(np.diff(t) == 0)),
                                               max_time_change_ms=float(1000*np.max(abs(grid-t))))


def basis(angle):
    phase = np.outer(angle, np.arange(1, HARMONICS+1))
    return np.column_stack([np.ones(len(angle)), np.cos(phase), np.sin(phase)])


def shaft(t, angle, sigma_s):
    if sigma_s:
        angle = gaussian_filter1d(angle, sigma_s/t[1], mode="nearest")
    return CubicSpline(t, angle)


def profile_path(grid, rotation, profile):
    harmonics = np.arange(1, HARMONICS+1)
    derivative = np.r_[0., profile[1+HARMONICS:] * harmonics, -profile[1:1+HARMONICS] * harmonics]
    matrix = basis(rotation(grid))
    return matrix @ profile, (matrix @ derivative) * rotation(grid, 1)


def predict(t, angle, lift, rise, profile, mass):
    curves = dict(cycloidal=cycloidal(angle, lift, rise), rigid=basis(angle) @ profile)
    rotation = shaft(t, angle, SIGMA_S)
    events = {}
    for hz in RATES:
        # Preserve the exact two endpoints even when the record is a fraction
        # of a step longer than an integer number of solver ticks.
        grid, dt = np.linspace(0, t[-1], round(t[-1]*hz)+1, retstep=True)
        surface = basis(np.interp(grid, t, angle)) @ profile
        # De Groote et al., equations 1-2 and setup in section II.B.
        for model, guide in (("gravity", {}), ("guide", GUIDE)):
            y = follower_travel(surface, float(dt), mass, **guide)
            curves[f"{model}_{hz}"] = np.interp(t, grid, y)
        smooth, velocity = profile_path(grid, rotation, profile)
        curves[f"filtered_grid_{hz}"] = np.interp(t, grid, follower_travel(smooth, float(dt), mass, **GUIDE))
        trace = contact_travel(grid, smooth, velocity, mass, sample_s=t, **GUIDE)
        curves[f"event_{hz}"] = trace.travel_m
        events[hz] = dict(releases=len(trace.release_s), captures=len(trace.capture_s),
                          first_release_s=next(iter(trace.release_s), None),
                          first_capture_s=next(iter(trace.capture_s), None))
    for key, width in (("raw", 0.), ("wide", 2*SIGMA_S)):
        path, velocity = profile_path(grid, shaft(t, angle, width), profile)
        curves[key] = contact_travel(grid, path, velocity, mass, sample_s=t, **GUIDE).travel_m
    return curves, events


def rms_mm(errors):
    return float(1000 * np.sqrt(np.mean(errors**2)))


def differences(trials, field):
    sensitivity = {}
    for key in trials[0][field]:
        worst = max(trials, key=lambda row: row[field][key])
        diffs = [row[field][key] for row in trials]
        sensitivity[key] = dict(mean_rms_mm=mean(diffs), above_1_mm=sum(x > 1 for x in diffs),
                                max_rms_mm=max(diffs), worst_run=worst["experiment"])
    return sensitivity


def timing_sensitivity(trials, low, high):
    pairs = [(r["events"][low], r["events"][high]) for r in trials]
    summary = {}
    for name in ("release", "capture"):
        field = f"first_{name}_s"
        times = [(a[field], b[field]) for a, b in pairs]
        ms = [1000*abs(a-b) for a, b in times if a is not None and b is not None]
        summary[name] = dict(different_count=sum(a[name+"s"] != b[name+"s"] for a, b in pairs),
                             only_one_detected=sum((a is None) != (b is None) for a, b in times),
                             both_detected=len(ms), first_over_1_ms=sum(d > 1 for d in ms),
                             first_median_ms=float(np.median(ms)) if ms else None,
                             first_max_ms=max(ms, default=None))
    return summary


def summary(trials):
    improvements = [r["rms_mm"]["rigid"] - r["rms_mm"]["guide_480"] for r in trials]
    return dict(runs=len(trials), mean_trace_rms_mm={
        name: mean(r["rms_mm"][name] for r in trials) for name in trials[0]["rms_mm"]},
        rate_sensitivity=differences(trials, "rate_difference_mm"),
        timing_sensitivity={f"{a}_{b}": timing_sensitivity(trials, a, b)
                            for a, b in zip(RATES, RATES[1:])},
        encoder_sensitivity=differences(trials, "encoder_difference_mm"),
        worst_event_960_run=max(trials, key=lambda r: r["rms_mm"]["event_960"])["experiment"],
        guide_480_beats_rigid=sum(x > 0 for x in improvements),
        guide_480_better_over_1_mm=sum(x > 1 for x in improvements),
        guide_480_worse_over_1_mm=sum(x < -1 for x in improvements),
        worst_guide_run=max(trials, key=lambda r: r["rms_mm"]["guide_480"])["experiment"])


def compare(path):
    with zipfile.ZipFile(path) as book:
        verify(book)
        parameters = np.loadtxt(io.BytesIO(book.read(ROOT + "parameters.csv")), delimiter=",", skiprows=1)
        minimum_mass = parameters[:, 3].min()
        profiles, training, trials, timing = {}, [], [], {}
        for index, lift, rise, mass, voltage in sorted(parameters, key=lambda row: row[4]):
            if mass == minimum_mass and (lift, rise) not in profiles:
                _, angle, measured, clock = measurements(book, int(index))
                if np.ptp(angle) < math.tau:
                    continue
                profile, _, rank, _ = np.linalg.lstsq(basis(angle), measured, rcond=None)
                if rank != len(profile):
                    raise ValueError("Underdetermined angular calibration")
                profiles[lift, rise] = profile
                timing[int(index)] = clock
                training.append(int(index))
        if len(profiles) != 20 or len(training) != 20:
            raise ValueError("Expected a single calibration run per cam")
        for index, lift, rise, mass, voltage in parameters:
            if int(index) in training:
                continue
            t, theta, y, clock = measurements(book, int(index))
            timing[int(index)] = clock
            paths, events = predict(t, theta, lift, rise, profiles[lift, rise], float(mass))
            trials.append(dict(experiment=int(index), lift_m=lift, rise_rad=rise, mass_kg=mass,
                               voltage_v=voltage, samples=len(t), duration_s=t[-1], full_turn=bool(np.ptp(theta) >= math.tau),
                               rms_mm={k: rms_mm(p-y) for k, p in paths.items()},
                               events=events,
                               encoder_difference_mm={k: rms_mm(paths[k] - paths["event_960"])
                                                      for k in ("raw", "wide")},
                               rate_difference_mm={f"{mode}_{a}_{b}": rms_mm(paths[f"{mode}_{a}"] - paths[f"{mode}_{b}"])
                                                   for mode in ("gravity", "guide", "filtered_grid", "event")
                                                   for a, b in zip(RATES, RATES[1:])}))
    voltages = sorted({row["voltage_v"] for row in trials})
    return dict(source=SOURCE, data_sha256=DATA_SHA256, engineering_verification=False,
                scope="Measured shaft input. Follower displacement is held out by run on the same cams. "
                      "Uniform clock between recorded endpoints. No fitted phase, delay, motor dynamics or rebound.",
                guide_source="https://doi.org/10.1109/TMECH.2021.3101420",
                guide=GUIDE, encoder_gaussian_sigma_s=SIGMA_S,
                encoder_controls="raw and wide use the 960 Hz event model with zero and double sigma",
                harmonics=HARMONICS, fit_experiments=training, held_out=summary(trials),
                repeated_timestamp_experiments=[k for k, v in timing.items() if v["repeated_times"]],
                max_time_change_ms=max(t["max_time_change_ms"] for t in timing.values()),
                full_turn=summary([r for r in trials if r["full_turn"]]),
                partial=summary([r for r in trials if not r["full_turn"]]),
                by_voltage=[dict(voltage_v=v, **summary([r for r in trials if r["voltage_v"] == v]))
                            for v in voltages], trials=trials)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="ZIP of the pinned cam-follower-dataset commit")
    print(json.dumps(compare(parser.parse_args().archive), allow_nan=False, indent=2))
