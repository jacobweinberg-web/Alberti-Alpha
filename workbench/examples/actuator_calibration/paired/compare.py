"""Check rigid axis travel against independent carriage acceleration in NIST stage 1."""

import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path
from statistics import mean
import zipfile

ARCHIVE = "3db0c8bdb2a311f96c959eb916c0884b648df166c423b50b492ee8002fb466fa"
STROKES = "4222f183bb6281d0f57a6f595ef31c91f858bf47226e2c8bbf546bf7ecf11de1"
LASER = "dfcc318b66f32043302b0ef397e94d5db24cf25816862bfc13fc88f64aa41b6e"
BASE = "20170418/Test 01/"
SPEEDS = {"Slow": 20, "Moderate": 100, "Fast": 500}
DIRECTIONS = {"Positive": 1, "Negative": -1}


def inertial(time, accel, stamps, pad):
    """Integrate without encoder positions. Use pre-motion bias or a rest-to-rest constraint."""
    import numpy as np
    from scipy.integrate import cumulative_trapezoid

    window = (time >= -pad) & (time <= stamps[-1] + pad)
    rest = (time >= -2) & (time < -1)
    t = time[window]
    a = accel[window] - accel[rest].mean()
    v = cumulative_trapezoid(a, t, initial=0)
    distance = cumulative_trapezoid(v, t, initial=0)
    # The constant residual bias giving zero final speed is dv / dt.
    corrected = distance - 0.5 * (t - t[0])**2 * v[-1] / (t[-1] - t[0])

    def sample(path):
        x = np.interp(stamps, t, path)
        return 1000 * (x - x[0])

    return sample(corrected), sample(distance), 1000 * v[-1]


def strokes(book):
    import numpy as np

    for direction in DIRECTIONS:
        for speed in SPEEDS:
            for run in range(1, 51):
                prefix = f"{BASE}Sensor Box Data/X/{direction}/Run {run:02}/{speed}/"

                def pair(name):
                    raw = io.BytesIO(book.read(prefix + name + ".txt"))
                    t, x = np.loadtxt(raw, usecols=(0, 1), unpack=True)
                    if not (np.isfinite(t).all() and np.isfinite(x).all() and (np.diff(t) > 0).all()):
                        raise ValueError(f"Invalid samples in {prefix}{name}")
                    return t, x

                stamps, x = pair("Position")
                t, a = pair("Accelerometers")
                t -= stamps[0]
                stamps -= stamps[0]
                if t[0] > -2 or t[-1] < stamps[-1] + 0.5 or np.diff(t).max() > 0.001:
                    raise ValueError(f"Insufficient accelerometer coverage in {prefix}")
                imu, initial_only, residual = inertial(t, a, stamps, 0.25)
                wide, _, _ = inertial(t, a, stamps, 0.5)
                motor = 1000 * (x - x[0])
                # Sample near the startup horizon of the pulley study. Avoid
                # interpolating the much sparser motor position measurements.
                i = np.searchsorted(stamps, 0.2)
                yield dict(direction=direction, speed_mm_s=SPEEDS[speed], run=run,
                           motor_samples=len(x), imu_samples=len(a), duration_s=stamps[-1],
                           largest_motor_gap_ms=1000 * np.diff(stamps).max(),
                           startup_ms=1000 * stamps[i], startup_motor_mm=motor[i],
                           startup_imu_mm=imu[i], startup_initial_only_mm=initial_only[i],
                           motor_mm=motor[-1], imu_mm=imu[-1], wider_window_mm=wide[-1],
                           initial_bias_only_mm=initial_only[-1], final_drift_mm_s=residual,
                           trace_rms_mm=np.sqrt(np.mean((motor - imu)**2)))


def laser(book):
    """The reference measurements use their own nominal positions and zero."""
    import numpy as np

    lines = book.read(BASE + "Reference Data/X/API_6DLSP.pos").decode("ascii").splitlines()
    first = next(i for i, s in enumerate(lines) if "LasRead" in s) + 1
    records = np.loadtxt(lines[first:first + 6420], usecols=(0, 1, 2, 3)).reshape(20, 321, 4)
    for index, sweep in enumerate(records):
        direction = "Positive" if index % 2 == 0 else "Negative"
        position, reading, error, status = sweep.T
        if (not np.isfinite(sweep).all() or status.any() or
                not np.array_equal(position, np.arange(1, 322)[::DIRECTIONS[direction]]) or
                not np.allclose(reading - (position - 1), error, rtol=0, atol=1.1e-5)):
            raise ValueError(f"Invalid laser sweep {index + 1}")
        motion = reading - reading[0]
        nominal = position - position[0]
        yield dict(direction=direction, run=index // 2 + 1, nominal_mm=nominal[-1],
                   laser_mm=motion[-1], trace_rms_mm=np.sqrt(np.mean((nominal - motion)**2)))


def table(rows):
    out = io.StringIO()
    first = next(rows)
    writer = csv.DictWriter(out, fieldnames=list(first), lineterminator="\n")
    writer.writeheader()
    for row in (first, *rows):
        writer.writerow({k: v if type(v) in (int, str) else f"{v:.6f}" for k, v in row.items()})
    return out.getvalue()


def extract(archive):
    with archive.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != ARCHIVE:
            raise ValueError("Expected the NIST 20170418.zip archive")
        with zipfile.ZipFile(stream) as book:
            return table(strokes(book)), table(laser(book))


def read(path, digest, actual):
    text = Path(__file__).with_name(path).read_text(encoding="ascii")
    if hashlib.sha256(text.encode()).hexdigest() != digest:
        raise ValueError(f"Unexpected data in {path}")
    if actual is not None and actual != text:
        raise ValueError(f"{path} differs from NIST extraction")
    return [{k: v if k == "direction" else float(v) for k, v in row.items()}
            for row in csv.DictReader(io.StringIO(text))]


def summary(rows, predicted, measured):
    errors = [row[predicted] - row[measured] for row in rows]
    return dict(trials=len(rows), mean_predicted_mm=mean(row[predicted] for row in rows),
                mean_observed_mm=mean(row[measured] for row in rows),
                bias_mm=mean(errors), endpoint_rms_mm=math.sqrt(mean(e**2 for e in errors)),
                max_abs_mm=max(map(abs, errors)),
                zero_predicted=sum(row[predicted] == 0 for row in rows),
                zero_observed=sum(row[measured] == 0 for row in rows),
                same_direction=sum(row[predicted] * row[measured] > 0 for row in rows))


def compare(archive=None):
    dynamic, optical = extract(archive) if archive else (None, None)
    motion = read("strokes.csv", STROKES, dynamic)
    separate = read("laser.csv", LASER, optical)
    results, reference = [], []
    for direction in DIRECTIONS:
        for speed in SPEEDS.values():
            rows = [r for r in motion if r["direction"] == direction and r["speed_mm_s"] == speed]
            results.append(dict(
                direction=direction, speed_mm_s=speed,
                startup_ms=[min(r["startup_ms"] for r in rows), max(r["startup_ms"] for r in rows)],
                startup=summary(rows, "startup_motor_mm", "startup_imu_mm"),
                startup_initial_bias_only=summary(rows, "startup_motor_mm", "startup_initial_only_mm"),
                rest_to_rest=summary(rows, "motor_mm", "imu_mm"),
                wider_window=summary(rows, "motor_mm", "wider_window_mm"),
                initial_bias_only=summary(rows, "motor_mm", "initial_bias_only_mm"),
                mean_trace_rms_mm=mean(r["trace_rms_mm"] for r in rows),
                max_motor_gap_ms=max(r["largest_motor_gap_ms"] for r in rows),
            ))
        sweep = [r for r in separate if r["direction"] == direction]
        reference.append(dict(direction=direction, **summary(sweep, "nominal_mm", "laser_mm")))
    return dict(
        source="https://doi.org/10.18434/T4/1502585", author="Gregory W. Vogl, NIST",
        changes="2026-12-20. Integrated acceleration and summarized motor and laser travel for stage 1.",
        license="https://www.nist.gov/open/license", archive_sha256=ARCHIVE,
        archive_checked=archive is not None, strokes_sha256=STROKES, laser_sha256=LASER,
        engineering_verification=False, synthetic=False,
        scope="Motor encoder converted to linear travel compared with integrated carriage acceleration. "
              "The laser measured different runs. No direct dynamic displacement or raw shaft counts.",
        errors="Prediction minus estimate, signed along X.",
        simultaneous=results, separate_laser_sweeps=reference,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, help="also regenerate both extracts from NIST 20170418.zip")
    print(json.dumps(compare(parser.parse_args().archive), indent=2, allow_nan=False))
