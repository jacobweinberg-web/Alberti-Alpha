"""Test encoder count modes against electrical signals in MotorsData_rev.xlsx v2."""

import argparse
import hashlib
import json
from pathlib import Path
import re
from statistics import mean, median
import zipfile

import numpy as np

from extract_motors import SHA256


TIME, COUNT, CURRENT, VOLTAGE, STATUS, PWM = range(6)
MODES = (1, 2, 4)
PULSES_PER_TURN = 1800
GEAR_RATIO = 17


def trials(sheet, column, square=False):
    # All requested blocks start in A or N and use the same 12-column layout.
    columns = []
    for offset in (0, 1, 4, 9, 10, 11):
        label = column[:-1] + chr(ord(column[-1]) + offset)
        pattern = rf'<c r="{label}([0-9]+)"[^>]*><v>([^<]+)</v>'
        columns.append({int(row): float(v) for row, v in re.findall(pattern, sheet)})
    time = columns[TIME]
    header = 15 if square else 20
    starts = [i for i in time if time[i] == header and time.get(i + 1) == 0]
    for start, end in zip(starts, starts[1:] + [max(time) + 1]):
        rows = np.array([[c[i] for c in columns] for i in range(start + 2, end)])
        if np.any(np.diff(rows[:, TIME]) <= 0):
            raise ValueError(f"Invalid time at {column}{start}")
        yield f"{column}{start}", rows


def current_peak_hz(current, sample_rate):
    indices = np.arange(len(current))
    trend = np.polyval(np.polyfit(indices, current, 1), indices)
    size = 8192
    power = abs(np.fft.fft(current - trend, size)) ** 2
    bins = np.arange(1, size // 2)
    # Keep the reflected half of the FFT to include aliased second harmonics.
    best = bins[np.argmax(power[bins] + power[2 * bins])]
    return float(best * sample_rate / size)


def count_rate(rows):
    delta = rows[-1] - rows[0]
    return float(1e6 * abs(delta[COUNT]) / delta[TIME])


def compare_peak(label, rows):
    fs = float(1e6 * (len(rows) - 1) / (rows[-1, TIME] - rows[0, TIME]))
    peak = current_peak_hz(rows[:, CURRENT], fs)
    rate = count_rate(rows)
    rotor_hz = rate / PULSES_PER_TURN
    errors = {}
    for mode in MODES:
        alias = abs((rotor_hz / mode + fs / 2) % fs - fs / 2)
        errors[mode] = abs(peak - alias)
    return dict(
        id=label, sample_rate_hz=fs, bin_hz=fs / len(rows), current_peak_hz=peak,
        counts_per_s=rate, abs_difference_hz=errors,
        current_rpm_if_first_upper_alias=(fs + peak) * 60 / GEAR_RATIO,
        encoder_rpm_x1=rotor_hz * 60 / GEAR_RATIO,
    )


def summarize(rows):
    return dict(
        windows=len(rows),
        within_one_bin={k: sum(r["abs_difference_hz"][k] <= r["bin_hz"] for r in rows)
                        for k in MODES},
        median_abs_difference_hz={k: median(r["abs_difference_hz"][k] for r in rows)
                                  for k in MODES},
        records=rows,
    )


def no_load(sheet):
    rows, volts, amps, peaks = [], [], [], []
    for label, trial in trials(sheet, "FN"):
        window = trial[trial[:, TIME] >= 500_000]
        if len(window) != 201 or not np.all(window[:, [STATUS, PWM]] == [1, 255]):
            raise ValueError(f"Unexpected unloaded step {label}")
        rows.append(compare_peak(label, window))
        volts.append(float(window[:, VOLTAGE].mean()))
        amps.append(float(window[:, CURRENT].mean()))
        peaks.append(float(trial[:, CURRENT].max()))
    baseline = dict(volts=mean(volts), amps=mean(amps), peak_amps=max(peaks))
    return summarize(rows), baseline


def square_wave(sheet):
    directions = {1: [], 2: []}
    for label, trial in trials(sheet, "A", square=True):
        changes = np.diff(trial[:, [STATUS, PWM]], axis=0).any(axis=1)
        for block in np.split(trial, np.flatnonzero(changes) + 1):
            if block[0, PWM] == 255:
                window = block[block[:, TIME] >= block[0, TIME] + 500_000]
                key = f"{label}-{int(block[0, TIME])}us"
                directions[block[0, STATUS]].append(compare_peak(key, window))
    return dict(clockwise=summarize(directions[1]), counterclockwise=summarize(directions[2]))


def lift_screen(sheet, baseline):
    # Sensitivity assumptions in SPEED.md. The limits are conditional on this motor model.
    max_ohms = 16 / baseline["peak_amps"]
    rows = []
    for kg, column in enumerate(("LA", "LN", "MA", "MN"), 1):
        for label, trial in trials(sheet, column):
            window = trial[(trial[:, TIME] >= 500_000) & (trial[:, TIME] < 1_250_000)]
            if len(window) != 75 or not np.all(window[:, [STATUS, PWM]] == [1, 255]):
                raise ValueError(f"Unexpected loaded step {label}")
            v, i = map(float, window[:, [VOLTAGE, CURRENT]].mean(axis=0))
            ratios = [(v - r * i) / (baseline["volts"] - r * baseline["amps"])
                      for r in (0, max_ohms)]
            rate = count_rate(window)
            rows.append(dict(
                id=label, mass_kg=kg, volts=v, amps=i, counts_per_s=rate,
                encoder_rpm_x1=rate * 60 / (PULSES_PER_TURN * GEAR_RATIO),
                low_rpm=470 * 0.9 * min(ratios), high_rpm=470 * 1.1 * max(ratios),
            ))
    return dict(
        no_load=baseline, max_ohms=max_ohms, trials=len(rows),
        inside_conditional_range={
            k: sum(r["low_rpm"] <= r["encoder_rpm_x1"] / k <= r["high_rpm"] for r in rows)
            for k in MODES
        },
        records=rows,
    )


def compare(path):
    if hashlib.sha256(path.read_bytes()).hexdigest() != SHA256:
        raise ValueError("Expected MotorsData_rev.xlsx from Mendeley version 2")
    motors = {}
    with zipfile.ZipFile(path) as book:
        for i, motor in enumerate("AB"):
            def sheet(n):
                return book.read(f"xl/worksheets/sheet{n + i}.xml").decode()

            steps, baseline = no_load(sheet(20))
            motors[motor] = dict(
                no_load=steps, square_wave=square_wave(sheet(18)),
                lifts=lift_screen(sheet(22), baseline),
            )
    return dict(
        source="https://doi.org/10.17632/2rkpsss6fd.2", sha256=SHA256,
        engineering_verification=False, independent_tachometer=False, motors=motors,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("workbook", type=Path)
    print(json.dumps(compare(parser.parse_args().workbook), indent=2, allow_nan=False))
