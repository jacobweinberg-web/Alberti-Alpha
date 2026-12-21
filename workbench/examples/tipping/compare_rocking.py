"""Replay one free swing per BED 92 limestone test in the shared rigid-body solver."""

import argparse
import csv
import hashlib
import io
import json
import math
import shutil
import statistics
import subprocess
import tempfile
from pathlib import Path

ARCHIVE_SHA256 = "a2423df131acf78692a18f8732d4054b1e87b5d798f8d322adb5d96d773952f4"
CSV_SHA256 = "342e8304ec52cdd0170ee29a24b729f9c4ebe803954f237a238448e2fe5b8d92"
FPS = 145
RATES = ("240", "480")
TAIL_FRAMES = 36


def extract(directory: Path) -> str:
    """Derive the attributed table from the authors' processed records."""
    output = io.StringIO()
    writer = csv.writer(output, lineterminator="\n")
    writer.writerow(["test", "mass_kg", "width_m", "height_m", "length_m",
                     "first_rad", "first_frame", "second_rad", "second_frame",
                     "third_rad", "third_frame", "prior_crossings", "first_rate_rad_s",
                     "tail_median_rad"])
    for test in sorted(directory.glob("BlockGroup_*")):
        with (test / "Singular_data.txt").open() as source:
            next(source)
            body = next(source).split()
            start, stop = map(int, body[18:20])
        with (test / "HalfCycle_and_Impact_data.txt").open() as source:
            next(source)
            peaks = [next(source).split()[1:3] for _ in range(3)]
        # Check the index convention, angle and frame rate against the camera time series.
        with (test / "TimeHistory_data.txt").open() as source:
            next(source)
            samples = [line.split() for line in source]
        angles = [float(sample[4]) for sample in samples]
        previous = start
        crossings = []
        for angle, frame in peaks:
            index = int(frame)
            if (angles[index] != float(angle)
                    or not math.isclose(float(samples[index][0]), index / FPS, rel_tol=1e-6)):
                raise ValueError(f"Peak inconsistent with time history in {test.name}")
            crossings.append(sum(angles[i] * angles[i + 1] < 0 for i in range(previous, index)))
            previous = index
        if not crossings[0] or crossings[1:] != [1, 1]:
            raise ValueError(f"Unexpected zero crossings in {test.name}")
        tail = angles[stop + 1:][-TAIL_FRAMES:]
        offset = format(statistics.median(tail), ".12g") if len(tail) == TAIL_FRAMES else ""
        writer.writerow([test.name, *body[:4], *peaks[0], *peaks[1], *peaks[2], crossings[0],
                         samples[int(peaks[0][1])][16], offset])
    return output.getvalue()


def verify_archive(archive: Path, table: str):
    with archive.open("rb") as source:
        if hashlib.file_digest(source, "sha256").hexdigest() != ARCHIVE_SHA256:
            raise ValueError("Expected the original BED 92 RockMasonry1.rar")
    with tempfile.TemporaryDirectory(dir=archive.resolve().parent) as temp:
        files = ("Singular_data", "HalfCycle_and_Impact_data", "TimeHistory_data")
        subprocess.run([shutil.which("bsdtar") or "tar", "-xf", str(archive), "-C", temp,
                        *(f"DATA_FreeRocking/*/{name}.txt" for name in files)], check=True)
        if extract(Path(temp) / "DATA_FreeRocking") != table:
            raise ValueError("Bundled table differs from BED 92")


def observation(row):
    first, second, third = (float(row[f"{p}_rad"]) for p in ("first", "second", "third"))
    frames = [int(row[f"{p}_frame"]) for p in ("first", "second", "third")]
    if not (first * second < 0 and second * third < 0 and frames[0] < frames[1] < frames[2]):
        raise ValueError(f"Expected consecutive opposite peaks in {row['test']}")
    release = dict(width_mm=1000 * float(row["width_m"]), height_mm=1000 * float(row["height_m"]),
                   length_mm=1000 * float(row["length_m"]), mass_kg=float(row["mass_kg"]),
                   angle_rad=abs(first))
    offset = float(row["tail_median_rad"]) if row["tail_median_rad"] else None
    measured = dict(peak_deg=math.degrees(abs(second)), duration_s=(frames[1] - frames[0]) / FPS,
                    prior_crossings=int(row["prior_crossings"]),
                    first_rate_rad_s=float(row["first_rate_rad_s"]),
                    opposite_peak_larger=abs(second) > abs(first),
                    same_side_smaller=abs(third) < abs(first),
                    equal_peak_offset_deg=math.degrees((first + second) / 2),
                    tail_median_deg=None if offset is None else math.degrees(offset),
                    larger_after_rezero=(None if offset is None else
                                         abs(second - offset) > abs(first - offset)))
    return dict(test=row["test"], frames=frames, initial=release, measured=measured,
                signed_peaks_rad=[first, second, third])


def score(trial, hz, angles):
    if not angles or not all(map(math.isfinite, angles)):
        raise ValueError("Invalid simulated angles")
    if not math.isclose(angles[0], trial["initial"]["angle_rad"]):
        raise ValueError("Initial orientation mismatch")
    peak = min(angles)
    if peak >= 0 or angles[-1] < 0 or abs(angles[-1]) >= math.pi / 2:
        return dict(status="overturned" if abs(angles[-1]) >= math.pi / 2 else "incomplete")
    amplitude = math.degrees(-peak)
    duration = angles.index(peak) / int(hz)
    observed = trial["measured"]
    return dict(status="complete", peak_deg=amplitude, duration_s=duration,
                peak_error_deg=amplitude - observed["peak_deg"],
                duration_error_ms=1000 * (duration - observed["duration_s"]))


def summarize(trials, hz):
    complete = [t for t in trials if t[hz]["status"] == "complete"]
    result = dict(complete=len(complete), incomplete=len(trials) - len(complete),
                  opposite_peak_larger=sum(t[hz]["peak_deg"] > math.degrees(t["initial"]["angle_rad"])
                                           for t in complete))
    if not complete:
        return result
    for field in ("peak_error_deg", "duration_error_ms"):
        errors = [t[hz][field] for t in complete]
        worst = max(complete, key=lambda t: abs(t[hz][field]))
        result[field] = dict(bias=statistics.mean(errors),
                             rms=math.sqrt(statistics.mean(e**2 for e in errors)),
                             worst_test=worst["test"], worst_error=worst[hz][field])
    return result


def diagnostics(trials):
    measured = [t["measured"] for t in trials]
    larger = [m for m in measured if m["opposite_peak_larger"]]
    tails = [m for m in larger if m["tail_median_deg"] is not None]
    paired = [t for t in trials if all(t[hz]["status"] == "complete" for hz in RATES)]
    return dict(
        paired_predictions=len(paired),
        max_rate_change_deg=max((abs(t["240"]["peak_deg"] - t["480"]["peak_deg"])
                                 for t in paired), default=None),
        max_rate_change_ms=max((1000 * abs(t["240"]["duration_s"] - t["480"]["duration_s"])
                                for t in paired), default=None),
        opposite_peak_larger=len(larger),
        same_side_smaller=sum(m["same_side_smaller"] for m in measured),
        max_abs_first_rate_rad_s=max(abs(m["first_rate_rad_s"]) for m in measured),
        larger_peak_baseline_check=dict(
            tail_frames=TAIL_FRAMES, available=len(tails), missing=len(larger) - len(tails),
            still_larger=sum(m["larger_after_rezero"] for m in tails),
            median_abs_tail_deg=statistics.median(abs(m["tail_median_deg"]) for m in tails),
            median_abs_equalizing_shift_deg=statistics.median(
                abs(m["equal_peak_offset_deg"]) for m in tails),
        ),
    )


def observations(archive: Path | None = None):
    table = Path(__file__).with_name("rocking_peaks.csv").read_text(encoding="ascii")
    if hashlib.sha256(table.encode()).hexdigest() != CSV_SHA256:
        raise ValueError("Unexpected rocking_peaks.csv digest")
    if archive is not None:
        verify_archive(archive, table)
    trials = [observation(row) for row in csv.DictReader(io.StringIO(table))]
    if len(trials) != 135 or len({t["test"] for t in trials}) != 135:
        raise ValueError("Expected 135 distinct BED 92 tests")
    return trials


def simulate(trials):
    vp = shutil.which("vp")
    command = [vp, "exec", "node"] if vp else ["node"]
    raw = subprocess.check_output(
        [*command, "packages/workbench-viewer/src/rockingBench.ts"],
        cwd=Path(__file__).resolve().parents[3],
        input=json.dumps([t["initial"] for t in trials], allow_nan=False).encode(), timeout=180,
    )
    solver = json.loads(raw)
    for trial, traces in zip(trials, solver.pop("predictions"), strict=True):
        for hz in RATES:
            trial[hz] = score(trial, hz, traces[hz])
    return solver


def compare(archive: Path | None = None) -> dict:
    trials = observations(archive)
    solver = simulate(trials)
    return dict(source="https://doi.org/10.60756/uminho-jh25",
                authors="Lourenço, Colombo, Vlachakis, Giouvanidis, Savalle and Mendes",
                study="https://doi.org/10.1007/s10518-025-02224-8",
                platform="https://doi.org/10.1002/eqe.4231",
                license="https://creativecommons.org/licenses/by/4.0/",
                changes="Selected nominal inputs and three peaks. Added diagnostics and predictions.",
                archive_sha256=ARCHIVE_SHA256, archive_checked=archive is not None,
                csv_lf_sha256=CSV_SHA256, fps=FPS, solver=solver, engineering_verification=False,
                diagnostics=diagnostics(trials),
                summary={hz: summarize(trials, hz) for hz in RATES}, trials=trials)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, help="also verify the table against RockMasonry1.rar")
    print(json.dumps(compare(parser.parse_args().archive), allow_nan=False, indent=2))
