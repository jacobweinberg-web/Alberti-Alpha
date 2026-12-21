"""Estimate separate rocking levers only from motion preceding the scored swing."""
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
from itertools import islice
from pathlib import Path

from alberti_physics.rocking import Arc, free_swing
from compare_rocking import ARCHIVE_SHA256, FPS, RATES, observations, simulate

ARCS = Path(__file__).with_name("rocking_arcs.csv")
TABLE_SHA256 = "28175fad224a74ff29fb3a8971e360c3e104d2ccf5875d19c8d4ce52dbcb4a3a"


def windows(history, *, completed, guard=4):
    """Input ends at the known release peak. Ranges are half open."""
    boundaries = [0] + [i for i in range(1, len(history)) if history[i-1] * history[i] < 0]
    if completed:
        # Last two complete lobes, in the order of the next two sides.
        a, b, c = boundaries[-3:]
        return [(a + guard, b - guard), (b + guard, c - guard)]
    a, b = boundaries[-2:]
    return [(b + guard, len(history)), (a + guard, b - guard)]


def extract(directory):
    stream = io.StringIO()
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(["test", "raw_sha256", "start_peak", "side", "first_frame", "last_frame",
                     "inward_rad_s2", "mean_cos", "mean_sin", "target_rad", "target_frame",
                     "marker_gap_frames"])
    for folder in sorted(directory.glob("BlockGroup_*")):
        singular = (folder / "Singular_data.txt").read_text().splitlines()[1].split()
        start = int(singular[18])
        with (folder / "HalfCycle_and_Impact_data.txt").open() as file:
            peaks = [(float(x[1]), int(x[2])) for x in map(str.split, islice(file, 1, 5))]
        with (folder / "TimeHistory_data.txt").open() as file:
            data = []
            for line in islice(file, 1, peaks[3][1]+2):
                cols = line.split()
                theta = float(cols[4])
                if abs(theta - math.atan2(float(cols[14]), float(cols[15]))) > 2e-7:
                    raise ValueError(f"Unexpected rotation convention in {folder.name}")
                data.append(theta)
        if any(data[i] != theta for theta, i in peaks):
            raise ValueError(f"Inconsistent angles in {folder.name}")
        raw = (folder / "Raw_data.txt").read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        missing = []
        for i, line in enumerate(islice(io.BytesIO(raw), 3, peaks[3][1] + 4)):
            cols = line.rstrip(b"\r\n").split(b"\t")
            if int(cols[0]) != i or len(cols) != 49:
                raise ValueError(f"Unexpected marker data in {folder.name}")
            if i >= start and any(not v.strip() for v in cols[1::2]):
                missing.append(i)
        for n in (0, 2):
            theta, release = peaks[n]
            target, frame = peaks[n+1]
            history = data[start:release+1]
            for side, (lo, hi) in enumerate(windows(history, completed=n == 2)):
                segment = history[lo:hi]
                if not 0 <= lo < hi <= len(history) or (segment[0] * theta < 0) != bool(side):
                    raise ValueError(f"Wrong side in {folder.name}")
                arc = Arc.measure(segment, FPS)
                writer.writerow([folder.name, digest, n+1, side, lo+start, hi+start-1,
                                 f"{arc.inward_rad_s2:.12g}", f"{arc.mean_cos:.12g}",
                                 f"{arc.mean_sin:.12g}", target, frame, sum(i <= frame for i in missing)])
    return stream.getvalue()


def load_table(archive):
    table = ARCS.read_text(encoding="ascii")
    if hashlib.sha256(table.encode()).hexdigest() != TABLE_SHA256:
        raise ValueError("Unexpected rocking arc summaries")
    if archive:
        with archive.open("rb") as file:
            if hashlib.file_digest(file, "sha256").hexdigest() != ARCHIVE_SHA256:
                raise ValueError("Expected RockMasonry1.rar from BED 92")
        with tempfile.TemporaryDirectory(dir=archive.resolve().parent) as temp:
            subprocess.run([shutil.which("bsdtar") or "tar", "-xf", str(archive), "-C", temp,
                            "DATA_FreeRocking/*/*.txt"], check=True)
            if extract(Path(temp) / "DATA_FreeRocking") != table:
                raise ValueError("Raw archive disagrees with the rocking arcs")
    return {(r["test"], int(r["start_peak"]), int(r["side"])): r
            for r in csv.DictReader(io.StringIO(table))}


def prepare(trial, arcs, peak):
    name = trial["test"]
    frame = trial["frames"][peak-1]
    angle = trial["signed_peaks_rad"][peak-1]
    start = trial["initial"] | dict(angle_rad=abs(angle))
    rows = [arcs[name, peak, side] for side in (0, 1)]
    arms = []
    for row in rows:
        if int(row["last_frame"]) > frame:
            raise ValueError("Cannot estimate support arms from future motion")
        arc = Arc(*(float(row[k]) for k in ("inward_rad_s2", "mean_cos", "mean_sin")))
        arms.append(1000 * arc.arm_m(height_m=start["height_mm"]/1000, width_m=start["width_mm"]/1000))
    target = float(rows[0]["target_rad"])
    target_frame = int(rows[0]["target_frame"])
    if angle * target >= 0 or target_frame <= frame:
        raise ValueError("Invalid target peak")
    if peak == 1 and (target != trial["signed_peaks_rad"][1] or target_frame != trial["frames"][1]):
        raise ValueError("Benchmark target changed")
    return dict(test=name, raw_sha256=rows[0]["raw_sha256"], initial=start,
                first_positive=angle > 0, arms_mm=arms,
                marker_gap_frames=int(rows[0]["marker_gap_frames"]),
                measured=dict(peak_deg=math.degrees(abs(target)), duration_s=(target_frame-frame)/FPS,
                              increased=abs(target) > abs(angle)), models={})


def unique(rows):
    # Keep the lower run number in each group for duplicate raw histories.
    records = {}
    for row in sorted(rows, key=lambda r: int(r["test"].split("_n")[-1])):
        records.setdefault(row["raw_sha256"], row)
    return list(records.values())


def transfer(row, distinct):
    # Other runs with the same nominal geometry. Exclude all copies of this trace.
    peers = []
    for other in distinct:
        if (other["raw_sha256"] != row["raw_sha256"] and
                other["initial"]["height_mm"] == row["initial"]["height_mm"]):
            pair = other["arms_mm"]
            peers.append(pair if other["first_positive"] == row["first_positive"] else pair[::-1])
    return [statistics.median(side) for side in zip(*peers, strict=True)]


def ideal(row, arms):
    start = row["initial"]
    prediction = free_swing(width_m=start["width_mm"]/1000, height_m=start["height_mm"]/1000,
                            angle_rad=start["angle_rad"], initial_arm_m=arms[0]/1000,
                            opposite_arm_m=arms[1]/1000)
    if prediction["status"] == "complete":
        prediction.update(peak_error_deg=prediction["peak_deg"] - row["measured"]["peak_deg"],
                          duration_error_ms=1000*(prediction["duration_s"] - row["measured"]["duration_s"]))
    return prediction


def evaluate(rows, rapier):
    distinct = unique(rows)
    for row in rows:
        a, b = row["arms_mm"]
        controls = dict(nominal=[row["initial"]["width_mm"]/2]*2, average=[(a+b)/2]*2,
                        identified=[a, b], swapped=[b, a], other_records=transfer(row, distinct))
        for name, arms in controls.items():
            row["models"][name] = ideal(row, arms) | dict(contact_arms_mm=arms)
    if rapier:
        for name in ("nominal", "identified"):
            trials = [dict(initial=r["initial"] | dict(contact_arms_mm=r["models"][name]["contact_arms_mm"]),
                           measured=r["measured"]) for r in rows]
            solver = simulate(trials)
            for row, t in zip(rows, trials, strict=True):
                for hz in RATES:
                    row["models"][f"rapier_{hz}_{name}"] = t[hz]
        return solver


def summarize(rows, model):
    control = model.replace("identified", "nominal") if model.startswith("rapier") else "nominal"
    done = [r for r in rows if r["models"][model]["status"] == "complete"]
    larger = [r for r in done if r["models"][model]["peak_deg"] > math.degrees(r["initial"]["angle_rad"])]
    stats = dict(complete=len(done),
                 other_outcomes=[r["test"] for r in rows if r["models"][model]["status"] != "complete"],
                 true_increases=sum(r["measured"]["increased"] for r in larger),
                 false_increases=sum(not r["measured"]["increased"] for r in larger),
                 observed_increases=sum(r["measured"]["increased"] for r in rows))
    if not done:
        return stats
    common = [r for r in done if r["models"][control]["status"] == "complete"]
    for key in ("peak_error_deg", "duration_error_ms"):
        def rms(sample, name):
            return math.sqrt(statistics.mean(r["models"][name][key]**2 for r in sample)) if sample else None
        stats[key] = dict(rms=rms(done, model), paired=len(common),
                          paired_rms=rms(common, model), paired_nominal_rms=rms(common, control))
    return stats


def compare(archive=None, *, rapier=False):
    arcs = load_table(archive)
    report = dict(source="https://doi.org/10.60756/uminho-jh25", archive_sha256=ARCHIVE_SHA256,
                  archive_checked=archive is not None, arcs_sha256=TABLE_SHA256,
                  engineering_verification=False, units="mm, s, deg unless marked",
                  scope="Conditional on measured rocking history and a known turning point. "
                        "Arms are inferred dynamic parameters, not measured contact locations.")
    trials = observations()
    for peak in (1, 3):
        rows = [prepare(t, arcs, peak) for t in trials]
        solver = evaluate(rows, rapier)
        if solver:
            report["solver"] = solver
        distinct = unique(rows)
        clean = [r for r in distinct if not r["marker_gap_frames"]]
        # Recompute donor controls with the same eligibility on both sides.
        clean = [r | dict(models=r["models"] | {"other_records": ideal(r, transfer(r, clean))}) for r in clean]
        reports = {key: {model: summarize(group, model) for model in rows[0]["models"]}
                   for key, group in [("all", rows), ("distinct", distinct), ("complete_markers", clean)]}
        report[f"peak_{peak}_to_{peak+1}"] = dict(summary=reports, trials=rows)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, help="verify derived data against BED 92 RockMasonry1.rar")
    parser.add_argument("--rapier", action="store_true", help="also run the shared simulation at both rates")
    print(json.dumps(compare(**vars(parser.parse_args())), allow_nan=False, indent=2))
