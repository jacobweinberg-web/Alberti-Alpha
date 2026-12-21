"""Compare input encoder and tachometer counts on independent gearbox recordings."""
import argparse
import hashlib
import json
from pathlib import Path

from alberti_physics.speed_check import SpeedCheck, compare


def inputs():
    raw = json.loads(Path(__file__).with_name("gearbox.json").read_bytes())
    digest = hashlib.sha256(json.dumps(raw, sort_keys=True).encode()).hexdigest()
    if digest != "e50199afa87f05b82f8255c099c4302fddb94d4f50f001604caf8382e7a32b99":
        raise ValueError("Unexpected gearbox measurements")
    # Only file 3 establishes the pulse ratio. Hold entire other files back.
    baseline = raw["complete_intervals"]["3"]["encoder_histogram"]
    pulses, = map(int, baseline)
    windows, totals, matched = [], [], {}
    for test in (1, 2, 4):
        intervals = raw["complete_intervals"][str(test)]
        histogram = intervals["encoder_histogram"]
        turns = intervals["periods"]
        observed = sum(int(k) * v for k, v in histogram.items())
        excess = observed - turns * pulses
        matched[test] = dict(
            tachometer_periods=turns, matching_periods=histogram.get(str(pulses), 0),
            encoder_excess_counts=excess,
            difference_rpm=60 * raw["sample_hz"] * excess / (pulses * intervals["elapsed_samples"]),
            stable_total_at_shifted_thresholds=all(
                n == observed for n in intervals["encoder_total_at_minus_plus_half_volt"]),
        )
        rows = [r for r in raw["windows"] if r["test"] == test]
        fields = ("duration_s", "encoder_counts", "tachometer_counts")
        windows.extend({k: r[k] for k in ("id", *fields)} for r in rows)
        totals.append(dict(id=f"file-{test}", **{k: sum(r[k] for r in rows) for k in fields},
                           encoder_peak_hz=max(r["encoder_counts"] / r["duration_s"] for r in rows),
                           tachometer_peak_hz=max(r["tachometer_counts"] / r["duration_s"] for r in rows)))

    def spec(rows):
        return SpeedCheck.model_validate(dict(
            protocol="alberti.speed_check/1", source=raw["source"], synthetic=False, scale_inferred=True,
            encoder=dict(instrument="Ecn In", pulses_per_rev=pulses, counts_per_pulse=1,
                         turns_per_output_rev=1, frequency_limit_hz=8000),
            tachometer=dict(instrument="Tacho", pulses_per_rev=1, counts_per_pulse=1,
                            turns_per_output_rev=1, frequency_limit_hz=8000),
            duration_error_s=1 / raw["sample_hz"], tolerance_rpm=15, windows=rows,
        ))
    return raw["sha256"], spec(windows), spec(totals), matched


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, help="write the whole-record speed-check input to a new file")
    archive, short, whole, matched = inputs()
    output = parser.parse_args().out
    if output:
        with output.open("x", encoding="utf-8", newline="\n") as file:
            file.write(whole.model_dump_json(indent=2) + "\n")
    print(json.dumps(dict(archive_sha256=archive, engineering_verification=False,
                          complete_tachometer_periods=matched,
                          half_second=compare(short), whole_record=compare(whole)), indent=2, allow_nan=False))
