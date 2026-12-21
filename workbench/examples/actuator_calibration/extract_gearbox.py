"""Extract unsigned rising-edge counts from the healthy Tecnalia gearbox tests."""

import argparse
from collections import Counter
import hashlib
import io
import json
import zipfile
from pathlib import Path

import numpy as np


SHA256 = "850f8c7d01c1976d860a2649f40c6ad320c9793fd4f843de778ca8235a58a6df"
SAMPLE_HZ = 20480
ROWS = 204800
WINDOW = SAMPLE_HZ // 2
FILES = {
    test: f"Gearbox variable conditions testing/Nextmon_GPS_{test}.txt"
    for test in (3, 1, 2, 4)
}
THRESHOLD_V = {"tachometer": 2.5, "encoder": 0.0, "output": 0.0}


def signals(archive, name):
    raw = archive.read(name)
    header, data = raw.split(b"Time (seconds) and Data Channels\r\n", 1)
    if (b"Legend\tTacho\tEcn In\tEnc Out\t" not in header
            or b"Volts/Unit\t1.000000\t1.000000\t1.000000\t" not in header):
        raise ValueError(f"Unexpected channels or scale in {name}")
    samples = np.loadtxt(io.BytesIO(data), usecols=(0, 1, 2, 3))
    if samples.shape != (ROWS, 4) or not np.isfinite(samples).all():
        raise ValueError(f"Invalid sample data in {name}")
    # The clock starts over in every 8192-row block. Assume consecutive blocks.
    if not np.allclose(samples[:, 0], (np.arange(ROWS) % 8192) / SAMPLE_HZ, rtol=0, atol=5.1e-9):
        raise ValueError(f"Unexpected block timing in {name}")
    return dict(zip(THRESHOLD_V, samples[:, 1:].T, strict=True))


def rises(values, threshold):
    return np.flatnonzero((values[:-1] <= threshold) & (values[1:] > threshold)) + 1


def extract(path):
    windows = []
    intervals = {}
    with path.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != SHA256:
            raise ValueError("Expected the original Mendeley whj3wxhw8j v1 ZIP")
        with zipfile.ZipFile(stream) as archive:
            for test, name in FILES.items():
                edges = {}
                channels = signals(archive, name)
                for key, values in channels.items():
                    edges[key] = rises(values, THRESHOLD_V[key])
                # Count complete tachometer periods only. Include the first edge
                # of a period and exclude the last, including at block boundaries.
                tach = edges["tachometer"]
                periods = np.diff(np.searchsorted(edges["encoder"], tach))
                if test == 3 and (len(periods) != 244 or not np.all(periods == 360)):
                    raise ValueError("Unexpected input pulses per baseline tachometer interval")
                alternatives = [rises(channels["encoder"], v) for v in (-0.5, 0.5)]
                intervals[test] = dict(
                    periods=len(periods), elapsed_samples=int(tach[-1] - tach[0]),
                    encoder_histogram=dict(Counter(periods.tolist())),
                    encoder_total_at_minus_plus_half_volt=[
                        int(np.diff(np.searchsorted(e, tach[[0, -1]]))[0]) for e in alternatives],
                )
                counts = {key: np.bincount(index // WINDOW, minlength=ROWS // WINDOW)
                          for key, index in edges.items()}
                for i in range(ROWS // WINDOW):
                    windows.append(dict(
                        id=f"{test}-{i + 1}", test=test, duration_s=WINDOW / SAMPLE_HZ,
                        encoder_counts=int(counts["encoder"][i]),
                        tachometer_counts=int(counts["tachometer"][i]),
                        output_counts=int(counts["output"][i]),
                    ))
    return dict(
        source="https://doi.org/10.17632/whj3wxhw8j.1", sha256=SHA256,
        author="Ignacio Gutierrez", license="https://creativecommons.org/licenses/by/4.0/",
        files=FILES, sample_hz=SAMPLE_HZ, rows_per_file=ROWS, threshold_v=THRESHOLD_V,
        changes="Unsigned rising edges per half second and complete tachometer period, assuming continuous 8192-row blocks.",
        limitations="Direction unknown. Pulse scales inferred. Enc Out shaft location uncertain.",
        complete_intervals=intervals, windows=windows,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--out", type=Path, default=Path("gearbox.json"))
    args = parser.parse_args()
    result = extract(args.archive)
    with args.out.open("x", encoding="utf-8", newline="\n") as out:
        json.dump(result, out, allow_nan=False, indent=2)
        out.write("\n")
