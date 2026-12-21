"""Fit axial compression on the unshod College Park heel and forefoot separately."""

import argparse
import hashlib
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np

from alberti_physics.contact_calibration import Measurements, fit


SHA256 = "16b8ad809607908bfe73dff4a0981aced099fd78c8d5095550d420b8ee5900be"
TESTS = {"Heel": range(99, 104), "Keel": range(94, 99)}
PRIMARY_RADIUS_MS = 100


def cycle(archive, side, number):
    path = f"RawData/College Park/CollegePark_Barefoot_{side}/Test{number}.Stop.csv"
    with archive.open(path) as csv:
        time, step, position, load = np.loadtxt(
            csv, delimiter=",", skiprows=1, usecols=(0, 4, 6, 7), unpack=True
        )
    ms = np.rint(time * 1000).astype(int)
    baseline = (step == 4) & (ms >= ms[step == 5][0] - 500)
    # Step transitions repeat the same observation when elapsed time resets.
    keep = ((step == 5) | (step == 6)) & np.r_[True, np.diff(ms) > 0]
    return ms[keep], position[baseline].mean() - position[keep], -load[keep], -load[baseline].mean()


def slopes(ms, depth_mm, radius_ms):
    """Local linear fit on actual sample times, clipped at cycle endpoints."""
    starts = np.searchsorted(ms, ms - radius_ms)
    ends = np.searchsorted(ms, ms + radius_ms, side="right")
    for start, end in zip(starts, ends, strict=True):
        t = ms[start:end]
        dt = (t - t.mean()) / 1000
        yield (dt @ depth_mm[start:end]) / (dt @ dt)


def measurements(side, cycles, radius_ms):
    traces = []
    for i, (number, (ms, depth, force, preload)) in enumerate(cycles.items()):
        rates = slopes(ms, depth, radius_ms)
        samples = [dict(indentation_mm=x, rate_mm_s=v, normal_n=f)
                   for x, v, f in zip(depth, rates, force, strict=True)]
        traces.append(dict(id=f"Test{number}", role="fit" if i < 3 else "held_out",
                           kind="compression", preload_n=preload, samples=samples))
    angle = "15 deg decline" if side == "Heel" else "20 deg incline"
    payload = dict(
        protocol="alberti.contact/1",
        source=dict(description="Matthew Justin Major, Raw instantaneous force-displacement data, "
                                "https://doi.org/10.18131/g3-m86n-mn57 (CC BY 4.0). "
                                "Second cycles with derived position rates.",
                    instrument="Instron 8800, axial load and position",
                    recorded="Acquisition date unspecified, published 2021-05-10", synthetic=False),
        interface=f"College Park Accent, barefoot {side}, whole assembly axial response",
        conditions=f"{angle}, nominal 100 to 1230 to 100 N at 200 N/s. "
                   f"Step 4 final 0.5 s datum, steps 5-6, local slope radius {radius_ms} ms.",
        traces=traces,
    )
    return Measurements.model_validate(payload)


def compare(path, out=None):
    with path.open("rb") as file:
        if hashlib.file_digest(file, "sha256").hexdigest() != SHA256:
            raise ValueError("Expected the original RawData.zip from DOI 10.18131/g3-m86n-mn57")
    results = {}
    with ZipFile(path) as archive:
        for side, numbers in TESTS.items():
            cycles = {n: cycle(archive, side, n) for n in numbers}
            spec = measurements(side, cycles, PRIMARY_RADIUS_MS)
            result = fit(spec)
            sensitivity = {ms: fit(measurements(side, cycles, ms))["parameters"]
                           for ms in (50, 200)}
            results[side] = dict(primary=result, alternate_slope_radius_ms=sensitivity)
            if out is not None:
                out.mkdir(parents=True, exist_ok=True)
                (out / f"major-{side.lower()}.json").write_text(spec.model_dump_json(), encoding="utf-8")
    return dict(engineering_verification=False, archive_sha256=SHA256,
                primary_slope_radius_ms=PRIMARY_RADIUS_MS, results=results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, help="Major (2021) RawData.zip")
    parser.add_argument("--out", type=Path, help="also save the two primary measurement files")
    print(json.dumps(compare(**vars(parser.parse_args())), indent=2, allow_nan=False))
