"""Score uninterrupted BED 92 motion from the first recorded turn to the stop frame."""
import argparse
import hashlib
import json
import shutil
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from alberti_physics.compliance import G, swing
from compare import CASES

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from compare_rocking import ARCHIVE_SHA256, FPS

TRIALS = ("BlockGroup_1_n1", "BlockGroup_6_n1", "BlockGroup_12_n1")


def read(folder):
    body = np.loadtxt(folder / "Singular_data.txt")
    peak = np.loadtxt(folder / "HalfCycle_and_Impact_data.txt", max_rows=1)
    first, last = int(peak[2]), int(body[19])
    clock, y, z, angle = np.loadtxt(folder / "TimeHistory_data.txt", usecols=(0, 2, 3, 4),
                                   unpack=True)[:, first:last+1]
    frames = np.arange(first, last+1)
    if (not np.allclose(clock, frames/FPS, atol=1e-7, rtol=1e-6) or angle[0] != peak[1]
            or not np.isfinite([angle, y, z]).all()):
        raise ValueError(f"Inconsistent camera record in {folder.name}")
    mass, width, height, length = body[:4]
    return (mass, width, length, height, angle[0]), (frames-first)/FPS, (angle, y-y[0], z-z[0])


def crossings(times, angle):
    # Upright passage is visible to the camera. The actual force impulse is not.
    change = np.flatnonzero(np.diff(np.signbit(angle)))
    return times[change] - angle[change]*np.diff(times)[change]/np.diff(angle)[change]


def score(times, body, observed, model):
    if model["status"] != "complete":
        return model
    m, w, _, h, _ = body
    predicted = model["angle_rad"], model["displacement_y_m"], model["displacement_z_m"]

    def rms(errors):
        return float(np.sqrt(np.mean(errors**2)))

    def indicators(angle, y, z):
        upright = crossings(times, angle)
        drift = None
        if len(upright) >= 3:
            positions = np.interp(upright[:3], times, y)
            drift = float(1000*(positions[2] - positions[0]))
        # Compare the same camera-band estimate on both sides. Marker centroid
        # approximates COM. Omit out-of-plane motion and unmeasured spring storage.
        omega, vy, vz = np.gradient(np.array([angle, y, z]), 1/FPS, axis=1)
        kinetic = m/2*(vy**2 + vz**2 + (w*w+h*h)/12*omega**2)
        loss = kinetic[0] - kinetic - m*G*z
        return upright, drift, loss

    actual, measured_drift, measured_loss = indicators(*observed)
    forecast, predicted_drift, predicted_loss = indicators(*predicted)
    delta, dy, dz = (a-b for a, b in zip(predicted, observed, strict=True))
    return dict(status="complete", camera_frames=len(times),
                angle_rms_deg=rms(np.degrees(delta)), y_proxy_rms_mm=rms(dy*1000),
                z_proxy_rms_mm=rms(dz*1000), loss_proxy_rms_mj=rms((predicted_loss-measured_loss)*1000),
                measured_crossings=len(actual), predicted_crossings=len(forecast),
                first_crossing_error_ms=float(1000*(forecast[0]-actual[0])) if len(forecast) and len(actual) else None,
                measured_cycle_drift_mm=measured_drift, predicted_cycle_drift_mm=predicted_drift,
                simulated_loss_j=float(model["loss_j"][-1]),
                max_relative_energy_residual=model["max_relative_energy_residual"])


def run(job):
    folder, case, tolerance = job
    body, times, observed = read(folder)
    try:
        result = swing(*body, sample_times_s=times, tolerance=tolerance, **CASES[case])
    except (ValueError, ArithmeticError, RuntimeError) as exc:
        result = dict(status="failed", detail=str(exc))
    return dict(test=folder.name, case=case, tolerance=tolerance, duration_s=float(times[-1]),
                **score(times, body, observed, result))


def compare(archive, workers):
    with archive.open("rb") as file:
        if hashlib.file_digest(file, "sha256").hexdigest() != ARCHIVE_SHA256:
            raise ValueError("Expected the original BED 92 RockMasonry1.rar")
    with TemporaryDirectory() as temp:
        tables = ("Singular_data", "HalfCycle_and_Impact_data", "TimeHistory_data")
        paths = [f"DATA_FreeRocking/{trial}/{table}.txt" for trial in TRIALS for table in tables]
        subprocess.run([shutil.which("bsdtar") or "tar", "-xf", str(archive), "-C", temp, *paths], check=True)
        jobs = [(Path(temp)/"DATA_FreeRocking"/trial, case, tol) for trial in TRIALS
                for case in CASES for tol in (1e-7, 1e-8)]
        with ProcessPoolExecutor(max_workers=workers) as pool:
            results = list(pool.map(run, jobs))
    changed = []
    for base, fine in zip(results[::2], results[1::2], strict=True):
        if (base["status"] != "complete" or fine["status"] != "complete"
                or base["predicted_crossings"] != fine["predicted_crossings"]):
            changed.append(dict(test=base["test"], case=base["case"]))
    return dict(source="https://doi.org/10.60756/uminho-jh25", archive_sha256=ARCHIVE_SHA256,
                fps=FPS, cases=CASES, friction=0.7, slip_scale_m_s=1e-4,
                unresolved_crossing_counts=changed,
                limits="Static friction substituted for sliding. Damping is a sensitivity study. "
                       "Marker displacement, upright crossings and energy change are proxies. "
                       "Complete means the integration returned every frame, regardless of agreement.",
                results=results, engineering_verification=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--workers", type=int, default=1)
    print(json.dumps(compare(**vars(parser.parse_args())), indent=2, allow_nan=False))
