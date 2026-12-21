"""Compare a sliding-force fit with a separate group of dry block-on-ring tests."""

import argparse
import hashlib
import io
import json
import math
import shutil
import subprocess
import zipfile
from pathlib import Path
from statistics import mean


ARCHIVE_SHA256 = "6daadf0ea913447d02e78355532d9eb89523635d999da8d8864e382edbabaa58"
DATA_SHA256 = "11180192dfd9abfc17280e35a5466579c4983a464fa1a75f7a4161acfd6826ff"
FIT_IDS = range(555689, 555693)
HELD_OUT_IDS = range(555693, 555697)
NORMAL_N = 16  # 1 MPa on 16 mm²
SPEED_M_S = 1


def extract(path):
    import numpy as np

    with path.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != ARCHIVE_SHA256:
            raise ValueError("Expected the original Mendeley nbz7hs4ckn v1 ZIP")
        runs = []
        with zipfile.ZipFile(stream) as archive:
            for test_id in (*FIT_IDS, *HELD_OUT_IDS):
                name = f"nbz7hs4ckn-1/{test_id:08d}.0001.proc"
                data = np.loadtxt(io.BytesIO(archive.read(name)))
                seconds = np.rint(data[:, 12])
                keep = (seconds >= 10800) & (seconds < 21600)
                if not np.array_equal(seconds[keep], np.arange(10800, 21600)):
                    raise ValueError(f"Unexpected elapsed time in {name}")
                window = data[keep]
                if not (np.all(window[:, 5] == 16) and np.all(window[:, 6] == 1)
                        and np.all(window[:, 13] > 0)):
                    raise ValueError(f"Unexpected area, pressure or slip in {name}")
                force = np.rint(window[:, 1] * 1000).astype(np.int64)
                if not np.array_equal(force / 1000, window[:, 1]):
                    raise ValueError(f"Expected millinewton resolution in {name}")
                channels = window[:, [9, 10, 13]].astype("<f8").tobytes()
                runs.append(dict(
                    id=test_id, count=len(force), sum_mN=int(force.sum()),
                    sum_squares_mN2=int(force @ force), min_mN=int(force.min()),
                    max_mN=int(force.max()), final_distance_m=float(data[-1, 14]),
                    ambient_humidity_speed_sha256=hashlib.sha256(channels).hexdigest(),
                ))
    return dict(
        source="https://doi.org/10.17632/nbz7hs4ckn.1", authors="Andreas Gebhard and Marc Fickert",
        license="https://creativecommons.org/licenses/by/4.0/", archive_sha256=ARCHIVE_SHA256,
        changes="Force moments and channel fingerprints for seconds 10800 to 21599, plus final distance.",
        runs=runs,
    )


def simulate(mu):
    command = ["vp", "exec", "node"] if shutil.which("vp") else ["node"]
    # All tests have the same load. Probe the contact solver once per rate.
    inputs = dict(kind="steady", mu=mu, normalN=NORMAL_N, speedMps=SPEED_M_S)
    return json.loads(subprocess.check_output(
        [*command, "packages/workbench-viewer/src/contactBench.ts"],
        cwd=Path(__file__).resolve().parents[3], input=json.dumps(inputs, allow_nan=False).encode(), timeout=90,
    ))


def mean_force(run):
    return run["sum_mN"] / run["count"] / 1000


def score(run, predicted):
    count = run["count"]
    measured = mean_force(run)
    bias = predicted - measured
    # For a constant prediction, mean squared error = bias² + population variance.
    variance = (count * run["sum_squares_mN2"] - run["sum_mN"] ** 2) / count**2 / 1e6
    rms = math.sqrt(bias**2 + variance)
    largest = max(abs(predicted - run[key] / 1000) for key in ("min_mN", "max_mN"))
    return dict(bias_n=bias, rms_n=rms, relative_rms_pct=100 * rms / measured,
                max_abs_error_n=largest)


def contact_measurements(data, surface):
    from alberti_physics.contact_calibration import Measurements

    traces = []
    for run in data["runs"]:
        role = "fit" if run["id"] in FIT_IDS else "held_out"
        sample = dict(speed_mm_s=SPEED_M_S * 1000, normal_n=NORMAL_N, tangent_n=-mean_force(run))
        traces.append(dict(id=str(run["id"]), kind="sliding", role=role, samples=[sample]))
    return Measurements.model_validate(dict(
        protocol="alberti.contact/1", interface=surface,
        source=dict(description=f"{data['authors']}, {data['source']} (CC BY 4.0, {data['license']}). "
                                "Corrected force averaged per run and signed against slip.",
                    instrument="Tribologic GmbH block-on-ring tribometer",
                    recorded="Published 2022-04-20, elapsed seconds 10800 through 21599",
                    synthetic=False),
        conditions=f"Nominal load {NORMAL_N} N and speed {SPEED_M_S} m/s. "
                   "One mean per run, four runs per group, one held-out group.",
        traces=traces,
    ))


def compare(archive=None, *, rapier=False, contact_out=None):
    data = extract(archive) if archive else json.loads(Path(__file__).with_name("repeats.json").read_bytes())
    digest = hashlib.sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()
    if digest != DATA_SHA256:
        raise ValueError("Unexpected test data, check repeats.json and the source archive")
    runs = {run["id"]: run for run in data["runs"]}
    fit = [mean_force(runs[i]) for i in FIT_IDS]
    mu = mean(fit) / NORMAL_N
    predictions = {"direct": mu * NORMAL_N}
    report = dict(
        source=data["source"], archive_sha256=ARCHIVE_SHA256, data_sha256=digest,
        surface="Victrex PEEK FG340 on AISI 52000 steel, dry", nominal_normal_n=NORMAL_N,
        nominal_speed_m_s=SPEED_M_S, seconds=[10800, 21599], engineering_verification=False,
        measured_static_mu=None, sliding_mu=mu, fit_mean_force_n=dict(zip(FIT_IDS, fit, strict=True)),
        predictions_n=predictions, held_out=[],
    )
    if rapier:
        result = simulate(mu)
        report["rapier_version"] = result["version"]
        report["rapier_speed_m_s"] = SPEED_M_S
        for hz in ("240", "480"):
            predictions[f"rapier_{hz}_hz"] = result["force_n"][hz]
    for test_id in HELD_OUT_IDS:
        run = runs[test_id]
        report["held_out"].append(dict(
            id=test_id, count=run["count"], measured_mean_n=mean_force(run),
            errors={model: score(run, force) for model, force in predictions.items()},
        ))
    if contact_out is not None:
        spec = contact_measurements(data, report["surface"])
        contact_out.write_text(spec.model_dump_json(indent=2) + "\n", encoding="utf-8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--archive", type=Path, help="recompute the pinned summaries from the original ZIP")
    parser.add_argument("--rapier", action="store_true", help="also probe steady slip at 240 and 480 Hz")
    parser.add_argument("--contact-out", type=Path, help="save eight sliding means for tcad_contact_calibrate")
    print(json.dumps(compare(**vars(parser.parse_args())), allow_nan=False, indent=2))
