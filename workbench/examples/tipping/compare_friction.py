"""Test constant sliding friction on the Jebali et al. archive, separately from tipping."""

import argparse
import hashlib
import io
import json
import shutil
import subprocess
import zipfile
from pathlib import Path

import numpy as np

FINISH = {"BL5": "shot peened", "GL2": "shot peened",
          "ES3": "grooved and shot peened", "ES5": "grooved and shot peened"}
CONDITION = {"1": "single wetting", "2": "periodic wetting", "3": "grease and periodic wetting"}


def surface(name, normal, time, force):
    disc = Path(name).name.split("-")[0]
    protocol = Path(name).parent.name.split("_")[1]
    # Seven disjoint windows preserve time dependence. Treating every
    # 100 Hz reading as an independent trial would overstate precision.
    estimates = []
    for start in range(5, 215, 30):
        window = (time >= start) & (time < start + 30)
        n = normal[window]
        estimates.append(float((n @ force[window]) / (n @ n)))
    return dict(pair=["steel", "rubber"], disc=disc, finish=FINISH[disc],
                protocol=protocol, condition=CONDITION[protocol], measured_static_mu=None,
                sliding_mu_30s_fit_range=[min(estimates), max(estimates)],
                replicate_uncertainty=None)


def compare(path: Path, *, rapier: bool = False) -> dict:
    with path.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()
    if digest != "3694cc65fa673d6f7e8eb65c7cf701b8ff5412c256977ce20db34121d5edf666":
        raise ValueError("Expected the original Zenodo 14959103 COF archive")
    trials = []
    inputs, targets, fit_sums = [], [], []
    with zipfile.ZipFile(path) as archive:
        for name in sorted(archive.namelist()):
            if not name.endswith(".csv"):
                continue
            # CETR records T in seconds, Fz and Ff in N. Ignore the first five seconds.
            normal, time, force = np.loadtxt(io.BytesIO(archive.read(name)), delimiter=",",
                                            skiprows=20, usecols=(1, 8, 9), unpack=True)
            fit = (time >= 5) & (time < 215)
            test = (time >= 215) & (time < 425)
            xy, xx = normal[fit] @ force[fit], normal[fit] @ normal[fit]
            fit_sums.append((xy, xx))
            mu = xy / xx
            error = mu * normal[test] - force[test]
            inputs.append(dict(mu=float(mu), loads=normal[test].tolist()))
            targets.append(force[test])
            rms = np.sqrt(np.mean(error**2))
            trials.append(dict(file=name, fit_count=int(fit.sum()), test_count=int(test.sum()),
                               surface=surface(name, normal, time, force),
                               mu=float(mu), bias_n=float(error.mean()), rms_n=float(rms),
                               relative_rms_pct=float(100 * rms / np.mean(np.abs(force[test])))))
    # Each protocol directory has four surfaces. For transfer, exclude all
    # friction observations from the target surface, including initial ones.
    transfer = []
    for row, trial, target in zip(trials, inputs, targets, strict=True):
        peers = [j for j, other in enumerate(trials)
                 if other is not row and Path(other["file"]).parent == Path(row["file"]).parent]
        if len(peers) != 3:
            raise ValueError("Expected three other surfaces per protocol")
        xy, xx = np.sum([fit_sums[j] for j in peers], axis=0)
        mu = float(xy / xx)
        transfer.append(dict(mu=mu, loads=trial["loads"]))
        error = mu * np.asarray(trial["loads"]) - target
        rms = np.sqrt(np.mean(error**2))
        row["other_surfaces"] = dict(mu=mu, fit_files=[trials[j]["file"] for j in peers],
                                     relative_rms_pct=float(100 * rms / np.mean(np.abs(target))))
    report = dict(source="https://doi.org/10.5281/zenodo.14959103", archive_sha256=digest,
                  engineering_verification=False, independent_trials=False, trials=trials)
    if rapier:
        report["rapier_version"] = simulate(inputs, targets, trials)
        version = simulate(transfer, targets, [row["other_surfaces"] for row in trials])
        if report["rapier_version"] != version:
            raise ValueError("Rapier version changed during comparison")
    return report


def worker(inputs):
    root = Path(__file__).resolve().parents[3]
    vp = shutil.which("vp")
    command = [vp, "exec", "node"] if vp else ["node"]
    raw = subprocess.check_output(
        [*command, "packages/workbench-viewer/src/contactBench.ts"], cwd=root,
        input=json.dumps(inputs, allow_nan=False).encode(), timeout=180,
    )
    return json.loads(raw)


def simulate(inputs, targets, trials):
    result = worker(inputs)
    for row, target, predictions in zip(trials, targets, result["predictions"], strict=True):
        row["rapier"] = {}
        for hz in ("240", "480"):
            predicted = np.asarray(predictions[hz], dtype=float)
            if predicted.shape != target.shape or not np.isfinite(predicted).all():
                raise ValueError("Invalid Rapier force trace")
            error = predicted - target
            rms = np.sqrt(np.mean(error**2))
            row["rapier"][hz] = dict(bias_n=float(error.mean()), rms_n=float(rms),
                                     relative_rms_pct=float(100 * rms / np.mean(np.abs(target))))
    return result["version"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("archive", type=Path)
    parser.add_argument("--rapier", action="store_true", help="also simulate sliding at 240 and 480 Hz")
    parser.add_argument("--breakaway", nargs=3, metavar=("DISC", "PROTOCOL", "STATIC_MU"),
                        help="run a simulated 24 N normal-load pull with an assumed static coefficient")
    args = parser.parse_args()
    report = compare(args.archive, rapier=args.rapier)
    if args.breakaway:
        disc, protocol, value = args.breakaway
        if disc not in FINISH or protocol not in CONDITION:
            parser.error("Expected BL5, GL2, ES3 or ES5 and protocol 1, 2 or 3")
        trial, = [t for t in report["trials"] if t["surface"]["disc"] == disc
                  and t["surface"]["protocol"] == protocol]
        try:
            static = float(value)
        except ValueError:
            parser.error("Expected a numeric static coefficient")
        if not trial["mu"] <= static <= 1:
            parser.error("Expected a static coefficient from the sliding coefficient through 1")
        report["breakaway"] = dict(file=trial["file"], assumed_static_mu=static,
                                   fitted_sliding_mu=trial["mu"], normal_n=24, measured_onset_n=None,
                                   simulation=worker(dict(kind="breakaway", staticMu=static, slidingMu=trial["mu"])))
    print(json.dumps(report, allow_nan=False, indent=2))
