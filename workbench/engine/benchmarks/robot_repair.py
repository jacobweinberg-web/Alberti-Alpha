"""Prepare a broken robot or check a trusted geometry repair against the same brief."""

import argparse
import json
import re
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

from tcad import history, objectives
from tcad.completion import isolated_trials
from tcad.pipeline import _INTERFERENCE_TOLERANCE_MM3, criteria, stale
from tcad.schema import SchemaError, load_design
from tcad.travel_repair import _passed

from design_trials import BRIEFS, score
from neck_geometry import EPS

CHECKOUT = Path(__file__).resolve().parents[3]
EXAMPLE = CHECKOUT / "workbench/examples/turning_robot"
FAULTS = {"sampled_capture", "solid_stops"}


def _broken_copy(folder):
    for name in ("design.yaml", "base/subsystem.yaml", "base/model.py", "head/subsystem.yaml"):
        path = folder / name
        path.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(EXAMPLE / name, path)
    source = (EXAMPLE / "head/model.py").read_text(encoding="utf-8")
    source = re.sub(r"^(?:KEY_IN,|    key =|    yield key ).*\n", "", source, flags=re.M)
    source = re.sub(r"^(POST, SLEEVE, HOOK, .*?= [^,]+, [^,]+, )[\d.]+", r"\g<1>6.15", source, flags=re.M)
    (folder / "head/model.py").write_text(source, encoding="utf-8")
    tree = load_design(folder)
    objectives.baseline(tree, {}, criteria(tree), False)
    return tree


def _score(seed, results):
    row = score("robot", seed, results)
    report = json.loads((results / "report.json").read_bytes())
    if stale(load_design(seed), report):
        raise ValueError("Design or evaluator changed during scoring")
    row.update({key: report[key] for key in ("requirements_sha256", "objective_stamp")})
    row["passed_checks"] = sorted(_passed(report))
    return row


def _check_baseline(row):
    failed = {key for key, passed in row["checks"].items() if not passed}
    readings = row["measurements"]
    overlaps = [readings["overlap_at_0_61_mm_lift_mm3"], *readings["stop_overtravel_mm3"]]
    if (row["brief"] != BRIEFS["robot"] or failed != FAULTS or not row["checks"]["torque_trial"]
            or max(overlaps) > _INTERFERENCE_TOLERANCE_MM3):
        raise ValueError("Expected the original brief and both physical defects with working playback")


def prepare(trial):
    trial.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=trial.parent) as tmp:
        folder = Path(tmp) / "trial"
        _broken_copy(folder / "candidate")
        before = isolated_trials(folder / "candidate", folder / "before", _score)
        _check_baseline(before)
        shutil.copytree(folder / "candidate", folder / "before/source")
        (folder / "brief.md").write_text(before["brief"] + "\n", encoding="utf-8")
        folder.rename(trial)
    print(f"Repair the geometry in {trial / 'candidate'}. See brief.md and before/comparison.json.")


def _compare(before, after):
    for key in ("brief", "requirements_sha256", "objective_stamp", "physics_sha256"):
        if not before[key] or after[key] != before[key]:
            raise ValueError(f"Cannot compare revisions with different {key}")
    for key in ("viewer_physics_sha256", "worker_sha256"):
        if after["measurements"].get(key) != before["measurements"][key]:
            raise ValueError(f"Missing or changed {key}")
    missing = sorted(set(before["passed_checks"]) - set(after["passed_checks"]))
    failed = sorted(key for key in before["checks"].keys() | after["checks"].keys()
                    if not after["checks"].get(key))
    gap = after["measurements"].get("nearest_coaxial_gap_mm")
    if gap is None or gap + EPS < before["measurements"]["nearest_coaxial_gap_mm"]:
        failed.append("REQ-BORE")
    if before["source_sha256"] == after["source_sha256"]:
        failed.append("unchanged_source")
    return dict(recovered=not (failed or missing), failed=failed, lost_engine_passes=missing,
                original_source_sha256=before["source_sha256"], **after)


def verify(trial, out):
    before = json.loads((trial / "before/comparison.json").read_bytes())
    _check_baseline(before)
    if (trial / "brief.md").read_text(encoding="utf-8").strip() != before["brief"]:
        raise ValueError("The assigned brief changed")
    candidate = trial / "candidate"
    with TemporaryDirectory(dir=trial.parent) as tmp:
        original = _broken_copy(Path(tmp))
        if before["source_sha256"] != history.source_digest(original):
            raise ValueError("Broken source changed. Prepare a new trial.")
        edited = load_design(candidate)
        if (edited.spec != original.spec or objectives.inspect(edited) != objectives.inspect(original)
                or [n.spec for n in edited.walk()] != [n.spec for n in original.walk()]):
            raise ValueError("Keep the original manifests and saved objectives. Edit geometry only.")

    def evaluate(seed, results):
        return _compare(before, _score(seed, results))

    return isolated_trials(candidate, out, evaluate)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("prepare").add_argument("trial", type=Path)
    check = commands.add_parser("verify")
    check.add_argument("trial", type=Path)
    check.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    trial = args.trial.resolve()
    target = args.out if args.command == "verify" else args.trial
    if (trial.is_relative_to(CHECKOUT) or target.resolve().is_relative_to(CHECKOUT)
            or target.exists() or target.is_symlink()):
        parser.error("Use paths outside the checkout and a fresh output folder")
    try:
        if args.command == "prepare":
            prepare(trial)
            return 0
        result = verify(trial, args.out)
    except (OSError, SchemaError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    print(json.dumps({k: result[k] for k in ("recovered", "failed", "lost_engine_passes", "verdict")}))
    return int(not result["recovered"])


if __name__ == "__main__":
    raise SystemExit(main())
