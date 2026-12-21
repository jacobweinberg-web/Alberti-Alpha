"""Repeatable control/defect pairs against the CAD verification functions."""

import argparse
from collections import Counter
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import random
import runpy
import secrets

from tcad import adversarial_limits, adversarial_dynamic, adversarial_hinge, adversarial_motion, adversarial_mount, adversarial_structure
from tcad.provenance import physics_identity

EXAMPLE = Path(__file__).resolve().parents[3] / "examples/tool_organizer"
OPENINGS = ("diameter", "depth", "floor", "shaft_fit")
MODULES = (adversarial_motion, adversarial_hinge, adversarial_mount, adversarial_dynamic, adversarial_structure, adversarial_limits)
EVALUATORS = {family: module.evaluate for module in MODULES for family in module.FAMILIES}
FAMILIES = (*OPENINGS, *EVALUATORS)


@lru_cache(maxsize=1)
def organizer():
    from tcad.schema import load_design

    tree = load_design(EXAMPLE)
    return tree


def opening(family, index, seed, defect):
    from build123d import Box, Pos
    from tcad.pipeline import Built, Report, _check_openings
    from tcad.schema import ShaftFit

    tree = organizer().model_copy(deep=True)
    module = runpy.run_path(str(EXAMPLE / "holder/model.py"))
    sockets = module["SOCKETS"]
    rng = random.Random(f"{seed}:{family}:{index}")
    i = index % len(sockets)
    x, y, diameter, depth = sockets[i]
    target = tree.spec.requirements[i]
    assert target.bore.center_mm[:2] == (x, y)
    delta = rng.uniform(0.025, 1.4) if defect else rng.uniform(0.0001, 0.009)
    if family == "diameter":
        diameter += delta * (-1 if index % 2 else 1)
    elif family == "depth":
        depth += delta * (-1 if index % 2 else 1)
    elif family == "shaft_fit":
        # Diametral play is 0.6 +/- 0.1. The tight side has 0.25 mm radial
        # play before offsets. A 0.1 mm minimum leaves 0.15 mm to share.
        shift = rng.uniform(0.151, 0.28) if defect else rng.uniform(0.01, 0.149)
        target.bore.fit = ShaftFit(shaft_tolerance_mm=0.05, bore_tolerance_mm=0.05,
                                   shaft_position_mm=shift / 2, bore_position_mm=shift / 2,
                                   min_clearance_mm=0.2, max_clearance_mm=1.5)
    sockets[i] = (x, y, diameter, depth)
    # Rebuild the example in memory. Keep the independent YAML targets unchanged.
    model = module["build"]()
    params = {"requirement": target.id, "socket_mm": sockets[i]}
    if family == "floor":
        model.part -= Box(1, 1, 2 * delta).moved(Pos(x + 2, y, 0))
        params["undercut_mm"] = delta
    elif family == "shaft_fit":
        params["combined_radial_offset_mm"] = shift
    item = Built(tree.subsystems[0], part=model.part, entities=model.resolve("holder")[0])
    report = Report(tree.spec.id)
    tree.spec.requirements = [target]
    _check_openings(tree, {"holder": item}, report)
    row, = report.requirements
    return row["status"], row["detail"], params


def evaluate(family, index, seed, defect):
    if family in OPENINGS:
        return opening(family, index, seed, defect)
    return EVALUATORS[family](family, index, seed, defect)


def trial(family, index, seed):
    results = {}
    for name in ("control", "defect"):
        try:
            status, detail, parameters = evaluate(family, index, seed, name == "defect")
            results[name] = dict(status=status, detail=detail, parameters=parameters)
        except Exception as exc:
            results[name] = dict(status="error", detail=f"{type(exc).__name__}: {exc}")
    expected = "not_checked" if family in ("access", "written_width") else "fail"
    control, defect = results["control"]["status"], results["defect"]["status"]
    if "error" in (control, defect):
        outcome = "error"
    elif control != "pass":
        outcome = "control_rejected"
    elif defect == expected:
        outcome = "flagged"
    elif defect == "pass":
        outcome = "false_pass"
    else:
        outcome = "unexpected"
    return dict(id=f"{family}-{index}", family=family, index=index, expected=expected, outcome=outcome, **results)


def suite_hash():
    paths = [Path(__file__), *(Path(module.__file__) for module in MODULES)]
    paths.extend(EXAMPLE / name for name in ("design.yaml", "holder/model.py", "holder/subsystem.yaml"))
    paths.append(EXAMPLE.parent / "solid_block/study.json")
    paths.append(EXAMPLE.parents[2] / "packages/workbench-viewer/src/adversarial.ts")
    return hashlib.sha256(b"".join(hashlib.sha256(p.read_bytes()).digest() for p in paths)).hexdigest()


def run(seed, families, indices):
    identity, versions = physics_identity(True, with_structures=True)
    suite = suite_hash()
    cases = [trial(f, i, seed) for f in families for i in indices]
    if identity != physics_identity(True, with_structures=True)[0] or suite != suite_hash():
        raise RuntimeError("Evaluator or fixture changed during evaluation")
    totals = Counter(c["outcome"] for c in cases)
    candidates = [
        {"seed": seed, "family": case["family"], "index": case["index"],
         "control": case["control"]["parameters"], "defect": case["defect"]["parameters"]}
        for case in cases if case["outcome"] in ("false_pass", "control_rejected", "unexpected")
    ]
    return {
        "regression_candidates": candidates,
        "schema": "tcad.adversarial/1", "seed": seed, "suite_sha256": suite,
        "engine_sha256": identity, "versions": versions,
        "summary": {"pairs": len(cases), "outcomes": dict(totals),
                    "controls_passed": sum(c["control"]["status"] == "pass" for c in cases),
                    "defects_passed": sum(c["defect"]["status"] == "pass" for c in cases),
                    "flagged_fraction": totals["flagged"] / len(cases)},
        "families": {f: dict(Counter(c["outcome"] for c in cases if c["family"] == f)) for f in families},
        "cases": cases,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    seeds = parser.add_mutually_exclusive_group()
    seeds.add_argument("--seed", type=int, default=42)
    seeds.add_argument("--discover", action="store_true", help="Generate and record a fresh random seed")
    parser.add_argument("--family", choices=FAMILIES)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--count", type=int, default=36, help="Pairs per family")
    group.add_argument("--index", type=int, help="Replay one zero-based index")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.count < 1 or (args.index is not None and args.index < 0):
        parser.error("count must be positive and index nonnegative")
    if args.out.exists():
        parser.error("choose a new report path")
    seed = secrets.randbits(32) if args.discover else args.seed
    print(f"Adversarial seed {seed}", flush=True)
    result = run(seed, [args.family] if args.family else FAMILIES,
                 range(args.count) if args.index is None else [args.index])
    encoded = json.dumps(result, indent=2, allow_nan=False)
    with args.out.open("x", encoding="utf-8") as stream:
        stream.write(encoded + "\n")
    print(json.dumps(result["summary"]))
    for case in result["cases"]:
        if case["outcome"] != "flagged":
            print(case["id"], case["outcome"], case["control"]["detail"], case["defect"]["detail"])
    return int(any(case["outcome"] != "flagged" for case in result["cases"]))


if __name__ == "__main__":
    raise SystemExit(main())
