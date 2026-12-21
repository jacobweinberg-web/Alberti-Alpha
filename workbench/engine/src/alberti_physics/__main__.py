"""The same JSON operations are available from tcad physics and python -m alberti_physics."""

import argparse
import json
import sys
from pathlib import Path

from . import calibration, lab


def configure(parser: argparse.ArgumentParser) -> None:
    actions = parser.add_subparsers(dest="operation", required=True)
    actions.add_parser("inspect", help="show equations, units, provenance and the experiment schema")
    compare = actions.add_parser("compare", help="run both models and validate their trajectories")
    compare.add_argument("config", type=Path)
    compare.add_argument("--out", type=Path, required=True, help="new directory for evidence and plot")
    replay = actions.add_parser("replay", help="recompute a saved comparison without modifying it")
    replay.add_argument("folder", type=Path)
    replay.add_argument("--expect-sha256", help="externally retained evidence digest")
    calibrate = actions.add_parser("calibrate", help="fit linear drive v1 to measured load and speed")
    steps = calibrate.add_subparsers(dest="step", required=True)
    fit = steps.add_parser("fit", help="fit on fit traces, report held-out trace errors separately")
    fit.add_argument("measurements", type=Path)
    fit.add_argument("--out", type=Path, required=True, help="new directory for evidence and plot")
    again = steps.add_parser("replay", help="recompute a saved calibration without modifying it")
    again.add_argument("folder", type=Path)
    again.add_argument("--expect-sha256", help="externally retained evidence digest")
    speed = steps.add_parser("speed-check", help="compare synchronized encoder and independent tachometer pulses")
    speed.add_argument("measurements", type=Path)


def execute(args: argparse.Namespace) -> int:
    try:
        if args.operation == "inspect":
            result = lab.inspect()
        elif args.operation == "calibrate" and args.step == "fit":
            result = calibration.run(args.measurements, args.out)
        elif args.operation == "calibrate" and args.step == "speed-check":
            from .speed_check import run
            result = run(args.measurements)
        elif args.operation == "calibrate":
            result = calibration.replay(args.folder, args.expect_sha256)
        elif args.operation == "compare":
            result = lab.compare(args.config, args.out)
        else:
            result = lab.replay(args.folder, args.expect_sha256)
    except (OSError, ValueError, TypeError, KeyError, RecursionError, OverflowError) as error:
        print(json.dumps({"error": str(error)[:1000], "status": "experimental"}), file=sys.stderr)
        return 2
    print(json.dumps(result, allow_nan=False, indent=2))
    if args.operation == "calibrate":
        if args.step == "speed-check":
            return 0 if result["all_windows_consistent"] else 1
        return 0 if result["held_out_within_tolerance"] else 1
    if args.operation != "inspect" and not all(row["within_tolerance"] for row in result["validation"].values()):
        return 1
    return 0


def main(argv: list[str] | None = None, *, prog: str | None = None) -> int:
    parser = argparse.ArgumentParser(prog=prog)
    configure(parser)
    return execute(parser.parse_args(argv))


if __name__ == "__main__":
    raise SystemExit(main())
