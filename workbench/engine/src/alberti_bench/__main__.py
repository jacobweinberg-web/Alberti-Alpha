"""The same operations from tcad bench and python -m alberti_bench."""

import argparse
import json
import sys
from pathlib import Path

from . import score as bench

_EXIT = {"passed": 0, "failed": 1, "incomplete": 1}
_LABEL = {"angle_rad": "angle", "velocity_rad_s": "velocity", "energy_j": "energy"}


def configure(parser: argparse.ArgumentParser) -> None:
    actions = parser.add_subparsers(dest="operation", required=True)
    listing = actions.add_parser("list", help="show each reference problem, its limits and the bench_sha256")
    listing.add_argument("--json", action="store_true", help="print the list as JSON")
    problem = actions.add_parser("problem", help="print what a candidate must submit for one problem, as JSON")
    problem.add_argument("id")
    run = actions.add_parser("run", help="score a built-in pendulum solver through the same submission door")
    run.add_argument("integrator", choices=["rk4", "split"])
    run.add_argument("--out", type=Path, help="also write the submission to this new file")
    score = actions.add_parser("score", help="recompute every number for a submission and print the scorecard")
    score.add_argument("submission", type=Path)
    for action in (run, score):
        action.add_argument("--expect-bench", metavar="SHA256", help="require this bench_sha256, from a trusted reference")
        action.add_argument("--json", action="store_true", help="print the full scorecard as JSON")


def _built_in(integrator: str) -> bytes:
    # The candidate side: run the engine's own solver and serialize what it returns.
    from alberti_physics import Damping, Simulation, SimulationState

    runs = []
    for problem in bench.load():
        for name, case in problem.cases.items():
            for hz in problem.grids_hz:
                sim = Simulation(length_m=case.length_m, mass_kg=case.mass_kg, gravity_m_s2=case.gravity_m_s2,
                                 initial=SimulationState(angle_rad=case.angle_rad, velocity_rad_s=case.velocity_rad_s),
                                 damping=Damping(**case.damping.model_dump()), integrator=integrator,
                                 hz=hz, duration_s=problem.duration_s)
                trajectory = sim.run()["trajectory"]
                runs.append({"problem": problem.id, "case": name, "hz": hz, "duration_s": problem.duration_s,
                             **{column: trajectory[column] for column in problem.columns}})
    submission = {"protocol": bench.PROTOCOL, "candidate": f"alberti_physics {integrator} (built in)", "runs": runs}
    return json.dumps(submission, allow_nan=False).encode()


def _problem(identifier: str) -> dict:
    found = [problem for problem in bench.load() if problem.id == identifier]
    if not found:
        raise bench.BenchInputError(f"no problem {identifier!r} (see `tcad bench list`)")
    problem = found[0]
    return {
        "protocol": bench.PROTOCOL, "bench_sha256": bench.identity()[0], "problem": problem.model_dump(exclude_none=True),
        "runs": [{"problem": problem.id, "case": name, "hz": hz, "duration_s": problem.duration_s,
                  "columns": problem.columns, "samples": hz * problem.duration_s + 1}
                 for name in problem.cases for hz in problem.grids_hz],
        "time_rule": "time_s[i] == i / hz exactly (IEEE double division), i = 0 .. hz * duration_s",
        "submission_schema": bench.Submission.model_json_schema(),
    }


def _limits(tolerances: dict) -> str:
    return ", ".join(f"{_LABEL[key]} {value['limit']:.3g} {value['unit']}" for key, value in tolerances.items())


def _print_list(listing: dict) -> None:
    for problem in listing["problems"]:
        grids = ", ".join(map(str, problem["grids_hz"]))
        bound = ", ".join(f"{value:.3g} {bench.UNITS[key]}" for key, value in problem["reference"]["bound"].items())
        print(f"{problem['id']}: {problem['reference']['kind'].replace('_', ' ')} reference (bound {bound}); "
              f"{grids} Hz for {problem['duration_s']} s; limits {_limits(problem['tolerances'])}")
        print(f"  {problem['statement']}")
    print(f"bench_sha256 {listing['bench_sha256']}")


def _print_card(card: dict) -> None:
    for problem in card["problems"]:
        print(f"{problem['id']}: {problem['status']} ({problem['reference']['kind'].replace('_', ' ')})")
        if "missing" in problem:
            print(f"  not submitted: {', '.join(problem['missing'])}")
        for row in problem.get("checks", []):
            print(f"  {row['hz']} Hz {row['check']}: {row['max_error']:.3g} of {row['limit']:.3g} {row['unit']}"
                  f"{'' if row['status'] == 'pass' else '  FAIL'}")
        for step in problem.get("convergence", []):
            order = step["note"] if step["observed_order"] is None else f"observed order {step['observed_order']:.2f}"
            print(f"  {step['from_hz']} -> {step['to_hz']} Hz: {order}{'' if step['status'] == 'pass' else '  FAIL: error grew'}")
    if card["candidate"]:
        print(f"candidate (self-declared): {card['candidate']['label']}")
    print(f"verdict: {card['verdict']}. Experimental, not engineering verification. bench_sha256 {card['bench_sha256']}")


def execute(args: argparse.Namespace) -> int:
    wants_json = getattr(args, "json", False)
    try:
        if args.operation == "list":
            listing = {"protocol": bench.PROTOCOL, "bench_sha256": bench.identity()[0], "held_out": [], "scope": bench.SCOPE,
                       "problems": [bench.describe(problem) for problem in bench.load()]}
            if wants_json:
                print(json.dumps(listing, indent=2))
            else:
                _print_list(listing)
            return 0
        if args.operation == "problem":
            print(json.dumps(_problem(args.id), indent=2))
            return 0
        if args.operation == "run":
            bench.pinned(args.expect_bench)
            data = _built_in(args.integrator)
            if args.out is not None:
                with args.out.open("xb") as stream:
                    stream.write(data)
        else:
            data = bench.read(args.submission)
        card = bench.score(data, expect=args.expect_bench)
    except (bench.BenchInputError, OSError) as error:
        _error(error, wants_json)
        return 2
    except Exception as error:  # Bench's own data or code broke: an engine error, never a verdict.
        _error(error, wants_json, "engine error: ")
        return 3
    if wants_json:
        print(json.dumps(card, indent=2, allow_nan=False))
    else:
        _print_card(card)
    return _EXIT[card["verdict"]]


def _error(error: Exception, wants_json: bool, prefix: str = "") -> None:
    message = f"{prefix}{error}"[:2000]
    print(json.dumps({"error": message, "status": "experimental"}) if wants_json else f"error: {message}", file=sys.stderr)


def main(argv: list[str] | None = None, *, prog: str | None = None) -> int:
    parser = argparse.ArgumentParser(prog=prog, description="Frozen reference problems and an independent scorer.")
    configure(parser)
    return execute(parser.parse_args(argv))


if __name__ == "__main__":
    raise SystemExit(main())
