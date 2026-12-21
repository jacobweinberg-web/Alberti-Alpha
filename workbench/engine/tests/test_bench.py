import copy
import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from alberti_bench import reference
from alberti_bench.__main__ import _built_in
from alberti_bench.score import MAX_BYTES, PROBLEMS, BenchInputError, identity, load, score
from tcad.cli import main


@pytest.fixture(scope="module")
def submission() -> dict:
    return json.loads(_built_in("rk4"))


def card(tmp_path: Path, capsys: pytest.CaptureFixture[str], data: dict | bytes, *flags: str) -> tuple[int, dict | None]:
    path = tmp_path / "submission.json"
    path.write_bytes(data if isinstance(data, bytes) else json.dumps(data).encode())
    capsys.readouterr()
    code = main(["bench", "score", str(path), "--json", *flags])
    out = capsys.readouterr().out
    return code, json.loads(out) if out else None


@pytest.mark.parametrize("integrator", ["rk4", "split"])
def test_built_in_solvers_pass_through_the_same_door_and_claim_no_engineering_verdict(
        integrator: str, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    out = tmp_path / "out.json"
    assert main(["bench", "run", integrator, "--out", str(out), "--json"]) == 0
    ran = json.loads(capsys.readouterr().out)
    assert ran["verdict"] == "passed" and {p["status"] for p in ran["problems"]} == {"pass"}
    assert ran["status"] == "experimental" and ran["engineering_verification"] is False and ran["held_out"] == []
    assert ran["candidate"] == {"label": f"alberti_physics {integrator} (built in)", "self_declared": True}
    code, scored = card(tmp_path, capsys, out.read_bytes())
    assert code == 0 and scored["submission_sha256"] == ran["submission_sha256"]


def test_an_error_just_past_a_limit_fails_the_card_and_just_inside_passes(
        submission: dict, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    quadratic = next(p for p in load() if p.id == "quadratic")
    limit = quadratic.tolerances["angle_rad"]
    truth = reference.trajectory(quadratic.cases["base"].model_dump(), quadratic.reference.model_dump(), 120, 10)
    for factor, code, verdict, status in ((1.001, 1, "failed", "fail"), (0.999, 0, "passed", "pass")):
        changed = copy.deepcopy(submission)
        run = next(r for r in changed["runs"] if r["problem"] == "quadratic")
        run["angle_rad"][600] = truth[600][0] + factor * limit
        got, result = card(tmp_path, capsys, changed)
        assert (got, result["verdict"]) == (code, verdict)
        assert next(p for p in result["problems"] if p["id"] == "quadratic")["status"] == status


def test_error_that_grows_under_refinement_fails_even_within_every_limit_and_rounding_gives_no_order(
        submission: dict, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    underdamped = next(p for p in load() if p.id == "underdamped")
    case = underdamped.cases["base"].model_dump()
    worse, exact = copy.deepcopy(submission), copy.deepcopy(submission)
    finest = next(r for r in worse["runs"] if r["problem"] == "underdamped" and r["hz"] == 240)
    finest["angle_rad"] = [x + 5e-6 for x in finest["angle_rad"]]
    for run in (r for r in exact["runs"] if r["problem"] == "underdamped"):
        truth = reference.closed_form(case, run["hz"], run["duration_s"])
        run["angle_rad"], run["velocity_rad_s"] = [x for x, _ in truth], [v for _, v in truth]
    code, result = card(tmp_path, capsys, worse)
    steps = next(p for p in result["problems"] if p["id"] == "underdamped")["convergence"]
    assert code == 1 and [s["status"] for s in steps] == ["pass", "fail"]
    code, result = card(tmp_path, capsys, exact)
    steps = next(p for p in result["problems"] if p["id"] == "underdamped")["convergence"]
    assert code == 0 and all(s["observed_order"] is None and s["note"] for s in steps)


def test_a_missing_problem_or_grid_leaves_the_card_incomplete(
        submission: dict, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    for dropped in (lambda r: r["problem"] == "critical", lambda r: r["problem"] == "underdamped" and r["hz"] == 240,
                    lambda r: True):
        partial = {**submission, "runs": [r for r in submission["runs"] if not dropped(r)]}
        code, result = card(tmp_path, capsys, partial)
        assert code == 1 and result["verdict"] == "incomplete"
        assert "not_checked" in {p["status"] for p in result["problems"]}


def _edit(change):
    def apply(data: dict) -> bytes:
        data = copy.deepcopy(data)
        change(data)
        return json.dumps(data).encode()
    return apply


def _run(data: dict, problem: str) -> dict:
    return next(r for r in data["runs"] if r["problem"] == problem)


@pytest.mark.parametrize("make", [
    _edit(lambda d: d.update(score=1.0)),
    _edit(lambda d: d.update(verdict="passed")),
    _edit(lambda d: _run(d, "critical").update(max_error=0.0)),
    _edit(lambda d: _run(d, "critical")["angle_rad"].__setitem__(3, float("nan"))),
    _edit(lambda d: _run(d, "critical")["velocity_rad_s"].__setitem__(3, float("inf"))),
    _edit(lambda d: _run(d, "critical")["time_s"].__setitem__(5, 5 / 60 + 1e-15)),
    _edit(lambda d: _run(d, "critical").update(hz=61)),
    _edit(lambda d: _run(d, "quadratic").update(energy_j=_run(d, "quadratic")["angle_rad"])),
    _edit(lambda d: _run(d, "undamped").pop("energy_j")),
    _edit(lambda d: d["runs"].append(_run(d, "critical"))),
    _edit(lambda d: _run(d, "critical").update(problem="invented")),
    lambda d: json.dumps(d).encode() + b" " * MAX_BYTES,
], ids=["score", "verdict", "run score", "nan", "infinity", "time grid", "hz", "extra column", "missing column",
        "duplicate", "unknown problem", "oversized"])
def test_a_submission_that_is_not_plain_trajectories_on_the_asked_grid_is_refused(
        make, submission: dict, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    assert card(tmp_path, capsys, make(submission)) == (2, None)


def test_bench_identity_covers_problems_and_a_stale_pin_never_passes(
        submission: dict, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    pinned, _ = identity()
    assert card(tmp_path, capsys, submission, "--expect-bench", pinned)[0] == 0
    assert card(tmp_path, capsys, submission, "--expect-bench", "0" * 64) == (2, None)
    capsys.readouterr()
    assert main(["bench", "run", "split", "--expect-bench", "0" * 64]) == 2
    assert capsys.readouterr().out == ""

    copied = tmp_path / "problems"
    shutil.copytree(PROBLEMS, copied)
    seen = {identity(copied)[0]}
    assert seen == {pinned}
    path = copied / "quadratic.json"
    for edit in (lambda p: p["tolerances"].update(angle_rad=2e-5), lambda p: p["cases"]["base"].update(gravity_m_s2=9.8),
                 lambda p: p["reference"].update(substeps=16)):
        problem = json.loads(path.read_text(encoding="utf-8"))
        edit(problem)
        path.write_text(json.dumps(problem), encoding="utf-8")
        seen.add(identity(copied)[0])
    assert len(seen) == 4
    with pytest.raises(BenchInputError, match="bench changed"):
        score(json.dumps(submission).encode(), problems=copied, expect=pinned)


def test_each_limit_exceeds_its_reference_bound_and_the_numerical_bound_is_measured() -> None:
    for problem in load():
        assert problem.tolerances.keys() == problem.reference.bound.keys()
        assert all(problem.tolerances[key] > bound for key, bound in problem.reference.bound.items()), problem.id
        if problem.reference.kind == "numerical":
            case, steps = problem.cases["base"].model_dump(), problem.reference.substeps
            fine = reference.dormand_prince(case, problem.grids_hz[0], problem.duration_s, steps)
            coarse = reference.dormand_prince(case, problem.grids_hz[0], problem.duration_s, steps // 2)
            assert max(abs(a[0] - b[0]) for a, b in zip(fine, coarse)) <= problem.reference.bound["angle_rad"]
            assert max(abs(a[1] - b[1]) for a, b in zip(fine, coarse)) <= problem.reference.bound["velocity_rad_s"]


def test_scoring_imports_neither_the_solver_nor_the_geometry_kernel(submission: dict, tmp_path: Path) -> None:
    path = tmp_path / "submission.json"
    path.write_text(json.dumps(submission), encoding="utf-8")
    probe = ("import sys; from tcad.cli import main; code = main(['bench', 'score', sys.argv[1]]); "
             "loaded = [m for m in sys.modules if m.split('.')[0] in ('alberti_physics', 'build123d')]; "
             "sys.exit(f'{code} {loaded}' if code or loaded else 0)")
    done = subprocess.run([sys.executable, "-c", probe, str(path)], capture_output=True, text=True, timeout=60)
    assert done.returncode == 0, done.stderr
