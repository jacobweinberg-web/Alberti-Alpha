"""Load the frozen problems, check a submission at the door and recompute every number."""

import hashlib
import json
import math
import platform
from importlib.metadata import version
from pathlib import Path
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, ValidationError

from . import reference

PROTOCOL = "alberti.bench/1"
PROBLEMS = Path(__file__).with_name("problems")
MAX_BYTES = 4_000_000
MAX_SAMPLES = 12001
UNITS = {"angle_rad": "rad", "velocity_rad_s": "rad/s", "energy_j": "J"}
SCOPE = "Reference problems only. No held-out or physical measurement data is in this version."


class BenchInputError(ValueError):
    """A submission or request Bench refuses before scoring."""


class Frozen(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", strict=True, allow_inf_nan=False)


class Damping(Frozen):
    model: Literal["linear", "quadratic"]
    coefficient: float
    unit: Literal["1/s", "1/rad"]


class Case(Frozen):
    length_m: float
    mass_kg: float
    gravity_m_s2: float
    angle_rad: float
    velocity_rad_s: float
    damping: Damping


class Reference(Frozen):
    kind: Literal["closed_form", "numerical", "metamorphic"]
    source: str
    substeps: int | None = None
    bound: dict[str, float]
    bound_basis: str


class Convergence(Frozen):
    quantity: Literal["angle_rad"]
    rounding_rad: float


class Problem(Frozen):
    id: str
    statement: str
    equation: str
    cases: dict[str, Case]
    duration_s: int
    grids_hz: list[int]
    columns: list[Literal["time_s", "angle_rad", "velocity_rad_s", "energy_j"]]
    reference: Reference
    tolerances: dict[str, float]
    convergence: Convergence | None = None


class Run(Frozen):
    problem: str = Field(max_length=64)
    case: str = Field(max_length=64)
    hz: int
    duration_s: int
    time_s: list[float] = Field(max_length=MAX_SAMPLES)
    angle_rad: list[float] = Field(max_length=MAX_SAMPLES)
    velocity_rad_s: list[float] = Field(max_length=MAX_SAMPLES)
    energy_j: list[float] | None = Field(default=None, max_length=MAX_SAMPLES)


class Submission(Frozen):
    protocol: Literal["alberti.bench/1"]
    candidate: str | None = Field(default=None, max_length=200)
    runs: list[Run] = Field(max_length=64)


def load(problems: Path = PROBLEMS) -> list[Problem]:
    loaded = []
    for path in sorted(problems.glob("*.json")):
        problem = Problem.model_validate_json(path.read_bytes())
        if problem.id != path.stem:
            raise ValueError(f"{path.name}: id {problem.id!r} does not match the file name")
        if "energy_j" in problem.columns and any(case.damping.coefficient for case in problem.cases.values()):
            raise ValueError(f"{path.name}: the energy check is conservation, so it needs zero damping")
        loaded.append(problem)
    return loaded


def identity(problems: Path = PROBLEMS) -> tuple[str, dict[str, str]]:
    """`bench_sha256`, the way `tcad.provenance` computes `physics_sha256`."""
    manifest = {"python": platform.python_version(), "pydantic": version("pydantic")}
    files = {f"problems/{path.name}": path for path in sorted(problems.glob("*.json"))}
    files |= {name: Path(__file__).with_name(name) for name in ("__init__.py", "__main__.py", "reference.py", "score.py")}
    for name, path in files.items():
        manifest[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    return hashlib.sha256(json.dumps(manifest, sort_keys=True).encode()).hexdigest(), manifest


def read(path: Path) -> bytes:
    if not path.is_file():
        raise BenchInputError(f"expected a submission file at {path}")
    with path.open("rb") as stream:
        data = stream.read(MAX_BYTES + 1)
    if len(data) > MAX_BYTES:
        raise BenchInputError(f"submission exceeds {MAX_BYTES} bytes")
    return data


def _admit(data: bytes, problems: list[Problem]) -> tuple[Submission, dict]:
    if len(data) > MAX_BYTES:
        raise BenchInputError(f"submission exceeds {MAX_BYTES} bytes")
    try:
        submission = Submission.model_validate_json(data)
    except ValidationError as error:
        raise BenchInputError(f"submission refused: {error}") from None
    by_id = {problem.id: problem for problem in problems}
    runs = {}
    for run in submission.runs:
        problem = by_id.get(run.problem)
        where = f"{run.problem}/{run.case} at {run.hz} Hz"
        if problem is None or run.case not in problem.cases:
            raise BenchInputError(f"{where}: no such problem or case (see `tcad bench list`)")
        if run.hz not in problem.grids_hz or run.duration_s != problem.duration_s:
            raise BenchInputError(f"{where}: grid does not match the problem")
        if (run.problem, run.case, run.hz) in runs:
            raise BenchInputError(f"{where}: submitted twice")
        given = {"time_s", "angle_rad", "velocity_rad_s"} | ({"energy_j"} if run.energy_j is not None else set())
        if given != set(problem.columns):
            raise BenchInputError(f"{where}: columns must be exactly {problem.columns}")
        n = run.hz * run.duration_s + 1
        if any(len(getattr(run, c)) != n for c in problem.columns):
            raise BenchInputError(f"{where}: every column needs {n} samples")
        if any(t != i / run.hz for i, t in enumerate(run.time_s)):
            raise BenchInputError(f"{where}: time_s[i] must equal i / hz exactly")
        runs[(run.problem, run.case, run.hz)] = run
    return submission, runs


def _row(check: str, quantity: str, case: str, hz: int, error: float, limit: float) -> dict:
    return {"check": check, "quantity": quantity, "case": case, "hz": hz, "max_error": error, "limit": limit,
            "unit": UNITS[quantity], "status": "pass" if error <= limit else "fail"}


def _convergence(problem: Problem, rows: list[dict]) -> list[dict]:
    floor, steps = problem.convergence.rounding_rad, []
    for name in problem.cases:
        errors = [(row["hz"], row["max_error"]) for row in rows
                  if row["quantity"] == problem.convergence.quantity and row["case"] == name]
        steps += _orders(name, errors, floor)
    return steps


def _orders(name: str, errors: list[tuple[int, float]], floor: float) -> list[dict]:
    steps = []
    for (coarse_hz, coarse), (fine_hz, fine) in zip(errors, errors[1:]):
        at_rounding = fine <= floor
        order = None if at_rounding or coarse <= floor else math.log(coarse / fine) / math.log(fine_hz / coarse_hz)
        steps.append({"case": name, "from_hz": coarse_hz, "to_hz": fine_hz, "observed_order": order,
                      "note": "error at rounding level, order not meaningful" if at_rounding else None,
                      "status": "fail" if fine > coarse + floor else "pass"})
    return steps


def _grade(problem: Problem, runs: dict) -> dict:
    tolerance, rows = problem.tolerances, []
    if problem.reference.kind == "metamorphic":
        first, *others = problem.cases
        for hz in problem.grids_hz:
            for other in others:
                a, b = runs[(problem.id, first, hz)].angle_rad, runs[(problem.id, other, hz)].angle_rad
                rows.append(_row(f"angle, {first} against {other}", "angle_rad", other, hz,
                                 max(abs(x - y) for x, y in zip(a, b)), tolerance["angle_rad"]))
        return {"checks": rows}
    for name, case in problem.cases.items():
        params = case.model_dump()
        for hz in problem.grids_hz:
            run = runs[(problem.id, name, hz)]
            truth = reference.trajectory(params, problem.reference.model_dump(), hz, problem.duration_s)
            rows.append(_row("angle", "angle_rad", name, hz,
                             max(abs(a - x) for a, (x, _) in zip(run.angle_rad, truth)), tolerance["angle_rad"]))
            rows.append(_row("velocity", "velocity_rad_s", name, hz,
                             max(abs(b - v) for b, (_, v) in zip(run.velocity_rad_s, truth)), tolerance["velocity_rad_s"]))
            if "energy_j" in problem.columns:
                # The reported column and the energy of the reported motion must both stay at the start value.
                initial = reference.energy(params, *truth[0])
                rows.append(_row("energy", "energy_j", name, hz,
                                 max(abs(e - initial) for e in run.energy_j), tolerance["energy_j"]))
                from_state = (reference.energy(params, x, v) for x, v in zip(run.angle_rad, run.velocity_rad_s))
                rows.append(_row("energy of the reported angle and velocity", "energy_j", name, hz,
                                 max(abs(e - initial) for e in from_state), tolerance["energy_j"]))
    return {"checks": rows, **({"convergence": _convergence(problem, rows)} if problem.convergence else {})}


def describe(problem: Problem) -> dict:
    return {"id": problem.id, "statement": problem.statement, "cases": list(problem.cases),
            "grids_hz": problem.grids_hz, "duration_s": problem.duration_s, "columns": problem.columns,
            "tolerances": {key: {"limit": value, "unit": UNITS[key]} for key, value in problem.tolerances.items()},
            "reference": problem.reference.model_dump(exclude_none=True)}


def pinned(expect: str | None, problems: Path = PROBLEMS) -> tuple[str, dict[str, str]]:
    digest, manifest = identity(problems)
    if expect is not None and expect != digest:
        raise BenchInputError(f"bench changed since the reference: bench_sha256 is {digest}, --expect-bench was {expect}")
    return digest, manifest


def score(data: bytes, *, problems: Path = PROBLEMS, expect: str | None = None) -> dict:
    digest, manifest = pinned(expect, problems)
    loaded = load(problems)
    submission, runs = _admit(data, loaded)
    results = []
    for problem in loaded:
        missing = [f"{name} at {hz} Hz" for name in problem.cases for hz in problem.grids_hz
                   if (problem.id, name, hz) not in runs]
        graded = {} if missing else _grade(problem, runs)
        rows = graded.get("checks", []) + graded.get("convergence", [])
        status = "not_checked" if missing else "fail" if any(row["status"] == "fail" for row in rows) else "pass"
        results.append({**describe(problem), "status": status, **({"missing": missing} if missing else {}), **graded})
    statuses = {result["status"] for result in results}
    verdict = "failed" if "fail" in statuses else "incomplete" if "not_checked" in statuses or not results else "passed"
    return {
        "protocol": PROTOCOL, "status": "experimental", "engineering_verification": False, "verdict": verdict,
        "bench_sha256": digest, "bench_manifest": manifest, "submission_sha256": hashlib.sha256(data).hexdigest(),
        "candidate": None if submission.candidate is None else {"label": submission.candidate, "self_declared": True},
        "held_out": [], "scope": SCOPE, "problems": results,
    }
