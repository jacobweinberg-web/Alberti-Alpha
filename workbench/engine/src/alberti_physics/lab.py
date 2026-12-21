"""Data-only Lab operations. No design imports, plugin loading or code evaluation."""

import hashlib
import json
import platform
from dataclasses import asdict
from pathlib import Path

import pydantic

from . import Experiment, PhysicsRegistry
from .plot import render


def _bytes(data) -> bytes:
    return json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def _hash(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def inspect() -> dict:
    return {
        "schema": "alberti/pendulum@1", "status": "experimental", "engineering_verification": False,
        "provenance": "Alberti Physics built-in small-angle pendulum v1",
        "dependencies": {"python": platform.python_version(), "pydantic": pydantic.__version__,
                         "platform": platform.system(), "machine": platform.machine()},
        "source_sha256": {name: _hash(Path(__file__).with_name(name).read_bytes())
                          for name in ("__init__.py", "__main__.py", "solver.py", "validation.py", "lab.py", "plot.py")},
        "state": {"angle_rad": "signed displacement from downward vertical", "velocity_rad_s": "d(angle)/dt"},
        "equation": "theta'' = -(gravity_m_s2 / length_m) * theta + damping",
        "energy_j": "mass_kg * length_m^2 * (omega^2 + gravity_m_s2 / length_m * theta^2) / 2",
        "dimensions": {"angle_rad": "angle", "time_s": "T", "length_m": "L", "mass_kg": "M",
                       "energy_j": "M L^2 T^-2", "gravity_m_s2": "L T^-2", "velocity_rad_s": "angle T^-1"},
        "damping": {key: asdict(value) for key, value in PhysicsRegistry.items()},
        "integrators": {"rk4": "classical Runge-Kutta 4 v1", "split": "symmetric exact-flow splitting v1"},
        "validation": {
            "linear": "closed form",
            "quadratic": "closed form at zero drag, otherwise Kutta 3 with at least 16 substeps per sample "
                         "and at most 1/256 rad of harmonic phase per substep",
        },
        "seed": None, "execution": "deterministic CPU float64, <=12000 steps, O(steps) storage",
        "assumptions": ["point mass on a rigid massless rod", "fixed pivot, constant gravity, planar motion",
                        "sin(theta) approximated by theta, initial equivalent amplitude <=0.2 rad"],
        "limitations": ["No physical calibration or held-out measurements", "No contact, drive or load coupling"],
        "input_schema": Experiment.model_json_schema(),
    }


def _read(path: Path, limit: int) -> bytes:
    if not path.is_file():
        raise ValueError(f"expected a regular file at {path}")
    with path.open("rb") as stream:
        data = stream.read(limit + 1)
    if len(data) > limit:
        raise ValueError("Lab input exceeds size limit")
    return data


def _run(spec: Experiment) -> dict:
    report = spec.compare()
    timing = {key: report[key].pop("integration_ns") for key in ("baseline", "experimental")}
    evidence = {"physics": inspect(), "experiment": spec.model_dump(), **report}
    return {"evidence": evidence, "integration_ns": timing, "evidence_sha256": _hash(_bytes(evidence))}


def _summary(bundle: dict, folder: Path) -> dict:
    result = bundle["evidence"]
    return {
        "status": "experimental", "engineering_verification": False,
        "evidence_sha256": bundle["evidence_sha256"], "integration_ns": bundle["integration_ns"],
        "comparison": result["comparison"],
        "validation": {key: result[key]["validation"] for key in ("baseline", "experimental")},
        "archive": str(folder / "experiment.json"), "plot": (folder / "comparison.svg").as_posix(),
    }


def compare(config: Path, folder: Path) -> dict:
    folder = folder.resolve()
    if {part.casefold() for part in folder.parts} & {"build", ".history", ".git"}:
        raise ValueError("keep Lab output outside design builds and history")
    spec = Experiment.model_validate_json(_read(config, 16384))
    bundle = _run(spec)
    svg = render(bundle["evidence"])
    folder.mkdir(parents=True, exist_ok=False)
    with (folder / "experiment.json").open("xb") as archive:
        archive.write(_bytes(bundle))
    with (folder / "comparison.svg").open("xb") as plot:
        plot.write(svg.encode("utf-8"))
    return _summary(bundle, folder)


def replay(folder: Path, expected: str | None = None) -> dict:
    folder = folder.resolve()
    bundle = json.loads(_read(folder / "experiment.json", 4_000_000))
    evidence = bundle["evidence"]
    digest = _hash(_bytes(evidence))
    if digest != bundle["evidence_sha256"] or (expected is not None and digest != expected):
        raise ValueError("Lab evidence digest mismatch")
    if evidence["physics"] != inspect():
        raise ValueError("physics source or runtime differs from the archived experiment")
    fresh = _run(Experiment.model_validate(evidence["experiment"]))
    if fresh["evidence_sha256"] != digest:
        raise ValueError("trajectory or validation did not reproduce")
    if _read(folder / "comparison.svg", 512000) != render(fresh["evidence"]).encode("utf-8"):
        raise ValueError("plot differs from reproduced evidence")
    return {**_summary(fresh, folder), "reproduced": True}
