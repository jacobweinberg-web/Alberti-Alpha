import json
import math
from pathlib import Path

import pytest
from pydantic import ValidationError

from alberti_physics import Damping, Experiment, Simulation, SimulationState, lab
from alberti_physics.validation import validate

EXAMPLE = Path(__file__).parents[2] / "examples" / "pendulum.json"


@pytest.mark.parametrize("method", ["rk4", "split"])
def test_fork_keeps_the_original_and_compares_equal_samples(method):
    spec = Experiment.model_validate_json(EXAMPLE.read_bytes())
    baseline = Simulation(**{**spec.baseline.model_dump(), "integrator": method})
    original = baseline.run()["trajectory"]
    branch = baseline.fork(spec.replacement)
    changed = branch.run()["trajectory"]
    assert branch.initial == baseline.initial
    assert baseline.run()["trajectory"] == original
    assert original["time_s"] == changed["time_s"]
    assert original["energy_j"][0] == pytest.approx(0.5 * 9.81 * 0.15**2)
    assert changed["energy_j"][-1] - original["energy_j"][-1] == pytest.approx(0.00733, abs=1e-5)
    for sim, trajectory in ((baseline, original), (branch, changed)):
        assert validate(sim, trajectory)["within_tolerance"]
        assert max(trajectory["energy_j"]) == trajectory["energy_j"][0]


def test_undamped_phase_conservation_and_detectable_numerical_error():
    sim = Simulation(damping=Damping(model="linear", coefficient=0, unit="1/s"),
                     initial=SimulationState(angle_rad=0, velocity_rad_s=0.4))
    trace = sim.run()["trajectory"]
    frequency = math.sqrt(sim.gravity_m_s2 / sim.length_m)
    assert trace["angle_rad"][-1] == pytest.approx(0.4 * math.sin(10 * frequency) / frequency, abs=1e-7)
    assert validate(sim, trace)["within_tolerance"]
    trace["energy_j"][42] *= 0.5
    assert not validate(sim, trace)["within_tolerance"]
    coarse = Simulation(hz=30, length_m=0.25, gravity_m_s2=20)
    assert not validate(coarse, coarse.run()["trajectory"])["within_tolerance"]


@pytest.mark.parametrize("coefficient", [0.0, 1e-9])
def test_quadratic_reference_resolves_fast_oscillations_at_low_sample_rate(coefficient):
    sim = Simulation(hz=30, duration_s=30, length_m=0.25, gravity_m_s2=20, integrator="split",
                     initial=SimulationState(angle_rad=0.2),
                     damping=Damping(model="quadratic", coefficient=coefficient, unit="1/rad"))
    trace = sim.run()["trajectory"]
    frequency = math.sqrt(80)
    # Harmonic flow preserves the norm of (frequency * angle, velocity).
    # Drag perturbs it by at most the integral of c * speed^2, with speed <= 0.2 * frequency.
    for t, x, v in zip(trace["time_s"], trace["angle_rad"], trace["velocity_rad_s"], strict=True):
        dx = x - 0.2 * math.cos(frequency * t)
        dv = v + 0.2 * frequency * math.sin(frequency * t)
        assert math.hypot(frequency * dx, dv) <= coefficient * (0.2 * frequency)**2 * t + 1e-12
    result = validate(sim, trace)
    assert result["within_tolerance"]
    assert result["max_angle_error_rad"] < 0.05 * result["angle_limit_rad"]
    assert result["max_velocity_error_rad_s"] < 0.05 * result["velocity_limit_rad_s"]


def test_lab_rejects_code_wrong_dimensions_and_out_of_range_requests():
    for override in ({"damping": {"model": "quadratic", "unit": "1/s", "coefficient": 1}},
                     {"initial": {"angle_rad": 0.5}}, {"hz": 1000, "duration_s": 30},
                     {"solver_path": "design/model.py"}, {"gravity_m_s2": math.nan}):
        with pytest.raises(ValidationError):
            Simulation(**override)


def test_lab_archive_replays_without_overwriting_or_affecting_verification(tmp_path):
    folder = tmp_path / "trial"
    config = tmp_path / "defaults.json"
    spec = json.loads(EXAMPLE.read_bytes())
    del spec["baseline"]["length_m"], spec["baseline"]["mass_kg"]
    config.write_text(json.dumps(spec), encoding="utf-8")
    summary = lab.compare(config, folder)
    path = folder / "experiment.json"
    archive = path.read_bytes()
    assert summary["engineering_verification"] is False
    assert lab.replay(folder, summary["evidence_sha256"])["reproduced"]
    assert path.read_bytes() == archive
    with pytest.raises(FileExistsError):
        lab.compare(EXAMPLE, folder)
    with pytest.raises(ValueError, match="outside design"):
        lab.compare(EXAMPLE, tmp_path / "build" / "trial")
    with pytest.raises(ValueError, match="digest mismatch"):
        lab.replay(folder, "0" * 64)
    data = json.loads(archive)
    data["evidence"]["experimental"]["trajectory"]["angle_rad"][10] += 1
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ValueError, match="digest mismatch"):
        lab.replay(folder)
