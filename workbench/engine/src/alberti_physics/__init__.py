"""Alberti Physics. Experimental simulations never produce engineering verdicts."""

import math
from dataclasses import dataclass
from types import MappingProxyType
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator


class Spec(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", strict=True, allow_inf_nan=False)


class SimulationState(Spec):
    angle_rad: float = 0.15
    velocity_rad_s: float = 0.0


class Damping(Spec):
    model: Literal["linear", "quadratic"]
    coefficient: float = Field(ge=0, le=1)
    unit: Literal["1/s", "1/rad"]

    @model_validator(mode="after")
    def dimensions(self):
        if self.unit != PhysicsRegistry[self.model].unit:
            raise ValueError("coefficient unit does not match the damping law")
        return self

    def coefficients(self) -> tuple[float, float]:
        if PhysicsRegistry[self.model].power == 1:
            return self.coefficient, 0.0
        return 0.0, self.coefficient


@dataclass(frozen=True)
class ForceModel:
    equation: str
    unit: str
    power: int
    version: str = "1"


PhysicsRegistry = MappingProxyType({
    "linear": ForceModel("angular acceleration = -c * omega", "1/s", 1),
    "quadratic": ForceModel("angular acceleration = -c * abs(omega) * omega", "1/rad", 2),
})


class Simulation(Spec):
    length_m: float = Field(default=1.0, ge=0.25, le=4)
    mass_kg: float = Field(default=1.0, ge=0.01, le=100)
    gravity_m_s2: float = Field(default=9.81, ge=1, le=20)
    initial: SimulationState = SimulationState()
    damping: Damping = Damping(model="linear", coefficient=0.25, unit="1/s")
    integrator: Literal["rk4", "split"] = "rk4"
    hz: int = Field(default=120, ge=30, le=1000)
    duration_s: int = Field(default=10, ge=1, le=30)

    @model_validator(mode="after")
    def operating_range(self):
        state = self.initial
        amplitude = math.hypot(state.angle_rad, state.velocity_rad_s * math.sqrt(self.length_m / self.gravity_m_s2))
        if amplitude > 0.2:
            raise ValueError("initial energy exceeds the 0.2 rad small-angle envelope")
        if self.hz * self.duration_s > 12000:
            raise ValueError("experiment exceeds 12000 steps")
        return self

    def fork(self, damping: Damping) -> "Simulation":
        return Simulation(**{**self.model_dump(), "damping": damping})

    def run(self):
        from .solver import integrate
        return integrate(self)


class Experiment(Spec):
    description: str = Field(min_length=1, max_length=512)
    hypothesis: str = Field(min_length=1, max_length=512)
    baseline: Simulation = Simulation()
    replacement: Damping

    def compare(self):
        from .validation import validate

        branch = self.baseline.fork(self.replacement)
        first = self.baseline.run()
        second = branch.run()
        for simulation, result in ((self.baseline, first), (branch, second)):
            result["validation"] = validate(simulation, result["trajectory"])
        a, b = first["trajectory"], second["trajectory"]
        return {
            "status": "experimental", "engineering_verification": False,
            "baseline": first, "experimental": second,
            "comparison": {
                "max_angle_difference_rad": max(abs(x-y) for x, y in zip(a["angle_rad"], b["angle_rad"], strict=True)),
                "final_energy_delta_j": b["energy_j"][-1] - a["energy_j"][-1],
                "max_energy_difference_j": max(abs(x-y) for x, y in zip(a["energy_j"], b["energy_j"], strict=True)),
            },
        }
