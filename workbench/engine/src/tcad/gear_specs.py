"""Inputs shared by the gear layout generator, evaluator and playback."""

from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator


class Inputs(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)


class ActuatorThermal(Inputs):
    ambient_c: float = Field(gt=-273.15)
    initial_c: float = Field(gt=-273.15)
    winding_resistance_ohm: float = Field(gt=0)
    thermal_capacity_j_per_c: float = Field(gt=0)
    thermal_resistance_c_per_w: float = Field(gt=0)
    shutdown_c: float = Field(gt=-273.15)

    @model_validator(mode="after")
    def _shutdown_range(self) -> "ActuatorThermal":
        if self.shutdown_c <= self.ambient_c:
            raise ValueError("shutdown_c must exceed ambient_c")
        return self


class GearDrive(Inputs):
    no_load_rpm: float = Field(gt=0, le=1e6)
    stall_n_mm: float = Field(gt=0, le=1e12)
    load_n_mm: float = Field(ge=0, le=1e12)
    efficiency: float = Field(gt=0, le=1)


class BranchEvent(Inputs):
    at_s: float = Field(gt=0, le=3600)
    engaged: bool | None = None
    jammed: bool | None = None
    load_n_mm: float | None = Field(default=None, ge=0, le=1e12)

    @model_validator(mode="after")
    def _changes(self):
        changes = self.model_fields_set - {"at_s"}
        if not changes or any(getattr(self, key) is None for key in changes):
            raise ValueError("A branch event must specify engagement, jam or load without nulls")
        return self


class ShaftBranch(Inputs):
    shaft: str = Field(pattern=r"^[a-z][a-z0-9_]*$")
    piece: str = Field(pattern=r"^[a-z][a-z0-9_]*$")
    load_n_mm: float = Field(ge=0, le=1e12)
    engaged: bool = True
    jammed: bool = False
    events: list[BranchEvent] = Field(default_factory=list, max_length=64)

    @model_validator(mode="after")
    def _ordered(self):
        if any(a.at_s >= b.at_s for a, b in zip(self.events, self.events[1:])):
            raise ValueError("Branch events need strictly increasing times")
        return self


class GearBranch(ShaftBranch):
    shaft: Literal["driven", "output"]


class Bending(Inputs):
    driver_form_factor: float = Field(gt=0)
    driven_form_factor: float = Field(gt=0)
    driver_allowable_mpa: float = Field(gt=0)
    driven_allowable_mpa: float = Field(gt=0)
    safety_factor: float = Field(ge=1)
    basis: str = Field(min_length=1, pattern=r"\S")


Teeth = Annotated[int, Field(ge=18, le=120)]


class Coupling(Inputs):
    joint: str = Field(pattern=r"^[a-z][a-z0-9_]*$")
    # Positive rack_sign means a positive shaft turn advances the slide.
    rack_radius_mm: float | None = Field(default=None, ge=0.001, le=1e5)
    rack_sign: Literal[-1, 1] = 1
    fixed_rack: bool = False
    min_axle_engagement_mm: float | None = Field(default=None, gt=0)


class Geometry(Inputs):
    module_mm: float = Field(ge=0.5, le=5)
    face_mm: float = Field(gt=0, le=100)
    bore_mm: float = Field(gt=0)
    backlash_mm: float = Field(ge=0)
    angle_deg: float = Field(default=0, ge=-36000, le=36000)
    coupling: Coupling | None = None
    drive: GearDrive | None = None
    bending: dict[str, Bending] = Field(default_factory=dict)

    def dimensions(self):
        return self.model_dump(exclude={"coupling", "angle_deg", "drive", "bending", "kind", "branches"})


class PairSpec(Geometry):
    kind: Literal["pair"]
    driver: Teeth
    driven: Teeth


class CompoundSpec(Geometry):
    kind: Literal["compound"]
    driver: Teeth
    driven: Teeth
    pinion: Teeth
    output: Teeth
    branches: list[GearBranch] | None = Field(default=None, min_length=2, max_length=2)

    @model_validator(mode="after")
    def _shared_drive(self):
        if self.branches is None:
            return self
        if self.coupling or self.backlash_mm or not self.drive or self.drive.load_n_mm:
            raise ValueError("Shared power requires a standalone drive with backlash_mm and load_n_mm both zero")
        if {b.shaft for b in self.branches} != {"driven", "output"}:
            raise ValueError("Provide one branch each on driven and output")
        pieces = {b.piece for b in self.branches}
        if len(pieces) != 2 or pieces.intersection({"driver", "driven", "pinion", "output", "plate"}):
            raise ValueError("Branches require distinct rotor pieces separate from the compound train")
        return self


class PlanetarySpec(Geometry):
    kind: Literal["planetary"]
    sun: Teeth
    planet: Teeth
    planets: int = Field(ge=2, le=6)


GearSpec = Annotated[PairSpec | CompoundSpec | PlanetarySpec, Field(discriminator="kind")]
