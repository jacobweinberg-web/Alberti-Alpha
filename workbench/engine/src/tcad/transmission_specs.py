"""Physical inputs for parallel open drives and axially restrained power screws."""

import math
from typing import Annotated, Literal

from pydantic import Field, model_validator

from tcad.gear_specs import GearDrive, Inputs


class Output(Inputs):
    joint: str = Field(pattern=r"^[a-z][a-z0-9_]*$")


class Transmission(Inputs):
    drive: GearDrive
    backlash_mm: float = Field(ge=0)

    @model_validator(mode="after")
    def one_load(self):
        if self.coupling and self.drive.load_n_mm:
            raise ValueError("The joint supplies the load. Set load_n_mm to zero.")
        return self


class Loop(Transmission):
    coupling: Output | None = None
    center_mm: float = Field(gt=0, le=5000)
    face_mm: float = Field(ge=1, le=200)
    bore_mm: float = Field(gt=0)
    allowable_tension_n: float | None = Field(default=None, gt=0)

    @model_validator(mode="after")
    def fit(self):
        r, R = self.radii_mm
        if self.backlash_mm >= min(r, R):
            raise ValueError("Lost motion must be smaller than either pitch radius")
        if self.kind == "belt":
            core, extra = min(r, R) - self.thickness_mm / 2, self.thickness_mm
        else:
            core, extra = min(r, R) - 0.30 * self.pitch_mm, 0.40 * self.pitch_mm
        if self.bore_mm / 2 >= core or self.center_mm <= r + R + extra:
            raise ValueError("Bore breaches the hub or the wheels overlap")
        return self


class BeltSpec(Loop):
    kind: Literal["belt"]
    driver_diameter_mm: float = Field(gt=0, le=2000)
    driven_diameter_mm: float = Field(gt=0, le=2000)
    thickness_mm: float = Field(gt=0, le=50)
    pretension_n: float | None = Field(default=None, gt=0)
    friction_coefficient: float | None = Field(default=None, gt=0, le=5)

    @property
    def radii_mm(self):
        return self.driver_diameter_mm / 2, self.driven_diameter_mm / 2


class ChainSpec(Loop):
    kind: Literal["chain"]
    driver_teeth: int = Field(ge=8, le=120)
    driven_teeth: int = Field(ge=8, le=120)
    pitch_mm: float = Field(ge=1, le=50)

    @property
    def radii_mm(self):
        return tuple(self.pitch_mm / (2 * math.sin(math.pi / n)) for n in (self.driver_teeth, self.driven_teeth))

    @property
    def pitch_count(self):
        c = self.center_mm / self.pitch_mm
        return 2 * c + (self.driver_teeth + self.driven_teeth) / 2 + ((self.driver_teeth - self.driven_teeth) / math.tau) ** 2 / c

    @property
    def links(self):
        return 2 * math.ceil(self.pitch_count / 2 - 1e-10)

    @model_validator(mode="after")
    def bounded(self):
        if self.links > 512:
            raise ValueError("Use at most 512 links")
        return self


class ScrewSpec(Transmission):
    kind: Literal["lead_screw"]
    diameter_mm: float = Field(ge=4, le=200)
    length_mm: float = Field(gt=0, le=2000)
    lead_mm: float = Field(ge=1, le=100)
    travel_mm: float = Field(gt=0)
    hand: Literal["right", "left"] = "right"
    coupling: Output = Output(joint="travel")
    allowable_thrust_n: float | None = Field(default=None, gt=0)

    @model_validator(mode="after")
    def travel(self):
        if not 2 <= self.length_mm / self.lead_mm <= 16 or self.length_mm - self.travel_mm < 3:
            raise ValueError("Use 2 to 16 turns and leave at least 3 mm for the nut")
        if self.backlash_mm >= min(self.lead_mm, self.travel_mm):
            raise ValueError("Lost travel must be below the screw lead and stroke")
        return self


TransmissionSpec = Annotated[BeltSpec | ChainSpec | ScrewSpec, Field(discriminator="kind")]
