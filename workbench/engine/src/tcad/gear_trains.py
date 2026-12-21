"""Static, parallel-axis gear layouts. Angles are absolute, positive about +Z."""

import math
from pathlib import Path
from typing import ClassVar

import yaml
from pydantic import BaseModel, ConfigDict, Field, model_validator

from tcad import Model
from tcad.gears import SpurPair


def _shaft(x, y, z, angle, speed, teeth=None):
    return {"center_mm": [x, y, z], "angle_deg": angle, "speed_ratio": speed, "teeth": teeth}


def _check_angle(value):
    if not math.isfinite(value) or abs(value) > 36000:
        raise ValueError("Input angle must be finite and within 100 revolutions")


class _Train(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True, strict=True, allow_inf_nan=False)
    kind: ClassVar[str]
    module_mm: float = Field(ge=0.5, le=5)
    face_mm: float = Field(gt=0, le=100)
    bore_mm: float = Field(gt=0)
    backlash_mm: float = Field(ge=0)

    def _external(self, teeth: int) -> SpurPair:
        return SpurPair(driver=teeth, driven=teeth, module_mm=self.module_mm, face_mm=self.face_mm,
                        bore_mm=self.bore_mm, backlash_mm=self.backlash_mm)

    def part(self, name: str, input_deg: float = 0) -> Model:
        from build123d import Box, Cylinder, Pos

        layout = self.layout(input_deg)
        shaft = layout[name]
        if name == "ring":
            return self.ring_gear()
        if shaft["teeth"]:
            return self._external(shaft["teeth"]).gear(input_deg=shaft["angle_deg"])

        # A board locates the three compound shafts. A carrier locates planet pins
        # about the common central axis. No shaft or bearing is implied by a hole.
        model = Model()
        if name == "plate":
            span = layout["output"]["center_mm"][0] * 2
            width = self.module_mm * (max(row["teeth"] or 0 for row in layout.values()) + 4)
            model.part = Box(span + width, width, 3)
        else:
            model.part = Cylinder(self.orbit_mm + self.bore_mm / 2 + self.module_mm, 3)
        holes = {tuple(row["center_mm"][:2]) for row in layout.values() if row["teeth"]}
        for x, y in sorted(holes):
            model.part -= Pos(x, y, 0) * Cylinder(self.bore_mm / 2, 5)
        return model

    def write_design(self, folder: Path, input_deg: float = 0) -> None:
        layout = self.layout(input_deg)
        folder.mkdir()
        cls = type(self).__name__
        for name, row in layout.items():
            piece = folder / name
            piece.mkdir()
            source = f"""from tcad.gear_trains import {cls}

def build():
    train = {cls}(**{self.model_dump()!r})
    return train.part({name!r}, input_deg={input_deg!r})
"""
            (piece / "model.py").write_text(source, encoding="utf8")
            x, y, z = row["center_mm"]
            if row["teeth"]:
                z -= self.face_mm / 2
            title = name.replace("_", " ").title()
            spec = {"schema": "tcad/subsystem@0", "id": name, "name": title, "purpose": title,
                    "source": "model.py", "material": {"name": "PLA", "density_g_cm3": 1.24},
                    "placement": {"translate_mm": [x, y, z]},
                    "risk": {"rating": 2, "why": "Unpowered layout model only"},
                    "difficulty": {"rating": 3, "why": "Inspect teeth and shaft alignment"}}
            (piece / "subsystem.yaml").write_text(yaml.safe_dump(spec, sort_keys=False), encoding="utf8")
        spec = {"schema": "tcad/design@0", "id": self.kind + "_train", "name": self.kind.title() + " gear train",
                "purpose": "Static tooth layout for inspection. Shafts, bearings and load capacity are not modeled.",
                "subsystems": list(layout),
                "gear_train": {"kind": self.kind, **self.model_dump(), "angle_deg": input_deg},
                "requirements": [{"id": "REQ-MESH", "statement": "Verify the gear mesh through a loaded revolution",
                                  "metric": "loaded_gear_revolutions", "min": 1}]}
        (folder / "design.yaml").write_text(yaml.safe_dump(spec, sort_keys=False), encoding="utf8")


class CompoundTrain(_Train):
    kind = "compound"
    driver: int = Field(ge=18, le=120)
    driven: int = Field(ge=18, le=120)
    pinion: int = Field(ge=18, le=120)
    output: int = Field(ge=18, le=120)

    @model_validator(mode="after")
    def check_geometry(self):
        self._external(min(self.driver, self.driven, self.pinion, self.output))
        return self

    def layout(self, input_deg: float = 0) -> dict:
        _check_angle(input_deg)
        first = self.module_mm * (self.driver + self.driven) / 2
        second = self.module_mm * (self.pinion + self.output) / 2
        end = (first + second) / 2
        low = 2 + self.face_mm / 2
        high = low + self.face_mm + 1
        middle_speed = -self.driver / self.driven
        middle = 180 - 180 / self.driven + input_deg * middle_speed
        out = 180 - 180 / self.output - middle * self.pinion / self.output
        return {
            "plate": _shaft(0, 0, 0, 0, 0),
            "driver": _shaft(-end, 0, low, input_deg, 1, self.driver),
            "driven": _shaft(first - end, 0, low, middle, middle_speed, self.driven),
            "pinion": _shaft(first - end, 0, high, middle, middle_speed, self.pinion),
            "output": _shaft(end, 0, high, out, -middle_speed * self.pinion / self.output, self.output),
        }


class PlanetaryTrain(_Train):
    kind = "planetary"
    sun: int = Field(ge=18, le=120)
    planet: int = Field(ge=18, le=120)
    planets: int = Field(ge=2, le=6)

    @property
    def ring(self) -> int:
        return self.sun + 2 * self.planet

    @property
    def orbit_mm(self) -> float:
        return self.module_mm * (self.sun + self.planet) / 2

    @model_validator(mode="after")
    def check_geometry(self):
        self._external(min(self.sun, self.planet))
        if self.ring > 120:
            raise ValueError("Internal ring exceeds 120 teeth")
        if (self.sun + self.ring) % self.planets:
            raise ValueError("Equally spaced planets cannot mesh simultaneously with sun and ring")
        if 2 * self.orbit_mm * math.sin(math.pi / self.planets) <= self.module_mm * (self.planet + 2):
            raise ValueError("Adjacent planet tip circles touch or overlap")
        return self

    def layout(self, input_deg: float = 0) -> dict:
        _check_angle(input_deg)
        ratio = self.sun / (self.sun + self.ring)
        carrier = input_deg * ratio
        z = 2 + self.face_mm / 2
        layout = {
            "carrier": _shaft(0, 0, 0, carrier, ratio),
            "sun": _shaft(0, 0, z, input_deg, 1, self.sun),
            "ring": _shaft(0, 0, z, (self.planet % 2) * 180 / self.ring, 0, self.ring),
        }
        for i in range(self.planets):
            theta = carrier + i * 360 / self.planets
            x, y = (self.orbit_mm * f(math.radians(theta)) for f in (math.cos, math.sin))
            # Solve in the radial frame, then rotate the planet back into the world frame.
            phase = theta + 180 - 180 / self.planet + (theta - input_deg) * self.sun / self.planet
            speed = ratio - (1 - ratio) * self.sun / self.planet
            layout[f"planet_{i+1}"] = _shaft(x, y, z, phase, speed, self.planet)
        return layout

    def ring_gear(self) -> Model:
        from build123d import Edge, Face, Wire, extrude

        pitch = self.module_mm * self.ring / 2
        angle = math.radians(20)
        base = pitch * math.cos(angle)
        tip, root = pitch - self.module_mm, pitch + 1.25 * self.module_mm
        step = math.tau / self.ring
        phase = math.radians(self.layout()["ring"]["angle_deg"])
        half = step / 4 - self.backlash_mm / (4 * pitch)
        start, stop = (math.sqrt((radius / base) ** 2 - 1) for radius in (tip, root))
        flank = []
        for i in range(17):
            t = start + (stop - start) * i / 16
            # An internal tooth widens toward its larger-radius root.
            flank.append((base * math.hypot(1, t), half + (t - math.atan(t)) - (math.tan(angle) - angle)))

        def point(radius, theta):
            return (radius * math.cos(theta), radius * math.sin(theta), 0)

        edges = []
        for tooth in range(self.ring):
            center = phase + tooth * step
            left = [point(r, center - a) for r, a in flank]
            right = [point(r, center + a) for r, a in flank]
            edges.append(Edge.make_spline(left[::-1]))
            edges.append(Edge.make_three_point_arc(left[0], point(tip, center), right[0]))
            edges.append(Edge.make_spline(right))
            edges.append(Edge.make_three_point_arc(right[-1], point(root, center + step / 2),
                                                   point(root, center + step - flank[-1][1])))
        model = Model()
        model.part = extrude(Face(Wire.make_circle(root + 2 * self.module_mm), [Wire(edges)]), amount=self.face_mm)
        return model
