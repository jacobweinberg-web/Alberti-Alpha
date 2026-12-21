"""External spur gears in mm. Geometry and ideal parallel-shaft kinematics only."""

import math
from pathlib import Path

import yaml
from pydantic import BaseModel, ConfigDict, Field, model_validator

from tcad import Model


class SpurPair(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True, strict=True, allow_inf_nan=False)
    driver: int = Field(ge=18, le=120)
    driven: int = Field(ge=18, le=120)
    module_mm: float = Field(ge=0.5, le=5)
    face_mm: float = Field(gt=0, le=100)
    bore_mm: float = Field(gt=0)
    backlash_mm: float = Field(ge=0)

    @model_validator(mode="after")
    def check_geometry(self):
        if self.bore_mm >= self.module_mm * (min(self.driver, self.driven) - 2.5):
            raise ValueError("Bore reaches the tooth roots")
        if self.backlash_mm > 0.25 * self.module_mm:
            raise ValueError("Tangential pair backlash exceeds the supported quarter module")
        return self

    @property
    def centers(self):
        return self.module_mm * (self.driver + self.driven) / 2

    def transmission(self, rpm: float, torque_n_mm: float, efficiency: float) -> dict:
        if not all(map(math.isfinite, (rpm, torque_n_mm, efficiency))) or torque_n_mm < 0 or not 0 < efficiency <= 1:
            raise ValueError("Use finite speed, nonnegative torque magnitude and efficiency in (0, 1]")
        ratio = self.driven / self.driver
        result = dict(ratio=ratio, center_distance_mm=self.centers, output_rpm=-rpm / ratio,
                      output_torque_magnitude_n_mm=torque_n_mm * ratio * efficiency,
                      pitch_force_n=2 * torque_n_mm / (self.module_mm * self.driver),
                      output_free_play_deg=math.degrees(2 * self.backlash_mm / (self.module_mm * self.driven)))
        if not all(map(math.isfinite, result.values())):
            raise ValueError("Operating point exceeds the numeric range")
        return {**result, "efficiency": efficiency, "pressure_angle_deg": 20,
                "scope": "Steady forward power transfer at the supplied operating point. No strength or contact validation."}

    def gear(self, driven: bool = False, input_deg: float = 0) -> Model:
        """One editable solid, centered at its own shaft. The two profiles are centered in the backlash gap."""
        from build123d import Align, Cylinder, Edge, Face, Wire, extrude

        n = self.driven if driven else self.driver
        pitch = self.module_mm * n / 2
        angle = math.radians(20)
        base = pitch * math.cos(angle)
        tip, root = pitch + self.module_mm, pitch - 1.25 * self.module_mm
        step = math.tau / n
        # Thin both teeth equally at the pitch circle, leaving half the gap on each side.
        half = step / 4 - self.backlash_mm / (4 * pitch)
        phase = math.radians(input_deg)
        if driven:
            phase = math.pi - step / 2 - phase * self.driver / self.driven
        start = math.sqrt((max(base, root) / base) ** 2 - 1)
        stop = math.sqrt((tip / base) ** 2 - 1)
        flank = []
        for i in range(17):
            t = start + (stop - start) * i / 16
            flank.append((base * math.hypot(1, t), half + math.tan(angle) - angle - (t - math.atan(t))))

        def point(radius, theta):
            return (radius * math.cos(theta), radius * math.sin(theta), 0)

        edges = []
        for tooth in range(n):
            center = phase + tooth * step
            left = [point(r, center - a) for r, a in flank]
            right = [point(r, center + a) for r, a in flank]
            a = flank[0][1]
            if root < base:
                edges.append(Edge.make_line(point(root, center - a), left[0]))
            edges.append(Edge.make_spline(left))
            edges.append(Edge.make_three_point_arc(left[-1], point(tip, center), right[-1]))
            edges.append(Edge.make_spline(right[::-1]))
            if root < base:
                edges.append(Edge.make_line(right[0], point(root, center + a)))
            edges.append(Edge.make_three_point_arc(point(root, center + a), point(root, center + step / 2),
                                                   point(root, center + step - a)))
        blank = extrude(Face(Wire(edges)), amount=self.face_mm)
        model = Model()
        model.part = blank - Cylinder(self.bore_mm / 2, self.face_mm, align=(Align.CENTER, Align.CENTER, Align.MIN))
        return model

    def write_design(self, folder: Path, input_deg: float) -> None:
        """Generate ordinary design sources so builds, history and export use the same files."""
        if not math.isfinite(input_deg) or abs(input_deg) > 36000:
            raise ValueError("Input angle must be finite and within 100 revolutions")
        folder.mkdir()
        radius = self.module_mm * (max(self.driver, self.driven) / 2 + 2)
        base = self.centers + 2 * radius
        parts = {
            "plate": ("Layout plate", f"""from build123d import Box
from tcad import Model

def build():
    model = Model()
    model.part = Box({base}, {2 * radius}, 3)
    return model
"""),
        }
        joins = []
        for name, driven in (("pinion", False), ("wheel", True)):
            parts[name] = ("Driven gear" if driven else "Driving gear",
                           f"""from build123d import Axis
from tcad.gears import SpurPair

def build():
    model = SpurPair(**{self.model_dump()!r}).gear(driven={driven}, input_deg={input_deg!r})
    model.tag("bottom", model.part.faces().sort_by(Axis.Z)[0])
    return model
""")
            joins.append({"id": name + "_seat", "put": name + "/face:bottom", "onto": "plate",
                          "offset_mm": [self.centers / 2 * (1 if driven else -1), 0, 0]})
        for name, (title, code) in parts.items():
            piece = folder / name
            piece.mkdir()
            (piece / "model.py").write_text(code, encoding="utf8")
            spec = {"schema": "tcad/subsystem@0", "id": name, "name": title, "purpose": title,
                    "source": "model.py", "material": {"name": "PLA", "density_g_cm3": 1.24},
                    "risk": {"rating": 2, "why": "Unpowered layout model only"},
                    "difficulty": {"rating": 3, "why": "Tooth fit needs inspection"}}
            (piece / "subsystem.yaml").write_text(yaml.safe_dump(spec, sort_keys=False), encoding="utf8")
        spec = {"schema": "tcad/design@0", "id": "spur_pair", "name": "Spur gear layout",
                "purpose": "Inspect a pair of external spur gears. Shafts and bearings are omitted.",
                "gear_train": {"kind": "pair", **self.model_dump(), "angle_deg": input_deg},
                "subsystems": list(parts), "connections": joins,
                "requirements": [{"id": "REQ-MESH", "statement": "Verify the gear mesh through a loaded revolution",
                                  "metric": "loaded_gear_revolutions", "min": 1}]}
        (folder / "design.yaml").write_text(yaml.safe_dump(spec, sort_keys=False), encoding="utf8")
