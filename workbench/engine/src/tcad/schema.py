"""Design schema v0: `design.yaml` and `subsystem.yaml`.

The subsystem hierarchy is free-form. The interface types are a closed set, so each
check is written once against a type instead of once per design.
"""

from __future__ import annotations

import re
from pathlib import Path
from typing import Annotated, Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator
from tcad.gear_specs import ActuatorThermal, CompoundSpec, GearSpec
from tcad.shaft_network import ShaftNetwork
from tcad.transmission_specs import ScrewSpec, TransmissionSpec

from tcad.hardware import HEX_HEIGHT, parse_screw
from tcad.step_study import StepStudy

DESIGN_FILE = "design.yaml"
SUBSYSTEM_FILE = "subsystem.yaml"

PhysicalNumber = Annotated[float, Field(strict=True, allow_inf_nan=False)]
Vec3 = tuple[PhysicalNumber, PhysicalNumber, PhysicalNumber]
Identifier = Annotated[str, Field(pattern=r"^[a-z][a-z0-9_]*$")]


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)


class Budgets(Strict):
    """Limits a subsystem and everything beneath it must stay within."""

    mass_g: PhysicalNumber | None = Field(default=None, gt=0)
    cost_usd: PhysicalNumber | None = Field(default=None, gt=0)
    power_w: PhysicalNumber | None = Field(default=None, gt=0)
    envelope_mm: Vec3 | None = None


class Material(Strict):
    """What a piece is made of, and how it gets made: `print` (the default for a print material
    such as PLA or PETG), `buy` for a part bought ready-made, or `workshop` for one that needs
    machining, casting or cutting."""

    name: str
    density_g_cm3: PhysicalNumber = Field(gt=0)
    made: Literal["print", "buy", "workshop"] | None = None

    @field_validator("made", mode="before")
    @classmethod
    def print_method(cls, value: object) -> object:
        if isinstance(value, str) and value.lower() in ("printed", "3d_printed"):
            raise ValueError("Use 'made: print' for a 3D-printed part.")
        return value


class Risk(Strict):
    """How badly someone could be hurt if the piece breaks or comes loose, from 1 (nothing happens)
    to 10 (could kill), and why. It says how much is at stake, never that the piece is safe."""

    rating: int = Field(strict=True, ge=1, le=10)
    why: str = Field(min_length=1)


class Difficulty(Strict):
    """How hard the piece is for an agent to design, from 1 (a plain shape) to 5 (too much for one
    go: split it into children), and why. With `risk` it decides which model designs the piece."""

    rating: int = Field(strict=True, ge=1, le=5)
    why: str = Field(min_length=1)


class Bought(Strict):
    """A part from Alberti's parts library, bought ready-made: which one, where its numbers come
    from, and what it does. A drive written `drive: { part: <this piece> }` takes its torque or
    force and its speed from here, so they are never guessed."""

    catalog: str = Field(pattern=r"^[a-z0-9_]+/[a-z0-9_]+$")
    datasheet: str = Field(min_length=1)
    torque_n_mm: PhysicalNumber | None = Field(default=None, gt=0)
    speed_deg_s: PhysicalNumber | None = Field(default=None, gt=0)
    speed_rpm: PhysicalNumber | None = Field(default=None, gt=0)
    force_n: PhysicalNumber | None = Field(default=None, gt=0)
    speed_mm_s: PhysicalNumber | None = Field(default=None, gt=0)
    voltage_v: PhysicalNumber | None = Field(default=None, gt=0)
    # A gearbox built into the part, as its ratio (100 for 100:1): it turns the output directly.
    gearbox_ratio: PhysicalNumber | None = Field(default=None, gt=0)
    # The torque it can keep up while running, when the datasheet gives one. `torque_n_mm` is at
    # stall (or holding, for a stepper), which a motor cannot run at.
    rated_torque_n_mm: PhysicalNumber | None = Field(default=None, gt=0)
    # At stall for a motor: the most it draws.
    current_a: PhysicalNumber | None = Field(default=None, gt=0)
    # Anything the numbers leave out, such as which supply voltage they are for.
    notes: str | None = None
    # Each size the maker's drawing does not give, so the model assumed it: the build lists them,
    # and what holds the part should be checked against a real one.
    unconfirmed: list[str] = []

    @model_validator(mode="after")
    def _one_speed(self) -> Bought:
        if self.speed_deg_s is not None and self.speed_rpm is not None:
            raise ValueError("give the part's speed as `speed_deg_s` or `speed_rpm`, not both")
        return self


class Placement(Strict):
    """Pose of a subsystem in its parent's frame. Rotation is XYZ Euler angles in degrees.

    A subsystem that leaves it out is positioned by its connections instead.
    """

    translate_mm: Vec3 = (0.0, 0.0, 0.0)
    rotate_deg: Vec3 = (0.0, 0.0, 0.0)


class BoltPattern(Strict):
    hole_diameter_mm: PhysicalNumber = Field(gt=0)
    # Hole centres on the mating face, in the subsystem's own frame.
    positions_mm: list[Vec3] = Field(min_length=1)
    # Tag in the geometry source naming the hole walls.
    holes: str


class MechanicalMount(Strict):
    type: Literal["mechanical_mount"]
    id: Identifier
    # Tag in the geometry source naming the mating face.
    face: str
    bolt_pattern: BoltPattern
    # A servo's output or a horn's socket: the teeth that carry the turn. Two splines joined by a
    # connection must have the same number.
    spline_teeth: int | None = Field(default=None, strict=True, ge=1)


# Joint, power, signal and thermal join this union as their checks are written.
Interface = Annotated[MechanicalMount, Field(discriminator="type")]


class AxialPlay(Strict):
    """Allowed total axial travel of a bearing or bushing between two shaft stops."""

    min_mm: PhysicalNumber = Field(default=0, ge=0)
    max_mm: PhysicalNumber = Field(ge=0)
    max_center_offset_mm: PhysicalNumber | None = Field(
        default=None, ge=0, description="Maximum absolute axial offset from equal adjacent gaps in the built pose.")

    @model_validator(mode="after")
    def _ordered(self):
        if self.min_mm > self.max_mm:
            raise ValueError("axial play minimum exceeds maximum")
        return self


class Subsystem(Strict):
    schema_: Literal["tcad/subsystem@0"] = Field(alias="schema")
    id: Identifier
    name: str
    # What this piece does in the design, in a sentence.
    purpose: str | None = None
    risk: Risk | None = None
    difficulty: Difficulty | None = None
    bought: Bought | None = None
    source: str | None = None
    material: Material | None = None
    surface_friction: PhysicalNumber | None = Field(default=None, ge=0, strict=True, allow_inf_nan=False)
    placement: Placement = Placement()
    axial_play: AxialPlay | None = None
    width_tolerance_mm: PhysicalNumber | None = Field(default=None, ge=0)
    stop_face_tolerance_mm: PhysicalNumber | None = Field(default=None, ge=0)
    budgets: Budgets = Budgets()
    interfaces: list[Interface] = []
    children: list[Identifier] = []

    @property
    def placed(self) -> bool:
        """Whether `placement` is written out, even as all zeros, rather than left out."""
        return "placement" in self.model_fields_set

    @model_validator(mode="after")
    def _geometry_needs_material(self) -> Subsystem:
        family = self.bought.catalog.split("/")[0] if self.bought else None
        if (self.axial_play or self.width_tolerance_mm is not None) and family not in ("bearing", "linear_bearing", "bushing"):
            raise ValueError("axial_play and width_tolerance_mm require a catalog bearing or bushing")
        if self.stop_face_tolerance_mm is not None and family not in ("collar", "coupler", "retaining_ring"):
            raise ValueError("stop_face_tolerance_mm requires a catalog collar, coupler or retaining ring")
        if self.bought and self.material and self.material.made not in (None, "buy"):
            raise ValueError("a part from the library is bought: its material's `made` is `buy`")
        if self.source and not self.material:
            raise ValueError("a subsystem with a geometry source needs a material, or its mass is unknown")
        ids = [interface.id for interface in self.interfaces]
        if len(ids) != len(set(ids)):
            raise ValueError("interface ids must be unique within a subsystem")
        return self


class LiftScenario(Strict):
    piece: Identifier
    allow_external_loads: bool | None = Field(default=None, strict=True)
    max_base_tilt_deg: PhysicalNumber | None = Field(default=None, ge=0, le=180)
    min_mass_g: PhysicalNumber = Field(gt=0, allow_inf_nan=False)
    within_s: PhysicalNumber = Field(gt=0, le=60, allow_inf_nan=False)


class HoldScenario(LiftScenario):
    hold_s: PhysicalNumber = Field(gt=0, le=60, allow_inf_nan=False)
    max_tilt_deg: PhysicalNumber = Field(ge=0, le=180)
    max_base_tilt_deg: PhysicalNumber = Field(ge=0, le=180)
    max_lateral_mm: PhysicalNumber | None = Field(default=None, ge=0, allow_inf_nan=False)
    max_base_slip_mm: PhysicalNumber | None = Field(default=None, ge=0, allow_inf_nan=False)
    max_rotation_deg: PhysicalNumber | None = Field(default=None, ge=0, le=180, allow_inf_nan=False)
    max_base_rotation_deg: PhysicalNumber | None = Field(default=None, ge=0, le=180, allow_inf_nan=False)
    max_hold_speed_mm_s: PhysicalNumber | None = Field(default=None, ge=0, allow_inf_nan=False)
    max_hold_spin_deg_s: PhysicalNumber | None = Field(default=None, ge=0, allow_inf_nan=False)
    max_support_slip_mm: PhysicalNumber | None = Field(default=None, ge=0, allow_inf_nan=False)
    require_contact: bool | None = Field(default=None, strict=True)


class StructuralUncertainty(Strict):
    """Symmetric fractional bounds. One multiplier scales all forces together."""

    load_fraction: PhysicalNumber = Field(ge=0, le=1)
    young_modulus_fraction: PhysicalNumber = Field(ge=0, lt=1)
    yield_strength_fraction: PhysicalNumber = Field(ge=0, lt=1)
    reference: str = Field(min_length=1, max_length=512, pattern=r"\S")


class StructuralCase(Strict):
    """Static face loads and restraints on one piece in its own coordinates."""

    id: Identifier
    piece: Identifier
    study: StepStudy
    uncertainty: StructuralUncertainty | None = None


class ShaftFit(Strict):
    """Symmetric diameter tolerances and permissible diametral play."""

    model_config = ConfigDict(allow_inf_nan=False)
    shaft_tolerance_mm: PhysicalNumber = Field(ge=0)
    shaft_position_mm: PhysicalNumber | None = Field(default=None, ge=0)
    bore_position_mm: PhysicalNumber | None = Field(default=None, ge=0)
    bore_tolerance_mm: PhysicalNumber = Field(ge=0)
    min_clearance_mm: PhysicalNumber = Field(ge=0)
    max_clearance_mm: PhysicalNumber = Field(gt=0)

    @model_validator(mode="after")
    def _position_pair(self):
        if (self.shaft_position_mm is None) != (self.bore_position_mm is None):
            raise ValueError("provide both radial position tolerances for a fixed-axis fit")
        return self


class Slot(Strict):
    model_config = ConfigDict(allow_inf_nan=False)
    piece: Identifier
    tag: Identifier
    center_mm: Vec3
    axis: Literal["x", "y"]
    width_mm: PhysicalNumber = Field(gt=0)
    length_mm: PhysicalNumber = Field(gt=0)
    depth_mm: PhysicalNumber = Field(gt=0)
    min_floor_mm: PhysicalNumber = Field(gt=0)

    @model_validator(mode="after")
    def _elongated(self):
        if self.length_mm <= self.width_mm:
            raise ValueError("slot overall length must exceed width")
        return self


class Bore(Strict):
    """A flat-bottom bore opening along local +Z, located by its mouth center."""

    model_config = ConfigDict(allow_inf_nan=False)
    piece: Identifier
    tag: Identifier
    center_mm: Vec3
    diameter_mm: PhysicalNumber = Field(gt=0)
    shank_mm: PhysicalNumber | None = Field(default=None, gt=0)
    clearance_mm: PhysicalNumber | None = Field(default=None, ge=0)
    depth_mm: PhysicalNumber = Field(gt=0)
    min_floor_mm: PhysicalNumber = Field(gt=0)
    min_wall_mm: PhysicalNumber | None = Field(default=None, gt=0)
    fit: ShaftFit | None = None

    @model_validator(mode="after")
    def _fit_limits(self):
        if self.fit and (self.shank_mm is None or self.fit.shaft_tolerance_mm >= self.shank_mm
                         or self.fit.bore_tolerance_mm >= self.diameter_mm
                         or self.fit.min_clearance_mm > self.fit.max_clearance_mm):
            raise ValueError("shaft fit needs a shank, positive diameter ranges and ordered clearance limits")
        return self

    @model_validator(mode="before")
    @classmethod
    def _fit(cls, data):
        if isinstance(data, dict) and (data.get("shank_mm") is not None or data.get("clearance_mm") is not None):
            shank, extra = data.get("shank_mm"), data.get("clearance_mm")
            if type(shank) not in (float, int) or type(extra) not in (float, int):
                raise ValueError("provide both shank_mm and diametral clearance_mm")
            diameter = shank + extra
            if "diameter_mm" in data and (type(data["diameter_mm"]) not in (int, float) or data["diameter_mm"] != diameter):
                raise ValueError("diameter_mm disagrees with shank_mm plus clearance_mm")
            return {**data, "diameter_mm": diameter}
        return data


class BorePitch(Strict):
    piece: Identifier
    pairs: list[tuple[Identifier, Identifier]] = Field(min_length=1)
    pitch_mm: PhysicalNumber = Field(gt=0, allow_inf_nan=False)


PositiveLength = Annotated[PhysicalNumber, Field(gt=0)]


class Insertion(Strict):
    """Axis-aligned payload at its final position, in design coordinates."""

    receiver: Identifier
    size_mm: tuple[PositiveLength, PositiveLength, PositiveLength]
    center_mm: Vec3
    entry: Literal["+x", "-x", "+y", "-y", "+z", "-z"]
    side_clearance_mm: PhysicalNumber = Field(ge=0)
    headroom_mm: PhysicalNumber = Field(ge=0)
    removed: list[Identifier] = []
    open_joint: Identifier | None = None
    open_deg: PhysicalNumber | None = None

    @model_validator(mode="after")
    def _receiver_present(self) -> Insertion:
        if (self.open_joint is None) != (self.open_deg is None):
            raise ValueError("Specify open_joint and open_deg together")
        if self.open_joint and (self.removed or self.open_deg == 0):
            raise ValueError("Open the hinge by a nonzero angle with all parts installed")
        if self.receiver in self.removed:
            raise ValueError("The receiver must remain in place during insertion")
        return self


class Connector(Strict):
    """Outside wall center and transverse dimensions, in design-axis order."""

    receiver: Identifier
    center_mm: Vec3
    entry: Literal["+x", "-x", "+y", "-y", "+z", "-z"]
    opening_mm: tuple[PositiveLength, PositiveLength]
    plug_mm: tuple[PositiveLength, PositiveLength]
    clearance_mm: PhysicalNumber = Field(ge=0)
    depth_mm: PositiveLength
    reach_mm: PositiveLength
    min_wall_mm: PositiveLength

    @model_validator(mode="after")
    def _through_wall(self) -> Connector:
        if self.reach_mm < self.depth_mm:
            raise ValueError("Connector reach must extend through the wall")
        return self


MOTION_METRICS = {f"{scope}_envelope_{axis}_mm" for scope in ("operating", "swept") for axis in "xyz"}


class PinLock(Strict):
    """Straight removable pin seated across a hinge's two members at position zero."""

    joint: Identifier
    entry: Literal["+x", "-x", "+y", "-y", "+z", "-z"]
    center_mm: Vec3
    length_mm: PositiveLength
    diameter_mm: PositiveLength
    clearance_mm: PositiveLength
    max_play_deg: PhysicalNumber = Field(gt=0, le=90)

    @property
    def hole_diameter_mm(self) -> float:
        return self.diameter_mm + self.clearance_mm


class Gate(Strict):
    """The outlet axis passes through the centre of the required closed plug, in design coordinates."""

    joint: Identifier
    closed_mm: PhysicalNumber
    open_mm: PhysicalNumber
    axis: Literal["x", "y", "z"]
    center_mm: Vec3
    hole_diameter_mm: PhysicalNumber = Field(gt=0)
    gauge_diameter_mm: PhysicalNumber = Field(gt=0)
    margin_mm: PhysicalNumber = Field(ge=0)
    thickness_mm: PhysicalNumber = Field(gt=0)

    @model_validator(mode="after")
    def _positions(self) -> Gate:
        if self.open_mm == self.closed_mm or self.gauge_diameter_mm > self.hole_diameter_mm:
            raise ValueError("gate needs distinct positions and a gauge no larger than the hole")
        return self


class Requirement(Strict):
    """A testable statement. `metric` names a number the pipeline computes."""

    id: str
    statement: str
    metric: str
    pin_lock: PinLock | None = None
    gate: Gate | None = None
    connector: Connector | None = None
    insertion: Insertion | None = None
    bore: Bore | None = None
    slot: Slot | None = None
    pitch: BorePitch | None = None
    scenario: HoldScenario | LiftScenario | None = None
    structural_case: Identifier | None = None
    max: PhysicalNumber | None = Field(default=None, allow_inf_nan=False)
    min: PhysicalNumber | None = Field(default=None, allow_inf_nan=False)

    @model_validator(mode="after")
    def _has_a_bound(self) -> Requirement:
        if self.metric in MOTION_METRICS and (self.min is not None or self.max is None or self.max <= 0):
            raise ValueError("motion envelope needs a positive maximum only")
        if self.metric == "pin_lock_error_mm3":
            if self.pin_lock is None or self.max != 0 or self.min is not None:
                raise ValueError("pin_lock_error_mm3 needs pin_lock and max: 0")
        elif self.pin_lock is not None:
            raise ValueError("pin_lock is only valid for pin_lock_error_mm3")
        if self.metric == "gate_error_mm3":
            if self.gate is None or self.max != 0 or self.min is not None:
                raise ValueError("gate_error_mm3 needs gate and max: 0")
        elif self.gate is not None:
            raise ValueError("gate is only valid for gate_error_mm3")
        if self.metric == "connector_overlap_mm3":
            if self.connector is None or self.max != 0 or self.min is not None:
                raise ValueError("connector_overlap_mm3 needs connector and max: 0")
        elif self.connector is not None:
            raise ValueError("connector is only valid for connector_overlap_mm3")
        if self.metric == "insertion_overlap_mm3":
            if self.insertion is None or self.max != 0 or self.min is not None:
                raise ValueError("insertion_overlap_mm3 needs insertion and max: 0")
        elif self.insertion is not None:
            raise ValueError("insertion is only valid for insertion_overlap_mm3")
        if self.metric == "slot_error_mm":
            if self.slot is None or self.min is not None or self.max is None or self.max < 0:
                raise ValueError("slot_error_mm needs slot and a nonnegative maximum tolerance only")
        elif self.slot is not None:
            raise ValueError("slot is only valid for slot_error_mm")
        if self.metric == "bore_pitch_error_mm":
            if self.pitch is None or self.min is not None or self.max is None or self.max < 0:
                raise ValueError("bore_pitch_error_mm needs pitch and a nonnegative maximum tolerance only")
        elif self.pitch is not None:
            raise ValueError("pitch is only valid for bore_pitch_error_mm")
        if self.metric == "bore_error_mm":
            if self.bore is None or self.min is not None or self.max is None or self.max < 0:
                raise ValueError("bore_error_mm needs bore and a nonnegative maximum tolerance only")
        elif self.bore is not None:
            raise ValueError("bore is only valid for bore_error_mm")
        if self.metric in ("max_von_mises_mpa", "max_displacement_mm"):
            if self.structural_case is None or self.scenario is not None or self.min is not None or self.max is None or self.max <= 0:
                raise ValueError(f"{self.metric} needs a structural_case and a positive maximum only")
        elif self.structural_case is not None:
            raise ValueError("structural_case is only valid for max_von_mises_mpa and max_displacement_mm")
        if self.metric in ("peak_lift_mm", "held_lift_mm"):
            expected = HoldScenario if self.metric == "held_lift_mm" else LiftScenario
            if type(self.scenario) is not expected or self.min is None or self.min <= 0 or self.max is not None:
                raise ValueError(f"{self.metric} needs a matching {expected.__name__} and a positive minimum only")
        elif self.scenario is not None:
            raise ValueError("only lift metrics support a lift scenario")
        if self.max is None and self.min is None:
            raise ValueError("a requirement needs `max`, `min` or both to be testable")
        return self


def piece_of(end: str) -> str:
    """The subsystem ID a connection end starts with, in any of its forms."""
    return re.match(r"[a-z][a-z0-9_]*", end).group()  # type: ignore[union-attr]


def _span(low: float, high: float) -> None:
    if not low <= 0 <= high or low == high:
        raise ValueError("a range runs from low to high and includes 0, the pose the connection builds")


def _nonzero(axis: Vec3 | None) -> None:
    if axis is not None and not any(axis):
        raise ValueError("`axis` needs a direction, not [0, 0, 0]")


_DRIVE_KEYS = {"hinge": ("torque_n_mm", "speed_deg_s", "speed_rpm"), "slide": ("force_n", "speed_mm_s")}


def _joint_units(item: Drive | Working, kind: str, label: str) -> None:
    other, takes = ("slide", "`torque_n_mm` and `speed_deg_s` or `speed_rpm`") if kind == "hinge" else ("hinge", "`force_n` and `speed_mm_s`")
    for key in _DRIVE_KEYS[other]:
        if getattr(item, key) is not None:
            raise ValueError(f"a {kind}'s {label} takes {takes}; `{key}` is for a {other}")
    if item.speed_deg_s is not None and item.speed_rpm is not None:
        raise ValueError("give a hinge's speed as `speed_deg_s` or `speed_rpm`, not both")


class Drive(Strict):
    """What moves a joint, as far as it is known; every value is optional. `name` says which motor
    or actuator was chosen or assumed. A hinge's drive gives `torque_n_mm` and turns at
    `speed_deg_s` or `speed_rpm`; a slide's gives `force_n` and moves at `speed_mm_s`. The drive
    check passes when it gives `safety_factor` times what holding the moving pieces still needs."""

    name: str | None = None
    # A bought piece from the parts library whose numbers this drive uses, such as `servo`.
    part: Identifier | None = None
    torque_n_mm: PhysicalNumber | None = Field(default=None, gt=0)
    speed_deg_s: PhysicalNumber | None = Field(default=None, gt=0)
    speed_rpm: PhysicalNumber | None = Field(default=None, gt=0)
    force_n: PhysicalNumber | None = Field(default=None, gt=0)
    speed_mm_s: PhysicalNumber | None = Field(default=None, gt=0)
    safety_factor: PhysicalNumber = Field(default=1.5, ge=1)

    def suits(self, kind: str) -> None:
        """Rejects values meant for the other kind of joint, which would otherwise go unused."""
        if self.part is not None:
            given = [key for key in (*_DRIVE_KEYS["hinge"], *_DRIVE_KEYS["slide"]) if getattr(self, key) is not None]
            if given:
                raise ValueError(f"a drive with `part` takes its numbers from that part; leave out `{given[0]}`")
            return
        _joint_units(self, kind, "drive")

    @property
    def gives(self) -> float | None:
        """Torque in N mm for a hinge, force in N for a slide."""
        return self.torque_n_mm if self.torque_n_mm is not None else self.force_n

    @property
    def speed(self) -> float | None:
        """Degrees per second for a hinge, millimetres per second for a slide."""
        if self.speed_rpm is not None:
            return self.speed_rpm * 6
        return self.speed_deg_s if self.speed_deg_s is not None else self.speed_mm_s


class Working(Strict):
    """External load on a driven joint, excluding gravity and joint resistance: what it
    works against, in the person's words, how fast, and the torque (hinge) or force (slide) that
    takes, with where the number comes from. A number not measured on the real thing is an
    estimate, and the build says so."""

    against: str = Field(min_length=1)
    torque_n_mm: PhysicalNumber | None = Field(default=None, gt=0)
    force_n: PhysicalNumber | None = Field(default=None, gt=0)
    speed_rpm: PhysicalNumber | None = Field(default=None, gt=0)
    speed_deg_s: PhysicalNumber | None = Field(default=None, gt=0)
    speed_mm_s: PhysicalNumber | None = Field(default=None, gt=0)
    # How the number was found, or what measurement would find it.
    basis: str = Field(min_length=1)
    # True only when the number comes from a test of the real mechanism.
    measured: bool = Field(default=False, strict=True)

    @property
    def needs(self) -> float | None:
        return self.torque_n_mm if self.torque_n_mm is not None else self.force_n

    @property
    def speed(self) -> float | None:
        """Degrees per second for a hinge, millimetres per second for a slide."""
        if self.speed_rpm is not None:
            return self.speed_rpm * 6
        return self.speed_deg_s if self.speed_deg_s is not None else self.speed_mm_s


class Load(Strict):
    """Something the moving piece carries, such as what sits on a lid or what an arm lifts: a mass
    at a point in the moving piece's own frame."""

    mass_g: PhysicalNumber = Field(gt=0)
    at_mm: Vec3


class Bearing(Strict):
    radius_mm: PhysicalNumber = Field(gt=0, strict=True, allow_inf_nan=False)
    friction_coefficient: PhysicalNumber = Field(ge=0, strict=True, allow_inf_nan=False)
    radial_clearance_mm: PhysicalNumber = Field(ge=0, strict=True, allow_inf_nan=False)
    span_mm: PhysicalNumber = Field(gt=0, strict=True, allow_inf_nan=False)
    overhang_mm: PhysicalNumber = Field(ge=0, strict=True, allow_inf_nan=False)

    @model_validator(mode="after")
    def check_clearance(self) -> "Bearing":
        if self.radial_clearance_mm >= self.radius_mm:
            raise ValueError("radial_clearance_mm must be less than radius_mm")
        return self


class Hinge(Strict):
    """Turns the moving piece about a line, in degrees. Positive turns counter-clockwise with
    `axis` pointing at you (the right-hand rule). The line is `at_mm` along `axis` in the still
    piece's frame, or the centre line of a round face, `about: <subsystem id>/face:<tag or face ID>`,
    where `axis` is optional and only picks which way is positive."""

    at_mm: Vec3 | None = None
    axis: Vec3 | None = None
    about: str | None = Field(default=None, pattern=r"^[a-z][a-z0-9_]*/face:\S+$")
    range_deg: tuple[PhysicalNumber, PhysicalNumber]
    max_axial_play_mm: PositiveLength | None = None
    backlash_deg: PhysicalNumber = Field(default=0, ge=0, strict=True, allow_inf_nan=False)
    bearing: Bearing | None = None
    friction_n_mm: PhysicalNumber | None = Field(default=None, ge=0, strict=True, allow_inf_nan=False)
    damping_n_mm_s_per_rad: PhysicalNumber | None = Field(default=None, ge=0, strict=True, allow_inf_nan=False)
    clearance_mm: PhysicalNumber = Field(default=0.3, gt=0)
    drive: Drive | None = None
    load: Load | None = None
    working: Working | None = None
    # What keeps the moving piece where it is left when no drive holds it, in plain words: `free`
    # when it should fall or swing, or such as `lock pin`, `detent at each end`, `spring`.
    hold: str | None = Field(default=None, min_length=1)

    @model_validator(mode="after")
    def _one_line(self) -> Hinge:
        if self.about and self.at_mm is not None:
            raise ValueError("a hinge takes its line from `about` or from `at_mm` and `axis`, not both")
        if not self.about and (self.at_mm is None or self.axis is None):
            raise ValueError("a hinge needs `at_mm` and `axis`, or `about` naming a round face")
        _nonzero(self.axis)
        _span(*self.range_deg)
        if self.backlash_deg and not (self.drive and (self.drive.part or (self.drive.name or "").strip())):
            raise ValueError("backlash_deg requires a named drive or drive part")
        if self.drive:
            self.drive.suits("hinge")
        if self.working:
            if not self.drive:
                raise ValueError("`working` requires a drive")
            _joint_units(self.working, "hinge", "working load")
        return self


class Retention(Strict):
    pull_axis: Vec3
    max_play_mm: PositiveLength


class Slide(Strict):
    """Moves the moving piece along `axis` (in the still piece's frame), in millimetres."""

    axis: Vec3
    range_mm: tuple[PhysicalNumber, PhysicalNumber]
    running_clearance_mm: PositiveLength | None = None
    retention: Retention | None = None
    backlash_mm: PhysicalNumber = Field(default=0, ge=0, strict=True, allow_inf_nan=False)
    friction_n: PhysicalNumber | None = Field(default=None, ge=0, strict=True, allow_inf_nan=False)
    damping_n_s_per_mm: PhysicalNumber | None = Field(default=None, ge=0, strict=True, allow_inf_nan=False)
    clearance_mm: PhysicalNumber = Field(default=0.3, gt=0)
    drive: Drive | None = None
    load: Load | None = None
    working: Working | None = None
    # What keeps the moving piece where it is left when no drive holds it, in plain words: `free`
    # when it should fall or swing, or such as `lock pin`, `detent at each end`, `spring`.
    hold: str | None = Field(default=None, min_length=1)

    @model_validator(mode="after")
    def _valid(self) -> Slide:
        _nonzero(self.axis)
        _span(*self.range_mm)
        if self.retention:
            from math import hypot
            pull = self.retention.pull_axis
            _nonzero(pull)
            if abs(sum(a * b for a, b in zip(self.axis, pull))) > 1e-9 * hypot(*self.axis) * hypot(*pull):
                raise ValueError("Slide retention pull_axis must be perpendicular to the travel axis")
        if self.backlash_mm and not (self.drive and (self.drive.part or (self.drive.name or "").strip())):
            raise ValueError("backlash_mm requires a named drive or drive part")
        if self.drive:
            self.drive.suits("slide")
        if self.working:
            if not self.drive:
                raise ValueError("`working` requires a drive")
            _joint_units(self.working, "slide", "working load")
        return self


class Fasten(Strict):
    """A screw through every hole of a bolted connection's pattern. `screw` is a size, such as
    `M3`, for the shortest standard length that grips, or a size and length, such as `M3x12`.
    With `nut: true` a nut holds it on the far side; without, it screws into the far piece's
    holes. `washers: true` puts a washer under the head and the nut. The heads go on the `b`
    side, or the `a` side with `head_on: a`."""

    screw: str
    nut: bool = Field(default=False, strict=True)
    washers: bool = Field(default=False, strict=True)
    head_on: Literal["a", "b"] = "b"
    head: Literal["socket", "hex"] = "socket"
    min_protrusion_mm: PhysicalNumber | None = Field(default=None, ge=0)
    max_protrusion_mm: PhysicalNumber | None = Field(default=None, ge=0)

    @model_validator(mode="after")
    def _validate_stack(self) -> Fasten:
        if self.head == "hex" and parse_screw(self.screw)[0] not in HEX_HEIGHT:
            raise ValueError(f"hex heads are available for {', '.join(HEX_HEIGHT)}")
        low, high = self.min_protrusion_mm, self.max_protrusion_mm
        if not self.nut and (low is not None or high is not None):
            raise ValueError("screw protrusion is measured beyond the nut and requires nut: true")
        if low is not None and high is not None and low > high:
            raise ValueError("min_protrusion_mm must not exceed max_protrusion_mm")
        return self

    @field_validator("screw")
    @classmethod
    def _standard(cls, value: str) -> str:
        parse_screw(value)
        return value


class Connection(Strict):
    """Two pieces that meet, in one of two forms.

    Bolted: `a` and `b` name two mechanical mounts, each `<subsystem id>.<interface id>`, and
    `fasten` can name the screws through their holes. Resting: `put` goes onto `onto` (`on` is taken to mean the same). Each is a subsystem
    ID, meaning the put piece's lowest face and the onto piece's top, or one face written
    `<subsystem id>/face:<tag or face ID>`. `offset_mm` slides the put piece along the onto
    face, in the onto piece's axes; `turn_deg` turns it about that face's normal.

    A `hinge` or a `slide` lets the `put` (or `b`) side move against the `onto` (or `a`) side,
    from the pose the connection builds, which is position 0.
    """

    id: Identifier
    a: str | None = Field(default=None, pattern=r"^[a-z][a-z0-9_]*\.[a-z][a-z0-9_]*$")
    b: str | None = Field(default=None, pattern=r"^[a-z][a-z0-9_]*\.[a-z][a-z0-9_]*$")
    put: str | None = Field(default=None, pattern=r"^[a-z][a-z0-9_]*(/face:\S+)?$")
    put_at_mm: Vec3 | None = None
    onto_at_mm: Vec3 | None = None
    onto: str | None = Field(default=None, pattern=r"^[a-z][a-z0-9_]*(/face:\S+)?$")
    offset_mm: Vec3 = (0.0, 0.0, 0.0)
    turn_deg: PhysicalNumber = 0.0
    hinge: Hinge | None = None
    slide: Slide | None = None
    fasten: Fasten | None = None
    contact: bool = Field(default=False, strict=True)

    @model_validator(mode="before")
    @classmethod
    def _on_means_onto(cls, data: object) -> object:
        # YAML reads a bare `on:` key as true. Take it, or a quoted "on", as `onto`.
        if isinstance(data, dict) and "onto" not in data:
            key = next((name for name in data if name is True or name == "on"), None)
            if key is not None:
                return {"onto" if name is key else name: value for name, value in data.items()}
        return data

    @model_validator(mode="after")
    def _one_form(self) -> Connection:
        if self.put_at_mm is not None or self.onto_at_mm is not None:
            if self.put_at_mm is None or self.onto_at_mm is None or not all("/face:" in (ref or "") for ref in (self.put, self.onto)):
                raise ValueError("put_at_mm and onto_at_mm require both points and two named faces")
        bolted, resting = (self.a, self.b), (self.put, self.onto)
        if None in (bolted if self.a or self.b else resting) or (any(bolted) and any(resting)):
            raise ValueError("a connection names either `a` and `b` (two mechanical mounts) or `put` and `onto`")
        if self.a and {"offset_mm", "turn_deg"} & self.model_fields_set:
            raise ValueError("`offset_mm` and `turn_deg` are for `put`/`onto` connections; bolt holes place a bolted one")
        if self.put and piece_of(self.put) == piece_of(self.onto):  # type: ignore[arg-type]
            raise ValueError("`put` and `onto` must name two different subsystems")
        if self.contact and (not self.put or self.hinge or self.slide):
            raise ValueError("contact requires a put/onto connection without a joint")
        if self.hinge and self.slide:
            raise ValueError("a connection has one joint: a `hinge` or a `slide`")
        if self.fasten and not self.a:
            raise ValueError("`fasten` is for bolted connections (`a` and `b`), whose holes the screws go through")
        return self

    @property
    def ends(self) -> tuple[str, str]:
        """As written: the two mounts, or `put` then `onto`."""
        return (self.a, self.b) if self.a else (self.put, self.onto)  # type: ignore[return-value]

    @property
    def pieces(self) -> tuple[str, str]:
        return piece_of(self.ends[0]), piece_of(self.ends[1])

    @property
    def still(self) -> str:
        """The end whose frame a joint's line is written in: `onto`, or `a` for a bolted connection."""
        return self.pieces[0 if self.a else 1]

    @property
    def moving(self) -> str:
        return self.pieces[1 if self.a else 0]


class PhysicalSource(Strict):
    model_config = ConfigDict(str_strip_whitespace=True)
    value: PhysicalNumber
    basis: Literal["specified", "measured", "estimated"]
    reference: str = Field(min_length=1, max_length=512)


class JointSensor(Strict):
    joint: Identifier
    measurement: Literal["position", "velocity"]


class ContactSensor(Strict):
    measurement: Literal["contact"]
    piece: Identifier
    other: Identifier


class LimitSensor(Strict):
    measurement: Literal["limit"]
    joint: Identifier
    side: Literal["low", "high"]
    margin: PhysicalNumber = Field(ge=0)


class ControlState(Strict):
    target: PhysicalNumber
    when: Literal["after_ticks", "at_least", "at_most"]
    value: PhysicalNumber
    next: int = Field(strict=True, ge=0)
    sensor: Annotated[JointSensor | ContactSensor | LimitSensor, Field(discriminator="measurement")] | None = None

    @model_validator(mode="after")
    def _binary_threshold(self) -> ControlState:
        if isinstance(self.sensor, (ContactSensor, LimitSensor)):
            if (self.when, self.value) not in (("at_least", 1), ("at_most", 0)):
                raise ValueError("A switch must test at_least 1 or at_most 0")
        return self


class SimulationController(Strict):
    version: Literal[1]
    box: Identifier
    joint: Identifier
    ticks: int = Field(strict=True, ge=1, le=3600)
    states: list[ControlState] = Field(min_length=1, max_length=64)


class SimulationBattery(Strict):
    full_voltage_v: PhysicalNumber = Field(gt=0)
    empty_voltage_v: PhysicalNumber = Field(gt=0)
    internal_resistance_ohm: PhysicalNumber = Field(ge=0)
    capacity_ah: PhysicalNumber = Field(gt=0)
    initial_soc: PhysicalNumber = Field(ge=0, le=1)
    cutoff_v: PhysicalNumber = Field(gt=0)

    @model_validator(mode="after")
    def _voltage_range(self) -> SimulationBattery:
        if self.empty_voltage_v > self.full_voltage_v:
            raise ValueError("empty_voltage_v cannot exceed full_voltage_v")
        if self.cutoff_v >= self.full_voltage_v:
            raise ValueError("cutoff_v must be below full_voltage_v")
        return self


class ActuatorCurrent(Strict):
    joint: Identifier
    idle_current_a: PhysicalNumber = Field(ge=0)
    stall_current_a: PhysicalNumber = Field(gt=0)
    rated_voltage_v: PhysicalNumber | None = Field(default=None, gt=0)
    thermal: ActuatorThermal | None = None

    @model_validator(mode="after")
    def _current_range(self) -> ActuatorCurrent:
        if self.stall_current_a <= self.idle_current_a:
            raise ValueError("stall_current_a must exceed idle_current_a")
        return self


class SimulationPower(Strict):
    max_current_a: PhysicalNumber = Field(gt=0)
    actuators: list[ActuatorCurrent] = Field(min_length=1, max_length=64)
    battery: SimulationBattery | None = None

    @model_validator(mode="after")
    def _voltage_ratings(self) -> SimulationPower:
        for actuator in self.actuators:
            if self.battery is not None and actuator.rated_voltage_v is None:
                raise ValueError(f"Battery simulation needs rated_voltage_v for {actuator.joint}")
            if self.battery is None and actuator.rated_voltage_v is not None:
                raise ValueError(f"rated_voltage_v for {actuator.joint} requires a battery")
        return self


class PlaybackLoad(Strict):
    piece: Identifier
    start_s: PhysicalNumber = Field(default=0.0, ge=0, lt=3600)
    duration_s: PhysicalNumber = Field(gt=0, le=3600)

    @model_validator(mode="after")
    def _within_playback(self) -> PlaybackLoad:
        if not self.start_s < self.start_s + self.duration_s <= 3600:
            raise ValueError("A playback load needs a positive interval ending within 3600 s")
        return self


class SimulationForce(PlaybackLoad):
    """World force through a body-fixed point given in the assembled rest frame, defaulting to the piece COM."""
    force_n: Vec3
    point_mm: Vec3 | None = None


class SimulationTorque(PlaybackLoad):
    torque_n_mm: Vec3


class Design(Strict):
    gear_train: GearSpec | None = None
    shaft_network: ShaftNetwork | None = None
    transmission: TransmissionSpec | None = None
    schema_: Literal["tcad/design@0"] = Field(alias="schema")
    id: Identifier
    name: str
    # What the design is for and what does the work, in a sentence or two; "decorative" is a purpose.
    purpose: str | None = None
    # The one unanswered question that most changes the design, in the person's words, while it
    # waits for their answer. Remove it once answered, and write the answer into the design.
    question: str | None = Field(default=None, min_length=1)
    # How it is held down when it does not just stand on its base, in plain words, such as
    # `two M4 screws into the desk` or `clamped to the table edge`. Without it, it stands free
    # on the floor and must not tip.
    mounted: str | None = Field(default=None, min_length=1)
    # The printer the person prints on: its build volume, X by Y by Z.
    printer_bed_mm: Vec3 = (220.0, 220.0, 250.0)
    requirements: list[Requirement] = []
    structural_cases: list[StructuralCase] = []
    simulation_floor_restitution: PhysicalNumber | None = Field(default=None, ge=0, le=1)
    simulation_forces: list[SimulationForce] = Field(default_factory=list, max_length=64)
    simulation_torques: list[SimulationTorque] = Field(default_factory=list, max_length=64)
    simulation_controller: SimulationController | None = None
    simulation_controllers: list[SimulationController] = Field(default_factory=list, max_length=64)
    simulation_power: SimulationPower | None = None

    budgets: Budgets = Budgets()
    subsystems: list[Identifier] = Field(min_length=1)
    connections: list[Connection] = []
    physical_sources: dict[str, PhysicalSource] = {}

    def simulation_inputs(self) -> dict:
        keys = ("simulation_controller", "simulation_controllers", "simulation_power", "simulation_forces",
                "simulation_torques", "simulation_floor_restitution")
        return self.model_dump(mode="json", include={k for k in keys if getattr(self, k)}, exclude_none=True)

    @model_validator(mode="after")
    def _unique_ids(self) -> Design:
        if self.simulation_floor_restitution:
            pivots = [c.hinge for c in self.connections if c.hinge]
            if (self.mounted or self.gear_train or self.transmission or len(pivots) > 1
                    or any(c.slide or c.contact for c in self.connections)
                    or any(h.drive or h.bearing or (h.hold and h.hold.strip().lower() != "free") for h in pivots)):
                raise ValueError("simulation_floor_restitution requires a free rigid assembly with at most "
                                 "one passive hinge and no loose pieces")
        if self.simulation_controller and self.simulation_controllers:
            raise ValueError("Choose simulation_controller or simulation_controllers")
        for kind, ids in (("requirement", [r.id for r in self.requirements]),
                          ("connection", [c.id for c in self.connections]),
                          ("simulation_controllers joint", [p.joint for p in self.simulation_controllers]),
                          ("structural case", [case.id for case in self.structural_cases])):
            repeated = sorted({identifier for identifier in ids if ids.count(identifier) > 1})
            if repeated:
                raise ValueError(f"{kind} ids must be unique, repeated: {repeated}")
        if self.simulation_power:
            controlled = ([self.simulation_controller] if self.simulation_controller else self.simulation_controllers)
            rated = [a.joint for a in self.simulation_power.actuators]
            if sorted(rated) != sorted(p.joint for p in controlled):
                raise ValueError("simulation_power must rate each controlled joint exactly once and no others")
        hinges = {c.id: c.hinge for c in self.connections if c.hinge}
        for req in self.requirements:
            if req.pin_lock:
                hinge = hinges.get(req.pin_lock.joint)
                if not hinge or max(map(abs, hinge.range_deg)) <= req.pin_lock.max_play_deg:
                    raise ValueError("Pin lock needs a hinge with travel beyond max_play_deg")
            if req.insertion and req.insertion.open_joint:
                hinge = hinges.get(req.insertion.open_joint)
                if not hinge or not hinge.range_deg[0] <= req.insertion.open_deg <= hinge.range_deg[1]:
                    raise ValueError("Insertion needs a hinge and open_deg within its range")
        if sum(t is not None for t in (self.gear_train, self.transmission, self.shaft_network)) > 1:
            raise ValueError("Use one transmission per design")
        if self.shaft_network:
            if self.simulation_inputs() or self.simulation_floor_restitution is not None:
                raise ValueError("Shaft networks require a single drive without other simulation inputs")
            self.shaft_network.check_connections(self.connections, self.mounted)
        train = self.gear_train or self.transmission
        if isinstance(train, CompoundSpec) and train.branches:
            if self.simulation_inputs() or any(c.hinge or c.slide or c.contact for c in self.connections):
                raise ValueError("Shared power requires a standalone train without joints, contacts or simulation inputs")
        if train and train.coupling:
            coupling = train.coupling
            if not self.mounted or not self.mounted.strip():
                raise ValueError("A coupled gear train requires a mounted base")
            if not train.drive or train.drive.load_n_mm != 0:
                raise ValueError("Supply a gear drive with load_n_mm: 0. The joint supplies the load.")
            target = next((c for c in self.connections if c.id == coupling.joint), None)
            if not target or not (joint := target.hinge or target.slide):
                raise ValueError("Gear coupling must name a hinge or slide connection")
            if joint.drive or joint.hold is not None or joint.load:
                raise ValueError("Gear output needs an unlocked joint without another drive. Model payloads as solids.")
            if self.transmission:
                if isinstance(joint, Slide) != isinstance(train, ScrewSpec):
                    raise ValueError("A lead screw needs a slide and a belt or chain needs a hinge")
            elif isinstance(joint, Slide) != (coupling.rack_radius_mm is not None):
                raise ValueError("Only a slide requires rack_radius_mm")
            if self.gear_train and coupling.min_axle_engagement_mm is not None and not coupling.fixed_rack:
                raise ValueError("min_axle_engagement_mm needs a fixed rack")
            if self.gear_train and coupling.fixed_rack and not target.slide:
                raise ValueError("A rolling gearbox needs a carriage slide")
            if self.gear_train and target.hinge and coupling.rack_sign != 1:
                raise ValueError("Hinge direction comes from its axis, not rack_sign")
        declared = {case.id for case in self.structural_cases}
        used = {r.structural_case for r in self.requirements if r.structural_case is not None}
        if used - declared:
            raise ValueError(f"requirements refer to unknown structural cases: {sorted(used - declared)}")
        if declared - used:
            raise ValueError(f"structural cases without requirements: {sorted(declared - used)}")
        return self


class SubsystemNode(BaseModel):
    """A subsystem with its directory and its loaded children."""

    spec: Subsystem
    directory: Path
    children: list[SubsystemNode] = []

    def walk(self) -> list[SubsystemNode]:
        return [self, *(node for child in self.children for node in child.walk())]


class DesignTree(BaseModel):
    spec: Design
    root: Path
    subsystems: list[SubsystemNode]

    def walk(self) -> list[SubsystemNode]:
        return [node for top in self.subsystems for node in top.walk()]

    def by_id(self) -> dict[str, SubsystemNode]:
        return {node.spec.id: node for node in self.walk()}


class SchemaError(Exception):
    """A design file is missing, malformed, or inconsistent with its neighbours."""


def _read_yaml(path: Path) -> dict:
    if not path.is_file():
        raise SchemaError(f"{path}: file not found")
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as error:
        # A sentence with ": " in it is the usual cause, so say how to write one.
        raise SchemaError(f"{path}: not valid YAML ({error}). Put a value that contains ': ' in quotes.") from error
    if not isinstance(data, dict):
        raise SchemaError(f"{path}: expected a mapping at the top level")
    return data


def load_subsystem(directory: Path) -> SubsystemNode:
    path = directory / SUBSYSTEM_FILE
    try:
        spec = Subsystem.model_validate(_read_yaml(path))
    except ValueError as error:
        raise SchemaError(f"{path}: {error}") from error
    # The directory name is the ID, so moving a folder is the only way to rename one.
    if spec.id != directory.name:
        raise SchemaError(f"{path}: id '{spec.id}' must match its directory name '{directory.name}'")
    if spec.source and not (directory / spec.source).is_file():
        raise SchemaError(f"{path}: source '{spec.source}' not found")
    return SubsystemNode(
        spec=spec,
        directory=directory,
        children=_load_subsystems(directory, spec.children),
    )


def _load_subsystems(directory: Path, names: list[str]) -> list[SubsystemNode]:
    nodes = []
    errors = []
    for name in names:
        try:
            nodes.append(load_subsystem(directory / name))
        except SchemaError as error:
            errors.append(str(error))
    if errors:
        raise SchemaError("\n".join(errors))
    return nodes


def load_design(root: Path) -> DesignTree:
    root = root.resolve()
    path = root / DESIGN_FILE
    raw = {}
    try:
        raw = _read_yaml(path)
        return _validate_design(root, raw)
    except SchemaError as error:
        if not path.is_file():
            raise
        subsystems = raw.get("subsystems")
        diagnostics = _missing_manifests(root, subsystems, str(error))
        diagnostics.extend(_syntax_errors(root, subsystems))
        if not diagnostics:
            raise
        raise SchemaError("\n".join([str(error), *diagnostics])) from error


def _missing_manifests(root: Path, subsystems: object, primary: str) -> list[str]:
    """Only probe simple directory names, even when the design failed validation."""
    if not isinstance(subsystems, list):
        return []
    reported = set(primary.splitlines())
    missing = []
    for name in subsystems[:512]:
        if not isinstance(name, str) or not re.fullmatch(r"[a-z][a-z0-9_]*", name):
            continue
        folder = root / name
        path = folder / SUBSYSTEM_FILE
        try:
            if folder.resolve() != folder or path.is_symlink() or path.is_file():
                continue
        except (OSError, RuntimeError):
            continue
        if f"{path}: file not found" not in reported:
            missing.append(f"{name}/{SUBSYSTEM_FILE}: missing subsystem manifest")
    return sorted(set(missing))


def _syntax_errors(root: Path, subsystems: object) -> list[str]:
    """An invalid manifest cannot supply a trusted file list. Never import geometry here."""
    import os
    import warnings

    pending = [root]
    errors = []
    entries, files = 512, 32
    while pending:
        folder = pending.pop()
        try:
            with os.scandir(folder) as children:
                for child in children:
                    entries -= 1
                    if entries < 0 or not files:
                        return [*errors, "Python syntax scan stopped at its file limit."]
                    if child.name.startswith(".") or child.name in {"build", "__pycache__", "node_modules"}:
                        continue
                    path = Path(child.path)
                    if child.is_dir(follow_symlinks=False):
                        if path.resolve() != path:
                            continue
                        if folder == root:
                            if isinstance(subsystems, list):
                                if child.name not in subsystems:
                                    continue
                            elif not (path / SUBSYSTEM_FILE).is_file():
                                continue
                        pending.append(path)
                    elif path.suffix == ".py" and child.is_file(follow_symlinks=False):
                        files -= 1
                        label = path.relative_to(root).as_posix()
                        try:
                            with path.open("rb") as stream:
                                source = stream.read(256 * 1024 + 1)
                            if len(source) > 256 * 1024:
                                errors.append(f"{label}: syntax scan skipped above 256 KiB")
                                continue
                            with warnings.catch_warnings():
                                warnings.simplefilter("ignore", SyntaxWarning)
                                compile(source.decode("utf-8-sig"), label, "exec", dont_inherit=True)
                        except SyntaxError as exc:
                            errors.append(f"{label}:{exc.lineno}:{exc.offset}: {exc.msg[:240]}")
                        except (OSError, ValueError, RecursionError, OverflowError):
                            errors.append(f"{label}: could not check Python syntax")
        except (OSError, RuntimeError):
            continue
    return sorted(errors)


def _validate_design(root: Path, raw: dict) -> DesignTree:
    from pydantic import ValidationError

    path = root / DESIGN_FILE
    try:
        spec = Design.model_validate(raw)
    except ValidationError as error:
        messages = [f"{path}: {error}"]
        for issue in error.errors():
            loc = issue["loc"]
            if loc[-2:] == ("bore", "min_floor_mm") and issue.get("input") == 0:
                messages.append("bore_error_mm checks blind sockets. A through-hole has no floor and needs "
                                "a separate passage check. For a sliding gate use gate_error_mm3.")
            if (len(loc) == 3 and loc[0] == "requirements" and loc[2] in ("min", "max")
                    and isinstance(issue.get("input"), list)):
                metric = raw["requirements"][loc[1]].get("metric")
                if metric == "envelope_mm":
                    messages.append("Use one numeric bound per requirement with envelope_x_mm, envelope_y_mm "
                                    "and envelope_z_mm. For a closed size limit, budgets.envelope_mm accepts [x, y, z].")
                elif metric == "clear_space_mm":
                    messages.append("clear_space_mm is unsupported. For straight access use insertion_overlap_mm3 "
                                    "with max: 0 and insertion.size_mm: [x, y, z]. Specify receiver, center_mm, "
                                    "entry, side_clearance_mm and headroom_mm. For a hinged lid also set open_joint and open_deg.")
        raise SchemaError("\n".join(dict.fromkeys(messages))) from error
    except ValueError as error:
        raise SchemaError(f"{path}: {error}") from error

    tree = DesignTree(
        spec=spec,
        root=root,
        subsystems=_load_subsystems(root, spec.subsystems),
    )

    nodes = tree.walk()
    ids = [node.spec.id for node in nodes]
    duplicates = sorted({identifier for identifier in ids if ids.count(identifier) > 1})
    if duplicates:
        raise SchemaError(f"{path}: subsystem ids must be unique across the design, repeated: {duplicates}")
    if network := spec.shaft_network:
        if missing := set(network.pieces()) - set(ids):
            raise SchemaError(f"{path}: unknown shaft network pieces {sorted(missing)}")
    if isinstance(spec.gear_train, CompoundSpec) and spec.gear_train.branches:
        missing = {b.piece for b in spec.gear_train.branches} - set(ids)
        if missing:
            raise SchemaError(f"{path}: unknown branch rotor pieces {sorted(missing)}")
    tags = set()
    bore_tags = set()
    centers = set()
    for requirement in spec.requirements:
        if gate := requirement.gate:
            slide = next((c.slide for c in spec.connections if c.id == gate.joint), None)
            if slide is None or not all(slide.range_mm[0] <= p <= slide.range_mm[1] for p in (gate.closed_mm, gate.open_mm)):
                raise SchemaError(f"{path}: gate needs a slide and both positions inside its range")
        target = requirement.bore or requirement.slot
        if target is None:
            continue
        if target.piece not in ids:
            raise SchemaError(f"{path}: unknown opening piece '{target.piece}'")
        tag = (target.piece, target.tag)
        center = (target.piece, target.center_mm[:2])
        if tag in tags or center in centers:
            raise SchemaError(f"{path}: duplicate opening tag or center on {target.piece}")
        tags.add(tag)
        if requirement.bore:
            bore_tags.add(tag)
        centers.add(center)
    for requirement in spec.requirements:
        pitch = requirement.pitch
        if pitch:
            for a, b in pitch.pairs:
                if a == b or (pitch.piece, a) not in bore_tags or (pitch.piece, b) not in bore_tags:
                    raise SchemaError(f"{path}: pitch needs two distinct declared bore tags on {pitch.piece}")
    for case in spec.structural_cases:
        if case.piece not in ids:
            raise SchemaError(f"{path}: structural case '{case.id}' refers to unknown subsystem '{case.piece}'")

    known = {
        f"{node.spec.id}.{interface.id}" for node in nodes for interface in node.spec.interfaces
    }
    for connection in spec.connections:
        if connection.a:
            for end in connection.ends:
                if end not in known:
                    raise SchemaError(f"{path}: connection '{connection.id}' refers to unknown interface '{end}'")
        about = connection.hinge.about if connection.hinge else None
        for piece in (*connection.pieces, *([piece_of(about)] if about else [])):
            if piece not in ids:
                raise SchemaError(f"{path}: connection '{connection.id}' refers to unknown subsystem '{piece}'")
    by_id = tree.by_id()
    joints = {c.id: c.hinge or c.slide for c in spec.connections if c.hinge or c.slide}
    for program in ([spec.simulation_controller] if spec.simulation_controller else spec.simulation_controllers):
        box = by_id.get(program.box)
        axis = joints.get(program.joint)
        if not box or not box.spec.source or not axis or not axis.drive:
            raise SchemaError(f"{path}: simulation_controller needs a modeled box and a driven joint")
        if not axis.drive.part and not (axis.drive.name and axis.drive.gives and axis.drive.speed):
            raise SchemaError(f"{path}: simulation_controller needs a named drive with speed and effort ratings")
        lo, hi = axis.range_deg if isinstance(axis, Hinge) else axis.range_mm
        if lo >= hi or isinstance(axis, Hinge) and (lo <= -180 or hi >= 180):
            raise SchemaError(f"{path}: simulation_controller needs finite position stops within half a turn")
        for i, state in enumerate(program.states):
            at = f"{path}: simulation_controller for {program.joint}, states[{i}]"
            if state.when == "after_ticks":
                valid = state.sensor is None and state.value.is_integer() and 1 <= state.value <= 3600
            elif isinstance(state.sensor, ContactSensor):
                pair = {state.sensor.piece, state.sensor.other}
                if len(pair) != 2 or any(p not in by_id or not by_id[p].spec.source for p in pair):
                    raise SchemaError(f"{at} contact sensor needs two distinct modeled pieces")
                valid = True
            else:
                sensed = joints.get(state.sensor.joint) if state.sensor else axis
                if not sensed or (not sensed.drive and sensed.hold and sensed.hold.strip().lower() != "free"):
                    raise SchemaError(f"{at} sensor needs an unlocked hinge or slide")
                low, high = sensed.range_deg if isinstance(sensed, Hinge) else sensed.range_mm
                velocity = state.sensor and state.sensor.measurement == "velocity"
                if not velocity and isinstance(sensed, Hinge) and (low <= -180 or high >= 180):
                    raise SchemaError(f"{at} position sensor needs stops within half a turn")
                if isinstance(state.sensor, LimitSensor):
                    if state.sensor.margin >= high - low:
                        raise SchemaError(f"{at} limit margin must be less than the joint travel")
                    valid = True
                else:
                    valid = velocity or low <= state.value <= high
            if not valid or state.next >= len(program.states) or not lo <= state.target <= hi:
                raise SchemaError(f"{at} invalid target, sensor, transition or next state")
    for field, loads in (("simulation_forces", spec.simulation_forces), ("simulation_torques", spec.simulation_torques)):
        for i, load in enumerate(loads):
            target = by_id.get(load.piece)
            if target is None or not target.spec.source:
                raise SchemaError(f"{path}: {field}[{i}] needs a modeled piece, got '{load.piece}'")
    for connection in spec.connections:
        if connection.contact:
            payload = by_id[connection.moving]
            if payload.children or not payload.spec.source or any(
                other is not connection and connection.moving in other.pieces for other in spec.connections
            ):
                raise SchemaError(f"{path}: contact needs a single modeled payload with no other connections")
        joint, kind = (connection.hinge, "hinge") if connection.hinge else (connection.slide, "slide")
        drive = joint.drive if joint else None
        if drive is None or drive.part is None:
            continue
        node = by_id.get(drive.part)
        if node is None:
            raise SchemaError(f"{path}: connection '{connection.id}': its drive's part '{drive.part}' is not a piece of this design")
        bought = node.spec.bought
        if bought is None:
            raise SchemaError(
                f"{path}: connection '{connection.id}': '{drive.part}' is not a part from the library, so its "
                "numbers are not known. Add one with `tcad add` (see `tcad parts`), or write the drive's numbers"
            )
        numbers = {key: getattr(bought, key) for key in _DRIVE_KEYS[kind]}
        if numbers[_DRIVE_KEYS[kind][0]] is None:
            raise SchemaError(f"{path}: connection '{connection.id}': {bought.catalog} gives no {'torque' if kind == 'hinge' else 'force'}, so it cannot drive a {kind}")
        joint.drive = drive.model_copy(update={"name": drive.name or node.spec.name, **numbers})  # type: ignore[union-attr]
    if spec.physical_sources:
        from tcad.calibration_evidence import input_ledger

        input_ledger(tree)
    return tree
