"""A rooted tree of parallel shafts with rigid gears and ideal open belt/chain paths."""

import math
from typing import Annotated, Literal

from pydantic import Field, model_validator

from tcad.gear_specs import ActuatorThermal, GearDrive, Inputs, ShaftBranch, Teeth

Name = Annotated[str, Field(pattern=r"^[a-z][a-z0-9_]*$")]


class Shaft(Inputs):
    id: Name
    center_mm: list[float] = Field(min_length=3, max_length=3)
    pieces: list[Name] = Field(min_length=1)


class Edge(Inputs):
    source: Name
    target: Name
    driver: Name
    driven: Name


class Gear(Edge):
    kind: Literal["gear"]
    driver_teeth: Teeth
    driven_teeth: Teeth
    module_mm: float = Field(ge=0.5, le=5)


class Loop(Edge):
    path_piece: Name | None = None


class Chain(Loop):
    kind: Literal["chain"]
    driver_teeth: int = Field(ge=8, le=120)
    driven_teeth: int = Field(ge=8, le=120)
    pitch_mm: float = Field(ge=1, le=50)


class Belt(Loop):
    kind: Literal["belt"]
    driver_diameter_mm: float = Field(gt=0, le=2000)
    driven_diameter_mm: float = Field(gt=0, le=2000)


Link = Annotated[Gear | Chain | Belt, Field(discriminator="kind")]


class JointCoupling(Inputs):
    shaft: Name
    joint: Name
    travel_mm_per_rad: float | None = None

    @model_validator(mode="after")
    def _travel(self):
        if "travel_mm_per_rad" in self.model_fields_set and (
            self.travel_mm_per_rad is None or not 0.001 <= abs(self.travel_mm_per_rad) <= 1e5
        ):
            raise ValueError("Use a signed slide travel of 0.001 to 100000 mm per shaft radian")
        return self


class TravelControl(Inputs):
    """Endpoint and progress thresholds for one slide, sampled at 60 Hz."""

    joint: Name
    endpoint_tolerance_mm: float = Field(gt=0)
    min_progress_mm: float = Field(gt=0)
    window_ticks: int = Field(ge=1, le=3600)


class Linkage(Inputs):
    """A rigid planar rod joining two pins in their world-space rest pose."""

    crank: Name
    follower: Name
    rod: Name
    crank_pin_mm: list[float] = Field(min_length=3, max_length=3)
    follower_pin_mm: list[float] = Field(min_length=3, max_length=3)

    @model_validator(mode="after")
    def _pins(self):
        if abs(self.crank_pin_mm[2] - self.follower_pin_mm[2]) > 1e-6:
            raise ValueError("The two rod pins must lie in the same XY plane")
        if not 1e-6 < math.dist(self.crank_pin_mm[:2], self.follower_pin_mm[:2]) < math.inf:
            raise ValueError("Rod pins need distinct centers and finite separation")
        return self


def _ratio(edge: Link, distance: float) -> float:
    if not math.isfinite(distance):
        raise ValueError("Shaft spacing exceeds numeric range")
    if isinstance(edge, Gear):
        centers = (edge.driver_teeth + edge.driven_teeth) * edge.module_mm / 2
        if abs(distance - centers) > 1e-4:
            raise ValueError(f"{edge.driver} and {edge.driven} need a gear center distance of {centers:g} mm")
        return -edge.driver_teeth / edge.driven_teeth
    if isinstance(edge, Belt):
        minimum = (edge.driver_diameter_mm + edge.driven_diameter_mm) / 2
        ratio = edge.driver_diameter_mm / edge.driven_diameter_mm
    else:
        minimum = sum(edge.pitch_mm / (2 * math.sin(math.pi / n))
                      for n in (edge.driver_teeth, edge.driven_teeth))
        ratio = edge.driver_teeth / edge.driven_teeth
    if distance <= minimum:
        raise ValueError(f"{edge.driver} and {edge.driven} need separate pitch circles")
    return ratio


class NetworkMotor(Inputs):
    idle_current_a: float = Field(ge=0)
    stall_current_a: float = Field(gt=0)
    thermal: ActuatorThermal

    @model_validator(mode="after")
    def _current_range(self):
        if self.stall_current_a <= self.idle_current_a:
            raise ValueError("stall_current_a must exceed idle_current_a")
        t = self.thermal
        if not 0 < t.thermal_capacity_j_per_c * t.thermal_resistance_c_per_w < math.inf:
            raise ValueError("Motor thermal time constant exceeds numeric range")
        heat = self.stall_current_a * self.stall_current_a * t.winding_resistance_ohm
        if not heat > 0 or not math.isfinite(t.ambient_c + heat * t.thermal_resistance_c_per_w):
            raise ValueError("Motor stall heating exceeds numeric range")
        return self


class ShaftFatigue(Inputs):
    reference_amplitude_mpa: float = Field(gt=0)
    reference_cycles: float = Field(ge=1)
    exponent: float = Field(ge=1)


class CircularShaft(Inputs):
    """Uniform solid or hollow shaft with optional viscous damping and fatigue."""

    length_mm: float = Field(gt=0)
    outer_diameter_mm: float = Field(gt=0)
    inner_diameter_mm: float = Field(ge=0)
    shear_modulus_mpa: float = Field(gt=0)
    failure_shear_mpa: float = Field(gt=0)
    shear_viscosity_mpa_s: float | None = Field(default=None, ge=0, exclude_if=lambda v: v is None)
    fatigue: ShaftFatigue | None = Field(default=None, exclude_if=lambda v: v is None)

    def torsion(self) -> dict[str, float]:
        outer, inner = self.outer_diameter_mm, self.inner_diameter_mm
        if outer - inner <= 1e-9 * outer:
            raise ValueError("Shaft needs a resolvable wall and inner diameter below outer diameter")
        # Factoring the annular polar moment avoids subtracting nearly equal
        # fourth powers. MPa is N/mm², so both results use N mm.
        polar = math.pi / 32 * (outer - inner) * (outer + inner) * (outer * outer + inner * inner)
        stiffness = self.shear_modulus_mpa * polar / self.length_mm
        torque = self.failure_shear_mpa * polar * 2 / outer
        if not all(0 < x < math.inf for x in (polar, stiffness / 1000, torque / 1000)):
            raise ValueError("Shaft stiffness or torque exceeds numeric range")
        twist = torque / stiffness
        if not all(0 < x < math.inf for x in (twist, torque / 2000 * twist)):
            raise ValueError("Shaft energy exceeds numeric range")
        values = dict(stiffness_n_mm_per_rad=stiffness, failure_torque_n_mm=torque, failure_twist_rad=twist)
        if self.shear_viscosity_mpa_s is not None:
            damping = self.shear_viscosity_mpa_s * polar / self.length_mm
            if self.shear_viscosity_mpa_s and not 0 < damping / 1000 < math.inf:
                raise ValueError("Shaft damping exceeds numeric range")
            values["damping_n_mm_s_per_rad"] = damping
        return values

    @model_validator(mode="after")
    def _validate_torsion(self):
        for field in ("shear_viscosity_mpa_s", "fatigue"):
            if field in self.model_fields_set and getattr(self, field) is None:
                raise ValueError(f"Supply a non-null {field} or omit it")
        if fatigue := self.fatigue:
            if fatigue.reference_amplitude_mpa >= self.failure_shear_mpa:
                raise ValueError("Fatigue reference amplitude must be below failure_shear_mpa")
            try:
                peak_damage = (self.failure_shear_mpa / fatigue.reference_amplitude_mpa) ** fatigue.exponent
            except OverflowError:
                peak_damage = math.inf
            if not math.isfinite(peak_damage):
                raise ValueError("Fatigue curve exceeds numeric range at the declared shear limit")
        self.torsion()
        return self


class InputShaft(CircularShaft):
    """Spring between an additional motor rotor and the CAD input."""

    motor_inertia_kg_m2: float = Field(gt=0)

    def torsion(self) -> dict[str, float]:
        values = super().torsion()
        if not 0 < values["stiffness_n_mm_per_rad"] / 1000 / self.motor_inertia_kg_m2 < math.inf:
            raise ValueError("Input shaft natural frequency exceeds numeric range")
        return values


class Span(CircularShaft):
    """Spring between a driven wheel and the remaining pieces on its shaft."""

    shaft: Name
    hub_inertia_kg_m2: float = Field(gt=0)


class ShaftNetwork(Inputs):
    input: Name
    drive: GearDrive
    motor: NetworkMotor | None = None
    input_shaft: InputShaft | None = None
    spans: list[Span] = Field(default_factory=list, min_length=1, max_length=63, exclude_if=lambda v: not v)
    shafts: list[Shaft] = Field(min_length=2, max_length=64)
    edges: list[Link] = Field(min_length=1, max_length=63)
    branches: list[ShaftBranch] = Field(default_factory=list, max_length=64)
    couplings: list[JointCoupling] = Field(default_factory=list, max_length=64)
    linkages: list[Linkage] = Field(default_factory=list, max_length=64)
    travel_control: TravelControl | None = Field(default=None, exclude_if=lambda v: v is None)

    def pieces(self):
        paths = [e.path_piece for e in self.edges if isinstance(e, Loop) and e.path_piece]
        return ([p for s in self.shafts for p in s.pieces] + [b.piece for b in self.branches] + paths
                + [link.rod for link in self.linkages])

    def paths(self):
        shafts = {s.id: s for s in self.shafts}
        if len(shafts) != len(self.shafts) or self.input not in shafts:
            raise ValueError("Use unique shaft IDs and an existing input shaft")
        targets = {e.target for e in self.edges}
        if len(targets) != len(self.edges) or targets != set(shafts) - {self.input}:
            raise ValueError("Every non-input shaft needs exactly one incoming edge")
        children = {name: [] for name in shafts}
        for edge in self.edges:
            if (edge.source not in shafts or edge.driver not in shafts[edge.source].pieces
                    or edge.driven not in shafts[edge.target].pieces):
                raise ValueError("The driver and driven pieces must belong to the corresponding shafts")
            children[edge.source].append(edge)
        ratios = {self.input: 1.0}
        efficiencies = {self.input: 1.0}
        queue = [self.input]
        for source in queue:
            for e in sorted(children[source], key=lambda e: e.target):
                distance = math.dist(shafts[source].center_mm[:2], shafts[e.target].center_mm[:2])
                ratio = ratios[source] * _ratio(e, distance)
                transfer = efficiencies[source] * self.drive.efficiency
                if (not transfer or not ratio * ratio or not math.isfinite(ratio * ratio / transfer)
                        or not math.isfinite(self.drive.no_load_rpm * ratio)):
                    raise ValueError(f"Path to {e.target} exceeds numeric range")
                ratios[e.target] = ratio
                efficiencies[e.target] = transfer
                queue.append(e.target)
        if len(queue) != len(shafts):
            raise ValueError("Disconnected shafts or cycles cannot share the input")
        return ratios, efficiencies

    @model_validator(mode="after")
    def _tree(self):
        if self.input_shaft:
            rotor = self.input_shaft.motor_inertia_kg_m2
            speed = self.drive.no_load_rpm * math.pi / 30
            if not (0 < self.drive.stall_n_mm / 1000 / rotor < math.inf
                    and 0 < rotor * speed * speed < math.inf):
                raise ValueError("Input shaft rotor dynamics exceed numeric range")
        if self.drive.load_n_mm:
            raise ValueError("Set load_n_mm to zero on the drive and supply loads on branches or joints")
        if not self.branches and not self.couplings:
            raise ValueError("A shaft network needs at least one branch or coupled joint")
        if self.couplings and any(b.events for b in self.branches):
            raise ValueError("Coupled mechanisms require constant rotor loads and clutch states")
        pieces = self.pieces()
        if len(pieces) != len(set(pieces)):
            raise ValueError("Each piece must belong to exactly one shaft, clutch, loop or connecting rod")
        ratios, efficiencies = self.paths()
        if self.spans:
            if self.couplings or self.linkages:
                raise ValueError("Flexible spans require a standalone shaft network")
            incoming = {e.target: e.driven for e in self.edges}
            targets = {s.shaft for s in self.spans}
            if len(targets) != len(self.spans) or targets - incoming.keys():
                raise ValueError("Each span requires a distinct non-input shaft")
            if any(e.source in targets and e.driver == incoming[e.source] for e in self.edges):
                raise ValueError("A span's incoming wheel cannot also drive an outgoing edge")
        if (len({c.joint for c in self.couplings}) != len(self.couplings)
                or any(c.shaft not in ratios for c in self.couplings)):
            raise ValueError("Each coupling requires a distinct joint and an existing shaft")
        if "travel_control" in self.model_fields_set:
            if self.travel_control is None or not any(
                c.joint == self.travel_control.joint and c.travel_mm_per_rad is not None for c in self.couplings
            ):
                raise ValueError("travel_control requires a directly coupled slide joint")
        direct = {c.joint for c in self.couplings}
        followers = {link.follower for link in self.linkages}
        if (len(followers) != len(self.linkages) or direct & followers
                or any(link.crank not in direct for link in self.linkages)):
            raise ValueError("Each rod needs a shaft-driven crank and a unique undriven follower")
        ports = {b.shaft for b in self.branches}
        if len(ports) != len(self.branches) or ports - set(ratios):
            raise ValueError("Each branch must use a different existing shaft")
        peak = 0.0
        for branch in self.branches:
            ratio = abs(ratios[branch.shaft])
            transfer = efficiencies[branch.shaft]
            loads = [branch.load_n_mm, *(e.load_n_mm for e in branch.events if e.load_n_mm is not None)]
            peak += max(loads) * ratio / transfer
            if not math.isfinite(peak) or any(x and not x * ratio / 1000 for x in loads):
                raise ValueError("Reflected branch demand exceeds numeric range")
        return self

    def check_connections(self, connections, mounted):
        joints = {c.id: c for c in connections if c.hinge or c.slide}
        if not self.couplings:
            if joints or any(c.contact for c in connections):
                raise ValueError("Standalone shaft networks do not support joints or loose contacts")
            return
        if not mounted or not mounted.strip():
            raise ValueError("A coupled shaft network requires a mounted base")
        if set(joints) != {link.joint for link in self.couplings} | {link.follower for link in self.linkages}:
            raise ValueError("Couple every moving joint to one network shaft or connecting rod")
        if self.linkages:
            rods = {link.rod for link in self.linkages}
            if any(c.contact or rods.intersection(c.pieces) for c in connections):
                raise ValueError("Linkages require separate rod solids without other connections or loose payloads")
            for link in self.linkages:
                crank = joints[link.crank].hinge
                if not crank or crank.range_deg[1] - crank.range_deg[0] < 360:
                    raise ValueError(f"{link.crank} must be a full-turn crank hinge")
        transmission = set(self.pieces())
        if any(c.contact and transmission.intersection(c.pieces) for c in connections):
            raise ValueError("Loose payloads can neither be nor rest directly on shaft, rotor or path pieces")
        for c in joints.values():
            part = c.hinge or c.slide
            if (part.drive or part.load or part.working or (part.hold and part.hold.strip().lower() != "free")
                    or (c.hinge and (c.hinge.backlash_deg or c.hinge.bearing)) or (c.slide and c.slide.backlash_mm)):
                raise ValueError(f"{c.id} needs a free joint without another drive, bearing, backlash or point load")
        for link in self.couplings:
            if (joints[link.joint].slide is not None) != (link.travel_mm_per_rad is not None):
                raise ValueError("Only slide couplings require travel_mm_per_rad")
        if control := self.travel_control:
            low, high = joints[control.joint].slide.range_mm
            stroke = high - low
            if not math.isfinite(stroke) or control.endpoint_tolerance_mm >= stroke / 2:
                raise ValueError("endpoint_tolerance_mm must be below half the finite slide stroke")
            if control.min_progress_mm >= stroke - 2 * control.endpoint_tolerance_mm:
                raise ValueError("min_progress_mm must be below the travel between endpoint tolerances")


def _loop_radius(part, name, xy, edge, driving):
    from build123d import GeomType

    circles = [e for e in part.edges() if e.geom_type == GeomType.CIRCLE
               and math.dist(tuple(e.arc_center)[:2], xy) < 1e-4]
    if isinstance(edge, Belt):
        pitch = (edge.driver_diameter_mm if driving else edge.driven_diameter_mm) / 2
        # A smooth pulley can run at the pitch radius. A flanged pulley uses
        # the midpoint of its groove root and outer flange, as in loop_cad.
        rings = [e for e in circles if abs(e.length - math.tau * e.radius) < 1e-5]
        rim = max((e.radius for e in rings), default=0)
        planes = sorted(e.arc_center.Z for e in rings if abs(e.radius - rim) < 1e-5)
        if len(planes) == 4:
            roots = [e.radius for e in rings if e.radius < rim - 1e-5
                     and min(abs(e.arc_center.Z - z) for z in planes[1:3]) < 1e-5]
            if len(roots) != 2 or abs(roots[0] - roots[1]) > 1e-5:
                raise ValueError(f"{name} needs a single centered pulley groove")
            expected = (rim + roots[0]) / 2
        elif len(planes) == 2:
            expected = rim
        else:
            raise ValueError(f"{name} needs a cylindrical or flanged pulley")
        if abs(expected - pitch) > 1e-5:
            raise ValueError(f"{name} CAD pulley does not match the declared pitch diameter")
        return rim
    n = edge.driver_teeth if driving else edge.driven_teeth
    pitch = edge.pitch_mm / (2 * math.sin(math.pi / n))
    tip = pitch + 0.20 * edge.pitch_mm
    z = part.bounding_box().max.Z
    tips = [e for e in circles if abs(e.radius - tip) < 1e-5 and abs(e.arc_center.Z - z) < 1e-4]
    if (len(tips) != n or not any(abs(e.radius - (pitch - 0.30 * edge.pitch_mm)) < 1e-5 for e in circles)):
        raise ValueError(f"{name} CAD sprocket tooth count or pitch differs from the network")
    return tip


def _check_edge(edge, axes, parts):
    from tcad.gear_system import _tooth_phase

    a, b = axes[edge.source], axes[edge.target]
    driver, driven = parts[edge.driver], parts[edge.driven]
    box, other = driver.bounding_box(), driven.bounding_box()
    z = box.center().Z
    if abs(z - other.center().Z) > 1e-4:
        raise ValueError(f"{edge.driver} and {edge.driven} need aligned wheel planes")
    if isinstance(edge, Gear):
        p = _tooth_phase(driver, edge.driver, (*a, z), edge.driver_teeth, edge.module_mm, box.size.Z, 0)
        q = _tooth_phase(driven, edge.driven, (*b, z), edge.driven_teeth, edge.module_mm, other.size.Z, 0)
        # At the pitch point, the two tooth phases sum to half a pitch modulo one pitch.
        line = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        phase = ((p - line) * edge.driver_teeth + (q - line - 180) * edge.driven_teeth) / 360
        if abs(math.remainder(phase - 0.5, 1)) > 1e-5:
            raise ValueError(f"{edge.driver} and {edge.driven} tooth phases do not mesh")
    else:
        r = _loop_radius(driver, edge.driver, a, edge, True)
        R = _loop_radius(driven, edge.driven, b, edge, False)
        if math.dist(a, b) <= r + R:
            raise ValueError(f"{edge.driver} and {edge.driven} outer circles overlap")


def _check_cycle(link, crank, follower):
    """Prove reach and travel on the assembled branch for an entire crank turn."""
    o = crank["origin_mm"][:2]
    a, b = link.crank_pin_mm[:2], link.follower_pin_mm[:2]
    r, length = math.dist(o, a), math.dist(a, b)
    if not 1e-6 < r < math.inf:
        raise ValueError(f"{link.crank} needs a nonzero finite throw")
    x, y, z = follower["axis"]
    low, high = follower["range"]
    if follower["kind"] == "slide":
        if abs(z) > 1e-6 or not math.hypot(x, y):
            raise ValueError(f"{link.follower} must slide in the crank plane")
        x, y = x / math.hypot(x, y), y / math.hypot(x, y)
        dx, dy = b[0] - o[0], b[1] - o[1]
        offset = abs(dx * y - dy * x)
        if length - r - offset <= 1e-6:
            raise ValueError(f"{link.rod} cannot reach every crank angle without a singularity")
        # At the stroke extrema the crank and rod are collinear. Project
        # both dead centers onto the guide, preserving the assembly side.
        rest = dx * x + dy * y
        side = math.copysign(1, (b[0] - a[0]) * x + (b[1] - a[1]) * y)
        limits = [side * math.sqrt((t - offset) * (t + offset)) - rest for t in (length - r, length + r)]
    else:
        if math.hypot(x, y) > 1e-6 or abs(abs(z) - 1) > 1e-6:
            raise ValueError(f"{link.follower} must turn about a vertical axis")
        pivot = follower["origin_mm"][:2]
        d, arm = math.dist(o, pivot), math.dist(b, pivot)
        # The pivot-to-crank-pin distance visits [|d-r|, d+r]. The two
        # follower circles must have two distinct intersections throughout.
        if abs(d - r) - abs(length - arm) <= 1e-6 or length + arm - (d + r) <= 1e-6:
            raise ValueError(f"{link.rod} cannot reach every crank angle without a singularity")
        if high - low >= 360:
            return
        if d < r:
            raise ValueError(f"{link.follower} must allow full turns")
        ux, uy = o[0] - pivot[0], o[1] - pivot[1]
        vx, vy = b[0] - pivot[0], b[1] - pivot[1]
        rest = math.atan2(ux * vy - uy * vx, ux * vx + uy * vy)
        limits = []
        for t in (length - r, length + r):
            cosine = (d * d + arm * arm - t * t) / (2 * d * arm)
            angle = math.copysign(math.acos(max(-1, min(1, cosine))), rest)
            limits.append(math.degrees(angle - rest) * z)
    if not all(low - 1e-6 <= v <= high + 1e-6 for v in limits):
        raise ValueError(f"{link.follower} needs travel from {min(limits):g} to {max(limits):g} for a full cycle")


def _check_rod(link, joints, built):
    from tcad.transmission import _solid

    crank, follower = joints[link.crank], joints[link.follower]
    _check_cycle(link, crank, follower)
    rod = _solid(built, link.rod).bounding_box()
    for pin, end in ((link.crank_pin_mm, crank), (link.follower_pin_mm, follower)):
        if not all(lo - 1e-4 <= value <= hi + 1e-4 for value, lo, hi in zip(pin, rod.min, rod.max)):
            raise ValueError(f"{link.rod} does not span the declared pin centers")
        if not any(all(lo - 1e-4 <= value <= hi + 1e-4 for value, lo, hi in zip(pin[:2], box.min, box.max))
                   for box in (built[p].placed().bounding_box() for p in end["moves"])):
            raise ValueError(f"{link.rod} pin lies outside the moving pieces of {end['id']}")


def _bindings(spec, report, axes, ratios, masses, built):
    joints = {j["id"]: j for j in report.joints}
    if set(joints) != {link.joint for link in spec.couplings} | {link.follower for link in spec.linkages}:
        raise ValueError("Every coupled joint needs a placed moving solid")
    blocked = next((c for c in report.checks if c.kind in ("interference", "connection", "rebuild")
                    and c.status == "fail"), None)
    if blocked:
        raise ValueError(f"Resolve the initial assembly before coupled playback: {blocked.detail}")
    loose = {piece for piece, mass in masses.items() if mass.get("contact")}
    assigned = set(spec.pieces())
    moving = set()
    bindings = []
    for joint in joints.values():
        carried = set(joint["moves"]) - loose
        if joint["piece"] not in carried or carried.intersection(assigned | moving):
            raise ValueError(f"{joint['id']} must move an independent group, separate from the shaft network")
        moving.update(carried)
    for link in spec.couplings:
        joint = joints[link.joint]
        if joint["kind"] == "hinge":
            axis = joint["axis"]
            if (math.hypot(*axis[:2]) > 1e-6 or abs(abs(axis[2]) - 1) > 1e-6
                    or math.dist(joint["origin_mm"][:2], axes[link.shaft]) > 1e-4):
                raise ValueError(f"{link.joint} must be coaxial with shaft {link.shaft}")
            travel = math.copysign(1.0, axis[2])
        else:
            travel = link.travel_mm_per_rad / 1000
        scale = ratios[link.shaft] * travel
        if not 0 < scale ** 2 < math.inf or not math.isfinite(scale * spec.drive.no_load_rpm):
            raise ValueError(f"{link.joint} exceeds the numeric range for coupled playback")
        bindings.append(dict(shaft=link.shaft, joint=link.joint, travel_per_rad=travel))
    for piece in moving | loose | {link.rod for link in spec.linkages}:
        mass = masses.get(piece, {})
        if (not mass.get("mass_g") or mass["mass_g"] <= 0 or not mass.get("center_of_mass_mm")
                or not mass.get("inertia_g_mm2") or mass["inertia_g_mm2"][2][2] <= 0):
            raise ValueError(f"Coupled playback requires CAD mass and inertia for {piece}")
    for link in spec.linkages:
        _check_rod(link, joints, built)
    # Placement includes resting contacts. Playback gives them their own bodies.
    for joint in report.joints:
        joint["moves"] = [piece for piece in joint["moves"] if piece not in loose]
    return bindings


def _spans_resolved(network: ShaftNetwork, gears) -> bool:
    """Match playback's fastest unloaded mode with all detachable rotors off."""
    parents = {e.target: e.source for e in network.edges}
    spans = {s["shaft"]: s for s in gears["spans"]}
    root = network.input
    groups = {root: root}
    bare = {root: 0.0}
    incident = {root: 0.0}
    damping = {root: 0.0}
    motor = root
    if network.input_shaft:
        motor = None  # Separate rotor upstream of the CAD input.
        bare[motor] = network.input_shaft.motor_inertia_kg_m2
        incident[motor] = incident[root] = gears["input_shaft"]["stiffness_n_mm_per_rad"] / 1000
        damping[motor] = damping[root] = gears["input_shaft"].get("damping_n_mm_s_per_rad", 0) / 1000
    # Exported shafts are in parent-first order. A driven wheel stays in
    # the parent group even if the span immediately after it fractures.
    for shaft in gears["shafts"]:
        name = shaft["id"]
        parent = groups[parents[name]] if name != root else root
        ratio = shaft["ratio"]
        inertia = shaft["inertia_kg_m2"]
        if span := spans.get(name):
            driven = span["driven_inertia_kg_m2"]
            if ((len(shaft["pieces"]) == 1) != (driven == inertia) or not driven * ratio * ratio
                    or not span["hub_inertia_kg_m2"] * ratio * ratio):
                return False
            bare[parent] += driven * ratio * ratio
            bare[name] = (inertia - driven + span["hub_inertia_kg_m2"]) * ratio * ratio
            groups[name] = name
            incident[name] = span["stiffness_n_mm_per_rad"] / 1000 * ratio * ratio
            if not 0 < incident[name] < math.inf:
                return False
            incident[parent] += incident[name]
            coefficient = span.get("damping_n_mm_s_per_rad", 0) / 1000
            damping[name] = coefficient * ratio * ratio
            if coefficient and not 0 < damping[name] < math.inf:
                return False
            damping[parent] += damping[name]
        else:
            groups[name] = parent
            bare[parent] += inertia * ratio ** 2

    _, efficiencies = network.paths()
    gain = min(efficiencies.values())
    free = network.drive.no_load_rpm * (math.pi / 30)
    stall = network.drive.stall_n_mm / 1000
    if not bare[motor] * gain or not all(0 < j * free * free < math.inf for j in bare.values()):
        return False
    response = stall / free / (bare[motor] * gain)
    frequency = math.sqrt(2 * max(incident[g] / j for g, j in bare.items()))
    decay = max(damping[g] / j for g, j in bare.items())
    return max(response, 20 * frequency / gain, 20 * decay / gain / gain) <= 245760


def bind_input_shaft(network: ShaftNetwork, preview, report):
    """Keep independent CAD results even if the dynamics cannot be resolved."""
    from tcad.pipeline import Check

    shaft = network.input_shaft
    if shaft:
        torsion = shaft.torsion()
        report.gears["input_shaft"] = {**shaft.model_dump(), **torsion}
    if network.spans and not _spans_resolved(network, report.gears):
        report.checks.append(Check("shaft_spans", "gear_drive", "shaft spans", "fail",
                                   "Cannot resolve shaft network dynamics within 245760 playback substeps per second."))
        return {"kind": preview["kind"], "invalid": True}
    if shaft is None:
        return preview
    # Bare reflected inertia gives the highest torsional frequency when
    # detachable loads leave the network. Match the playback substep bound.
    gears = sum(s["inertia_kg_m2"] * s["ratio"] ** 2 for s in preview["shafts"])
    rotor = shaft.motor_inertia_kg_m2
    stiffness = torsion["stiffness_n_mm_per_rad"] / 1000
    damping = torsion.get("damping_n_mm_s_per_rad", 0) / 1000
    speed = preview["input_rpm"] * (math.pi / 30)
    inverse_inertia = 1 / rotor + 1 / gears if 0 < gears < math.inf else math.inf
    frequency = math.sqrt(stiffness * inverse_inertia)
    response = preview["torque_n_mm"] / 1000 / (speed * rotor)
    if not (0 < 20 * frequency <= 245760 and 0 < response <= 245760
            and 10 * damping * inverse_inertia <= 245760):
        report.checks.append(Check("input_shaft", "gear_drive", "input shaft", "fail",
                                   "Cannot resolve input shaft dynamics within 245760 playback substeps per second."))
        return {"kind": preview["kind"], "invalid": True}
    preview["input_shaft"] = shaft.model_dump()
    # With flexible spans the input can turn before all branches move,
    # but still has to transmit the full demand in steady operation.
    if not network.couplings and not any(b.events for b in network.branches):
        ratios, efficiencies = network.paths()
        demand = sum(abs(ratios[b.shaft]) * b.load_n_mm / efficiencies[b.shaft]
                     for b in network.branches if b.engaged)
        if demand >= torsion["failure_torque_n_mm"]:
            mode = "Steady transmission" if network.spans else "Breakaway"
            report.checks.append(Check("input_shaft", "gear_drive", "input shaft", "fail",
                                       f"{mode} requires {demand:g} N mm or more through the input shaft. "
                                       f"Its declared shear limit is {torsion['failure_torque_n_mm']:g} N mm."))
            return preview
    report.checks.append(Check("input_shaft", "gear_drive", "input shaft", "not_checked",
                               f"Declared shaft reaches its shear limit at {torsion['failure_torque_n_mm']:g} N mm. "
                               "CAD dimensions, material properties and strength under load remain unverified."))
    return preview


def evaluate(spec: ShaftNetwork, built, masses, report):
    from tcad.gear_system import _shaft_inertia, _shared_drive
    from tcad.pipeline import Check
    from tcad.transmission import _solid

    try:
        ratios, efficiencies = spec.paths()
        by_id = {s.id: s for s in spec.shafts}
        axes = {s.id: s.center_mm[:2] for s in spec.shafts}
        shafts = []
        parts = {}
        inertias = {}
        for name, ratio in ratios.items():
            shaft = by_id[name]
            inertia = 0.0
            for piece in shaft.pieces:
                parts[piece] = _solid(built, piece)
                inertias[piece] = _shaft_inertia(built[piece], masses.get(piece, {}), shaft.center_mm)
                inertia += inertias[piece]
            shafts.append({**shaft.model_dump(), "inertia_kg_m2": inertia, "ratio": ratio})
        for edge in spec.edges:
            if isinstance(edge, Loop) and edge.path_piece:
                _solid(built, edge.path_piece)
            _check_edge(edge, axes, parts)
        edges = [e.model_dump(exclude_none=True) for e in spec.edges]
        drive = spec.drive
        report.gears = dict(shafts=shafts, edges=edges, drive=drive.model_dump())
        couplings = _bindings(spec, report, axes, ratios, masses, built) if spec.couplings else []
        if couplings:
            report.gears["couplings"] = couplings
        branches = _shared_drive(spec, shafts, built, masses, report, efficiencies=efficiencies,
                                 coupled=bool(couplings))
        inertia = 0.0
        for entity in [*shafts, *branches]:
            name = entity.get("shaft", entity.get("id"))
            reflected = entity["inertia_kg_m2"] * ratios[name] ** 2
            if not reflected:
                raise ValueError(f"Reflected inertia on {name} underflowed")
            inertia += reflected / efficiencies[name]
        free = drive.no_load_rpm * math.pi / 30
        stall = drive.stall_n_mm / 1000
        if not stall or not free or not 0 < inertia * free ** 2 < math.inf or not 0 < inertia * free / stall < math.inf:
            raise ValueError("Shaft network dynamics exceed numeric range")
        report.checks.append(Check("gear_geometry", "gear_geometry", "shaft network", "pass",
                                   "Checked shaft axes, wheel planes, pitch geometry and CAD mass properties."))
        links = "Ideal rigid links downstream of the input." if spec.input_shaft else "Ideal rigid links only."
        if spec.spans:
            links = "Only declared shaft sections can twist. Wheel and loop drives remain ideal."
        report.checks.append(Check("network_load", "gear_drive", "loaded network", "not_checked",
                                   f"{links} Verify shaft connections, loaded mesh, loop paths, slip, strength and retention."))
        preview = dict(kind="network", shafts=shafts, edges=edges, branches=branches, input_rpm=drive.no_load_rpm,
                       torque_n_mm=drive.stall_n_mm, efficiency=drive.efficiency, load_n_mm=0, backlash_deg=0)
        if spec.spans:
            driven = {e.target: inertias[e.driven] for e in spec.edges}
            preview["spans"] = []
            report.gears["spans"] = []
            for span in spec.spans:
                data = {**span.model_dump(), "driven_inertia_kg_m2": driven[span.shaft]}
                torsion = span.torsion()
                preview["spans"].append(data)
                report.gears["spans"].append({**data, **torsion})
                report.checks.append(Check(f"shaft_span:{span.shaft}", "gear_drive", span.shaft, "not_checked",
                                           f"Declared span reaches its shear limit at {torsion['failure_torque_n_mm']:g} N mm. "
                                           "CAD dimensions, material properties and strength under load remain unverified."))
        if spec.motor:
            report.gears["motor"] = preview["motor"] = spec.motor.model_dump()
        if couplings:
            preview.update(kind="mechanism_network", couplings=couplings)
        if control := spec.travel_control:
            report.gears["travel_control"] = preview["travel_control"] = control.model_dump()
            report.checks.append(Check("travel_control", "gear_drive", control.joint, "not_checked",
                                       "Playback models slide feedback. Verify endpoint sensing and stall response under load."))
        if spec.linkages:
            preview["linkages"] = report.gears["linkages"] = [link.model_dump() for link in spec.linkages]
            report.checks.append(Check("linkage_reach", "gear_geometry", "planar rods", "pass",
                                       "Declared pin centers admit full crank cycles within the follower limits."))
            report.checks.append(Check("linkage_fit", "gear_drive", "planar rods", "not_checked",
                                       "Verify pin engagement, bore clearance, retention and loads in motion."))
        return preview
    except (ValueError, RuntimeError, ArithmeticError) as error:
        report.checks.append(Check("gear_geometry", "gear_geometry", "shaft network", "fail", str(error)))
        return None
