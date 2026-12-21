"""Bind the declared train to actual CAD shafts before allowing analytical playback."""

import math
import json
from typing import TYPE_CHECKING

import yaml
from pydantic import TypeAdapter

from tcad.gear_specs import CompoundSpec, GearSpec, PairSpec, PlanetarySpec
from tcad.gears import SpurPair

if TYPE_CHECKING:
    from tcad.pipeline import Built, Report


def mechanism(spec: GearSpec):
    if isinstance(spec, PairSpec):
        return SpurPair(**spec.dimensions())
    from tcad.gear_trains import CompoundTrain, PlanetaryTrain
    return (CompoundTrain if isinstance(spec, CompoundSpec) else PlanetaryTrain)(**spec.dimensions())


def layout(spec: GearSpec):
    train = mechanism(spec)
    if not isinstance(train, SpurPair):
        return train.layout(spec.angle_deg)
    height = 1.5 + train.face_mm / 2
    ratio = -train.driver / train.driven
    return {
        "pinion": dict(center_mm=[-train.centers / 2, 0, height], speed_ratio=1,
                       teeth=train.driver, angle_deg=spec.angle_deg),
        "wheel": dict(center_mm=[train.centers / 2, 0, height], speed_ratio=ratio,
                      teeth=train.driven, angle_deg=180 - 180 / train.driven + spec.angle_deg * ratio),
    }


def free_play(spec: GearSpec) -> float:
    """Total output travel with the input held, in degrees."""
    gap = 2 * spec.backlash_mm / spec.module_mm
    if isinstance(spec, CompoundSpec):
        return math.degrees(gap * (1 + spec.pinion / spec.driven) / spec.output)
    if isinstance(spec, PlanetarySpec):
        return math.degrees(gap / (spec.sun + spec.planet))
    # The rolling carriage has two meshes in series with the same tangential play.
    meshes = 2 if spec.coupling and spec.coupling.fixed_rack else 1
    return math.degrees(meshes * gap / spec.driven)


def stages(spec: GearSpec):
    # Each stage is screened at full stall with no beneficial loss or planet load sharing.
    if isinstance(spec, PairSpec):
        return [("pinion", "wheel", 1.0)]
    if isinstance(spec, CompoundSpec):
        return [("driver", "driven", 1.0), ("pinion", "output", spec.driven / spec.driver)]
    return [mesh for i in range(1, spec.planets + 1) for mesh in (
        ("sun", f"planet_{i}", 1.0), (f"planet_{i}", "ring", spec.planet / spec.sun))]


def generate(args) -> dict:
    inputs = {key: value for key, value in vars(args).items() if key in (
        "kind", "driver", "driven", "pinion", "output", "planets", "module_mm", "face_mm",
        "bore_mm", "backlash_mm", "angle_deg") and value is not None}
    if args.kind == "planetary":
        inputs["sun"] = inputs.pop("driver")
        inputs["planet"] = inputs.pop("driven")
    if any(v is not None for v in (args.no_load_rpm, args.stall_n_mm, args.load_n_mm)):
        inputs["drive"] = dict(no_load_rpm=args.no_load_rpm, stall_n_mm=args.stall_n_mm,
                               load_n_mm=args.load_n_mm, efficiency=args.efficiency)
    if args.bending:
        inputs["bending"] = json.loads(args.bending.read_bytes())
        if "drive" not in inputs or not args.out:
            raise ValueError("Bending screening requires drive inputs and --out. Build the resulting design.")
    spec = TypeAdapter(GearSpec).validate_python(inputs)
    train = mechanism(spec)
    if set(spec.bending) - {f"{a}_{b}" for a, b, _ in stages(spec)}:
        raise ValueError("Unknown mesh in bending input")
    if isinstance(train, SpurPair):
        result = {"pair": train.model_dump(), **train.transmission(args.rpm, args.torque_n_mm, args.efficiency)}
    else:
        poses = layout(spec)
        speed = poses["output" if spec.kind == "compound" else "carrier"]["speed_ratio"]
        if not 0 < args.efficiency <= 1 or not args.torque_n_mm >= 0:
            raise ValueError("Provide efficiency in (0,1] and nonnegative torque")
        result = {"kind": spec.kind, "layout": poses, "ratio": 1 / abs(speed),
                  "output_rpm": args.rpm * speed, "efficiency": args.efficiency,
                  "output_torque_magnitude_n_mm": args.torque_n_mm * args.efficiency / abs(speed),
                  "output_free_play_deg": free_play(spec), "scope": "Steady forward power transfer only"}
    if spec.drive:
        result["drive"] = spec.drive.model_dump()
    result["meshes"] = [f"{a}_{b}" for a, b, _ in stages(spec)]
    json.dumps(result, allow_nan=False)
    if args.out:
        train.write_design(args.out, args.angle_deg)
        path = args.out / "design.yaml"
        data = yaml.safe_load(path.read_bytes())
        data["gear_train"] = spec.model_dump(exclude_none=True)
        path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf8")
    return result


def _check_shape(item: "Built", name: str, pose: dict, spec: GearSpec):
    part = item.placed()
    if part is None or item.hardware or len(part.solids()) != 1:
        raise ValueError(f"{name} needs a single gear solid without attached hardware")
    if not pose["teeth"]:
        return
    n = pose["teeth"]
    _tooth_phase(part, name, pose["center_mm"], n, spec.module_mm, spec.face_mm,
                 spec.backlash_mm, name == "ring", pose["angle_deg"])


def _tooth_phase(part, name, center, n, module, width, backlash, internal=False, phase=None):
    from build123d import GeomType

    radius = module * (n / 2 + (-1 if internal else 1))
    cx, cy, cz = center
    # A changed backlash value leaves the tip centres untouched but alters each tip arc.
    pitch_radius = module * n / 2
    pressure = math.radians(20)
    roll = math.acos(pitch_radius * math.cos(pressure) / radius)
    delta = math.tan(roll) - roll - (math.tan(pressure) - pressure)
    half_width = math.pi / (2 * n) - backlash / (4 * pitch_radius)
    arc_length = 2 * radius * (half_width + (delta if internal else -delta))
    angles = []
    for edge in part.edges():
        if edge.geom_type != GeomType.CIRCLE or abs(edge.radius - radius) > 1e-5:
            continue
        if math.dist(tuple(edge.arc_center), (cx, cy, cz + width / 2)) > 1e-4:
            continue
        if abs(edge.length - arc_length) > 1e-5:
            raise ValueError(f"{name} CAD tooth width differs from the declared backlash")
        x, y, _ = edge.position_at(0.5)
        angles.append(math.degrees(math.atan2(y - cy, x - cx)))
    pitch = 360 / n
    offsets = [(angle - (angles[0] if phase is None else phase)) / pitch for angle in angles]
    if (len(angles) != n or len({round(v) % n for v in offsets}) != n
            or any(abs(v - round(v)) > 1e-5 for v in offsets)
            or abs(part.bounding_box().size.Z - width) > 1e-4):
        raise ValueError(f"{name} CAD tooth count, tip circle, phase or placement differs from the train")
    return angles[0]


def _shaft_inertia(item, mass, center):
    from tcad.pipeline import _apply

    tensor = mass.get("inertia_g_mm2")
    if not tensor or not mass["mass_g"] or not mass["center_of_mass_mm"]:
        raise ValueError(f"Missing mass properties on {item.id}")
    com = _apply(item.world, mass["center_of_mass_mm"])
    # Local +Z is the shaft axis for every generated layout.
    axis = _apply(item.world, (0, 0, 1), direction=True)
    if abs(axis[2] - 1) > 1e-8 or math.dist(com[:2], center[:2]) > 1e-3:
        raise ValueError(f"{item.id} must be centered on its declared vertical shaft")
    inertia = tensor[2][2] * 1e-9  # g mm² to kg m²
    if not math.isfinite(inertia) or inertia <= 0:
        raise ValueError(f"Invalid axial inertia on {item.id}")
    return inertia


def _shafts(spec, poses, built, masses):
    if isinstance(spec, PairSpec):
        groups = [["pinion"], ["wheel"]]
    elif isinstance(spec, CompoundSpec):
        groups = [["driver"], ["driven", "pinion"], ["output"]]
    else:
        groups = [["sun"], ["ring"], *[[f"planet_{i}"] for i in range(1, spec.planets + 1)], ["carrier"]]
    orbit = 0.0
    shafts = []
    for group in groups:
        name = group[0]
        pose = poses[name]
        center = list(pose["center_mm"])
        inertia = 0.0
        for piece in group:
            _check_shape(built[piece], piece, poses[piece], spec)
            inertia += _shaft_inertia(built[piece], masses[piece], center)
        shaft = dict(id=name, pieces=group, center_mm=center, ratio=pose["speed_ratio"],
                     inertia_kg_m2=inertia)
        if name.startswith("planet_"):
            shaft["carrier_ratio"] = poses["carrier"]["speed_ratio"]
            distance = math.dist(center[:2], poses["carrier"]["center_mm"][:2])
            orbit += masses[name]["mass_g"] * distance ** 2 * 1e-9
        if name == "carrier":
            shaft["inertia_kg_m2"] += orbit
        shafts.append(shaft)
    return shafts


def _shared_drive(spec, shafts, built, masses, report, *, efficiencies=None, coupled=False):
    from tcad.pipeline import Check

    by_id = {shaft["id"]: shaft for shaft in shafts}
    branches = []
    reflected = 0.0
    jams = []
    for branch in spec.branches:
        shaft = by_id[branch.shaft]
        piece = branch.piece
        item = built.get(piece)
        if (not item or item.part is None or item.hardware or len(item.part.solids()) != 1
                or piece not in masses):
            raise ValueError(f"Branch rotor {piece} needs one solid without attached hardware")
        inertia = _shaft_inertia(item, masses[piece], shaft["center_mm"])
        branches.append({**branch.model_dump(mode="json", exclude_none=True), "inertia_kg_m2": inertia})
        if branch.engaged:
            # Both loads resist forward power, even on the counter-rotating shaft.
            transfer = efficiencies[branch.shaft] if efficiencies else 1
            reflected += abs(shaft["ratio"]) * branch.load_n_mm / transfer
            if branch.jammed:
                jams.append(piece)
    capacity = spec.drive.stall_n_mm * (1 if efficiencies else spec.drive.efficiency)
    detail = (f"Initially engaged rotors reflect {reflected:g} N mm to the input against {capacity:g} N mm "
              "available at stall after losses. Running requires positive torque margin.")
    if jams:
        blocked = "prevents steady transmission" if getattr(spec, "spans", None) else "blocks the train"
        detail += f" Engaged jam on {', '.join(jams)} {blocked}."
    # Match the viewer's breakaway guard. Cumulative speed and efficiency
    # products can each round once per link on a deep network.
    tolerance = 8 * math.ulp(1.0) * (len(shafts) if efficiencies else 1)
    starts = not jams and reflected < capacity * (1 - tolerance)
    status = "pass" if starts else "fail"
    if coupled:
        status = "fail" if jams else "not_checked"
        detail += " Joint gravity, friction and contact reactions remain unverified."
        if not spec.branches:
            detail = "Motor sizing requires all coupled joint loads, including gravity, friction and contact reactions."
    report.checks.append(Check("gear_drive", "gear_drive", "initial shared drive", status, detail))
    if any(branch.events for branch in spec.branches):
        report.checks.append(Check("gear_schedule", "gear_drive", "branch events", "not_checked",
                                   "The static check excludes scheduled clutch, jam and load changes."))
    if spec.branches:
        report.open.append("Branch clutches are ideal. Rotor mounting, clutch capacity and transient loads are unverified.")
    report.gears["branches"] = branches
    return branches


def _fixed_rack(spec, shafts, built, masses, report):
    from build123d import GeomType
    from tcad.pipeline import Check
    from tcad.rack import check_axles, check_flanks

    link = spec.coupling
    joint = next((j for j in report.joints if j["id"] == link.joint), None)
    if (not isinstance(spec, PairSpec) or not joint or joint["piece"] != "carriage"
            or math.dist(joint["axis"], [1, 0, 0]) > 1e-6 or link.rack_sign != -1
            or any("rack" in row["moves"] for row in report.joints)):
        raise ValueError("Fixed rack requires a stationary rack below a spur pair on a +X carriage")
    x, y, z = shafts[-1]["center_mm"]
    module = spec.module_mm
    pitch = math.pi * module
    radius = spec.driven * module / 2
    if not math.isclose(link.rack_radius_mm, radius) or "rack" not in built:
        raise ValueError("Fixed rack requires the driven pitch radius and a toothed rack")
    rack = built["rack"].placed()
    if rack is None or abs(rack.bounding_box().size.Z - spec.face_mm) > 1e-4:
        raise ValueError("Rack face width differs from the wheel")
    tip = pitch / 2 - spec.backlash_mm / 2 - 2 * module * math.tan(math.radians(20))
    centers = []
    for edge in rack.edges():
        if edge.geom_type != GeomType.LINE or abs(edge.length - tip) > 1e-5:
            continue
        cx, cy, cz = edge.position_at(0.5)
        if (abs(cy - (y - radius + module)) < 1e-5 and abs(cz - (z + spec.face_mm / 2)) < 1e-5
                and abs(edge.tangent_at(0.5).X) > 0.999999):
            centers.append(cx)
    centers.sort()
    low, high = joint["range"]
    phase = (270 - layout(spec)["wheel"]["angle_deg"]) * spec.driven / 360
    if (not centers or centers[0] > x + low - pitch or centers[-1] < x + high + pitch
            or any(abs(b - a - pitch) > 1e-5 for a, b in zip(centers, centers[1:]))
            or abs(math.remainder((centers[0] - x) / pitch + phase - 0.5, 1)) > 1e-5):
        raise ValueError(f"Wheel and rack cannot maintain tooth contact over {low:g} to {high:g} mm. "
                         f"Expected tooth tips at Y={y - radius + module:g} mm, top Z={z + spec.face_mm / 2:g} mm, "
                         f"pitch {pitch:.5g} mm. Check the rack displacement, phase and length.")
    if not any(c.id == "rack_support" and c.status == "pass" for c in report.checks):
        raise ValueError("Rack support is unverified. Seat the rack before coupling the drive.")
    if "carriage" not in joint["moves"] or built["carriage"].part is None:
        raise ValueError("Fixed rack needs one carriage carrying the two gear axles")
    spans = check_axles(spec, shafts, built, joint["moves"])
    report.checks.append(Check("gear_axles", "gear_geometry", "carriage axles", "pass",
                               f"Engagement in pinion bore {spans['pinion']:g} mm, wheel bore {spans['wheel']:g} mm."))
    witness = check_flanks(spec, built, shafts, joint["range"])
    report.gears["rack"] = {**witness, "axle_engagement_mm": spans}
    report.checks.append(Check("gear_contact:wheel_rack", "gear_contact", "wheel and rack", "pass",
                               f"Pinion to wheel and wheel to rack touch after {spec.backlash_mm / 2:g} mm play per side "
                               f"at {len({s['position_mm'] for s in witness['samples']})} sampled positions."))
    return sum(masses[s["id"]]["mass_g"] for s in shafts) / 1000


def _couple(spec, shafts, report, *, play_deg=None, name="Gear train", translating_mass=0):
    from tcad.pipeline import Check
    from tcad.transmission_specs import ScrewSpec

    link = spec.coupling
    drive = spec.drive
    output = shafts[-1]
    joint = next((j for j in report.joints if j["id"] == link.joint), None)
    if not joint or joint["motion"] != "pass" or joint["range"][0] >= joint["range"][1]:
        raise ValueError("Gear output requires a placed moving joint with a clear sampled sweep")
    gears = {piece for shaft in shafts for piece in shaft["pieces"]}
    for other in report.joints:
        if gears.intersection(other["moves"]) or (other is not joint and joint["piece"] in other["moves"]):
            raise ValueError("The gearbox and the output joint parent must be fixed to the base")
    if joint["drive"] or joint["hold"] or not drive or drive.load_n_mm:
        raise ValueError("The gear train must be the sole drive and the mechanism the sole load")
    axis = joint["axis"]
    if isinstance(spec, ScrewSpec):
        if joint["kind"] != "slide" or abs(abs(axis[2]) - 1) > 1e-6:
            raise ValueError("Lead screw travel must be parallel to the shaft")
        radius = scale = spec.lead_mm / math.tau
        travel = math.copysign(radius / 1000, axis[2]) * (-1 if spec.hand == "right" else 1)
        unit = "N"
    elif joint["kind"] == "hinge":
        if abs(abs(axis[2]) - 1) > 1e-6 or math.dist(joint["origin_mm"][:2], output["center_mm"][:2]) > 1e-4:
            raise ValueError("The hinge must be coaxial with the gear output shaft")
        travel = math.copysign(1.0, axis[2])
        radius = 1.0
        scale = 180 / math.pi
        unit = "N mm"
    else:
        if abs(axis[2]) > 1e-6 or not link.rack_radius_mm:
            raise ValueError("A rack must travel perpendicular to the output axis")
        radius = link.rack_radius_mm
        travel = link.rack_sign * radius / 1000
        scale = radius
        unit = "N"
    ratio = output["ratio"]
    effort = drive.stall_n_mm * drive.efficiency / abs(ratio) / radius
    speed = drive.no_load_rpm * math.pi / 30 * abs(ratio) * scale
    backlash = math.radians(free_play(spec) if play_deg is None else play_deg) * scale
    inertia = translating_mass + sum(s["inertia_kg_m2"] * (s["ratio"] / ratio / travel) ** 2 for s in shafts)
    if not all(math.isfinite(n) and n > 0 for n in (effort, speed, inertia)):
        raise ValueError("Invalid reflected gear ratings")
    joint.update(drive=name, gear_inertia=inertia, effort=effort, speed=speed,
                 backlash=backlash, gearbox_ratio=1 / abs(ratio))
    resistance = joint.get("friction", 0)
    starts = effort > resistance + (joint["needs"] or 0)
    kind = "gear_drive" if play_deg is None else "transmission"
    report.checks.append(Check("gear_drive", kind, joint["id"], "pass" if starts else "fail",
                               f"Stall effort {effort:g} {unit} against {resistance:g} {unit} of friction "
                               f"and {joint['needs'] or 0:g} {unit} of peak gravity load. "
                               "Running speed depends on the mechanism. Bearing and contact loads are excluded here."))
    report.open.append("The transmission uses an ideal output connection. Verify the mounting, travel and loaded operation.")
    coupling = {"joint": joint["id"], "travel_per_rad": travel}
    if translating_mass:
        coupling.update(fixed_rack=True, rack_verified=True, translating_mass_kg=translating_mass)
    return coupling


def evaluate(spec: GearSpec, built: dict[str, "Built"], masses: dict, report: "Report"):
    from tcad.gear_checks import check_bending, check_mesh
    from tcad.pipeline import Check

    try:
        if spec.coupling and spec.coupling.rack_radius_mm and not spec.coupling.fixed_rack:
            raise ValueError("The sliding rack has no verified tooth engagement. A smooth bar or an ideal radius "
                             "cannot transmit gear torque. Use a supported toothed fixed rack and moving carriage.")
        poses = layout(spec)
        if (report.joints and not spec.coupling) or any(name not in built or name not in masses for name in poses):
            raise ValueError("Gear playback requires the generated pieces and an explicit coupling for joints")
        shafts = _shafts(spec, poses, built, masses)
        known = {f"{a}_{b}" for a, b, _ in stages(spec)}
        if set(spec.bending) - known:
            raise ValueError("Bending data names an unknown mesh")
        report.gears = {"shafts": shafts, "backlash_deg": free_play(spec), "meshes": {}}
        report.open.append("Gear calculations screen ideal profiles and static loads. Loaded contact, supports, wear and life are unverified.")
        mesh_ok = True
        for a, b, scale in stages(spec):
            key = f"{a}_{b}"
            pair = SpurPair(driver=poses[a]["teeth"], driven=poses[b]["teeth"],
                            module_mm=spec.module_mm, face_mm=spec.face_mm,
                            bore_mm=spec.bore_mm, backlash_mm=spec.backlash_mm)
            distance = math.dist(poses[a]["center_mm"][:2], poses[b]["center_mm"][:2])
            mesh = check_mesh(pair, center_distance_mm=distance, internal=b == "ring")
            mesh_ok &= mesh["status"] == "pass"
            rating = spec.bending.get(key)
            bending = {"status": "not_checked", "detail": "Supply stall torque, Lewis factors, allowable stresses and their basis."}
            if rating and spec.drive:
                bending = check_bending(pair, torque_n_mm=spec.drive.stall_n_mm * scale,
                                        internal=b == "ring", **rating.model_dump(exclude={"basis"}))
                bending["basis"] = rating.basis
            report.gears["meshes"][key] = {"contact": mesh, "bending": bending}
            for kind, row in (("gear_contact", mesh), ("tooth_bending", bending)):
                evidence = row.get("evidence", {})
                detail = row["detail"]
                if "contact_ratio" in evidence:
                    detail += f". Contact ratio {evidence['contact_ratio']:.3f}."
                if "driver" in evidence and "driven" in evidence:
                    detail += (f". Driver stress {evidence['driver']['stress_mpa']:.3g} MPa, "
                               f"driven stress {evidence['driven']['stress_mpa']:.3g} MPa.")
                report.checks.append(Check(f"{kind}:{key}", kind, key, row["status"], detail))
        mass = _fixed_rack(spec, shafts, built, masses, report) if spec.coupling and spec.coupling.fixed_rack else 0
        drive = spec.drive
        if not drive or not mesh_ok:
            return None
        preview = dict(shafts=shafts, input_rpm=drive.no_load_rpm, torque_n_mm=drive.stall_n_mm,
                       load_n_mm=drive.load_n_mm, efficiency=drive.efficiency, backlash_deg=free_play(spec))
        if isinstance(spec, CompoundSpec) and spec.branches:
            preview.update(kind="shared", branches=_shared_drive(spec, shafts, built, masses, report))
        elif spec.coupling:
            preview["coupling"] = _couple(spec, shafts, report, translating_mass=mass)
            if mass:
                report.open.append("The rack follows an ideal rolling constraint. Verify guides, end clearance and tooth loading.")
            report.gears["coupling"] = preview["coupling"]
        else:
            capacity = drive.stall_n_mm * drive.efficiency / abs(shafts[-1]["ratio"])
            feasible = drive.load_n_mm < capacity
            report.checks.append(Check("gear_drive", "gear_drive", "output", "pass" if feasible else "fail",
                                   f"Output load {drive.load_n_mm:g} N mm against {capacity:g} N mm at stall. "
                                   "A running speed requires positive torque margin."))
        report.gears["drive"] = drive.model_dump()
        return preview
    except (ValueError, RuntimeError, ArithmeticError) as error:
        report.checks.append(Check("gear_geometry", "gear_geometry", "train", "fail", str(error)))
        return None
