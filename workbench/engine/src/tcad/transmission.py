"""Open belt and chain drives, plus a rotating screw with a guided nut."""

import json
import math
from pathlib import Path

from pydantic import TypeAdapter

from tcad.transmission_specs import BeltSpec, ChainSpec, ScrewSpec, TransmissionSpec


def calculate(spec: TransmissionSpec) -> dict:
    drive = spec.drive
    if isinstance(spec, ScrewSpec):
        # A right-hand screw turning about +Z advances a restrained nut toward -Z.
        radius = spec.lead_mm / math.tau
        return dict(kind=spec.kind, ratio=1.0, travel_per_rad=(-1 if spec.hand == "right" else 1) * radius / 1000,
                    no_load_mm_s=drive.no_load_rpm * spec.lead_mm / 60,
                    stall_thrust_n=drive.stall_n_mm * drive.efficiency / radius,
                    backlash_deg=math.degrees(spec.backlash_mm / radius))

    r, R = spec.radii_mm
    alpha = math.asin(abs(R - r) / spec.center_mm)
    wrap = math.pi - 2 * alpha
    data = dict(kind=spec.kind, radii_mm=[r, R], small_wrap_deg=math.degrees(wrap))
    if isinstance(spec, BeltSpec):
        ratio = r / R
        advance = r
        data["belt_length_mm"] = 2 * spec.center_mm * math.cos(alpha) + math.pi * (r + R) + 2 * abs(R - r) * alpha
        if spec.pretension_n and spec.friction_coefficient:
            # Capstan limit with equal initial span tensions, ignoring centrifugal effects.
            data["traction_limit_n"] = 2 * spec.pretension_n * math.tanh(spec.friction_coefficient * wrap / 2)
        if spec.pretension_n:
            data["tight_side_at_stall_n"] = spec.pretension_n + drive.stall_n_mm / (2 * r)
    else:
        ratio = spec.driver_teeth / spec.driven_teeth
        advance = spec.driver_teeth * spec.pitch_mm / math.tau
        # Solve the conventional approximate chain length equation for centre distance.
        k = spec.links - (spec.driver_teeth + spec.driven_teeth) / 2
        delta = (spec.driver_teeth - spec.driven_teeth) / math.tau
        data.update(ideal_pitches=spec.pitch_count, recommended_links=spec.links,
                    chain_length_mm=spec.links * spec.pitch_mm,
                    suggested_center_mm=spec.pitch_mm * (k + math.sqrt(k * k - 8 * delta * delta)) / 4)
    stall = drive.stall_n_mm * drive.efficiency / ratio
    data.update(ratio=ratio, advance_mm_per_rad=advance, no_load_rpm=drive.no_load_rpm * ratio,
                stall_torque_n_mm=stall, stall_pull_n=drive.stall_n_mm / advance,
                backlash_deg=math.degrees(spec.backlash_mm * ratio / advance))
    if not spec.coupling:
        data["ideal_loaded_rpm"] = data["no_load_rpm"] * max(0, 1 - drive.load_n_mm / stall)
    return data


def generate(path: Path, out: Path | None):
    spec = TypeAdapter(TransmissionSpec).validate_json(path.read_bytes())
    data = calculate(spec)
    json.dumps(data, allow_nan=False)
    if out:
        if isinstance(spec, ScrewSpec):
            from tcad.screw_cad import write_design
        else:
            if spec.coupling:
                raise ValueError("Generate the layout first, then add the hinge and coupling in design.yaml")
            from tcad.loop_cad import write_design
        write_design(spec, out)
    return data


def _solid(built, name):
    item = built.get(name)
    part = item.placed() if item else None
    if part is None or len(part.solids()) != 1 or item.hardware:
        raise ValueError(f"Expected one placed {name} solid without attached hardware")
    return part


def _shaft(built, masses, name, center, ratio, height):
    from tcad.pipeline import _apply

    part = _solid(built, name)
    frame = built[name].world
    mass = masses.get(name, {})
    tensor = mass.get("inertia_g_mm2")
    com = mass.get("center_of_mass_mm")
    if not tensor or not com or tensor[2][2] <= 0:
        raise ValueError(f"Missing shaft inertia for {name}")
    if (math.dist(_apply(frame, (0, 0, 1), direction=True), (0, 0, 1)) > 1e-6
            or math.dist(_apply(frame, com), center) > 0.01
            or abs(part.bounding_box().size.Z - height) > 0.001):
        raise ValueError(f"{name} shaft must match its declared center, axis and height")
    return dict(id=name, pieces=[name], center_mm=center, ratio=ratio, inertia_kg_m2=tensor[2][2] * 1e-9)


def _loop_shafts(spec, data, built, masses):
    from build123d import GeomType
    from tcad.loop_cad import shaft_radii

    loop = _solid(built, spec.kind)
    z = 2 + spec.face_mm / 2
    shafts = []
    for i, name in enumerate(("driver", "driven")):
        x = (i - 0.5) * spec.center_mm
        shafts.append(_shaft(built, masses, name, [x, 0, z], data["ratio"] if i else 1, spec.face_mm))
        root, tip = shaft_radii(spec, i)
        circles = [e for e in built[name].placed().edges() if e.geom_type == GeomType.CIRCLE
                   and math.dist(tuple(e.arc_center)[:2], (x, 0)) < 1e-4]
        if not all(any(abs(e.radius - r) < 1e-5 for e in circles) for r in (root, tip, spec.bore_mm / 2)):
            raise ValueError(f"{name} pitch geometry or bore differs from CAD")
        if isinstance(spec, ChainSpec):
            teeth = spec.driven_teeth if i else spec.driver_teeth
            if sum(abs(e.radius - tip) < 1e-5 for e in circles) != 2 * teeth:
                raise ValueError(f"{name} sprocket tooth count differs from CAD")
        half = spec.thickness_mm / 2 if isinstance(spec, BeltSpec) else spec.pitch_mm * 0.30
        low = z - spec.face_mm * 0.37 if isinstance(spec, BeltSpec) else z + spec.face_mm / 2
        if not any(e.geom_type == GeomType.CIRCLE and abs(e.radius - spec.radii_mm[i] - half) < 1e-5
                   and math.dist(tuple(e.arc_center), (x, 0, low)) < 1e-4 for e in loop.edges()):
            raise ValueError(f"The loop does not follow the declared {name} pitch path")
    return shafts


def _screw_shafts(spec, built, masses, report):
    from build123d import GeomType
    from tcad.screw_cad import validate_thread

    joint = next((j for j in report.joints if j["id"] == spec.coupling.joint), None)
    if not joint or joint["piece"] != "nut" or joint["needs"] is None:
        raise ValueError("A lead screw needs a guided nut with known mass")
    screw = _solid(built, "screw")
    validate_thread(screw, spec)
    nut = _solid(built, "nut")
    if not any(e.geom_type == GeomType.CIRCLE and math.hypot(e.arc_center.X, e.arc_center.Y) < 1e-4
               and e.radius > spec.diameter_mm / 2 for e in nut.edges()):
        raise ValueError("The nut needs a coaxial clearance bore")
    low, high = sorted(v * joint["axis"][2] for v in joint["range"])
    box = nut.bounding_box()
    if (abs(high - low - spec.travel_mm) > 1e-5 or box.min.Z + low < 2 - 1e-4
            or box.max.Z + high > 2 + spec.length_mm + 1e-4):
        raise ValueError("Nut stroke differs from the design or runs off the screw")
    return [_shaft(built, masses, "screw", [0, 0, 2 + spec.length_mm / 2], 1, spec.length_mm)]


def evaluate(spec, built, masses, report):
    from tcad.gear_system import _couple
    from tcad.pipeline import Check

    def check(key, ok, detail):
        status = "not_checked" if ok is None else "pass" if ok else "fail"
        report.checks.append(Check(f"transmission:{key}", "transmission", key, status, detail))

    try:
        data = calculate(spec)
        json.dumps(data, allow_nan=False)
        drive = spec.drive
        screw = isinstance(spec, ScrewSpec)
        if report.joints and not spec.coupling:
            raise ValueError("Choose an output coupling before adding joints")
        shafts = _screw_shafts(spec, built, masses, report) if screw else _loop_shafts(spec, data, built, masses)
        preview = dict(kind=spec.kind, shafts=shafts, input_rpm=drive.no_load_rpm, torque_n_mm=drive.stall_n_mm,
                       efficiency=drive.efficiency, load_n_mm=drive.load_n_mm, backlash_deg=data["backlash_deg"])
        report.transmission = {**data, "shafts": shafts, "drive": drive.model_dump()}
        if screw:
            thrust = data["stall_thrust_n"]
            check("screw_travel", True, f"{spec.lead_mm:g} mm/rev, {data['no_load_mm_s']:g} mm/s unloaded.")
            limit = spec.allowable_thrust_n
            check("thrust", None if limit is None else thrust <= limit,
                  f"Forward stall thrust {thrust:.4g} N. " + ("Supply allowable thrust." if limit is None else f"Limit {limit:g} N."))
            report.open.append("The nut is guided by an ideal constraint. Lowering assumes motor braking. Thread fit, buckling, bearings and backdriving are unverified.")
        else:
            preview.update(radii_mm=data["radii_mm"], face_mm=spec.face_mm, advance_mm_per_rad=data["advance_mm_per_rad"])
            pull = data["stall_pull_n"]
            limit = spec.allowable_tension_n
            if isinstance(spec, BeltSpec):
                check("belt_path", True, f"Pitch length {data['belt_length_mm']:.3f} mm. Small pulley wrap {data['small_wrap_deg']:.2f} degrees.")
                capacity = data.get("traction_limit_n")
                check("traction", None if capacity is None else pull <= capacity,
                      f"Stall pull {pull:.4g} N. " + ("Supply pretension and friction." if capacity is None else f"Grip limit {capacity:.4g} N."))
                tight = data.get("tight_side_at_stall_n")
                check("belt_tension", None if limit is None or tight is None else tight <= limit,
                      "Supply pretension and allowable tension." if limit is None or tight is None else f"Tight span {tight:.4g} N at stall against {limit:g} N allowable.")
                report.open.append("No slip is assumed during playback. Verify belt stretch, tracking and traction under load.")
            else:
                preview.update(links=spec.links, pitch_mm=spec.pitch_mm)
                check("chain_length", None, f"About {data['ideal_pitches']:.4f} pitches. Try {spec.links} links at {data['suggested_center_mm']:.4f} mm centers. Check take-up.")
                check("chain_pull", False if limit is not None and pull > limit else None,
                      f"Mean stall pull {pull:.4g} N. " + (f"Allowable {limit:g} N. " if limit else "") + "Peak tension and pre-load are unknown.")
                report.open.append("The chain path represents mean motion. Verify link fit, tension, tooth engagement and chordal speed variation.")
            if not spec.coupling:
                check("output_torque", drive.load_n_mm < data["stall_torque_n_mm"],
                      f"Load {drive.load_n_mm:g} N mm against {data['stall_torque_n_mm']:.4g} N mm at stall.")
        if spec.coupling:
            preview["coupling"] = _couple(spec, shafts, report, play_deg=data["backlash_deg"],
                                          name=spec.kind.replace("_", " ").title())
            report.transmission["coupling"] = preview["coupling"]
        return preview
    except (ValueError, ArithmeticError) as error:
        check("layout", False, str(error))
        return None
