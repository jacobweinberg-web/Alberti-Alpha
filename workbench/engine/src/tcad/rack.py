"""Geometric prerequisites for the fixed rack's ideal rolling constraint."""

import math

from build123d import Axis, Cylinder, GeomType, Pos, Rot


def check_support(tree, built, report, meshes):
    """Release an isolated, unconnected rack instead of welding it to the mounted base."""
    from tcad.pipeline import Check, _shared_patch

    if "rack" not in built or built["rack"].part is None:
        return
    rack = built["rack"].placed()
    plate = built["plate"].placed() if "plate" in built else None
    bottom = rack.faces().filter_by(Axis.Z).sort_by(Axis.Z)[:1]
    if plate is not None and _shared_patch(bottom, plate.faces().filter_by(Axis.Z), (0, 0, 1)):
        report.checks.append(Check("rack_support", "support", "rack", "pass",
                                   "Rack bears on the plate under gravity. Lateral fastening is assumed."))
        return
    # A constraint or a side contact may support the part. Do not detach it
    # merely because this particular plate is missing.
    connected = any("rack" in c.pieces for c in tree.spec.connections)
    others = [item.world * item.assembled() for k, item in built.items() if k != "rack" and item.part is not None]
    gap = min((rack.distance_to(other) for other in others), default=0)
    if not connected and gap > 1e-6:
        mesh = next(m for m in meshes if m.name == "rack")
        mesh.extras["contact"] = True
        # Minimum Euclidean clearance bounds the unobstructed first drop
        # with the rest of the assembly at its built pose.
        seconds = math.sqrt(2 * gap / 9810)
        detail = (f"Rack is unsupported. Under gravity it can fall at least {gap:.4g} mm along -Z "
                  f"in {seconds * 1000:.4g} ms with the assembly held still. "
                  "Released in simulation. Seat the rack on the plate and secure it before driving.")
        report.checks.append(Check("rack_support", "support", "rack", "fail", detail))
        report.open.append(detail)
    else:
        report.checks.append(Check("rack_support", "support", "rack", "not_checked",
                                   "No confirmed rack seat on the plate. Verify support before driving."))


def check_axles(spec, shafts, built, moves):
    """Only the carriage axles may enter the cylindrical sweep of the gears."""
    from build123d import Compound

    if not moves or any(k not in built or built[k].part is None for k in moves):
        raise ValueError("Missing carriage geometry")
    carriage = Compound([built[k].world * built[k].assembled() for k in moves])
    spans = {}
    for shaft in shafts:
        name = shaft["id"]
        x, y, z = shaft["center_mm"]
        r = spec.bore_mm / 2
        low, high = z - spec.face_mm / 2, z + spec.face_mm / 2
        reach = 0
        for face in carriage.faces().filter_by(GeomType.CYLINDER):
            rims = [e for e in face.edges().filter_by(GeomType.CIRCLE) if e.is_closed]
            if len(rims) != 2 or rims[0].radius > r:
                continue
            a, b = (e.arc_center for e in rims)
            if any(math.hypot(p.X - x, p.Y - y) > 1e-5 for p in (a, b)):
                continue
            if face.normal_at().dot(face.center() - a) <= 0:
                continue
            start, end = sorted((a.Z, b.Z))
            reach = max(reach, min(high, end) - max(low, start))
        minimum = spec.coupling.min_axle_engagement_mm
        if reach <= 1e-5 or (minimum and reach + 1e-5 < minimum):
            required = f"Required depth {minimum:g} mm. " if minimum else ""
            raise ValueError(f"Carriage axle enters the {name} bore by only {reach:g} mm at ({x:g}, {y:g}) mm. "
                             f"{required}Check bolt length, seating depth and alignment before driving.")
        teeth = spec.driver if name == "pinion" else spec.driven
        blank = Cylinder(spec.module_mm * (teeth / 2 + 1), spec.face_mm) - Cylinder(r, spec.face_mm + 2)
        hit = carriage & (Pos(x, y, z) * blank)
        if hit is not None and hit.volume > 1e-6:
            raise ValueError(f"Carriage intrudes into the rotating envelope of {name}")
        spans[name] = reach
    return spans


def check_flanks(spec, built, shafts, travel):
    """Compare the actual solids at both loaded backlash limits of the preview."""
    (x1, y1, _), (x2, y2, _) = (shaft["center_mm"] for shaft in shafts)
    pinion, wheel, rack = (built[key].placed() for key in ("pinion", "wheel", "rack"))
    r1, r2 = (n * spec.module_mm / 2 for n in (spec.driver, spec.driven))
    play = spec.backlash_mm / 2
    low, high = travel
    samples = []

    def mesh(a, b, pair, position, offset):
        common = a & b
        if common is not None and (not math.isfinite(common.volume) or common.volume > 1e-6):
            raise ValueError(f"{pair} bind at {position:g} mm travel. Check tooth phase and clearance.")
        if offset == 0 and play:
            return None
        gap = a.distance_to(b)
        if not math.isfinite(gap) or gap > 1e-5:
            raise ValueError(f"{pair} lose contact at {position:g} mm travel, {offset:g} mm flank offset. "
                             f"{gap:.5g} mm gap after backlash. Check tooth depth and shaft spacing.")
        return gap

    for distance in sorted({low, high, 0.0, (low + high) / 2}):
        for offset in sorted({-play, 0.0, play}):
            # One tangential half-gap per mesh, as in coupledMotions.
            driver = Pos(x1 + distance, y1, 0) * Rot(0, 0, math.degrees((distance + 2 * offset) / r1))
            output = Pos(x2 + distance, y2, 0) * Rot(0, 0, -math.degrees((distance + offset) / r2))
            moved_pinion = driver * Pos(-x1, -y1, 0) * pinion
            moved_wheel = output * Pos(-x2, -y2, 0) * wheel
            rack_gap = mesh(moved_wheel, rack, "Wheel and rack", distance, offset)
            gear_gap = mesh(moved_pinion, moved_wheel, "Pinion and wheel", distance, offset)
            if rack_gap is not None:
                samples.append(dict(position_mm=distance, offset_mm=offset, wheel_rack_gap_mm=rack_gap,
                                    pinion_wheel_gap_mm=gear_gap))
    return dict(samples=samples, play_each_side_mm=play, physically_validated=False)
