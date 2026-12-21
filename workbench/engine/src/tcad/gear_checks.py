"""Independent ideal-profile screens for the 20° unshifted spur layouts in tcad.gears."""

import math
import sys

import numpy as np

from tcad.gears import SpurPair


_ANGLE = math.radians(20)
_INV = math.tan(_ANGLE) - _ANGLE
_MESH_LIMITS = [
    "Ideal 20 degree involutes, parallel axes, full face overlap and equal teeth. One pitch repeats.",
    "Contact ratio assumes backlash has been taken up. Signed clearances combine radial tip gaps and base-circle flank margins.",
    "Profile probes are discrete, not minimum 3D distances or CAD clearance certification.",
    "No manufacturing errors, elastic deflection, bearing motion, assembly path or loaded motion validation.",
]
_BENDING_LIMITS = [
    "Static Lewis estimate for one tooth carrying the full pitch force over the stated face width.",
    "Form factors and bending allowables must apply to the actual material, root profile and service conditions.",
    "No fatigue life, dynamic amplification, rim flexibility, load distribution, wear or contact stress check.",
]


def _result(status, detail, evidence, limits):
    return dict(status=status, detail=detail, evidence=evidence, limitations=list(limits))


def _validate(pair, internal):
    if not isinstance(pair, SpurPair) or type(internal) is not bool:
        raise ValueError("Supply a SpurPair and a boolean internal flag")
    if internal and pair.driven <= pair.driver:
        raise ValueError("The driven internal ring must have more teeth than the external driver")


def _number(name, value):
    if type(value) not in (int, float) or not abs(value) <= sys.float_info.max:
        raise ValueError(f"{name} must be a finite number")


def _sweep(pair, distance, internal, error, samples):
    """Probe both driver flanks and tips against the analytic mating tooth at each pose.

    The residual is a signed flank angle resolved onto the base circle, not a 3D distance.
    A ring is centered to the left of the driver, an external wheel to its right.
    """
    m = pair.module_mm
    radius = m * pair.driver / 2
    base = radius * math.cos(_ANGLE)
    root = radius - 1.25 * m
    tip = radius + m
    radii = np.linspace(root, tip, 33)
    roll = np.sqrt(np.maximum(0, (radii / base)**2 - 1))
    half = math.pi / (2 * pair.driver) - pair.backlash_mm / (4 * radius)
    width = half + _INV - (roll - np.arctan(roll))
    outline = np.concatenate((radii * np.exp(1j * width), radii * np.exp(-1j * width),
                              tip * np.exp(1j * np.linspace(-width[-1], width[-1], 17))))
    angles = np.arange(pair.driver) * (math.tau / pair.driver)
    points = (np.exp(1j * angles[:, None]) * outline).ravel()
    sign = -1 if internal else 1
    other = m * pair.driven / 2
    rb = other * math.cos(_ANGLE)
    tip2 = other + sign * m
    half2 = math.pi / (2 * pair.driven) - pair.backlash_mm / (4 * other)
    pitch = math.tau / pair.driven
    # At zero input a driver tooth faces the center of a space on the mating gear.
    phase = (0 if internal else math.pi) - pitch / 2 + error
    worst = math.inf
    worst_angle = None
    for index in range(samples):
        theta = math.tau * index / (samples * pair.driver)
        relative = points * complex(math.cos(theta), math.sin(theta)) - sign * distance
        radius2 = np.abs(relative)
        inside = sign * (radius2 - tip2) <= 0
        if not inside.any():
            continue
        roll = np.sqrt(np.maximum(0, (radius2[inside] / rb)**2 - 1))
        boundary = half2 + sign * (_INV - (roll - np.arctan(roll)))
        rotation = phase - sign * theta * pair.driver / pair.driven
        angle = (np.angle(relative[inside]) - rotation + pitch / 2) % pitch - pitch / 2
        residual = float(np.min(np.abs(angle) - boundary)) * rb
        if residual < worst:
            worst = residual
            worst_angle = math.degrees(theta)
    return (worst if worst_angle is not None else None), worst_angle


def check_mesh(pair: SpurPair, *, center_distance_mm: float, internal: bool = False,
               phase_error_deg: float = 0, samples: int = 48) -> dict:
    """Check an ideal mesh. Phase error is measured on the driven shaft from mid-backlash."""
    _validate(pair, internal)
    _number("center_distance_mm", center_distance_mm)
    _number("phase_error_deg", phase_error_deg)
    if center_distance_mm <= 0 or type(samples) is not int or not 12 <= samples <= 720:
        raise ValueError("Use positive shaft spacing and 12 to 720 angular samples per pitch")
    m = pair.module_mm
    sign = -1 if internal else 1
    r1, r2 = m * pair.driver / 2, m * pair.driven / 2
    b1, b2 = r1 * math.cos(_ANGLE), r2 * math.cos(_ANGLE)
    nominal = r2 + sign * r1
    span = b2 + sign * b1
    tip1, tip2 = r1 + m, r2 + sign * m
    tip_gap = 0.25 * m + sign * (center_distance_mm - nominal)
    pitch = math.pi * m * math.cos(_ANGLE)
    evidence = dict(internal=internal, center_distance_mm=center_distance_mm, nominal_center_distance_mm=nominal,
                    phase_error_deg=phase_error_deg, samples=0, base_pitch_mm=pitch, contact_ratio=None,
                    min_tip_clearance_mm=tip_gap, min_signed_clearance_mm=None)

    def result(status, detail):
        return _result(status, detail, evidence, _MESH_LIMITS)

    if tip_gap <= 0:
        evidence["min_signed_clearance_mm"] = tip_gap
        return result("fail", "No positive radial clearance between a tooth tip and the opposite root circle")
    if center_distance_mm < span:
        return result("fail", "No common line of action at this center distance")
    if tip_gap >= 2.25 * m:
        evidence["contact_ratio"] = 0.0
        return result("fail", "The tip circles have no working overlap")
    if internal and tip2 <= b2:
        return result("fail", "Ring tip reaches the base circle, outside the supported involute")

    # SDP/SI Elements of Metric Gear Technology §3: contact ratio is path length / base pitch.
    # Roll distance is measured along the common tangent from each base circle.
    # Between the tangency points the rolls sum for an external mesh and differ for a ring.
    working = math.acos(span / center_distance_mm)
    length = center_distance_mm * math.sin(working)
    roll1 = math.sqrt(tip1**2 - b1**2)
    roll2 = math.sqrt(tip2**2 - b2**2)
    start = sign * (length - roll2)
    end = roll1
    root1 = math.sqrt(max(0, (r1 - 1.25 * m)**2 - b1**2))
    root2 = math.sqrt(max(0, (r2 - sign * 1.25 * m)**2 - b2**2))
    available = max(0.0, min(end, sign * (length - root2)) - max(start, root1))
    ratio = available / pitch
    error = math.radians(math.remainder(phase_error_deg, 360 / pair.driven))
    normal_gap = pair.backlash_mm * math.cos(_ANGLE) / 2 + sign * span * (math.tan(working) - working - _INV)
    margin = normal_gap - b2 * abs(error)
    residual, worst_angle = _sweep(pair, center_distance_mm, internal, error, samples)
    # Both take-up directions move each sampled point toward its nearest flank by at most
    # half the normal backlash. Check that whole interval, not only the unloaded center pose.
    centered = residual if error == 0 else _sweep(pair, center_distance_mm, internal, 0, samples)[0]
    take_up = centered - normal_gap if centered is not None and normal_gap >= 0 else None
    clearance = min(tip_gap, margin, residual if residual is not None else math.inf)
    # Only absorb floating-point roundoff in a nominal zero-clearance mesh.
    eps = 128 * math.ulp(max(r1, r2, center_distance_mm))
    evidence.update(samples=samples, working_pressure_angle_deg=math.degrees(working),
                    path_of_contact_mm=available, contact_ratio=ratio,
                    driver_roll_margin_mm=start - root1, driven_roll_margin_mm=sign * (length - root2) - end,
                    normal_backlash_mm=2 * normal_gap, phase_margin_mm=margin,
                    sampled_take_up_margin_mm=take_up,
                    sampled_flank_margin_mm=residual, worst_sample_input_deg=worst_angle,
                    min_signed_clearance_mm=0.0 if abs(clearance) <= eps else clearance)
    if start < root1 - eps or sign * (length - root2) < end - eps:
        return result("fail", "Tooth contact extends past the usable involute into the root")
    if ratio < 1:
        return result("fail", "Contact ratio below one leaves a gap in power transfer")
    if clearance < -eps:
        return result("fail", "Insufficient flank clearance for the specified spacing and phase")
    if take_up is not None and take_up < -eps:
        return result("fail", "Interference before the flanks take up the full running backlash")
    if residual is None:
        return result("not_checked", "No profile samples reached the mating gear")
    # KHK Technical Data §4.2: the standard 20° trochoid exclusion only covers differences above nine.
    if internal and pair.driven - pair.driver <= 9:
        return result("not_checked", "Small tooth-count difference needs a dedicated trochoid interference check")
    return result("pass", "Continuous ideal involute contact after take-up, no interference found in the sampled pitch")


def check_bending(pair: SpurPair, *, torque_n_mm: float | None = None, driver_form_factor: float | None = None,
                  driven_form_factor: float | None = None, driver_allowable_mpa: float | None = None,
                  driven_allowable_mpa: float | None = None, safety_factor: float | None = None,
                  internal: bool = False) -> dict:
    """Lewis bending using module-based Y, not circular-pitch y. All ratings are supplied by the caller."""
    _validate(pair, internal)
    inputs = dict(torque_n_mm=torque_n_mm, safety_factor=safety_factor, driver_form_factor=driver_form_factor,
                  driven_form_factor=driven_form_factor, driver_allowable_mpa=driver_allowable_mpa,
                  driven_allowable_mpa=driven_allowable_mpa)
    missing = []
    for name, value in inputs.items():
        if value is None:
            missing.append(name)
            continue
        _number(name, value)
        if value < 0 or (value == 0 and name != "torque_n_mm") or (name == "safety_factor" and value < 1):
            raise ValueError(f"Invalid {name}: use positive ratings, safety factor at least one and torque magnitude")
    evidence = dict(internal=internal, **inputs)
    if not torque_n_mm:
        reason = "Missing " + ", ".join(missing) if missing else "No applied torque to screen"
        return _result("not_checked", reason, evidence, _BENDING_LIMITS)
    force = torque_n_mm / (pair.module_mm * pair.driver / 2)
    if not math.isfinite(force) or force <= 0:
        raise ValueError("Pitch force exceeds numeric range")
    evidence["pitch_force_n"] = force
    failed = []
    for side, factor, allowable in (("driver", driver_form_factor, driver_allowable_mpa),
                                    ("driven", driven_form_factor, driven_allowable_mpa)):
        if factor is None or allowable is None:
            continue
        stress = force / pair.face_mm / pair.module_mm / factor
        if not math.isfinite(stress) or stress <= 0:
            raise ValueError("Bending stress exceeds numeric range")
        margin = allowable / stress
        if not math.isfinite(margin) or margin <= 0:
            raise ValueError("Bending safety factor exceeds numeric range")
        evidence[side] = {"stress_mpa": stress, "available_safety_factor": margin}
        if margin < 1 or (safety_factor is not None and margin < safety_factor):
            failed.append(side)
    if failed:
        return _result("fail", "Insufficient tooth bending margin on " + " and ".join(failed), evidence, _BENDING_LIMITS)
    if missing:
        return _result("not_checked", "Missing " + ", ".join(missing), evidence, _BENDING_LIMITS)
    return _result("pass", "Both teeth meet the supplied static bending factor", evidence, _BENDING_LIMITS)
