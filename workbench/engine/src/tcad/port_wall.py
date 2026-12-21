"""Check a rectangular through-port and its continuous frame in world coordinates."""

from math import isclose, isfinite

from build123d import Axis, Box, Part, Pos


def check_port_wall(
    receiver: Part,
    center_mm: tuple[float, float, float],
    entry: str,
    opening_mm: tuple[float, float],
    depth_mm: float,
    min_wall_mm: float,
) -> tuple[str, str]:
    """Opening dimensions follow XYZ with the entry axis omitted. Depth runs inward."""
    if (entry not in ("+x", "-x", "+y", "-y", "+z", "-z")
            or not all(isfinite(v) for v in center_mm)
            or not all(isfinite(v) and v > 0 for v in (*opening_mm, depth_mm, min_wall_mm))):
        return "not_checked", "Invalid port position, axis, dimensions or wall target"

    index = "xyz".index(entry[1])
    axis = (Axis.X, Axis.Y, Axis.Z)[index]
    sign = 1 if entry[0] == "+" else -1
    center = list(center_mm)
    center[index] -= sign * depth_mm / 2

    def prism(margin: float):
        size = [v + 2 * margin for v in opening_mm]
        size.insert(index, depth_mm)
        return Pos(*center) * Box(*size)

    try:
        opening = prism(0)
        common = opening & receiver
        if common is not None and common.solids():
            return "fail", f"Receiver intrudes into the declared {entry} opening by {common.volume:g} mm3"

        # A blind pocket can end exactly at the declared depth with zero common volume.
        exit_face = opening.faces().filter_by(axis).sort_by(axis)[0 if sign > 0 else -1]
        cap = exit_face & receiver
        if cap is not None and cap.faces():
            return "fail", f"Receiver blocks the inside of the {entry} opening at {depth_mm:g} mm depth"

        frame = prism(min_wall_mm) - opening
        material = frame & receiver
        if material is None or not isclose(material.volume, frame.volume, rel_tol=1e-10, abs_tol=1e-7):
            return "fail", (f"Opening lacks a continuous {min_wall_mm:g} mm frame through "
                            f"{depth_mm:g} mm of wall on {entry}")

        mouth = frame.faces().filter_by(axis).sort_by(axis)[-1 if sign > 0 else 0]
        exposed = 0.0
        for face in receiver.faces().filter_by(axis):
            if sign * face.normal_at().dot(axis.direction) < 1 - 1e-9:
                continue
            patch = mouth & face
            if patch is not None:
                exposed += patch.area
        if not isclose(exposed, mouth.area, rel_tol=1e-10, abs_tol=1e-7):
            return "fail", f"Port frame is not flush with the declared {entry} exterior face"
        return "pass", (f"{opening_mm[0]:g} x {opening_mm[1]:g} mm through-opening on {entry} has "
                        f"at least {min_wall_mm:g} mm of material around it for {depth_mm:g} mm depth")
    except (ValueError, RuntimeError, ArithmeticError) as error:
        return "not_checked", f"Could not resolve port geometry: {error}"
