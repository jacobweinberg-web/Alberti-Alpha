"""Synchronous world-space poses and displacement bounds for a mounted shaft tree."""

import cmath
import math
from fractions import Fraction

from build123d import Location

from tcad.shaft_network import ShaftNetwork, _check_cycle


def _ratios(spec):
    # Use the specified decimal diameters, never a rational approximation
    # to the product of floating-point ratios. A shorter period misses poses.
    incoming = {e.target: e for e in spec.edges}
    ratios = {spec.input: Fraction(1)}
    for shaft in spec.paths()[0]:
        if shaft == spec.input:
            continue
        edge = incoming[shaft]
        if edge.kind == "belt":
            factor = Fraction(str(edge.driver_diameter_mm)) / Fraction(str(edge.driven_diameter_mm))
        else:
            factor = Fraction(edge.driver_teeth, edge.driven_teeth)
            if edge.kind == "gear":
                factor = -factor
        ratios[shaft] = ratios[edge.source] * factor
    return ratios


def _xy(point):
    return complex(*point[:2])


def _pair(z):
    return z.real, z.imag


def _move(start, end, angle):
    """Map a world-space point to its new position and rotate about it."""
    shift = end - start * cmath.rect(1, angle)
    if not all(map(math.isfinite, (shift.real, shift.imag, angle))):
        raise ValueError("Cycle pose exceeds numeric range")
    return Location((shift.real, shift.imag, 0), (0, 0, 1), math.degrees(angle))


def _slider(origin, a, b, follower):
    axis = _xy(follower["axis"])
    axis /= abs(axis)
    along = axis.conjugate()
    side = math.copysign(1, ((b - a) * along).real)
    length, radius = abs(b - a), abs(a - origin)
    rest = (b - origin) * along

    def projection(span, offset):
        return side * math.sqrt((span - offset) * (span + offset))

    def solve(pin):
        delta = (pin - b) * along
        shift = axis * (delta.real + projection(length, delta.imag))
        return b + shift, _move(0j, shift, 0)

    limits = sorted(projection(span, rest.imag) - rest.real for span in (length - radius, length + radius))
    # Differentiate constant rod length. The denominator of both rates
    # is the projection of the rod onto the guide, smallest at max offset.
    minimum = abs(projection(length, abs(rest.imag) + radius))
    return solve, length / minimum, 1 / minimum, tuple(_pair(axis * t) for t in limits)


def _rocker(origin, a, b, follower):
    pivot = _xy(follower["origin_mm"])
    side = math.copysign(1, ((a - pivot).conjugate() * (b - pivot)).imag)
    arm, length = abs(b - pivot), abs(b - a)
    distance, radius = abs(origin - pivot), abs(a - origin)

    def area(h):
        # Twice the triangle area, i.e. |rod x arm|. Its square is concave
        # in h^2, so the smallest determinant is at one of the two endpoints.
        p, q = abs(arm - length), arm + length
        return 0.5 * math.sqrt((h - p) * (h + p) * (q - h) * (q + h))

    def solve(pin):
        ray = pin - pivot
        h = abs(ray)
        parallel = (h * h + (arm - length) * (arm + length)) / (2 * h)
        swung = (ray / h) * complex(parallel, side * area(h) / h)
        return pivot + swung, _move(pivot, pivot, cmath.phase(swung / (b - pivot)))

    minimum = min(area(abs(distance - radius)), area(distance + radius))
    return solve, length / minimum, arm / minimum, None


class CyclePose:
    """Poses from the assembled rest frame. Unlisted pieces stay fixed."""

    def __init__(self, spec: ShaftNetwork, joints: list[dict]):
        if spec.spans:
            raise ValueError("Flexible spans allow independent shaft motion without a fixed repeating cycle")
        if any(b.events or (b.engaged and b.jammed) for b in spec.branches):
            raise ValueError("A locked or scheduled shaft network has no prescribed repeating cycle")
        ratios = _ratios(spec)
        self.turns = math.lcm(*(r.denominator for r in ratios.values()))
        if self.turns > 256 or any(abs(r) * self.turns > 256 for r in ratios.values()):
            raise ValueError("The common cycle exceeds 256 revolutions on a shaft")
        self.groups = {}
        self.axes = {}
        self.slide_ranges = {}
        self.pins = {}
        self._speeds = {}
        self._spins = {}
        self._rods = []

        def spin(group, names, pivot, shaft):
            ratio = float(ratios[shaft])
            self._spins[group] = (pivot, ratio)
            for name in names:
                self.groups[name] = group
                self.axes[name] = _pair(pivot)
                self._speeds[name] = (0, abs(ratio), pivot)

        centers = {shaft.id: _xy(shaft.center_mm) for shaft in spec.shafts}
        for shaft in spec.shafts:
            names = shaft.pieces + [b.piece for b in spec.branches if b.engaged and b.shaft == shaft.id]
            spin("shaft:" + shaft.id, names, centers[shaft.id], shaft.id)
        by_id = {j["id"]: j for j in joints}
        for j in joints:
            x, y, z = j["axis"]
            if (abs(z) if j["kind"] == "slide" else math.hypot(x, y)) > 1e-12:
                raise ValueError("A planar sweep needs Z hinges and horizontal guides")

        driver = {}
        for c in spec.couplings:
            j = by_id[c.joint]
            lo, hi = j["range"]
            if j["kind"] != "hinge" or hi - lo < 360:
                raise ValueError(f"{c.joint} cannot complete a shaft cycle with finite travel")
            # A reversed joint axis reverses the reported angle as well.
            # The resulting world rotation still follows the shaft.
            pivot = _xy(j["origin_mm"])
            group = "shaft:" + c.shaft if pivot == centers[c.shaft] else "joint:" + c.joint
            spin(group, j["moves"], pivot, c.shaft)
            driver[c.joint] = group

        for link in spec.linkages:
            j = by_id[link.follower]
            _check_cycle(link, by_id[link.crank], j)
            origin, ratio = self._spins[driver[link.crank]]
            a, b = _xy(link.crank_pin_mm), _xy(link.follower_pin_mm)
            for end, pin in ((link.crank, a), (link.follower, b)):
                for name in by_id[end]["moves"]:
                    self.pins[name, link.rod] = _pair(pin)
            slide = j["kind"] == "slide"
            solve, follower_rate, rod_rate, limits = (_slider if slide else _rocker)(origin, a, b, j)
            speed = abs(a - origin) * abs(ratio)
            pivot = _xy(j["origin_mm"])
            group = "joint:" + link.follower
            for name in j["moves"]:
                self.groups[name] = group
                if slide:
                    self.slide_ranges[name] = limits
                    self._speeds[name] = (speed * follower_rate, 0, pivot)
                else:
                    self.axes[name] = _pair(pivot)
                    self._speeds[name] = (0, speed * follower_rate, pivot)
            rod = "rod:" + link.rod
            self.groups[link.rod] = rod
            self._speeds[link.rod] = (speed, speed * rod_rate, a)
            self._rods.append((origin, ratio, a, b, solve, group, rod))

    def at(self, input_rad: float) -> dict[str, Location]:
        """Rigid transforms in mm, keyed by piece, at the signed driven input angle."""
        if not math.isfinite(input_rad):
            raise ValueError("Expected a finite cycle angle")
        q = math.remainder(input_rad, math.tau * self.turns)
        if not q:
            return {piece: Location() for piece in self.groups}
        poses = {key: _move(o, o, q * ratio) for key, (o, ratio) in self._spins.items()}
        for origin, ratio, a, b, solve, follower, rod in self._rods:
            pin = origin + (a - origin) * cmath.rect(1, q * ratio)
            other, poses[follower] = solve(pin)
            poses[rod] = _move(a, pin, cmath.phase((other - pin) / (b - a)))
        return {piece: poses[group] for piece, group in self.groups.items()}

    def speed(self, piece: str, box) -> float:
        """Upper bound in mm per input radian for any point of a world-rest box."""
        if piece not in self._speeds:
            return 0.0
        v, omega, pivot = self._speeds[piece]
        dx = max(abs(box.min.X - pivot.real), abs(box.max.X - pivot.real))
        dy = max(abs(box.min.Y - pivot.imag), abs(box.max.Y - pivot.imag))
        bound = v + omega * math.hypot(dx, dy)
        if not math.isfinite(bound):
            raise ValueError(f"Cannot bound the speed of {piece}")
        return bound
