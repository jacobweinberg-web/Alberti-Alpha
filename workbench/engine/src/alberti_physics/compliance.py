"""Planar free rocking on a distributed unilateral foundation. Experimental SI bench."""

from dataclasses import dataclass
from math import atan, cos, degrees, isfinite, sin, sqrt, tanh

import numpy as np
from scipy.integrate import solve_ivp

G = 9.81


@dataclass(frozen=True)
class Interface:
    width_m: float
    length_m: float
    stiffness_n_m3: float
    damping_ns_m3: float

    def reaction(self, depth, slope, rate, rate_slope):
        """Return force, first moment, spring energy and damping power.

        At base coordinate y, compression = depth - slope*y. Integrate the
        linear spring over the compressed strip. The dashpot only acts where
        compression also increases. Moments are about the base midpoint.
        """
        width = self.width_m
        maximum = depth + abs(slope) * width / 2
        if maximum <= 0:
            return 0., 0., 0., 0.
        if depth >= abs(slope) * width / 2:
            center = 0.
        else:
            size = maximum / abs(slope)
            center = (size - width) / 2 if slope > 0 else (width - size) / 2
            width = size
        # On a strip centered at y0, mean[(y-y0)^2] = width^2/12.
        k = self.stiffness_n_m3 * self.length_m * width
        at_center = depth - slope * center
        normal = k * at_center
        moment = center * normal - k * slope * width**2 / 12
        energy = 0.5 * k * (at_center**2 + slope**2 * width**2 / 12)

        speed = rate - center * rate_slope
        change = abs(rate_slope) * width / 2
        if speed + change <= 0:
            return normal, moment, energy, 0.
        if speed < change:
            size = (speed + change) / abs(rate_slope)
            center += (size - width) / 2 if rate_slope > 0 else (width - size) / 2
            width = size
            speed = rate - center * rate_slope
        c = self.damping_ns_m3 * self.length_m * width
        force = c * speed
        loss = c * (speed**2 + rate_slope**2 * width**2 / 12)
        return normal + force, moment + center * force - c * rate_slope * width**2 / 12, energy, loss


def swing(mass_kg, width_m, length_m, height_m, angle_rad, *, stiffness_n_m3, damping_ratio,
          friction=0.7, slip_scale_m_s=0.0001, tolerance=1e-7, arms_m=None, sample_times_s=None):
    """Start on one loaded edge at rest. Supply a clock to continue past the first turn.

    Arms are ordered by initial side. Histories use the original signed world frame.
    """
    if (not all(isfinite(x) and x > 0 for x in
                (mass_kg, width_m, length_m, height_m, stiffness_n_m3, slip_scale_m_s))
            or not 0 <= friction <= 1 or not 0 <= damping_ratio <= 1 or not 1e-10 <= tolerance <= 1e-4):
        raise ValueError("Invalid block or interface inputs")
    m, h = mass_kg, height_m / 2
    inertia = m * ((width_m / 2)**2 + h*h) / 3
    a, b = (width_m/2, width_m/2) if arms_m is None else arms_m
    if not (0 < a < width_m and 0 < b < width_m):
        raise ValueError("Invalid effective supports")
    span, offset = a + b, (b - a) / 2
    start = abs(angle_rad)
    if not 0 < start < atan(a / h):
        raise ValueError("A restoring tilt is required")
    # Match the energy of a small full-face harmonic compression cycle.
    # The dashpot acts for half of it, hence twice the two-way coefficient.
    c = 4 * damping_ratio * sqrt(m * stiffness_n_m3 / (length_m * span))
    bed = Interface(span, length_m, stiffness_n_m3, c)
    indentation = sqrt(2 * m * G * sin(start) / (stiffness_n_m3 * length_m))
    if indentation >= span * sin(start):
        raise ValueError("Initial condition requires a partly loaded base")
    z0 = a * sin(start) - 2 * h * sin(start / 2)**2 - indentation
    initial = (z0, 0., 0., start, 0., 0., 0.)
    history = sample_times_s is not None
    if history:
        times = np.asarray(sample_times_s, dtype=float)
        if (times.ndim != 1 or len(times) < 2 or times[0] != 0
                or not np.isfinite(times).all() or not (np.diff(times) > 0).all()):
            raise ValueError("Expected increasing sample times from zero")
        initial += (0.,)  # Horizontal COM displacement, integrated alongside velocity.

    def contact(state):
        z, vz, _, theta, omega = state[:5]
        # z is vertical COM displacement relative to an undeformed, level base.
        s = sin(theta)
        lever = h*s + offset*cos(theta)
        return bed.reaction(-z - 2*h*sin(theta / 2)**2 - offset*s, s,
                            -vz - lever*omega, cos(theta)*omega)

    def derivative(_, state):
        z, vz, vx, theta, omega = state[:5]
        force, moment, _, loss = contact(state)
        # Apply the resultant shear in the floor plane. Using the same lever
        # arm for velocity and torque makes tangential work nonpositive.
        slip = vx + (h + z) * omega
        shear = -friction * force * tanh(slip / slip_scale_m_s)
        torque = h * sin(theta) * force + cos(theta) * (moment + offset * force) + (h + z) * shear
        rates = (vz, force/m - G, shear/m, omega, torque/inertia, loss, -slip*shear)
        return rates + (vx,) if history else rates

    def turn(_, state):
        return state[4]

    turn.direction = 1
    turn.terminal = True

    def overturn(_, state):
        return cos(state[3])

    overturn.terminal = True

    def energy(state):
        z, vz, vx, _, omega = state[:5]
        return m*G*z + (m*(vz*vz + vx*vx) + inertia*omega**2) / 2 + contact(state)[2]

    scales = np.array([1e-5, .005, .005, .01, .05, .001, .001])
    if derivative(0., initial)[4] >= 0:
        return dict(status="non_restoring_initial_contact")
    if energy(initial) <= 0:
        return dict(status="unresolved_initial_energy")
    if history:
        sol = solve_ivp(derivative, (0., times[-1]), initial, method="LSODA", events=overturn,
                        t_eval=times, rtol=tolerance, atol=np.append(scales, .01)*tolerance)
        if not sol.success or not np.isfinite(sol.y).all():
            return dict(status="solver_failed", detail=sol.message)
        if sol.status or len(sol.t) != len(times):
            return dict(status="overturned", end_s=float(sol.t_events[0][0]))
        sign = 1 if angle_rad > 0 else -1
        z, _, _, angle, _, normal, slip, y = sol.y
        stored = np.array([energy(state) for state in sol.y.T])
        residual = stored + normal + slip - stored[0]
        return dict(status="complete", angle_rad=sign*angle, displacement_y_m=sign*y,
                    displacement_z_m=z-z0, loss_j=normal+slip,
                    max_relative_energy_residual=float(max(abs(residual))/stored[0]))
    sol = solve_ivp(derivative, (0., 3.), initial, method="LSODA", events=(turn, overturn),
                    rtol=tolerance, atol=scales*tolerance)
    if not sol.success or not np.isfinite(sol.y).all():
        return dict(status="solver_failed", detail=sol.message)
    final = sol.y[:, -1]
    if len(sol.t_events[1]):
        return dict(status="overturned")
    if not sol.status or final[3] >= 0:
        return dict(status="no_opposite_turn")
    z, theta = sol.y[0], sol.y[3]
    base = -z - 2*h*np.sin(theta / 2)**2
    old, new = base + a*np.sin(theta), base - b*np.sin(theta)
    touches = np.flatnonzero(new > 0)
    if not len(touches) or old[-1] > 0:
        return dict(status="incomplete_transfer")

    def crossing(depth, i):
        return sol.t[i] + (sol.t[i+1] - sol.t[i]) * depth[i] / (depth[i] - depth[i+1])

    first = crossing(new, touches[0] - 1)
    last = crossing(old, np.flatnonzero(old > 0)[-1])
    e0, e1 = energy(initial), energy(final)
    normal_loss, slip_loss = final[5:]
    residual = (e1 + normal_loss + slip_loss - e0) / e0
    return dict(status="complete", peak_deg=degrees(-final[3]), duration_s=sol.t[-1],
                new_edge_contact_s=first, old_edge_release_s=last,
                transfer_ms=1000 * (last - first), max_indentation_mm=1000 * max(old.max(), new.max()),
                initial_energy_j=e0, final_energy_j=e1, normal_loss_j=normal_loss,
                slip_loss_j=slip_loss, energy_residual_fraction=residual)
