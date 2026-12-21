"""Planar rigid body on two compliant floor contacts in SI units."""

from dataclasses import asdict, dataclass
import math

import numpy as np
from scipy.integrate import solve_ivp

from .support import Support


@dataclass(frozen=True)
class Edge:
    stiffness_n_m: float
    damping_ns_m: float
    friction: float

    def __post_init__(self):
        if (not all(type(value) in (float, int) and math.isfinite(value) and value >= 0
                    for value in (self.stiffness_n_m, self.damping_ns_m, self.friction))
                or self.stiffness_n_m == 0):
            raise ValueError("Expected positive edge stiffness and nonnegative damping and friction")


def normal_force(elastic_n, rate_m_s, damping_ns_m):
    """Signed elastic demand is negative across a gap. Positive rate closes it."""
    return max(0., elastic_n + damping_ns_m*rate_m_s) if elastic_n >= 0 else 0.


def sliding_force(normal_n, speed_m_s, friction, friction_speed_m_s):
    return -friction*normal_n*math.tanh(speed_m_s/friction_speed_m_s)


def simulate(support: Support, angle_rad: float, *, negative_edge: Edge, positive_edge: Edge,
             duration_s=1., sample_hz=240, friction_speed_m_s=.001, max_step_s=.001):
    """Release from rest with the low edge just touching and no initial compression.

    Sliding friction has a smooth transition near zero speed. It permits
    creep under sustained force. Edge compression replaces rigid impact;
    geometric edge recession and changing contact patches are excluded.
    """
    if (not all(type(value) in (int, float) and math.isfinite(value) for value in
                (angle_rad, duration_s, sample_hz, friction_speed_m_s, max_step_s))
            or abs(angle_rad) >= math.pi/2 or not 0 < duration_s <= 10
            or not 1 <= sample_hz <= 2000 or friction_speed_m_s <= 0
            or max_step_s <= 0 or duration_s/max_step_s > 100_000):
        raise ValueError("Invalid dynamic rocking release or integration settings")
    mass, height = support.mass_kg, support.height_m
    inertia = mass * support.inertia_per_kg_m2
    gravity = 9.81
    edges = ((support.negative_arm_m, negative_edge), (support.positive_arm_m, positive_edge))

    def contact(state, arm, edge):
        _, z, angle, vy, vz, omega = state[:6]
        cosine, sine = math.cos(angle), math.sin(angle)
        dy, dz = arm*cosine + height*sine, arm*sine - height*cosine
        slip_speed, normal_speed = vy - omega*dz, vz + omega*dy
        indentation = -(z + dz)
        compression = max(0., indentation)
        normal = normal_force(edge.stiffness_n_m*indentation, -normal_speed, edge.damping_ns_m)
        tangent = sliding_force(normal, slip_speed, edge.friction, friction_speed_m_s)
        return dy, dz, compression, normal, tangent, slip_speed, normal_speed

    evaluations = 0

    def derivative(_, state):
        nonlocal evaluations
        evaluations += 1
        if evaluations > 200_000:
            raise ValueError("Dynamic rocking exceeded integration work limit")
        _, _, _, vy, vz, omega = state[:6]
        loads = [contact(state, arm, edge) for arm, edge in edges]
        dissipated_power = -sum(
            (normal - edge.stiffness_n_m*depth)*normal_speed + tangent*slip_speed
            for (_, edge), (_, _, depth, normal, tangent, slip_speed, normal_speed)
            in zip(edges, loads, strict=True))
        return (vy, vz, omega, sum(load[4] for load in loads)/mass,
                sum(load[3] for load in loads)/mass - gravity,
                sum(dy*normal - dz*tangent
                    for dy, dz, _, normal, tangent, _, _ in loads)/inertia,
                *(abs(slip) if normal > 0 else 0. for _, _, _, normal, _, slip, _ in loads),
                dissipated_power)

    def overturned(_, state):
        return math.pi/2 - abs(state[2])

    overturned.terminal = True
    overturned.direction = -1

    def centre_reaches_floor(_, state):
        return state[1]

    centre_reaches_floor.terminal = True
    centre_reaches_floor.direction = -1
    low_arm = edges[0 if angle_rad >= 0 else 1][0]
    z0 = height*math.cos(angle_rad) - low_arm*math.sin(angle_rad)
    initial = (0., z0, angle_rad, 0., 0., 0., 0., 0., 0.)
    solution = solve_ivp(derivative, (0., duration_s), initial, method="Radau",
                         rtol=1e-7, atol=1e-10, max_step=max_step_s,
                         dense_output=True, events=(overturned, centre_reaches_floor))
    if not solution.success or not np.isfinite(solution.y).all():
        raise ValueError("Dynamic rocking integration failed")
    end_time = float(solution.t[-1])
    times = np.linspace(0., end_time, math.ceil(end_time*sample_hz) + 1)
    rows, residuals = [], []
    for time_s, state in zip(times, solution.sol(times).T, strict=True):
        loads = [contact(state, arm, edge) for arm, edge in edges]
        energy = (mass*gravity*(state[1] - z0)
                  + .5*mass*(state[3]**2 + state[4]**2) + .5*inertia*state[5]**2
                  + sum(.5*edge.stiffness_n_m*load[2]**2
                        for (_, edge), load in zip(edges, loads, strict=True)))
        residuals.append(abs(energy + state[8]))
        rows.append(dict(time_s=float(time_s), com_y_m=float(state[0]), com_z_m=float(state[1]),
                         angle_rad=float(state[2]), com_vy_m_s=float(state[3]),
                         com_vz_m_s=float(state[4]), omega_rad_s=float(state[5]), edges=[
                             dict(compression_m=depth, normal_n=normal, tangent_n=tangent,
                                  slip_speed_m_s=slip, slip_distance_m=float(state[6+i]))
                             for i, (_, _, depth, normal, tangent, slip, _) in enumerate(loads)]))
    status = "complete"
    if solution.status == 1:
        status = "angle_limit" if len(solution.t_events[0]) else "centre_height_limit"
    return dict(status=status,
                engineering_verification=False, trace=rows,
                scope="Two fixed material contact points on a planar rigid body. Unloaded release, "
                      "unilateral Kelvin-Voigt normal law and regularized sliding friction.",
                inputs=dict(angle_rad=angle_rad, duration_s=duration_s, sample_hz=sample_hz,
                            max_step_s=max_step_s, friction_speed_m_s=friction_speed_m_s,
                            negative_edge=asdict(negative_edge), positive_edge=asdict(positive_edge)),
                summary=dict(
                    end_time_s=end_time, displacement_m=rows[-1]["com_y_m"],
                    peak_sampled_compression_m=[max(row["edges"][i]["compression_m"] for row in rows)
                                                for i in range(2)],
                    dissipated_energy_j=float(solution.y[8, -1]),
                    max_sampled_energy_residual_j=float(max(residuals)),
                    slip_distance_m=[float(value) for value in solution.y[6:8, -1]]))
