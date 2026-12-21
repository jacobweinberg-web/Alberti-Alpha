import type { World } from "@dimforge/rapier3d-compat";

import { loadRapier, SOLVER_PARAMETERS } from "./physics.ts";

/** Bare Rapier worlds in SI isolate integration and contact from CAD import and drive control. */
export async function conservation(
  stepHz: 120 | 240 | 480 | 960,
  solverIterations: 4 | 8 | 16,
  slopeDegrees: 30 | 60 = 30,
) {
  const R = await loadRapier();
  const zero = { x: 0, y: 0, z: 0 };
  const readings: {
    name: string;
    quantity: string;
    value: number;
    reference: number;
    tolerance: number;
  }[] = [];
  function experiment(
    name: string,
    gravity: typeof zero,
    run: (
      world: World,
      measure: (quantity: string, value: number, reference: number, tolerance: number) => void,
    ) => void,
  ) {
    const world = new R.World(gravity);
    try {
      world.timestep = 1 / stepHz;
      world.integrationParameters.numSolverIterations = solverIterations;
      world.integrationParameters.allowedLinearError = SOLVER_PARAMETERS.allowed_linear_error_m;
      world.integrationParameters.predictionDistance = SOLVER_PARAMETERS.prediction_distance_m;
      run(world, (quantity, value, reference, tolerance) =>
        readings.push({ name: "rapier_" + name, quantity, value, reference, tolerance }),
      );
    } finally {
      world.free();
    }
  }

  // A 1 kg ball at 2 m/s strikes a stationary 2 kg ball. p = 2 and v2 - v1 = 2e.
  for (const restitution of [0, 1]) {
    experiment(
      restitution ? "elastic_collision" : "inelastic_collision",
      zero,
      (world, measure) => {
        function ball(mass: number, x: number, speed: number) {
          const body = world.createRigidBody(
            R.RigidBodyDesc.dynamic().setTranslation(x, 0, 0).setLinvel(speed, 0, 0),
          );
          world.createCollider(
            R.ColliderDesc.ball(0.1).setMass(mass).setRestitution(restitution),
            body,
          );
          return body;
        }
        const a = ball(1, 0, 2);
        const b = ball(2, 0.45, 0);
        let maxMomentumError = 0;
        for (let i = 0; i < stepHz / 4; i++) {
          world.step();
          maxMomentumError = Math.max(
            maxMomentumError,
            Math.abs(a.linvel().x + 2 * b.linvel().x - 2),
          );
        }
        const v1 = a.linvel().x;
        const v2 = b.linvel().x;
        measure("max_momentum_error_kg_m_s", maxMomentumError, 0, 1e-4);
        measure("separation_speed_m_s", v2 - v1, 2 * restitution, 0.005);
        measure("kinetic_energy_j", 0.5 * v1 * v1 + v2 * v2, restitution ? 2 : 2 / 3, 0.01);
      },
    );
  }

  // Start at first contact to isolate restitution from contact detection.
  // A 1 kg sphere hits the plane at 2 m/s down and 2 m/s across. The
  // tangential impulse either saturates at mu*Jn or arrests the contact
  // point. With I = 2mr²/5 the latter takes 2/(1 + 5/2) = 4/7 N s.
  for (const friction of [0.1, 0.5]) {
    const sliding = friction === 0.1;
    experiment(sliding ? "sliding_impact" : "gripping_impact", zero, (world, measure) => {
      const radius = 0.05;
      const restitution = 0.5;
      world.integrationParameters.erp = SOLVER_PARAMETERS.free_base_erp;
      world.integrationParameters.allowedLinearError = SOLVER_PARAMETERS.free_base_error_m;
      world.integrationParameters.numSolverIterations = 1;
      world.integrationParameters.numInternalPgsIterations = solverIterations;
      const sphere = world.createRigidBody(
        R.RigidBodyDesc.dynamic().setTranslation(0, 0, radius).setLinvel(2, 0, -2),
      );
      world.createCollider(
        R.ColliderDesc.ball(radius).setMass(1).setFriction(friction).setRestitution(restitution),
        sphere,
      );
      world.createCollider(
        new R.ColliderDesc(new R.HalfSpace({ x: 0, y: 0, z: 1 }))
          .setFriction(friction)
          .setRestitution(restitution),
      );
      world.step();
      const velocity = sphere.linvel();
      const spin = sphere.angvel();
      const impulse = sliding ? 0.3 : 4 / 7;
      const kinetic =
        (velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2) / 2 +
        (radius ** 2 * (spin.x ** 2 + spin.y ** 2 + spin.z ** 2)) / 5;
      // Bound tangential impulse and its spin transfer to 2% and energy to 0.5%.
      measure("normal_restitution", velocity.z / 2, restitution, 0.001);
      measure("friction_impulse_n_s", 2 - velocity.x, impulse, 0.02 * impulse);
      measure("spin_impulse_n_s", 0.4 * radius * spin.y, impulse, 0.02 * impulse);
      const retained = ((2 - impulse) ** 2 + 1) / 2 + 1.25 * impulse ** 2;
      measure("kinetic_energy_j", kinetic, retained, 0.005 * retained);
    });
  }

  // An ideal Hooke spring with m=1 kg and k=16 N/m has angular frequency 4 rad/s.
  experiment("spring_mass", zero, (world, measure) => {
    const anchor = world.createRigidBody(R.RigidBodyDesc.fixed());
    const mass = world.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(1.25, 0, 0));
    world.createCollider(R.ColliderDesc.ball(0.05).setMass(1), mass);
    world.createImpulseJoint(R.JointData.spring(1, 16, 0, zero, zero), anchor, mass, true);
    let drift = 0;
    for (let i = 0; i < stepHz; i++) {
      world.step();
      const elongation = mass.translation().x - 1;
      const energy = 8 * elongation ** 2 + 0.5 * mass.linvel().x ** 2;
      drift = Math.max(drift, Math.abs(energy - 0.5));
    }
    measure("extension_m", mass.translation().x - 1, 0.25 * Math.cos(4), 0.005);
    measure("velocity_m_s", mass.linvel().x, -Math.sin(4), 0.02);
    measure("max_energy_error_j", drift, 0, 0.02);
  });

  // Both slopes permit pure rolling since (2/7) tan(slope) < 0.6.
  const half = 9.81 / 2;
  const other = half * Math.sqrt(3);
  const gravity = slopeDegrees === 30 ? { x: half, y: 0, z: -other } : { x: other, y: 0, z: -half };
  for (const mode of [
    "frictionless_incline",
    "rolling_sphere",
    "rolling_sphere_10um",
    "rolling_resolved_100mm",
    "rolling_resolved_30mm",
  ]) {
    experiment(mode, gravity, (world, measure) => {
      const rolling = mode !== "frictionless_incline";
      // Keep the original controls. These raw probes don't change the shared
      // solver: zero contact slop may destabilize stacks or faceted CAD hulls.
      if (mode === "rolling_sphere_10um") world.integrationParameters.allowedLinearError = 1e-5;
      const resolved = mode.startsWith("rolling_resolved_");
      // Refresh the manifold on every time increment. Preserve at least
      // the four position updates per step of the coarsest original grid.
      const subdivisions = resolved ? 4 * (Math.floor(960 / stepHz) + 1) : 1;
      if (resolved) {
        world.integrationParameters.allowedLinearError = 0;
        world.integrationParameters.erp = SOLVER_PARAMETERS.free_base_erp;
        world.integrationParameters.numSolverIterations = 1;
        world.integrationParameters.numInternalPgsIterations = solverIterations;
        world.timestep = 1 / (stepHz * subdivisions);
      }
      const friction = rolling ? 0.6 : 0;
      const floor = world.createRigidBody(R.RigidBodyDesc.fixed());
      world.createCollider(
        new R.ColliderDesc(new R.HalfSpace({ x: 0, y: 0, z: 1 })).setFriction(friction),
        floor,
      );
      const radius = mode === "rolling_resolved_30mm" ? 0.03 : 0.1;
      const sphere = world.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(0, 0, radius));
      world.createCollider(R.ColliderDesc.ball(radius).setMass(1).setFriction(friction), sphere);
      const t = 0.5;
      let peakSlip = 0;
      for (let i = 0; i < stepHz * subdivisions * t; i++) {
        world.step();
        if (resolved)
          peakSlip = Math.max(peakSlip, Math.abs(sphere.linvel().x - radius * sphere.angvel().y));
      }
      // I = 2mr²/5 for the uniform sphere.
      const acceleration = gravity.x / (rolling ? 1.4 : 1);
      const x = sphere.translation().x;
      const speed = sphere.linvel().x;
      const spin = sphere.angvel().y;
      measure("distance_m", x, 0.5 * acceleration * t * t, 0.005);
      measure("velocity_m_s", speed, acceleration * t, 0.01);
      measure("angular_velocity_rad_s", spin, rolling ? (acceleration * t) / radius : 0, 0.1);
      if (rolling) measure("slip_speed_m_s", speed - radius * spin, 0, 0.005);
      if (resolved) measure("peak_slip_speed_m_s", peakSlip, 0, 0.005);
    });
  }
  return readings;
}
