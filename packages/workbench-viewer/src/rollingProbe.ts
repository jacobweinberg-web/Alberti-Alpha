import { loadRapier, SOLVER_PARAMETERS } from "./physics.ts";

/** Reproduce conservation.ts's 100 mm radius sphere while varying one contact setting at a time. */
export async function rollingProbe(
  stepHz: number,
  solverIterations: number,
  allowanceM: number,
  refine: boolean,
) {
  if (![120, 240, 480, 960].includes(stepHz) || ![4, 8, 16].includes(solverIterations))
    throw new RangeError("Expected an accuracy grid setting");
  if (!Number.isFinite(allowanceM) || allowanceM < 0 || typeof refine !== "boolean")
    throw new RangeError("Invalid rolling probe settings");

  const R = await loadRapier();
  const world = new R.World({ x: 9.81 / 2, y: 0, z: (-9.81 * Math.sqrt(3)) / 2 });
  try {
    const subdivisions = refine ? Math.floor(960 / stepHz) + 1 : 1;
    const hz = stepHz * subdivisions;
    world.timestep = 1 / hz;
    world.integrationParameters.numSolverIterations = solverIterations;
    world.integrationParameters.allowedLinearError = allowanceM;
    world.integrationParameters.predictionDistance = SOLVER_PARAMETERS.prediction_distance_m;

    const floor = world.createRigidBody(R.RigidBodyDesc.fixed());
    world.createCollider(
      new R.ColliderDesc(new R.HalfSpace({ x: 0, y: 0, z: 1 })).setFriction(0.6),
      floor,
    );
    const radius = 0.1;
    const sphere = world.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(0, 0, radius));
    world.createCollider(R.ColliderDesc.ball(radius).setMass(1).setFriction(0.6), sphere);
    let peak = 0;
    let slip = 0;
    for (let step = 0; step < hz / 2; step++) {
      world.step();
      slip = sphere.linvel().x - radius * sphere.angvel().y;
      peak = Math.max(peak, Math.abs(slip));
    }
    return {
      distance_m: sphere.translation().x,
      velocity_m_s: sphere.linvel().x,
      angular_velocity_rad_s: sphere.angvel().y,
      slip_speed_m_s: slip,
      peak_slip_speed_m_s: peak,
    };
  } finally {
    world.free();
  }
}
