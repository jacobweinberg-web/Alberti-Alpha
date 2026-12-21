/// <reference types="node" />
import { loadRapier, SOLVER_PARAMETERS } from "./physics.ts";

const units = 10;

async function fixture(mu: number, hz: 240 | 480) {
  const rapier = await loadRapier();
  const world = new rapier.World({ x: 0, y: 0, z: 0 });
  try {
    world.timestep = 1 / hz;
    world.integrationParameters.numSolverIterations = SOLVER_PARAMETERS.solver_iterations;
    world.integrationParameters.allowedLinearError =
      SOLVER_PARAMETERS.allowed_linear_error_m * units;
    world.integrationParameters.predictionDistance =
      SOLVER_PARAMETERS.prediction_distance_m * units;
    const track = world.createCollider(
      rapier.ColliderDesc.cuboid(50 * units, 1, 1)
        .setTranslation(0, 0, -1)
        .setFriction(mu),
    );
    const slider = world.createRigidBody(
      rapier.RigidBodyDesc.dynamic().lockRotations().setTranslation(0, 0, 0.1),
    );
    const block = world.createCollider(
      rapier.ColliderDesc.cuboid(0.1, 0.1, 0.1).setMass(1).setFriction(mu),
      slider,
    );
    return { world, slider, track, block };
  } catch (error) {
    world.free();
    throw error;
  }
}

// This one-way transition is a bench hypothesis. Rapier uses one coefficient
// per collider, so neither onset nor sliding can identify the other parameter.
export async function breakawayBench(staticMu: number, slidingMu: number, hz: 240 | 480) {
  if (
    ![staticMu, slidingMu].every((x) => Number.isFinite(x) && x >= 0 && x <= 1) ||
    staticMu < slidingMu ||
    (hz !== 240 && hz !== 480)
  )
    throw new Error("Invalid static/sliding coefficients or step rate");
  const { world, slider, track, block } = await fixture(staticMu, hz);
  try {
    const normal = 24;
    const step = (pull: number) => {
      slider.resetForces(true);
      slider.addForce({ x: pull * units, y: 0, z: -normal * units }, true);
      world.step();
      if (!(Math.abs(slider.translation().z - 0.1) < 0.01))
        throw new Error("Lost breakaway contact");
      return slider.linvel().x / units;
    };
    for (let i = 0; i < hz / 4; i++) step(0);
    for (let i = 1; i <= 3 * hz; i++) {
      const force = (10 * i) / hz;
      const speed = step(force);
      if (speed <= 0.0001) continue;
      track.setFriction(slidingMu);
      block.setFriction(slidingMu);
      // The active contact manifold still uses the old coefficient for one tick.
      const start = step(force);
      let end = start;
      for (let j = 0; j < hz / 20; j++) end = step(force);
      if (!Number.isFinite(end) || end <= 0) throw new Error("Lost steady slip");
      return {
        onset_n: force,
        sliding_resistance_n: force - (slider.mass() * (end - start)) / 0.05,
      };
    }
    throw new Error("No breakaway detected");
  } finally {
    world.free();
  }
}

// A guided slider on a flat track. Re-impose sliding velocity, leaving the
// normal DOF free. Tangential momentum lost per step measures friction.
export async function contactBench(mu: number, loads: number[], hz: 240 | 480, speedMps = 0.2) {
  if (
    !Number.isFinite(mu) ||
    mu < 0 ||
    mu > 1 ||
    !Array.isArray(loads) ||
    !loads.length ||
    loads.length > 21000 ||
    (hz !== 240 && hz !== 480) ||
    !Number.isFinite(speedMps) ||
    speedMps <= 0 ||
    (Math.ceil((loads.length * hz) / 100) * speedMps) / hz + 0.01 > 50 ||
    loads.some((n) => !Number.isFinite(n) || n <= 0 || n > 40)
  )
    throw new Error("Invalid friction bench input");
  const velocity = speedMps * units;
  const { world, slider } = await fixture(mu, hz);
  try {
    let tick = 0;
    return loads.map((load, index) => {
      slider.resetForces(true);
      slider.addForce({ x: 0, y: 0, z: -load * units }, true);
      // Keep the cumulative time at each 100 Hz observation within half a tick.
      const end = Math.round(((index + 1) * hz) / 100);
      const steps = end - tick;
      let loss = 0;
      for (; tick < end; tick++) {
        slider.setLinvel({ x: velocity, y: 0, z: slider.linvel().z }, true);
        world.step();
        const vx = slider.linvel().x;
        if (!(vx > 0) || Math.abs(slider.translation().z - 0.1) > 0.01)
          throw new Error("Lost sliding contact");
        loss += velocity - vx;
      }
      return (loss * hz * slider.mass()) / (steps * units);
    });
  } finally {
    world.free();
  }
}

if (import.meta.main) {
  process.stdin.setEncoding("utf8");
  let data = "";
  for await (const chunk of process.stdin) {
    data += chunk;
    if (data.length > 4000000) throw new Error("Input too large");
  }
  const trials = JSON.parse(data);
  if (trials?.kind === "breakaway") {
    const { staticMu, slidingMu } = trials;
    process.stdout.write(
      JSON.stringify({
        version: (await loadRapier()).version(),
        240: await breakawayBench(staticMu, slidingMu, 240),
        480: await breakawayBench(staticMu, slidingMu, 480),
      }),
    );
  } else if (trials?.kind === "steady") {
    const { mu, normalN, speedMps } = trials;
    if (!Number.isFinite(speedMps)) throw new Error("Missing steady slip speed");
    const estimate = async (hz: 240 | 480) => {
      const forces = await contactBench(mu, Array(200).fill(normalN), hz, speedMps);
      // The settled second spans exactly hz ticks, unevenly divided over 100 bins.
      let impulse = 0;
      for (const [i, force] of forces.entries()) {
        if (i < 100) continue;
        const ticks = Math.round(((i + 1) * hz) / 100) - Math.round((i * hz) / 100);
        impulse += (force * ticks) / hz;
      }
      return impulse;
    };
    process.stdout.write(
      JSON.stringify({
        version: (await loadRapier()).version(),
        force_n: { 240: await estimate(240), 480: await estimate(480) },
      }),
    );
  } else {
    if (!Array.isArray(trials) || trials.length !== 12) throw new Error("Expected 12 traces");
    const predictions = [];
    for (const trial of trials) {
      predictions.push({
        240: await contactBench(trial.mu, trial.loads, 240),
        480: await contactBench(trial.mu, trial.loads, 480),
      });
    }
    process.stdout.write(JSON.stringify({ version: (await loadRapier()).version(), predictions }));
  }
}
