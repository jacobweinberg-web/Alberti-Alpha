/// <reference types="node" />
import { heldInPlace } from "./joints.ts";
import { readModel } from "./lift.ts";
import { createSimulation, loadRapier, STEP_S } from "./physics.ts";
import { createPreview } from "./preview.ts";
import { readLoads } from "./simulationForces.ts";

// Each control starts in a fresh world. The first run uses the exact inputs in the viewer's GLB.
async function trial(glb: ArrayBuffer) {
  const model = await readModel(glb);
  const joint = model.joints[0];
  if (
    !joint ||
    model.joints.length !== 1 ||
    joint.kind !== "hinge" ||
    heldInPlace(joint) ||
    joint.drive ||
    model.mounted ||
    model.gearTrain ||
    model.pieces.some((piece) => piece.contact)
  )
    throw new Error("Expected a freestanding assembly with one passive hinge");
  const loads = readLoads(model.inputs?.simulation_torques, "torque_n_mm");
  if (
    !loads.length ||
    model.inputs?.simulation_forces ||
    model.inputs?.simulation_controller ||
    model.inputs?.simulation_controllers ||
    model.inputs?.simulation_power
  )
    throw new Error("Apply only external torques to the passive assembly");
  const rapier = await loadRapier();
  const reversed = loads.map(({ piece, start, end, vector }) => ({
    piece,
    start_s: start,
    duration_s: end - start,
    torque_n_mm: vector.clone().negate().toArray(),
  }));
  const run = (mode: "authored" | "idle" | "reversed" | "refined") => {
    const inputs =
      mode === "idle" || mode === "reversed"
        ? { ...model.inputs, simulation_torques: mode === "idle" ? [] : reversed }
        : (model.inputs ?? {});
    const setup = { ...model, inputs, positions: new Map<string, number>() };
    const hz = mode === "refined" ? 960 : 1 / STEP_S;
    const sim =
      mode === "refined"
        ? createSimulation(rapier, setup, { stepHz: 960 })
        : createPreview(rapier, setup);
    try {
      if (!("position" in sim) || sim.excludedContacts.length)
        throw new Error("The trial needs a simulated hinge and no excluded contacts");
      const frames = [];
      for (let i = 0; i <= hz; i++) {
        if (i) sim.advance(1 / hz);
        const angle = sim.position(joint.id);
        const work = sim.energy().positiveExternalWorkJ;
        const transforms = Object.fromEntries(
          Array.from(sim.motions(), ([id, m]) => [id, m.toArray()]),
        );
        if (angle === null || !Number.isFinite(angle) || !Number.isFinite(work))
          throw new Error("No finite hinge angle or work reading");
        frames.push({ angle, work, transforms });
      }
      return { hz, substepsPerTick: sim.substepsPerTick, frames };
    } finally {
      if ("free" in sim) sim.free();
    }
  };
  return {
    joint: joint.id,
    torques: model.inputs?.simulation_torques,
    authored: run("authored"),
    idle: run("idle"),
    reversed: run("reversed"),
    refined: run("refined"),
  };
}

if (import.meta.main) {
  const chunks: Uint8Array[] = [];
  for await (const chunk of process.stdin) chunks.push(chunk);
  try {
    const result = await trial(Uint8Array.from(Buffer.concat(chunks)).buffer);
    process.stdout.write(JSON.stringify(result));
  } catch (error) {
    process.stdout.write(
      JSON.stringify({ error: error instanceof Error ? error.message : String(error) }),
    );
    process.exitCode = 1;
  }
}
