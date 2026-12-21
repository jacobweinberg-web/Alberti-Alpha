import {
  createGearSimulation,
  coupleGearSimulation,
  freeShaft,
  gearMotions,
  type GearTrain,
} from "./gearTrain.ts";
import { createSimulation, type Simulation } from "./physics.ts";
import { refineHingeHulls } from "./hingeHulls.ts";
import { heldInPlace } from "./joints.ts";
import { mechanismNetwork, validCouplings } from "./mechanismNetwork.ts";
import { validBranches } from "./sharedPower.ts";

type PreviewModel = Omit<
  Parameters<typeof createSimulation>[1],
  "benchSweep" | "gearSeats" | "freeShaft" | "network"
> & {
  gearTrain?: GearTrain | null;
  /** Bench experiments can interrupt the slide encoder independently of the shaft reading. */
  travelEncoder?: (positionMm: number, tick: number) => number | null;
};

function rejectOverlap(overlap: Simulation["excludedContacts"][number]): never {
  throw new Error(
    `Collision shapes overlap by ${overlap.overlap_mm.toPrecision(3)} mm (${overlap.a ?? "floor"} / ${overlap.b ?? "floor"}). Check the starting pose and collision hulls.`,
  );
}

function requireClear(sim: Simulation) {
  const overlap = sim.excludedContacts[0];
  if (!overlap) return;
  sim.free();
  rejectOverlap(overlap);
}

function refinableHinge(model: PreviewModel, sim: Simulation) {
  const joint = model.joints[0];
  const inputs = model.inputs;
  if (
    !sim.excludedContacts.length ||
    model.gearTrain ||
    model.mounted ||
    model.command ||
    model.joints.length !== 1 ||
    joint?.kind !== "hinge" ||
    joint.motion !== "pass" ||
    joint.drive ||
    heldInPlace(joint) ||
    model.pieces.some((piece) => piece.contact) ||
    inputs?.simulation_forces ||
    inputs?.simulation_torques ||
    inputs?.simulation_controller ||
    inputs?.simulation_controllers ||
    inputs?.simulation_power ||
    inputs?.simulation_floor_restitution
  )
    return null;
  return joint;
}

export function createPreview(
  rapier: Parameters<typeof createSimulation>[0] | null,
  model: PreviewModel,
):
  | Simulation
  | ReturnType<typeof createGearSimulation>
  | ReturnType<typeof coupleGearSimulation>
  | (Simulation & ReturnType<typeof createGearSimulation>) {
  const { gearTrain, inputs, joints } = model;
  if (gearTrain?.kind === "mechanism_network" || gearTrain?.couplings) {
    const ids = new Set(model.pieces.filter((p) => !p.contact).map((p) => p.id));
    const looseSupports = new Set(
      model.pieces.flatMap((p) => (p.contact && p.supportId ? [p.supportId] : [])),
    );
    const moving = new Set(joints.flatMap((j) => j.moves));
    for (const l of gearTrain.linkages ?? []) moving.add(l.rod);
    if (
      !rapier ||
      !model.mounted ||
      (gearTrain.linkages && model.pieces.some((p) => p.contact)) ||
      model.command ||
      inputs?.simulation_controller ||
      inputs?.simulation_controllers ||
      inputs?.simulation_power ||
      inputs?.simulation_forces ||
      inputs?.simulation_torques ||
      inputs?.simulation_floor_restitution != null ||
      !validBranches(gearTrain, gearTrain.branches) ||
      !validCouplings(gearTrain, gearTrain.couplings, joints, ids, looseSupports) ||
      joints.some((j) => (model.positions.get(j.id) ?? 0) !== 0) ||
      model.pieces.some(
        (p) =>
          (moving.has(p.id) || p.contact) &&
          (!(p.massG && p.massG > 0 && Number.isFinite(p.massG)) ||
            !p.centerOfMassMm ||
            !p.inertia),
      )
    )
      throw new Error("Invalid network mechanism");
    const drive = mechanismNetwork(gearTrain, joints, model.travelEncoder);
    const sim = createSimulation(rapier, { ...model, network: drive });
    requireClear(sim);
    return {
      ...sim,
      setDirection: drive.setDirection,
      drivenAngle: drive.drivenAngle,
      state: drive.state,
      energy() {
        const e = sim.energy(),
          spin = drive.rotationalEnergy();
        const elasticJ = drive.elasticEnergy();
        return {
          ...e,
          rotationalJ: e.rotationalJ + spin,
          elasticJ,
          totalJ: e.totalJ + spin + elasticJ,
        };
      },
      motions() {
        const motions = gearMotions(gearTrain.shafts, drive.drivenAngle(), 0, sim.motions());
        for (const b of gearTrain.branches ?? []) {
          if (!b.engaged) continue;
          const piece = gearTrain.shafts.find((s) => s.id === b.shaft)!.pieces[0]!;
          motions.set(b.piece, motions.get(piece)!);
        }
        return motions;
      },
    };
  }
  if (gearTrain && !gearTrain.coupling) {
    if (
      inputs?.simulation_controller ||
      inputs?.simulation_controllers ||
      inputs?.simulation_power ||
      inputs?.simulation_floor_restitution ||
      inputs?.simulation_forces ||
      inputs?.simulation_torques
    )
      throw new Error("Standalone transmission requires a shaft command");
    return createGearSimulation(gearTrain, false);
  }
  if (!rapier) throw new Error("Missing physics runtime");
  const coupling = gearTrain?.coupling;
  const output = joints.find((j) => j.id === coupling?.joint);
  if ((coupling && !output) || (!coupling && joints.some((j) => j.gearInertia !== undefined)))
    throw new Error("Missing transmission coupling");
  const sim = createSimulation(rapier, {
    ...model,
    freeShaft: gearTrain && coupling ? freeShaft({ ...gearTrain, coupling }) : undefined,
    gearSeats:
      gearTrain && coupling
        ? coupling.fixed_rack
          ? gearTrain.shafts.flatMap((shaft) => shaft.pieces)
          : gearTrain.shafts.at(-1)?.pieces.slice(0, 1)
        : undefined,
  });
  const joint = refinableHinge(model, sim);
  const overlap = sim.excludedContacts[0];
  if (joint && overlap) {
    // Single convex hulls fill sockets. Retry once with compound shapes, keeping
    // the same mass properties, initial pose and penetration threshold.
    const overlaps = sim.excludedContacts;
    sim.free();
    const pieces = refineHingeHulls(model.pieces, joint, overlaps);
    if (!pieces) rejectOverlap(overlap);
    const retry = createSimulation(rapier, { ...model, pieces });
    requireClear(retry);
    return retry;
  }
  requireClear(sim);
  if (gearTrain && coupling && output) {
    return coupleGearSimulation({ ...gearTrain, coupling }, sim, output.kind);
  }
  return sim;
}
