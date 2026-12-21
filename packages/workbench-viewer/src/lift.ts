/// <reference types="node" />
// @effect-diagnostics-next-line nodeBuiltinImport:off -- GLTFLoader needs a binary buffer in the standalone Python engine's Node worker.
import * as NodeFS from "node:fs";
import { LoadingManager, Mesh, type Object3D, Vector3 } from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";

import { readGearTrain, type GearTrain } from "./gearTrain.ts";
import { readFaceEntity } from "./entity.ts";
import { clearanceBounds } from "./bearing.ts";
import { readSurfaceFriction } from "./joints.ts";
import { hardwarePoints, readCollisionHulls } from "./contactFilter.ts";
import { readInertia } from "./inertia.ts";
import { type Joint, readJoints, turnsFreely } from "./joints.ts";
import {
  createSimulation,
  hasDrivenChain,
  loadRapier,
  mechanismOf,
  SOLVER_PARAMETERS,
  STEP_S,
  stopsWhereDesigned,
  type PhysicsPiece,
} from "./physics.ts";
import { createPoseTracker } from "./pose.ts";
import protocol from "./protocol.json" with { type: "json" };

/** What every number in a request and its answer means. A request in anything else is refused. */
const UNITS = { length: "mm", mass: "g", angle: "deg", time: "s" };
const FRAME = "design, Z up";

interface Model {
  readonly gearTrain?: GearTrain | null;
  readonly inputs?: NonNullable<Parameters<typeof createSimulation>[1]["inputs"]>;
  readonly pieces: readonly PhysicsPiece[];
  readonly joints: readonly Joint[];
  readonly mounted: boolean;
}

const isRecord = (value: unknown): value is Record<string, unknown> =>
  typeof value === "object" && value !== null && !Array.isArray(value);

function fields(value: unknown, keys: readonly string[], what: string): Record<string, unknown> {
  if (!isRecord(value) || Object.keys(value).toSorted().join() !== keys.toSorted().join())
    throw new Error(`Expected ${what} with exactly ${keys.join(", ")}`);
  return value;
}

function physicsPiece(node: Object3D): PhysicsPiece {
  const {
    subsystem: id,
    mass_g: mass,
    center_of_mass_mm: center,
  }: Record<string, unknown> = node.userData;
  if (
    typeof id !== "string" ||
    !id ||
    typeof mass !== "number" ||
    !Number.isFinite(mass) ||
    mass < 0.01 ||
    !Array.isArray(center) ||
    center.length !== 3 ||
    !center.every(Number.isFinite)
  ) {
    throw new Error(`Missing or unsupported mass properties on ${node.name}`);
  }
  // The GLB root rotates Z up to Y up for display. Physics uses the original Z up.
  const com = new Vector3().fromArray(center).applyMatrix4(node.matrix);
  const inertia = readInertia(node.userData.inertia_g_mm2, node.matrix);
  if (!inertia) throw new Error(`Missing CAD inertia on ${id}. Rebuild the design.`);
  const hardware: Float32Array[] = [];
  const corners: number[] = [];
  const point = new Vector3();
  for (const face of node.children) {
    if (face.userData.hardware && face instanceof Mesh) {
      hardware.push(hardwarePoints(face, node.matrix));
      continue;
    }
    if (!(face instanceof Mesh) || readFaceEntity(face.userData)?.subsystem !== id) {
      throw new Error(`Invalid face on ${id}`);
    }
    const matrix = node.matrix.clone().multiply(face.matrix);
    const vertices = face.geometry.getAttribute("position");
    const index = face.geometry.getIndex();
    for (let i = 0; i < (index ?? vertices).count; i++) {
      point.fromBufferAttribute(vertices, index ? index.getX(i) : i).applyMatrix4(matrix);
      corners.push(point.x, point.y, point.z);
    }
  }
  const triangles = Float32Array.from(corners);
  if (!triangles.length || triangles.length % 9 || !triangles.every(Number.isFinite)) {
    throw new Error(`Invalid triangles on ${id}`);
  }
  return {
    id,
    contact: node.userData.contact === true,
    supportId: typeof node.userData.support_id === "string" ? node.userData.support_id : null,
    surfaceFriction: readSurfaceFriction(node.userData.surface_friction),
    hardware,
    collisionHulls: readCollisionHulls(node.userData.collision_hulls_mm, node.matrix),
    inertia,
    triangles,
    massG: mass,
    centerOfMassMm: com.toArray(),
  };
}

export async function readModel(glb: ArrayBuffer): Promise<Model> {
  const manager = new LoadingManager().setURLModifier(() => {
    throw new Error("Expected a self-contained build");
  });
  const { scene, asset } = await new GLTFLoader(manager).parseAsync(glb, "");
  const root = scene.children[0];
  const extras = asset.extras;
  if (
    asset.generator !== "tcad-engine" ||
    !root ||
    scene.children.length !== 1 ||
    extras?.units !== "mm" ||
    !Array.isArray(extras.joints)
  )
    throw new Error("Expected an Alberti build in mm");
  const joints = readJoints(extras);
  if (joints.length !== extras.joints.length) throw new Error("Incomplete joint data for lift");
  const pieces = root.children.map(physicsPiece);
  const gearTrain = readGearTrain(extras, new Set(pieces.map((p) => p.id)), joints);
  if (!gearTrain && (extras.gear_train != null || joints.some((j) => j.gearInertia !== undefined)))
    throw new Error("Invalid transmission");
  return {
    gearTrain,
    inputs: {
      simulation_floor_restitution: extras.simulation_floor_restitution,
      simulation_forces: extras.simulation_forces,
      simulation_controller: extras.simulation_controller,
      simulation_controllers: extras.simulation_controllers,
      simulation_torques: extras.simulation_torques,
      simulation_power: extras.simulation_power,
    },
    pieces,
    joints,
    mounted: typeof extras.mounted === "string" && extras.mounted.trim() !== "",
  };
}

export async function measureLift(
  { pieces, joints, mounted, inputs, gearTrain }: Model,
  target: string,
  steps: number,
  holdSteps = 0,
  resolution?: Parameters<typeof createSimulation>[2],
  traceMm?: number[],
  configured = Boolean(inputs && Object.values(inputs).some((value) => value !== undefined)),
) {
  if (gearTrain) throw new Error("Transmission lift scoring unavailable");
  if (
    configured &&
    !inputs?.simulation_controller &&
    !inputs?.simulation_controllers &&
    !inputs?.simulation_forces &&
    !inputs?.simulation_torques
  )
    throw new Error("Configured trial needs simulation inputs");
  const dt = resolution ? 1 / resolution.stepHz : STEP_S;
  const maxSteps = Math.round((protocol.max_steps * STEP_S) / dt);
  if (!Number.isInteger(holdSteps) || holdSteps < 0 || holdSteps > maxSteps)
    throw new Error("Invalid hold duration");
  if (!Number.isInteger(steps) || steps < 1 || steps > maxSteps)
    throw new Error("Invalid lift duration");
  const ids = new Set(pieces.map((piece) => piece.id));
  const payload = pieces.find((piece) => piece.id === target);
  if (ids.size !== pieces.length || !payload?.centerOfMassMm)
    throw new Error("Missing or ambiguous payload");
  if (
    new Set(joints.map((joint) => joint.id)).size !== joints.length ||
    joints.some(
      (joint) =>
        !joint.moves.includes(joint.piece) ||
        joint.moves.some((id) => !ids.has(id)) ||
        (joint.drive !== null && (joint.effort === null || joint.speed === null)) ||
        (joint.drive === null && joint.hold === null),
    ) ||
    !joints.some((joint) => joint.drive !== null && joint.moves.includes(target))
  ) {
    throw new Error("Incomplete joint or drive data for lift");
  }
  const unstoppable = joints.find((joint) => !stopsWhereDesigned(joint));
  if (unstoppable)
    throw new Error(
      `Hinge ${unstoppable.id} stops at ${unstoppable.range.join(" and ")} degrees; the solver cannot stop a hinge at half a turn or beyond`,
    );
  const groundIds = !mounted
    ? mechanismOf(
        joints,
        pieces.filter((piece) => !piece.contact).map((piece) => piece.id),
      ).ground
    : [];
  const base = groundIds[0];
  const support = holdSteps && payload.contact ? payload.supportId : null;
  if (holdSteps && payload.contact && (!support || support === target || !ids.has(support)))
    throw new Error("Missing or invalid payload support");
  const baseStart = new Vector3();
  let baseMass = 0;
  for (const piece of pieces) {
    if (!holdSteps || !groundIds.includes(piece.id)) continue;
    if (!piece.centerOfMassMm || !piece.massG) throw new Error("Missing base mass properties");
    baseStart.addScaledVector(new Vector3(...piece.centerOfMassMm), piece.massG);
    baseMass += piece.massG;
  }
  if (holdSteps && (mounted || !base)) throw new Error("Lift and hold needs an unmounted base");
  if (holdSteps && joints.some((joint) => joint.drive !== null && turnsFreely(joint)))
    throw new Error("Lift and hold needs drives with an upper stop");
  const sim = createSimulation(
    await loadRapier(),
    {
      pieces,
      joints,
      mounted,
      holdAtEnd: holdSteps > 0,
      benchSweep: !configured,
      ...(configured && inputs ? { inputs } : {}),
      positions: new Map(),
    },
    resolution,
  );
  try {
    const start = new Vector3(...payload.centerOfMassMm);
    const pose =
      holdSteps && base ? createPoseTracker(start, baseStart.divideScalar(baseMass), dt) : null;
    let unsupportedSteps = 0;
    // A loose upper bound for linear drives, using stall effort and no-load
    // speed together. Leave ample margin for contact and integration error.
    const initialJ = sim.energy().totalJ;
    const watts = joints.reduce((sum, joint) => {
      if (joint.drive === null) return sum;
      const scale = joint.kind === "hinge" ? Math.PI / 180 : 1;
      return sum + ((joint.effort ?? 0) * (joint.speed ?? 0) * scale) / 1000;
    }, 0);
    let stepsRun = 0;
    let peak = 0;
    let peakStep = 0;
    let final = 0;
    let minHold = Infinity;
    let maxTilt = 0;
    let maxBaseTilt = 0;
    let maxBaseTiltStep = 0;
    let finalBaseTilt = 0;
    const up = new Vector3(0, 0, 1);
    const axis = new Vector3();
    for (let step = 1; step <= steps + holdSteps; step++) {
      sim.advance(dt);
      const energy = sim.energy();
      const budget =
        10 * (Math.abs(initialJ) + watts * step * dt + energy.positiveExternalWorkJ + 0.001);
      if (
        !Number.isFinite(energy.totalJ) ||
        !Number.isFinite(budget) ||
        Math.max(Math.abs(energy.totalJ), energy.translationalJ + energy.rotationalJ) > budget
      )
        throw new Error(`Unstable simulation: excessive mechanical energy at step ${step}`);
      stepsRun = step;
      const motions = sim.motions();
      const motion = motions.get(target);
      if (!motion) throw new Error("Payload is not simulated");
      final = start.clone().applyMatrix4(motion).z - start.z;
      if (!Number.isFinite(final)) throw new Error("Invalid simulated displacement");
      traceMm?.push(final);
      if (base) {
        const ground = motions.get(base);
        if (!ground) throw new Error("Base is not simulated");
        finalBaseTilt = axis.setFromMatrixColumn(ground, 2).angleTo(up);
        if (!Number.isFinite(finalBaseTilt)) throw new Error("Invalid base tilt");
        if (finalBaseTilt > maxBaseTilt) {
          maxBaseTilt = finalBaseTilt;
          maxBaseTiltStep = step;
        }
        if (pose) {
          const carrier = support ? motions.get(support) : null;
          if (carrier === undefined) throw new Error("Support is not simulated");
          pose.sample(motion, ground, carrier, step >= steps);
          if (support && !sim.supportedBy(target, support)) unsupportedSteps++;
          // The third column rotates the initial world Z axis, independent of yaw or translation.
          maxTilt = Math.max(maxTilt, axis.setFromMatrixColumn(motion, 2).angleTo(up));
          if (step >= steps) minHold = Math.min(minHold, final);
        }
      }
      if (step <= steps && final > peak) {
        peak = final;
        peakStep = step;
      }
    }
    const result = { peak_mm: peak, final_mm: final, peak_step: peakStep, mass_g: payload.massG };
    if (!pose)
      return {
        stepsRun,
        measurements: {
          ...result,
          base_tilt: base
            ? {
                max_deg: (maxBaseTilt * 180) / Math.PI,
                max_step: maxBaseTiltStep,
                final_deg: (finalBaseTilt * 180) / Math.PI,
              }
            : null,
        },
        excludedContacts: sim.excludedContacts,
        substeps: sim.substepsPerTick,
      };
    if (![minHold, maxTilt, maxBaseTilt].every(Number.isFinite))
      throw new Error("Invalid simulated hold");
    return {
      stepsRun,
      excludedContacts: sim.excludedContacts,
      substeps: sim.substepsPerTick,
      measurements: {
        ...result,
        ...pose.result(),
        unsupported_steps: support ? unsupportedSteps : null,
        min_hold_mm: minHold,
        max_tilt_deg: (maxTilt * 180) / Math.PI,
        max_base_tilt_deg: (maxBaseTilt * 180) / Math.PI,
      },
    };
  } finally {
    sim.free();
  }
}

/** Keep extrema on both sides of the lift deadline. Index zero is the initial pose. */
export function sampleRise(rise: readonly number[], deadline: number) {
  const end = rise.length - 1;
  const indices = new Set([0, deadline, end]);
  for (const [start, stop] of [
    [0, deadline],
    [deadline, end],
  ] as const) {
    const width = Math.ceil((stop - start) / 24);
    for (let i = start + 1; i <= stop; i += width) {
      let low = i;
      let high = i;
      for (let j = i + 1; j <= stop && j < i + width; j++) {
        if (rise[j]! < rise[low]!) low = j;
        if (rise[j]! > rise[high]!) high = j;
      }
      indices.add(low);
      indices.add(high);
    }
  }
  return [...indices].sort((a, b) => a - b).map((step) => [step, rise[step]!] as const);
}

/**
 * Answers one `alberti.lift` request, saying exactly what it ran. Anything it cannot run as asked
 * (another protocol, step rate, units or frame, or model bytes other than the ones named) is refused.
 */
export async function answer(
  request: unknown,
  read: (path: string) => Promise<ArrayBuffer>,
  trace = false,
) {
  if (!isRecord(request) || request.protocol !== protocol.protocol)
    throw new Error(`Unsupported protocol, this worker answers ${protocol.protocol}`);
  const { model, units, frame, sampling, scenario } = fields(
    request,
    ["protocol", "model", "units", "frame", "sampling", "scenario"],
    "a request",
  );
  const unitsGiven = fields(units, Object.keys(UNITS), "units");
  if (Object.entries(UNITS).some(([quantity, unit]) => unitsGiven[quantity] !== unit))
    throw new Error("Unsupported units, this worker answers in mm, g, deg and s");
  if (frame !== FRAME) throw new Error(`Unsupported frame, this worker answers in ${FRAME}`);
  const {
    step_hz: stepHz,
    steps,
    hold_steps: holdSteps,
  } = fields(sampling, ["step_hz", "steps", "hold_steps"], "sampling");
  if (stepHz !== 240 && stepHz !== 480) throw new Error("Unsupported step rate");
  if (typeof steps !== "number" || typeof holdSteps !== "number")
    throw new Error("Invalid step counts");
  const { kind, piece } = fields(scenario, ["kind", "piece"], "a scenario");
  const baseKind = holdSteps > 0 ? "hold" : "lift";
  const configured = kind === "configured_" + baseKind;
  if (typeof piece !== "string" || (!configured && kind !== baseKind))
    throw new Error("Unsupported scenario, expected a lift, or a hold with hold steps");
  const { path, sha256: expected } = fields(model, ["path", "sha256"], "a model");
  if (typeof path !== "string") throw new Error("Invalid model path");
  const glb = await read(path);
  const sha256 = Array.from(new Uint8Array(await crypto.subtle.digest("SHA-256", glb)), (byte) =>
    byte.toString(16).padStart(2, "0"),
  ).join("");
  if (sha256 !== expected) throw new Error("Model bytes do not match the requested sha256");
  const decoded = await readModel(glb);
  const bounds: Record<string, number> = {};
  for (const { id, bearing: b } of decoded.joints) {
    if (!b) continue;
    const { tiltDeg, runoutMm } = clearanceBounds(b.radial_clearance_mm, b.span_mm, b.overhang_mm);
    bounds[`bearing.${id}.max_tilt_deg`] = tiltDeg;
    bounds[`bearing.${id}.max_runout_mm`] = runoutMm;
  }
  const rise = trace ? [0] : undefined;
  const { stepsRun, measurements, substeps, excludedContacts } = await measureLift(
    decoded,
    piece,
    steps,
    holdSteps,
    { stepHz },
    rise,
    configured,
  );
  // A tipping base can give the same peak at two rates while remaining
  // sensitive to constraint convergence. Vary passes at fixed time steps.
  if (!decoded.mounted && hasDrivenChain(decoded.joints)) {
    for (const solverIterations of [4, 16] as const) {
      const trial = await measureLift(
        decoded,
        piece,
        steps,
        holdSteps,
        { stepHz, solverIterations },
        undefined,
        configured,
      );
      const sample = trial.measurements;
      bounds[`height_pgs_${solverIterations}_mm`] =
        "min_hold_mm" in sample ? sample.min_hold_mm : sample.peak_mm;
    }
  }
  const rapier = await loadRapier();
  return {
    protocol: protocol.protocol,
    model: { sha256 },
    units: UNITS,
    frame: FRAME,
    sampling: { step_hz: stepHz, steps, hold_steps: holdSteps, steps_run: stepsRun },
    scenario: { kind, piece },
    solver: {
      excluded_contacts: excludedContacts,
      name: "rapier3d-compat",
      version: rapier.version(),
      node: process.version,
      // oxlint-disable-next-line t3code/no-global-process-runtime -- a standalone worker outside Effect reports the host it ran on.
      platform: `${process.platform}-${process.arch}`,
      parameters: { ...SOLVER_PARAMETERS, ...bounds, substeps_per_tick: substeps },
    },
    measurements,
    ...(rise && { rise_samples_mm: sampleRise(rise, steps) }),
  };
}

if (import.meta.main) {
  let input = "";
  process.stdin.setEncoding("utf8");
  for await (const chunk of process.stdin) input += chunk;
  const response = await answer(
    JSON.parse(input),
    async (path) => (await NodeFS.openAsBlob(path)).arrayBuffer(),
    process.argv.includes("--trace"),
  );
  process.stdout.write(JSON.stringify(response) + "\n");
}
