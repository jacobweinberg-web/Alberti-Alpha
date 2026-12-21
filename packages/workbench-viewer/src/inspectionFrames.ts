/// <reference types="node" />
import { readModel } from "./lift.ts";
import { createPreview } from "./preview.ts";
import { loadRapier, SOLVER_PARAMETERS, STEP_S } from "./physics.ts";
import { travelTrace } from "./travelControl.ts";
import type { ShaftReading } from "./inputShaft.ts";
import { networkLayout } from "./shaftNetwork.ts";
import type { GearTrain } from "./gearTrain.ts";
import type { Joint } from "./joints.ts";

/** Static virtual work at the onset of motion. Positive values resist the requested direction.
 * Do not attribute drive faults on paths whose loads vary with contact or shaft angle. */
export function breakaway(
  train: GearTrain,
  joints: readonly Joint[],
  pieces: readonly { id: string; massG?: number | null; contact?: boolean }[],
) {
  if (
    !train.travel_control ||
    !train.couplings ||
    train.input_shaft ||
    train.linkages?.length ||
    train.obstruction ||
    train.branches?.some((b) => b.engaged) ||
    pieces.some((p) => p.contact)
  )
    return;
  const nodes = networkLayout(train);
  if (!nodes) return;
  const loads = nodes.map(() => ({ gravity: 0, friction: 0 }));
  const dry: Record<string, number> = {};
  let slideSign = 0;
  for (const c of train.couplings) {
    const i = nodes.findIndex((n) => n.shaft.id === c.shaft);
    const joint = joints.find((j) => j.id === c.joint);
    if (i < 0 || !joint) return;
    const k = nodes[i]!.shaft.ratio * c.travel_per_rad;
    if (c.joint === train.travel_control.joint) slideSign = Math.sign(k);
    if (joint.kind === "slide") {
      const grams = joint.moves.reduce(
        (m, id) => m + (pieces.find((p) => p.id === id)?.massG ?? NaN),
        0,
      );
      // g × m/s² × m/rad gives N mm at the input, before transmission losses.
      loads[i]!.gravity += grams * SOLVER_PARAMETERS.gravity_m_s2 * joint.axis[2] * k;
    } else if (Math.abs(joint.axis[2]) !== 1) return;
    const friction = (joint.friction ?? 0) * Math.abs(k) * (joint.kind === "slide" ? 1000 : 1);
    loads[i]!.friction += friction;
    if (friction) dry[joint.id] = friction;
  }
  const demand = (sign: number, withFriction: boolean) => {
    const terms = loads.map((l) => sign * l.gravity + (withFriction ? l.friction : 0));
    // Resolve each branch before crossing the next lossy stage. A descending
    // load can drive a sibling, so reflected torques do not all divide by η.
    for (let i = nodes.length - 1; i > 0; --i) {
      const t = terms[i]!;
      terms[nodes[i]!.parent]! += t > 0 ? t / train.efficiency : t * train.efficiency;
    }
    return terms[0]!;
  };
  const free = demand(1, false),
    forward = demand(1, true),
    reverse = demand(-1, true);
  const reverseFree = demand(-1, false);
  if (!slideSign || ![free, forward, reverse, reverseFree].every(Number.isFinite)) return;
  return {
    slide_sign: slideSign,
    stall_n_mm: train.torque_n_mm,
    frictionless_n_mm: free,
    reverse_frictionless_n_mm: reverseFree,
    forward_n_mm: forward,
    reverse_n_mm: reverse,
    joint_drag_before_losses_n_mm: dry,
  };
}

function material(s: ShaftReading) {
  return {
    broken: s.broken,
    broken_at_s: s.brokenAtS,
    failure_mode: s.failureMode,
    damage: s.damage,
  };
}

// This worker takes only the built GLB on stdin. Its playback is independent of scored trials.
if (import.meta.main) {
  const chunks: Uint8Array[] = [];
  for await (const chunk of process.stdin) chunks.push(chunk);
  const model = await readModel(Uint8Array.from(Buffer.concat(chunks)).buffer);
  const simulation = createPreview(await loadRapier(), { ...model, positions: new Map() });
  try {
    const roundTrip = process.argv[2] === "--round-trip";
    const forward = roundTrip || process.argv[2] === "--forward";
    if (forward) {
      if (!model.gearTrain || !("setDirection" in simulation))
        throw new Error("Missing transmission drive");
      simulation.setDirection(1);
    }
    const frames = [];
    const budget =
      forward && model.gearTrain
        ? breakaway(model.gearTrain, model.joints, model.pieces)
        : undefined;
    let cutoff:
      | { tick: number; input_rpm: number; position_mm: number | null; direction: number }
      | undefined;
    let direction = 1;
    let tick = 0;
    const times = process.argv.slice(forward ? 3 : 2).map(Number);
    if (times.length > 5 || times.some((t) => !(t > 0 && t <= 60)))
      throw new Error("Invalid inspection times");
    if (
      roundTrip &&
      (!model.gearTrain?.travel_control || times.length !== 2 || times[1]! <= times[0]!)
    )
      throw new Error("Expected a controlled slide and two successive deadlines");
    for (const seconds of times.length ? times : [0.25, 0.5, 1]) {
      // Never reset or reverse into a fault. A short outward stroke remains unresolved.
      if (roundTrip && frames.length && "setDirection" in simulation && "state" in simulation) {
        if (simulation.state().travelControl?.status === "arrived") {
          simulation.setDirection(-1);
          direction = -1;
        }
      }
      while (tick < Math.round(seconds / STEP_S)) {
        simulation.advance(STEP_S);
        tick++;
        if (
          model.gearTrain?.travel_control &&
          tick % Math.round(1 / STEP_S / 60) === 0 &&
          "state" in simulation
        ) {
          const reading = simulation.state();
          const control = reading.travelControl;
          if (control?.cutoff && control.cutoff.tick !== cutoff?.tick) {
            cutoff = {
              tick: control.cutoff.tick,
              direction,
              input_rpm: reading.inputRpm,
              position_mm: control.positionMm,
            };
          }
        }
      }
      const transforms = Object.fromEntries(
        Array.from(simulation.motions(), ([id, matrix]) => [id, matrix.toArray()]),
      );
      const state = forward && "state" in simulation ? simulation.state() : undefined;
      const transmission = state && {
        shaft_rpm: Object.fromEntries(state.shaftRpm),
        input_torque_n_mm: state.inputTorqueNmm,
        travel_control: travelTrace(state.travelControl),
        breakaway: budget,
        cutoff_motion: state.travelControl?.cutoff ? cutoff : undefined,
        joint_positions:
          state.jointPositions &&
          Object.fromEntries(
            model.joints.map(({ id, kind }) => [
              id,
              { position: state.jointPositions!.get(id), unit: kind === "slide" ? "mm" : "deg" },
            ]),
          ),
        reaction_at_input: state.reaction && {
          cause: state.reaction.cause,
          pieces: state.reaction.pieces,
          min_n_mm: state.reaction.minNmm,
          max_n_mm: state.reaction.maxNmm,
        },
        stalled: state.stalled,
        disconnected: [...(state.disconnected ?? [])],
        input_shaft: state.shaft && material(state.shaft),
        spans: Object.fromEntries(
          Array.from(state.spans ?? [], ([id, span]) => [id, material(span)]),
        ),
        branches: Object.fromEntries(
          Array.from(state.branches ?? [], ([id, b]) => [
            id,
            { engaged: b.engaged, jammed: b.jammed, load_n_mm: b.loadNmm, rpm: b.rpm },
          ]),
        ),
      };
      frames.push({ seconds: tick * STEP_S, transforms, transmission });
    }
    process.stdout.write(JSON.stringify(frames));
  } finally {
    if ("free" in simulation) simulation.free();
  }
}
