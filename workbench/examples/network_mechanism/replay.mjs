// Run the same forward and reverse commands on each built revision, including failed builds.
import * as NodeCrypto from "node:crypto";
import * as NodeFS from "node:fs";
import * as NodePath from "node:path";
import { readModel } from "../../../packages/workbench-viewer/src/lift.ts";
import { loadRapier, STEP_S } from "../../../packages/workbench-viewer/src/physics.ts";
import { createPreview } from "../../../packages/workbench-viewer/src/preview.ts";
import { travelTrace } from "../../../packages/workbench-viewer/src/travelControl.ts";

const folders = process.argv.slice(2);
const dropEncoder = folders[0] === "--drop-encoder";
if (dropEncoder) folders.shift();
if (!folders.length) throw Error("Supply one or more built lift-and-crank design folders");
const rapier = await loadRapier();
const hz = Math.round(1 / STEP_S);

function stroke(sim, direction, seconds, previousTurns) {
  const previousCutoff = sim.state().travelControl?.cutoff;
  sim.setDirection(direction);
  let stop;
  let cutoffPosition;
  let drift = 0;
  let poweredAfterCutoff = false;
  const samples = [];
  let maxTrackingError = 0;
  for (let tick = 1; tick <= seconds * hz; tick++) {
    sim.advance(STEP_S);
    const state = sim.state();
    const lift = state.jointPositions.get("lift");
    const crank = state.jointPositions.get("crank_turn");
    const poses = sim.motions();
    const block = poses.get("weight").elements[14];
    const handle = poses.get("handle").elements;
    // Count crossings from consecutive rendered poses independently of
    // the solver's joint angle. At 180 rpm the crank moves < 3 degrees per tick.
    const turns = Math.atan2(handle[1], handle[0]) / (2 * Math.PI);
    const unwrapped = turns + Math.round(previousTurns - turns);
    previousTurns = unwrapped;
    maxTrackingError = Math.max(
      maxTrackingError,
      Math.abs(block - lift),
      Math.abs(unwrapped * 8 - block),
      Math.abs(crank / 45 - lift),
    );
    if (![maxTrackingError, state.inputRpm, state.inputTorqueNmm].every(Number.isFinite))
      throw Error(`Invalid lift or crank reading at tick ${tick}`);
    const firstStop = state.stalled && !stop;
    const cutoff = state.travelControl?.cutoff;
    const firstCutoff = cutoff && cutoffPosition === undefined;
    if (cutoff) {
      cutoffPosition ??= block;
      drift = Math.max(drift, Math.abs(block - cutoffPosition));
      poweredAfterCutoff ||= state.inputTorqueNmm !== 0;
    }
    if (tick % Math.round(hz / 20) && !firstStop && !firstCutoff && tick !== seconds * hz) continue;
    const row = {
      seconds: tick * STEP_S,
      lift_mm: block,
      crank_turns: unwrapped,
      input_rpm: state.inputRpm,
      input_torque_n_mm: state.inputTorqueNmm,
      stalled: state.stalled,
      cause: state.reaction?.cause,
      pieces: state.reaction?.pieces,
      control_status: state.travelControl?.status,
    };
    if (firstStop) stop = row;
    samples.push(row);
  }
  const end = samples.at(-1);
  const target = direction === 1 ? 24 : 0;
  const control = sim.state().travelControl;
  return {
    target_mm: target,
    end_error_mm: target - end.lift_mm,
    max_tracking_error_mm: maxTrackingError,
    first_stall: stop ?? null,
    travel_control: travelTrace(control),
    ...(control?.cutoff && {
      request_blocked: control.cutoff === previousCutoff,
      max_unpowered_travel_mm: drift,
      powered_after_cutoff: poweredAfterCutoff,
    }),
    samples,
  };
}

async function replay(folder) {
  const build = NodePath.join(folder, "build");
  const bytes = NodeFS.readFileSync(NodePath.join(build, "model.glb"));
  const report = JSON.parse(NodeFS.readFileSync(NodePath.join(build, "report.json"), "utf8"));
  if (NodeCrypto.createHash("sha256").update(bytes).digest("hex") !== report.model_sha256)
    throw Error(`Model and report disagree in ${folder}. Rebuild the design.`);
  const model = await readModel(Uint8Array.from(bytes).buffer);
  const lift = model.joints.find((joint) => joint.id === "lift" && joint.kind === "slide");
  const crank = model.joints.find((joint) => joint.id === "crank_turn" && joint.kind === "hinge");
  if (
    !model.gearTrain?.couplings ||
    !lift?.moves.includes("weight") ||
    !crank?.moves.includes("handle")
  )
    throw Error(`Expected the coupled lift and crank in ${folder}`);
  if (dropEncoder && !model.gearTrain.travel_control)
    throw Error("Encoder loss requires travel_control");
  const sim = createPreview(rapier, {
    ...model,
    positions: new Map(),
    travelEncoder: dropEncoder ? (mm, tick) => (tick === 30 ? null : mm) : undefined,
  });
  try {
    const mass = model.pieces
      .filter((p) => lift.moves.includes(p.id))
      .reduce((g, p) => g + p.massG, 0);
    const raise = stroke(sim, 1, 4, 0);
    const lower = stroke(sim, -1, 3, raise.samples.at(-1).crank_turns);
    return {
      folder,
      verdict: report.verdict,
      model_sha256: report.model_sha256,
      requirements_sha256: report.requirements_sha256,
      moving_mass_g: mass,
      step_hz: hz,
      substeps_per_tick: sim.substepsPerTick,
      travel_control: model.gearTrain.travel_control,
      dropped_encoder_tick: dropEncoder ? 30 : undefined,
      raise,
      lower,
    };
  } finally {
    sim.free();
  }
}

const runs = [];
for (const folder of folders) runs.push(await replay(folder));
if (new Set(runs.map((run) => run.requirements_sha256)).size !== 1)
  throw Error("The revisions use different requirements");
process.stdout.write(JSON.stringify({ engineering_verification: false, runs }, null, 2) + "\n");
