/// <reference types="node" />
// @effect-diagnostics-next-line nodeBuiltinImport:off -- Local CLI reads a compiled model and a data-only program.
import * as NodeFS from "node:fs";
import { readModel } from "./lift.ts";
import { createControllers, type ControlSample } from "./controller.ts";
import { createPreview } from "./preview.ts";
import { loadRapier, STEP_S } from "./physics.ts";

type Model = Awaited<ReturnType<typeof readModel>>;

type PowerSummary = {
  through_tick: number;
  first_shutdown_tick: number | null;
  final: NonNullable<ControlSample["power"]>;
};

export async function runPrograms(model: Model, input?: unknown) {
  const inputs =
    input === undefined
      ? model.inputs
      : {
          ...model.inputs,
          simulation_controller: Array.isArray(input) ? undefined : input,
          simulation_controllers: Array.isArray(input) ? input : undefined,
        };
  const controllers = createControllers(model, inputs);
  if (!controllers.size) throw new Error("No controller program");
  const runs = Array.from(controllers.values(), ({ box, jointId, unit, ticks }) => ({
    version: 1,
    box,
    joint: jointId,
    unit,
    ticks,
    tick_s: 4 * STEP_S,
    engineering_verification: false,
    trace: [] as ControlSample[],
    power_summary: undefined as PowerSummary | undefined,
  }));
  const byJoint = new Map(runs.map((run) => [run.joint, run]));
  const sim = createPreview(await loadRapier(), {
    ...model,
    inputs: inputs ?? {},
    positions: new Map(),
    onControlSample: (sample) => byJoint.get(sample.joint)!.trace.push(sample),
    onPowerSample(joint, tick, power) {
      const run = byJoint.get(joint)!;
      run.power_summary = {
        through_tick: tick,
        first_shutdown_tick:
          run.power_summary?.first_shutdown_tick ?? (power.thermal?.shutdown ? tick : null),
        final: power,
      };
    },
  });
  try {
    if (!("energy" in sim)) throw new Error("Expected a controlled mechanism");
    const ticks = Math.max(...runs.map((run) => run.ticks));
    for (let tick = 1; tick <= ticks; tick++) {
      sim.advance(4 * STEP_S);
      if (!Number.isFinite(sim.energy().totalJ))
        throw new Error("Invalid simulation at tick " + tick);
    }
    return runs;
  } finally {
    if ("free" in sim) sim.free();
  }
}

export async function runComputer(model: Model, input: unknown) {
  if (Array.isArray(input)) throw new Error("Expected one controller");
  return (await runPrograms(model, input))[0]!;
}

if (import.meta.main) {
  const [glb, file] = process.argv.slice(2);
  if (!glb) throw new Error("Usage: computer.ts model.glb [program.json]");
  const program = file ? NodeFS.readFileSync(file, "utf8") : undefined;
  if (program && program.length > 32768) throw new Error("Program too large");
  const model = await readModel(new Uint8Array(NodeFS.readFileSync(glb)).buffer);
  const runs = await runPrograms(model, program === undefined ? undefined : JSON.parse(program));
  process.stdout.write(JSON.stringify(runs.length === 1 ? runs[0] : runs, null, 2) + "\n");
}
