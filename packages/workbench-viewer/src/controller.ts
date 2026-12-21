import { type Joint, turnsFreely, stopsWhereDesigned, heldInPlace } from "./joints.ts";

function record(input: unknown, keys: string): Record<string, unknown> {
  if (
    !input ||
    typeof input !== "object" ||
    Array.isArray(input) ||
    JSON.stringify(Object.keys(input).sort()) !== JSON.stringify(keys.split(" "))
  )
    throw new Error("Expected fields " + keys);
  return input as Record<string, unknown>;
}

function integer(x: unknown, min: number, max: number): x is number {
  return typeof x === "number" && Number.isInteger(x) && x >= min && x <= max;
}

export type Sensor =
  | { measurement: "contact"; piece: string; other: string; unit: "binary" }
  | { measurement: "limit"; joint: string; side: "low" | "high"; margin: number; unit: "binary" }
  | {
      joint: string;
      measurement: "position" | "velocity";
      unit: "deg" | "mm" | "deg/s" | "mm/s";
    };

export interface ControlSample {
  tick: number;
  state: number;
  target: number;
  position: number;
  joint: string;
  feedback: Sensor & { value: number };
  power?: {
    requested_a: number;
    current_a: number;
    supply_a: number;
    limited: boolean;
    overload: boolean;
    peak_requested_supply_a: number;
    jam_current_bound?: boolean;
    jam_current_bound_seen?: boolean;
    battery?: {
      soc: number;
      open_circuit_v: number;
      terminal_v: number;
      cutoff: "empty" | "undervoltage" | null;
    };
    thermal?: { temperature_c: number; copper_loss_w: number; shutdown: boolean };
  };
}

type Model = { pieces: readonly { id: string }[]; joints: readonly Joint[] };

function readSensor(
  model: Model,
  raw: unknown,
  when: string,
  value: number,
  index: number,
): Sensor {
  const mode = raw && typeof raw === "object" && "measurement" in raw ? raw.measurement : undefined;
  const invalid = () => new Error("Invalid sensor in state " + index);
  if (mode === "contact" || mode === "limit") {
    if (!((when === "at_least" && value === 1) || (when === "at_most" && value === 0)))
      throw invalid();
  }
  if (mode === "contact") {
    const { piece, other } = record(raw, "measurement other piece");
    if (
      typeof piece !== "string" ||
      typeof other !== "string" ||
      !piece ||
      !other ||
      piece === other ||
      !model.pieces.some((p) => p.id === piece) ||
      !model.pieces.some((p) => p.id === other)
    )
      throw invalid();
    return { measurement: mode, piece, other, unit: "binary" };
  }
  const source = record(
    raw,
    mode === "limit" ? "joint margin measurement side" : "joint measurement",
  );
  const measured = model.joints.find((j) => j.id === source.joint);
  if (!measured || heldInPlace(measured)) throw invalid();
  const [low, high] = measured.range;
  if (mode === "limit") {
    const { side, margin } = source;
    if (
      turnsFreely(measured) ||
      !stopsWhereDesigned(measured) ||
      (side !== "low" && side !== "high") ||
      typeof margin !== "number" ||
      !Number.isFinite(margin) ||
      margin < 0 ||
      margin >= high - low
    )
      throw invalid();
    return { measurement: mode, joint: measured.id, side, margin, unit: "binary" };
  }
  if (mode === "velocity")
    return {
      measurement: mode,
      joint: measured.id,
      unit: measured.kind === "hinge" ? "deg/s" : "mm/s",
    };
  if (
    mode !== "position" ||
    turnsFreely(measured) ||
    !stopsWhereDesigned(measured) ||
    (when !== "after_ticks" && (value < low || value > high))
  )
    throw invalid();
  return { measurement: mode, joint: measured.id, unit: measured.kind === "hinge" ? "deg" : "mm" };
}

export function createControllers(
  model: Model,
  inputs?: { simulation_controller?: unknown; simulation_controllers?: unknown },
) {
  const single = inputs?.simulation_controller;
  const multiple = inputs?.simulation_controllers;
  if (single !== undefined && multiple !== undefined)
    throw new Error("Choose one controller format");
  const programs: unknown =
    multiple !== undefined ? multiple : single === undefined ? [] : [single];
  if (
    !Array.isArray(programs) ||
    programs.length > 64 ||
    (multiple !== undefined && !programs.length)
  )
    throw new Error("Expected 1-64 controllers");
  const controls = new Map<string, ReturnType<typeof createController>>();
  for (const program of programs) {
    const control = createController(model, program);
    if (controls.has(control.jointId))
      throw new Error("Duplicate controller for " + control.jointId);
    controls.set(control.jointId, control);
  }
  return controls;
}

export function createController(model: Model, input: unknown) {
  const { version, box, joint, ticks, states } = record(input, "box joint states ticks version");
  if (
    version !== 1 ||
    !integer(ticks, 1, 3600) ||
    !Array.isArray(states) ||
    !integer(states.length, 1, 64)
  )
    throw new Error("Expected version 1, 1-3600 ticks and 1-64 states");
  if (typeof box !== "string" || !box || model.pieces.filter((p) => p.id === box).length !== 1)
    throw new Error("Expected one computer part in the build");
  const axis = model.joints.find((j) => j.id === joint);
  if (
    !axis ||
    heldInPlace(axis) ||
    !axis.drive ||
    !axis.speed ||
    !axis.effort ||
    turnsFreely(axis) ||
    axis.range[0] >= axis.range[1] ||
    !stopsWhereDesigned(axis) ||
    new Set(model.joints.map((j) => j.id)).size !== model.joints.length
  )
    throw new Error("Expected one rated position drive with finite stops matching the program");
  const [low, high] = axis.range;
  function inRange(n: unknown): n is number {
    return typeof n === "number" && Number.isFinite(n) && n >= low && n <= high;
  }
  const code = states.map((raw: unknown, i: number) => {
    const explicit = raw !== null && typeof raw === "object" && "sensor" in raw;
    const { target, when, value, next, sensor } = record(
      raw,
      explicit ? "next sensor target value when" : "next target value when",
    );
    if (
      typeof value !== "number" ||
      !Number.isFinite(value) ||
      !inRange(target) ||
      !integer(next, 0, states.length - 1) ||
      (when !== "after_ticks" && when !== "at_least" && when !== "at_most") ||
      (when === "after_ticks" && (explicit || !integer(value, 1, 3600)))
    )
      throw new Error("Invalid state " + i);
    const feedback = readSensor(
      model,
      explicit ? sensor : { joint: axis.id, measurement: "position" },
      when,
      value,
      i,
    );
    return { target, when, value, next, feedback };
  });
  let state = 0;
  let elapsed = 0;
  let remaining = ticks;
  return {
    box,
    jointId: axis.id,
    ticks,
    unit: axis.kind === "hinge" ? "deg" : "mm",
    state: () => state,
    target: () => code[state]!.target,
    sensor: () => code[state]!.feedback,
    advance(
      reading: number,
      comparePosition: (joint: string, reading: number, threshold: number) => number,
    ) {
      if (!Number.isFinite(reading)) throw new Error("Invalid sensor feedback");
      // Hold the last executed target after the final tick.
      if (remaining <= 1) return;
      remaining--;
      const op = code[state]!;
      elapsed++;
      const difference =
        op.when === "after_ticks"
          ? elapsed - op.value
          : op.feedback.measurement === "position"
            ? comparePosition(op.feedback.joint, reading, op.value)
            : reading - op.value;
      if (op.when === "at_most" ? difference <= 0 : difference >= 0) {
        state = op.next;
        elapsed = 0;
      }
    },
  };
}
