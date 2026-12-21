import { BoxGeometry, Vector3 } from "three";
import { readJoints } from "./joints.ts";
import { createSimulation, loadRapier, type PhysicsPiece } from "./physics.ts";

function block(
  id: string,
  x: number,
  z: number,
  width: number,
  height: number,
  massG: number,
): PhysicsPiece {
  const box = new BoxGeometry(width, 10, height).translate(x, 0, z).toNonIndexed();
  return {
    id,
    massG,
    centerOfMassMm: [x, 0, z],
    triangles: Float32Array.from(box.getAttribute("position").array),
  };
}

const rad = Math.PI / 180;

export async function mechanisms(stepHz: 120 | 240 | 480 | 960, solverIterations: 4 | 8 | 16) {
  const rapier = await loadRapier();
  const rows: {
    name: string;
    quantity: string;
    value: number;
    reference: number | null;
    tolerance: number;
  }[] = [];
  const dt = 1 / stepHz;
  function run(
    pieces: PhysicsPiece[],
    definitions: Record<string, unknown>[],
    seconds: number,
    sample: (sim: ReturnType<typeof createSimulation>, tick: number) => void,
    positions = new Map<string, number>(),
  ) {
    const joints = readJoints({ joints: definitions });
    if (joints.length !== definitions.length) throw new Error("Invalid benchmark joint");
    const sim = createSimulation(
      rapier,
      {
        pieces: [block("base", 0, -500, 30, 10, 100), ...pieces],
        joints,
        mounted: true,
        benchSweep: true,
        positions,
        holdAtEnd: true,
      },
      { stepHz, solverIterations },
    );
    try {
      sample(sim, 0);
      for (let tick = 1; tick <= seconds * stepHz; tick++) {
        sim.advance(dt);
        sample(sim, tick);
      }
    } finally {
      sim.free();
    }
  }
  const pivot = { kind: "hinge", axis: [0, 1, 0], range: [-160, 160], hold: "free", damping: 0 };
  let initial = 0,
    drift = 0,
    angle = 0;
  run(
    [block("upper", 0, -100, 10, 180, 100), block("lower", 0, -300, 10, 180, 100)],
    [
      { ...pivot, id: "root", piece: "upper", moves: ["upper", "lower"], origin_mm: [0, 0, 0] },
      { ...pivot, id: "elbow", piece: "lower", moves: ["lower"], origin_mm: [0, 0, -200] },
    ],
    1,
    (sim, tick) => {
      const e = sim.energy().totalJ;
      if (tick === 0) initial = e;
      drift = Math.max(drift, Math.abs(e - initial));
      angle = (sim.position("elbow") ?? Number.NaN) * rad;
    },
    new Map([["root", 45]]),
  );
  rows.push(
    {
      name: "double_pendulum",
      quantity: "peak_energy_drift_J",
      value: drift,
      reference: 0,
      tolerance: 0.003,
    },
    {
      name: "double_pendulum",
      quantity: "elbow_at_1s_rad",
      value: angle,
      reference: null,
      tolerance: 0.02,
    },
  );

  // Gravity moments cancel at the pivot: 100 g at 100 mm against 200 g at 50 mm.
  let tilt = 0;
  run(
    [block("arm", 100, 0, 20, 10, 100), block("weight", -50, 0, 20, 10, 200)],
    [{ ...pivot, id: "balance", origin_mm: [0, 0, 0], piece: "arm", moves: ["arm", "weight"] }],
    1,
    (sim) => {
      tilt = Math.max(tilt, Math.abs(sim.position("balance") ?? Number.NaN) * rad);
    },
  );
  rows.push({
    name: "counterbalanced_arm",
    quantity: "peak_rotation_rad",
    value: tilt,
    reference: 0,
    tolerance: 0.001,
  });

  const servo = {
    kind: "hinge",
    axis: [0, 0, 1],
    range: [0, 45],
    drive: "servo",
    effort: 100,
    speed: 90,
  };
  let tip = 0;
  run(
    [block("upper", 50, 0, 90, 10, 50), block("lower", 150, 0, 90, 10, 50)],
    [
      { ...servo, id: "root", piece: "upper", moves: ["upper", "lower"], origin_mm: [0, 0, 0] },
      { ...servo, id: "elbow", piece: "lower", moves: ["lower"], origin_mm: [100, 0, 0] },
    ],
    1.5,
    (sim, tick) => {
      if (tick === 1.5 * stepHz)
        tip = new Vector3(200, 0, 0).applyMatrix4(sim.motions().get("lower")!).y / 1000;
    },
  );
  rows.push({
    name: "two_link_arm",
    quantity: "tip_y_m",
    value: tip,
    reference: 0.1 * (Math.SQRT1_2 + 1),
    tolerance: 0.001,
  });

  // Ideal 4:1 reducer fed by a 25 N mm, 360 deg/s motor. A 50 N mm
  // resisting torque puts its output halfway along the linear drive curve.
  const ratio = 4;
  let start = 0,
    finish = 0;
  run(
    [block("shaft", 50, 0, 40, 10, 200)],
    [
      {
        ...servo,
        id: "reducer",
        piece: "shaft",
        moves: ["shaft"],
        origin_mm: [0, 0, 0],
        range: [0, 120],
        effort: 25 * ratio,
        speed: 360 / ratio,
        friction: 50,
      },
    ],
    1,
    (sim, tick) => {
      if (tick === stepHz / 2) start = sim.position("reducer") ?? NaN;
      if (tick === stepHz) finish = sim.position("reducer") ?? NaN;
    },
  );
  rows.push({
    name: "ideal_reduction",
    quantity: "loaded_output_rad_s",
    value: (finish - start) * 2 * rad,
    reference: Math.PI / 4,
    tolerance: 0.005,
  });

  // The drive law consumes output ratings. No gear mesh or rotor dynamics are simulated.
  let engaged = Number.NaN;
  run(
    [block("pointer", 50, 0, 90, 10, 50)],
    [
      {
        ...servo,
        id: "output",
        piece: "pointer",
        moves: ["pointer"],
        origin_mm: [0, 0, 0],
        backlash: 9,
      },
    ],
    0.25,
    (sim, tick) => {
      if (!Number.isFinite(engaged) && (sim.position("output") ?? Number.NaN) > 0)
        engaged = (tick - 1) * dt;
    },
  );
  rows.push({
    name: "backlash",
    quantity: "first_engagement_s",
    value: engaged,
    reference: 4.5 / 90,
    tolerance: 1 / 120,
  });

  let separation = 0,
    travel = 0;
  const load = { ...block("load", 0, 15, 10, 20, 50), contact: true };
  run(
    [block("tray", 0, 0, 50, 10, 50), load],
    [
      {
        kind: "slide",
        id: "lift",
        piece: "tray",
        moves: ["tray", "load"],
        origin_mm: [0, 0, 0],
        axis: [0, 0, 1],
        range: [0, 300],
        drive: "linear",
        speed: 200,
        effort: 1.962,
      },
    ],
    1,
    (sim, tick) => {
      const motions = sim.motions();
      const actual = new Vector3(0, 0, 15).applyMatrix4(motions.get("load")!);
      const retained = new Vector3(0, 0, 15).applyMatrix4(motions.get("tray")!);
      const rise = actual.z - 15;
      separation = Math.max(separation, actual.distanceTo(retained) / 1000);
      if (tick === stepHz / 2) travel = -rise;
      if (tick === stepHz) travel += rise;
    },
  );
  // Half stall load on a 0.2 m/s linear drive yields 0.1 m/s terminal speed.
  rows.push(
    {
      name: "unsecured_payload",
      quantity: "max_support_slip_m",
      value: separation,
      reference: 0,
      tolerance: 0.0005,
    },
    {
      name: "unsecured_payload",
      quantity: "steady_speed_m_s",
      value: travel / 500,
      reference: 0.1,
      tolerance: 0.003,
    },
  );
  return rows;
}
