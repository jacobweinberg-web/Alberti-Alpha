import { describe, expect, it } from "vite-plus/test";

import { createSupply } from "./supply.ts";
import { runComputer, runPrograms } from "./computer.ts";
import { readJoints } from "./joints.ts";
import { answer, measureLift, sampleRise } from "./lift.ts";
import { createSimulation, loadRapier, type PhysicsPiece } from "./physics.ts";

type Vec = readonly [number, number, number];

function block(id: string, min: Vec, max: Vec, massG: number): PhysicsPiece {
  const corner = (index: number) =>
    [0, 1, 2].map((axis) => ((index >> axis) & 1 ? max : min)[axis] ?? 0);
  const quads = [
    [0, 2, 3, 1],
    [4, 5, 7, 6],
    [0, 1, 5, 4],
    [2, 6, 7, 3],
    [0, 4, 6, 2],
    [1, 3, 7, 5],
  ];
  const triangles = quads.flatMap(([a = 0, b = 0, c = 0, d = 0]) =>
    [a, b, c, a, c, d].flatMap(corner),
  );
  const center = [0, 1, 2].map((axis) => ((min[axis] ?? 0) + (max[axis] ?? 0)) / 2);
  return {
    id,
    triangles: Float32Array.from(triangles),
    massG,
    centerOfMassMm: [center[0] ?? 0, center[1] ?? 0, center[2] ?? 0],
  };
}

// An arm sticking out level along +y from a hinge on +x, so turning it lifts its centre 30 mm.
const pieces = [
  block("base", [-10, -10, -80], [10, 10, -5], 500),
  block("arm", [-5, 0, -2], [5, 60, 2], 50),
];
const servo = (range: readonly [number, number]) =>
  readJoints({
    joints: [
      {
        id: "shoulder",
        kind: "hinge",
        piece: "arm",
        moves: ["arm"],
        origin_mm: [0, 0, 0],
        axis: [1, 0, 0],
        range,
        drive: "servo",
        speed: 180,
        effort: 500,
      },
    ],
  });

it.each(["slide", "hinge"] as const)(
  "holds and releases a free-falling %s under a load on either body",
  async (kind) => {
    const rapier = await loadRapier();
    const slide = kind === "slide";
    // The base has three times the mass and axial inertia. Both pushes
    // require the same brake effort, 3 N on the slide or 0.03 N mm on the hinge.
    for (const piece of ["arm", "base"]) {
      const effort = piece === "arm" ? 4 : 12;
      const inputs = slide
        ? { simulation_forces: [{ piece, force_n: [0, 0, effort], duration_s: 0.05 }] }
        : { simulation_torques: [{ piece, torque_n_mm: [0, 0, effort / 100], duration_s: 0.05 }] };
      for (const holds of [true, false])
        for (const connected of [false, true]) {
          const joints = readJoints({
            joints: [
              {
                id: "joint",
                piece: "arm",
                moves: ["arm"],
                kind,
                origin_mm: [0, 0, 0],
                axis: [0, 0, 1],
                range: [-100, 100],
                hold: "free",
                ...(connected ? { drive: "motor", speed: 100, effort: 5 } : {}),
                friction: (slide ? 3 : 0.03) * (holds ? 1.01 : 0.75),
              },
            ],
          });
          const sim = createSimulation(rapier, {
            joints,
            inputs: connected
              ? {
                  ...inputs,
                  simulation_controller: {
                    version: 1,
                    box: "base",
                    joint: "joint",
                    ticks: 3,
                    states: [{ target: 50, when: "after_ticks", value: 3, next: 0 }],
                  },
                  simulation_power: {
                    max_current_a: 4,
                    battery: {
                      full_voltage_v: 5,
                      empty_voltage_v: 4,
                      internal_resistance_ohm: 0,
                      capacity_ah: 1,
                      initial_soc: 0,
                      cutoff_v: 3,
                    },
                    actuators: [
                      {
                        joint: "joint",
                        rated_voltage_v: 5,
                        idle_current_a: 0.1,
                        stall_current_a: 2,
                      },
                    ],
                  },
                }
              : inputs,
            mounted: false,
            positions: new Map(),
            pieces: [
              block("arm", [-5, -5, -5], [5, 5, 5], 100),
              block("base", [-5, -5, -45], [5, 5, -35], 300),
              { ...block("floor", [95, -5, -205], [105, 5, -195], 1), contact: true },
            ],
          });
          try {
            sim.advance(0.05);
            // A 25% shortfall gives 10 m/s² or 6 rad/s² of relative acceleration.
            const travel = sim.position("joint")! * (piece === "arm" ? 1 : -1);
            if (holds) expect(Math.abs(travel)).toBeLessThan(0.001);
            else expect(travel / (slide ? 12.5 : (0.0075 * 180) / Math.PI)).toBeCloseTo(1, 1);
          } finally {
            sim.free();
          }
        }
    }
  },
);

it.each([120, 240, 480, 960] as const)(
  "carries a slide through free fall and re-establishes support on a loose pedestal at %i Hz",
  async (stepHz) => {
    const rapier = await loadRapier();
    for (const gap of [0, 5]) {
      const sim = createSimulation(
        rapier,
        {
          pieces: [
            { ...block("pedestal", [-60, -60, -5 - gap], [60, 60, -gap], 500), contact: true },
            block("base", [-50, -50, 0], [50, 50, 10], 100),
            block("carriage", [-5, -5, 100], [5, 5, 110], 100),
          ],
          joints: readJoints({
            joints: [
              {
                id: "guide",
                piece: "carriage",
                moves: ["carriage"],
                kind: "slide",
                origin_mm: [0, 0, 0],
                axis: [0, 0, 1],
                range: [-90, 90],
                hold: "free",
                friction: 5,
              },
            ],
          }),
          mounted: false,
          positions: new Map(),
        },
        { stepHz },
      );
      try {
        sim.advance(0.025);
        if (gap) {
          expect(sim.motions().get("base")!.elements[14]).toBeCloseTo(-3.066, 0);
          expect(Math.abs(sim.position("guide")!)).toBeLessThan(0.001);
        }
        sim.advance(0.075);
        const seated = sim.position("guide")!;
        expect(sim.motions().get("base")!.elements[14]).toBeCloseTo(-gap, 1);
        // Impact can shift the carriage. At rest its weight is 0.981 N,
        // well within the 5 N brake. No sustained slip is possible.
        sim.advance(0.4);
        expect(Math.abs(sim.position("guide")! - seated)).toBeLessThan(0.05);
      } finally {
        sim.free();
      }
    }
  },
);

it("transmits compression through coincident pad edges without launching the stack", async () => {
  const sim = createSimulation(await loadRapier(), {
    pieces: [
      { ...block("lower", [-60, -60, -10], [60, 60, -5], 1000), contact: true },
      { ...block("upper", [-60, -60, -5], [60, 60, 0], 500), contact: true },
      block("foot", [-50, -50, 0], [50, 50, 10], 100),
      block("base", [-5, -5, 100], [5, 5, 110], 100),
    ],
    joints: readJoints({
      joints: [
        {
          id: "guide",
          piece: "foot",
          moves: ["foot"],
          kind: "slide",
          origin_mm: [0, 0, 0],
          axis: [0, 0, -1],
          range: [-90, 90],
          hold: "free",
          friction: 1.5,
        },
      ],
    }),
    mounted: false,
    positions: new Map(),
    inputs: {
      simulation_forces: [
        { piece: "foot", force_n: [0, 0, 0.4], duration_s: 0.05 },
        { piece: "base", force_n: [0, 0, 1.4], duration_s: 0.05 },
      ],
    },
  });
  try {
    // Total upward force is below the 1.962 N stack weight. Holding the
    // upper body takes only 1.4 - 0.981 N of the available brake force.
    for (let tick = 0; tick < 12; tick++) {
      sim.advance(1 / 240);
      for (const motion of sim.motions().values())
        expect(Math.abs(motion.elements[14])).toBeLessThan(0.05);
    }
  } finally {
    sim.free();
  }
});

it("translating a mounted lift and its floor preserves clearance and travel", async () => {
  const joints = readJoints({
    joints: [
      {
        id: "slide",
        kind: "slide",
        piece: "payload",
        moves: ["payload"],
        origin_mm: [0, 0, 0],
        axis: [0, 0, 1],
        range: [0, 100],
        drive: "linear",
        speed: 1000,
        effort: 100,
      },
    ],
  });
  const run = (z: number) =>
    measureLift(
      {
        mounted: true,
        joints,
        pieces: [
          block("base", [-5, -5, z], [5, 5, z + 10], 100),
          block("payload", [-5, -5, z + 300], [5, 5, z + 310], 100),
        ],
      },
      "payload",
      24,
    );
  const original = await run(0);
  expect(original.excludedContacts).toEqual([]);
  expect(original.measurements.peak_mm).toBeGreaterThan(20);
  for (const z of [-10, -55, 50]) {
    const shifted = await run(z);
    expect(shifted.excludedContacts).toEqual([]);
    expect(shifted.measurements.peak_mm).toBeCloseTo(original.measurements.peak_mm, 2);
  }
});

describe("computer box", () => {
  const model = { pieces, joints: servo([0, 90]), mounted: true };
  const program = {
    version: 1,
    box: "base",
    joint: "shoulder",
    ticks: 90,
    states: [
      { target: 70, when: "at_least", value: 45, next: 1 },
      { target: 70, when: "after_ticks", value: 5, next: 2 },
      { target: 5, when: "at_most", value: 10, next: 2 },
    ],
  };
  it("keeps the controller at 60 Hz across fractional force intervals", async () => {
    const ticks: number[] = [];
    const sim = createSimulation(await loadRapier(), {
      ...model,
      positions: new Map(),
      inputs: {
        simulation_controller: program,
        simulation_forces: [0.001, 0.0159, 0.017, 0.032].map((start_s) => ({
          piece: "arm",
          force_n: [0, 0, 0.2],
          start_s,
          duration_s: 0.001,
        })),
      },
      onControlSample: ({ tick }) => ticks.push(tick),
    });
    try {
      for (let step = 1; step <= 12; step++) {
        sim.advance(1 / 240);
        expect(ticks).toHaveLength(Math.floor(step / 4));
      }
      expect(ticks).toEqual([1, 2, 3]);
    } finally {
      sim.free();
    }
  });

  it("reacts to a falling payload, then reverses at a measured travel limit", async () => {
    const cup = { ...block("cup", [-2, 20, 8], [2, 25, 12], 5), contact: true, supportId: "arm" };
    const loaded = {
      ...model,
      pieces: [...pieces, cup],
      joints: model.joints.map((j) => ({ ...j, moves: ["arm", "cup"] })),
    };
    const sensor = { measurement: "contact", piece: "cup", other: "arm" };
    const sequence = {
      ...program,
      states: [
        { target: 0, when: "at_least", value: 1, next: 1, sensor },
        {
          target: 90,
          when: "at_least",
          value: 1,
          next: 2,
          sensor: { measurement: "limit", joint: "shoulder", side: "high", margin: 10 },
        },
        { target: 10, when: "at_most", value: 1, next: 2 },
      ],
    };
    const { trace } = await runComputer(loaded, sequence);
    const hit = trace.findIndex((t) => t.state === 0 && t.feedback.value === 1);
    expect(hit).toBeGreaterThan(0);
    expect(trace[hit + 1]?.target).toBe(90);
    const limit = trace.findIndex((t) => t.state === 1 && t.feedback.value === 1);
    expect(limit).toBeGreaterThan(hit);
    expect(trace[limit]?.position).toBeGreaterThanOrEqual(80);
    expect(trace[limit + 1]?.target).toBe(10);
    const miss = await runComputer(loaded, {
      ...sequence,
      states: [
        { ...sequence.states[0], sensor: { ...sensor, other: "base" } },
        ...sequence.states.slice(1),
      ],
    });
    expect(miss.trace.every((t) => t.state === 0)).toBe(true);
  });

  const axes = {
    ...model,
    pieces: [...pieces, block("flag", [95, 0, -2], [105, 60, 2], 50)],
    joints: [
      ...model.joints,
      {
        ...model.joints[0]!,
        id: "indicator",
        piece: "flag",
        moves: ["flag"],
        originMm: [100, 0, 0] as const,
      },
    ],
  };
  it("splits available current between simultaneous demands and cuts off below idle", async () => {
    const pair = [program, { ...program, joint: "indicator" }];
    const actuators = pair.map((p) => ({
      joint: p.joint,
      idle_current_a: 0.1,
      stall_current_a: 1.1,
    }));
    const withSupply = (cap: number) => ({
      ...axes,
      inputs: { simulation_power: { max_current_a: cap, actuators } },
    });
    const constrained = await runPrograms(withSupply(0.22), pair);
    const full = await runPrograms(withSupply(3), pair);
    const none = await runPrograms(withSupply(0.15), pair);
    for (const run of constrained) {
      expect(run.trace.every((t) => t.power && t.power.supply_a <= 0.22)).toBe(true);
      expect(run.trace[0]!.power!.current_a).toBeCloseTo(0.11, 5);
      expect(run.trace[0]!.power!.limited).toBe(true);
      expect(run.trace[10]!.position).toBeLessThan(full[0]!.trace[10]!.position);
    }
    expect(none[0]!.trace[0]!.power).toMatchObject({ overload: true, supply_a: 0, current_a: 0 });
    expect(none[0]!.trace.at(-1)!.position).toBeLessThan(1);
    expect((await runPrograms(withSupply(0.22), [...pair].reverse())).reverse()).toEqual(
      constrained,
    );
    expect((await runPrograms(axes, pair))[0]!.trace[0]!.power).toBeUndefined();
    await expect(runPrograms(withSupply(1), [program])).rejects.toThrow("ratings");
  });

  const battery = {
    full_voltage_v: 6,
    empty_voltage_v: 6,
    internal_resistance_ohm: 1,
    capacity_ah: 1,
    initial_soc: 1,
    cutoff_v: 3,
  };
  it("keeps a dead actuator stationary in free fall with a second independent guide", async () => {
    const sim = createSimulation(await loadRapier(), {
      pieces: [
        block("base", [-5, -5, -45], [5, 5, -35], 230),
        block("arm", [-5, -5, -5], [5, 5, 5], 100),
        block("other", [-5, -5, 35], [5, 5, 45], 70),
        { ...block("floor", [95, -5, -405], [105, 5, -395], 1), contact: true },
      ],
      joints: readJoints({
        joints: [
          {
            id: "shoulder",
            piece: "arm",
            moves: ["arm"],
            kind: "slide",
            origin_mm: [0, 0, 0],
            axis: [0, 0, 1],
            range: [-100, 100],
            speed: 100,
            drive: "motor",
            effort: 5,
            friction: 2,
          },
          {
            id: "other",
            piece: "other",
            moves: ["other"],
            kind: "slide",
            origin_mm: [0, 0, 0],
            axis: [1, 0, 0],
            range: [-100, 100],
            hold: "free",
            friction: 0,
          },
        ],
      }),
      mounted: false,
      positions: new Map(),
      inputs: {
        simulation_controller: program,
        simulation_power: {
          max_current_a: 4,
          battery: { ...battery, initial_soc: 0 },
          actuators: [rated],
        },
      },
    });
    try {
      sim.advance(0.2);
      expect(Math.abs(sim.position("shoulder")!)).toBeLessThan(0.001);
      expect(sim.motions().get("base")!.elements[14]).toBeCloseTo(-196.2, 0);
    } finally {
      sim.free();
    }
  });
  it("holds the same vertical stack when the driven end supports the base", async () => {
    for (const reversed of [false, true]) {
      const cube = (id: string, z: number) => block(id, [-5, -5, z - 5], [5, 5, z + 5], 100);
      const sim = createSimulation(await loadRapier(), {
        pieces: [cube("base", reversed ? 150 : 0), cube("arm", reversed ? 0 : 150)],
        joints: readJoints({
          joints: [
            {
              id: "shoulder",
              piece: "arm",
              moves: ["arm"],
              kind: "slide",
              origin_mm: [0, 0, 0],
              axis: [0, 0, 1],
              range: [-100, 100],
              speed: 100,
              drive: "motor",
              effort: 5,
              friction: 5,
            },
          ],
        }),
        mounted: false,
        positions: new Map(),
        inputs: {
          simulation_controller: program,
          simulation_power: {
            max_current_a: 4,
            battery: { ...battery, initial_soc: 0 },
            actuators: [rated],
          },
        },
      });
      try {
        sim.advance(0.2);
        expect(Math.abs(sim.position("shoulder")!)).toBeLessThan(0.001);
      } finally {
        sim.free();
      }
    }
  });
  it.each([false, true])(
    "releases the floor immediately under common upward acceleration (powered joint %s)",
    async (connected) => {
      for (const reversed of [false, true]) {
        const foot = reversed ? "arm" : "base";
        const top = reversed ? "base" : "arm";
        const sim = createSimulation(await loadRapier(), {
          pieces: [
            block(foot, [-50, -50, 0], [50, 50, 10], 100),
            block(top, [-5, -5, 100], [5, 5, 110], 500),
          ],
          joints: readJoints({
            joints: [
              {
                id: "shoulder",
                piece: "arm",
                moves: ["arm"],
                kind: "slide",
                origin_mm: [0, 0, 0],
                axis: [0, 0, 1],
                range: [-90, 90],
                friction: 50,
                hold: "free",
                ...(connected ? { drive: "motor", speed: 100, effort: 5 } : {}),
              },
            ],
          }),
          mounted: false,
          positions: new Map(),
          inputs: {
            simulation_forces: [
              { piece: foot, force_n: [0, 0, 3], duration_s: 0.05 },
              { piece: top, force_n: [0, 0, 15], duration_s: 0.05 },
            ],
            ...(connected
              ? {
                  simulation_controller: program,
                  simulation_power: {
                    max_current_a: 4,
                    battery: { ...battery, initial_soc: 0 },
                    actuators: [rated],
                  },
                }
              : {}),
          },
        });
        try {
          // Each end accelerates at 30 - g. A compressive floor can exert
          // no reaction and no relative impulse is needed from the brake.
          sim.advance(0.05);
          expect(Math.abs(sim.position("shoulder")!)).toBeLessThan(0.001);
          expect(sim.motions().get(foot)!.elements[14]).toBeCloseTo(25.2375, 0);
        } finally {
          sim.free();
        }
      }
    },
  );
  const thermal = {
    ambient_c: 20,
    initial_c: 20,
    winding_resistance_ohm: 2,
    thermal_capacity_j_per_c: 2,
    thermal_resistance_c_per_w: 5,
    shutdown_c: 80,
  };
  const rated = { joint: "shoulder", idle_current_a: 0, stall_current_a: 3, rated_voltage_v: 6 };
  it("preserves idle power at the current ceiling regardless of actuator order", () => {
    const actuators = [0.1, 0.2, 0.3].map((idle_current_a, i) => ({
      ...rated,
      joint: "axis" + i,
      idle_current_a,
      thermal,
    }));
    const run = (cap: number, demand: number, reverse = false) => {
      const ratings = reverse ? actuators.toReversed() : actuators;
      const supply = createSupply(
        {
          max_current_a: cap,
          battery: { ...battery, internal_resistance_ohm: 0 },
          actuators: ratings,
        },
        new Map(ratings.map((motor) => [motor.joint, motor])),
      )!;
      let effort = 0;
      for (const { joint } of ratings) {
        supply.request(
          joint,
          1,
          () => demand,
          (value) => {
            effort += value;
          },
          { noLoadSpeed: 1, rate: 0, inertia: 1, external: 0 },
        );
      }
      supply.allocate(1);
      return { effort, ...supply.reading("axis0") };
    };
    const idle = run(0.6, 0);
    expect(run(0.6, 0, true)).toEqual(idle);
    expect(idle).toMatchObject({ current_a: 0.1, supply_a: 0.6, overload: false, limited: false });
    expect(idle.battery!.soc).toBeCloseTo(1 - 0.6 / 3600, 12);
    expect(idle.thermal!.copper_loss_w).toBeCloseTo(0.02, 12);
    expect(run(0.6, 1)).toMatchObject({
      current_a: 0.1,
      effort: 0,
      limited: true,
      overload: false,
    });
    expect(run(0.6 - 1e-12, 1)).toMatchObject({ supply_a: 0, effort: 0, overload: true });
    expect(run(0.6 + 1e-12, 1).effort).toBeGreaterThan(0);
  });
  it.each(["slide", "hinge"] as const)(
    "accounts for recoil of a 1 g base when driving a 100 g %s",
    async (kind) => {
      const speed = kind === "slide" ? 100 : 90;
      const joints = readJoints({
        joints: [
          {
            id: "shoulder",
            piece: "arm",
            moves: ["arm"],
            kind,
            origin_mm: [0, 0, 0],
            axis: kind === "slide" ? [1, 0, 0] : [0, 0, 1],
            range: [0, 90],
            speed,
            effort: kind === "slide" ? 1 : 50,
            drive: "motor",
          },
        ],
      });
      const base =
        kind === "slide"
          ? [block("base", [-25, -5, -5], [-15, 5, 5], 1)]
          : [
              block("base", [-5, -5, -25], [5, 5, -15], 1),
              // An independent body defines the floor below the coaxial pair in free fall.
              { ...block("floor", [95, -5, -105], [105, 5, -95], 1), contact: true },
            ];
      for (const stepHz of [240, 480, 960] as const) {
        const sim = createSimulation(
          await loadRapier(),
          {
            joints,
            pieces: [...base, block("arm", [-5, -5, -5], [5, 5, 5], 100)],
            mounted: false,
            positions: new Map(),
            inputs: {
              simulation_controller: program,
              simulation_power: {
                battery: {
                  ...battery,
                  full_voltage_v: 5,
                  empty_voltage_v: 5,
                  internal_resistance_ohm: 0,
                },
                max_current_a: 0.02,
                actuators: [{ ...rated, stall_current_a: 0.02, rated_voltage_v: 5 }],
              },
            },
          },
          { stepHz },
        );
        try {
          const initial = sim.energy().totalJ;
          sim.advance(1 / stepHz);
          const travel = sim.position("shoulder")!;
          expect(travel).toBeGreaterThan((0.1 * speed) / stepHz);
          expect(travel).toBeLessThanOrEqual(speed / stepHz);
          expect(sim.energy().totalJ - initial).toBeLessThanOrEqual((5 * 0.02) / stepHz);
        } finally {
          sim.free();
        }
      }
    },
  );
  const carriageJoints = (axis: Vec) =>
    readJoints({
      joints: [
        {
          id: "shoulder",
          piece: "arm",
          moves: ["arm"],
          kind: "slide",
          origin_mm: [0, 0, 0],
          axis,
          range: [0, 50],
          speed: 100,
          effort: 10,
          drive: "motor",
        },
      ],
    });
  const carriageProgram = {
    ...program,
    ticks: 120,
    states: [{ target: 50, when: "after_ticks", value: 120, next: 0 }],
  };
  it("lifts a 100 g carriage on a floor-supported 5 g base under battery power", async () => {
    const lift = {
      joints: carriageJoints([0, 0, 1]),
      pieces: [
        block("base", [-15, -15, -22.5], [15, 15, -17.5], 5),
        block("arm", [-15, -15, -10], [15, 15, 10], 100),
      ],
      mounted: false,
      positions: new Map<string, number>(),
      inputs: {
        simulation_controller: carriageProgram,
        simulation_power: {
          battery: {
            ...battery,
            full_voltage_v: 5,
            empty_voltage_v: 5,
            internal_resistance_ohm: 0,
          },
          max_current_a: 4,
          actuators: [
            { ...rated, idle_current_a: 0.005, stall_current_a: 0.4, rated_voltage_v: 5 },
          ],
        },
      },
    };
    for (const stepHz of [240, 480, 960] as const) {
      const sim = createSimulation(await loadRapier(), lift, { stepHz });
      try {
        for (let i = 0; i < stepHz; i++) sim.advance(1 / stepHz);
        expect(sim.position("shoulder")).toBeCloseTo(50, 1);
      } finally {
        sim.free();
      }
    }
  });
  it.each([
    ["along", 5],
    ["along", 50],
    ["into", 50],
  ] as const)(
    "distinguishes driving %s the floor on a free base with a %i g carriage",
    async (direction, massG) => {
      const blocked = direction === "into";
      const joints = carriageJoints(blocked ? [0, 0, -1] : [1, 0, 0]);
      const base = blocked
        ? block("base", [-25, -50, -10], [-15, 50, 30], 5000)
        : block("base", [-25, -50, -5], [-15, 50, 35], 1);
      for (const stepHz of [120, 240, 480, 960] as const) {
        let jam: boolean | undefined;
        const sim = createSimulation(
          await loadRapier(),
          {
            pieces: [block("arm", [-5, -5, -5], [5, 5, 5], massG), base],
            joints,
            mounted: false,
            positions: new Map(),
            inputs: {
              simulation_controller: carriageProgram,
              simulation_power: {
                max_current_a: 4,
                actuators: [{ joint: "shoulder", idle_current_a: 0.1, stall_current_a: 2 }],
              },
            },
            onControlSample: ({ power }) => {
              if (power) jam = !!power.jam_current_bound_seen;
            },
          },
          { stepHz },
        );
        try {
          for (let t = 0; t < 2 * stepHz; t++) sim.advance(1 / stepHz);
          if (blocked) expect(sim.position("shoulder")).toBeCloseTo(5, 1);
          else expect(sim.position("shoulder")).toBeGreaterThan(40);
          expect(jam).toBe(blocked);
        } finally {
          sim.free();
        }
      }
    },
  );
  it("takes up centered backlash at the supplied voltage before moving the arm", async () => {
    const { trace } = await runComputer(
      {
        ...model,
        joints: model.joints.map((j) => ({ ...j, axis: [0, 0, 1] as const, backlash: 36 })),
        inputs: {
          simulation_power: {
            max_current_a: 4,
            battery: {
              ...battery,
              full_voltage_v: 1.2,
              empty_voltage_v: 1.2,
              cutoff_v: 0.5,
              internal_resistance_ohm: 0,
            },
            actuators: [{ ...rated, idle_current_a: 0.1 }],
          },
        },
      },
      program,
    );
    // The first 18 degrees at 36 degrees/s take half a second.
    expect(trace[28]!.position).toBeCloseTo(0, 3);
    expect(trace[35]!.position).toBeGreaterThan(1);
  });

  it("rejects impossible winding heat even with no shaft effort", () => {
    const rail = createSupply(
      {
        max_current_a: 5,
        battery,
        actuators: [
          { ...rated, idle_current_a: 0.1, thermal: { ...thermal, winding_resistance_ohm: 100 } },
        ],
      },
      new Map([["shoulder", 1]]),
    )!;
    rail.request(
      "shoulder",
      1,
      () => 0,
      () => {},
      { noLoadSpeed: 1, rate: 0, inertia: 1, external: 0 },
    );
    expect(() => rail.allocate(1 / 240)).toThrow("Winding losses exceed supplied power");
  });

  it("solves the shared loaded voltage and integrates charge and heat", () => {
    const rail = createSupply(
      { max_current_a: 5, battery, actuators: [{ ...rated, thermal }] },
      new Map([["shoulder", 1]]),
    )!;
    let delivered = 0;
    // I=3 V/6, V=6-I, so 2 A at 4 V and 8 W of copper loss.
    for (let i = 0; i < 10; i++) {
      rail.request(
        "shoulder",
        1,
        (r) => r,
        (x) => {
          delivered = x;
        },
        { noLoadSpeed: 1, rate: 0, inertia: 1, external: -1 },
      );
      rail.allocate(0.1);
    }
    const sample = rail.reading("shoulder");
    expect(sample.battery!.terminal_v).toBeCloseTo(4, 7);
    expect(delivered).toBeCloseTo(2 / 3, 7);
    expect(sample.current_a).toBeCloseTo(2, 7);
    expect(sample.battery!.soc).toBeCloseTo(1 - 2 / 3600, 8);
    expect(sample.thermal!.copper_loss_w).toBeCloseTo(8, 7);
    expect(sample.thermal!.temperature_c).toBeCloseTo(20 + 40 * (1 - Math.exp(-0.1)), 7);
  });

  it("refuses a battery servo whose rated curve would create energy", async () => {
    await expect(
      runComputer(
        {
          ...model,
          inputs: {
            simulation_power: {
              max_current_a: 1,
              battery,
              actuators: [{ ...rated, stall_current_a: 0.000001 }],
            },
          },
        },
        program,
      ),
    ).rejects.toThrow("exceed electrical input power");
  });

  it.each([
    { inertia: 0.1, external: 0 },
    { inertia: 1, external: -5, recoil: 0.1 },
  ])("reserves copper losses before accelerating a stationary load %o", (response) => {
    const rail = createSupply(
      {
        max_current_a: 5,
        battery: { ...battery, internal_resistance_ohm: 0 },
        actuators: [{ ...rated, thermal }],
      },
      new Map([["shoulder", 1]]),
    )!;
    let effort = 0;
    rail.request(
      "shoulder",
      10,
      () => 5,
      (value) => {
        effort = value;
      },
      { noLoadSpeed: 1, rate: 0, ...response },
    );
    rail.allocate(0.1);
    const power = rail.reading("shoulder");
    expect(power.limited).toBe(true);
    expect(effort).toBeGreaterThan(0);
    expect((effort ** 2 * 0.1) / 0.1 + power.thermal!.copper_loss_w).toBeLessThanOrEqual(
      6 * power.current_a,
    );
  });

  it("reduces motion on a weak supply and latches cutoff without overdrawing charge", async () => {
    const run = (changes: Partial<typeof battery>) =>
      runComputer(
        {
          ...model,
          inputs: {
            simulation_power: {
              max_current_a: 5,
              battery: { ...battery, ...changes },
              actuators: [{ ...rated, idle_current_a: 0.1 }],
            },
          },
        },
        program,
      );
    const full = await run({ internal_resistance_ohm: 0 });
    const weak = await run({ full_voltage_v: 4, empty_voltage_v: 4, internal_resistance_ohm: 0 });
    expect(weak.trace[10]!.position).toBeLessThan(full.trace[10]!.position);
    const trip = await run({ cutoff_v: 5.95 });
    expect(
      trip.trace.every(
        (t) => t.power?.battery?.cutoff === "undervoltage" && t.power.supply_a === 0,
      ),
    ).toBe(true);
    const flat = await run({ capacity_ah: 0.00001 });
    expect(flat.trace.at(-1)!.power).toMatchObject({
      supply_a: 0,
      battery: { soc: 0, cutoff: "empty" },
    });
  });

  it("cuts only the hot drive, which cools while the other continues moving", async () => {
    const hold = { ...program, states: [{ target: 70, when: "after_ticks", value: 90, next: 0 }] };
    const indicator = { ...program, joint: "indicator" };
    const powered = {
      ...axes,
      inputs: {
        simulation_power: {
          max_current_a: 4,
          actuators: [
            {
              joint: "shoulder",
              idle_current_a: 0.4,
              stall_current_a: 1,
              thermal: { ...thermal, shutdown_c: 20.02 },
            },
            { joint: "indicator", idle_current_a: 0.4, stall_current_a: 1, thermal },
          ],
        },
      },
    };
    const runs = await runPrograms(powered, [hold, indicator]);
    const hot = runs[0]!.trace;
    const trip = hot.findIndex((t) => t.power!.thermal!.shutdown);
    expect(trip).toBeGreaterThan(0);
    expect(hot.at(-1)!.power).toMatchObject({ current_a: 0, thermal: { shutdown: true } });
    expect(hot.at(-1)!.power!.thermal!.temperature_c).toBeLessThan(
      hot[trip]!.power!.thermal!.temperature_c,
    );
    expect(Math.max(...runs[1]!.trace.map((t) => t.position))).toBeGreaterThan(60);
    expect(runs[1]!.trace.at(-1)!.power!.thermal!.shutdown).toBe(false);
    expect(runs[1]!.power_summary?.first_shutdown_tick).toBeNull();

    // A one-tick program keeps holding the same target through the other program's run.
    const [, short] = await runPrograms(powered, [indicator, { ...hold, ticks: 1 }]);
    expect(short!.trace).toEqual(hot.slice(0, 1));
    expect(short!.power_summary).toEqual({
      through_tick: indicator.ticks,
      first_shutdown_tick: hot[trip]!.tick,
      final: hot.at(-1)!.power,
    });
  });

  it.each(["slide", "hinge"] as const)(
    "agrees with a limit switch at either %s endpoint while preserving the raw position",
    async (kind) => {
      const rapier = await loadRapier();
      const joint = "indicator";
      for (const endpoint of [-1, 1]) {
        for (const gap of [0, 0.001]) {
          for (const measurement of ["position", "limit"]) {
            const lower = endpoint < 0;
            const limit = measurement === "limit";
            const states: number[] = [];
            const readings: number[] = [];
            const sim = createSimulation(rapier, {
              ...axes,
              joints: [
                axes.joints[0]!,
                {
                  ...axes.joints[1]!,
                  kind,
                  axis: kind === "slide" ? [1, 0, 0] : [0, 0, 1],
                  range: [-1, 1],
                  drive: null,
                  hold: "free",
                  friction: 0,
                },
              ],
              positions: new Map([[joint, endpoint * (1 - gap)]]),
              inputs: {
                simulation_controller: {
                  ...program,
                  ticks: 2,
                  states: [
                    {
                      target: 0,
                      when: lower && !limit ? "at_most" : "at_least",
                      value: limit ? 1 : endpoint,
                      next: 1,
                      sensor: limit
                        ? { joint, measurement, side: lower ? "low" : "high", margin: 0 }
                        : { joint, measurement },
                    },
                    { target: 30, when: "after_ticks", value: 1, next: 1 },
                  ],
                },
              },
              onControlSample: ({ state, feedback }) => {
                states.push(state);
                readings.push(feedback.value);
              },
            });
            try {
              sim.advance(1 / 60);
              if (!limit) expect(readings[0]).toBe(sim.position(joint));
              sim.advance(1 / 60);
              expect(states).toEqual([0, gap === 0 ? 1 : 0]);
            } finally {
              sim.free();
            }
          }
        }
      }
    },
  );

  it("retracts on the same tick after rotating a powered slide in its plane", async () => {
    for (const measurement of ["position", "limit"]) {
      const retract = async (axis: Vec) => {
        const { trace } = await runComputer(
          {
            ...model,
            pieces: [pieces[0]!, block("arm", [-10, -10, 90], [10, 10, 110], 100)],
            joints: [
              {
                ...model.joints[0]!,
                kind: "slide",
                originMm: [0, 0, 100],
                axis,
                range: [0, 10],
                speed: 100,
                effort: 10,
                friction: 0,
              },
            ],
          },
          {
            ...program,
            states: [
              {
                target: 10,
                when: "at_least",
                next: 1,
                value: measurement === "limit" ? 1 : 10,
                sensor:
                  measurement === "limit"
                    ? { joint: program.joint, measurement, side: "high", margin: 0 }
                    : { joint: program.joint, measurement },
              },
              { target: 0, when: "after_ticks", value: program.ticks, next: 1 },
            ],
          },
        );
        expect(trace.at(-1)?.position).toBeCloseTo(0, 4);
        return trace.find((sample) => sample.state === 1)?.tick;
      };
      const straight = await retract([1, 0, 0]);
      expect(straight).toBeDefined();
      expect(await retract([Math.SQRT1_2, Math.SQRT1_2, 0])).toBe(straight);
    }
  });

  it("samples another servo once per tick independent of controller order", async () => {
    const follower = {
      ...program,
      joint: "indicator",
      states: [
        {
          target: 0,
          when: "at_least",
          value: 20,
          next: 1,
          sensor: { joint: "shoulder", measurement: "position" },
        },
        {
          target: 50,
          when: "at_most",
          value: -20,
          next: 2,
          sensor: { joint: "shoulder", measurement: "velocity" },
        },
        { target: 10, when: "after_ticks", value: 90, next: 2 },
      ],
    };
    const runs = await runPrograms(axes, [program, follower]);
    const [leader, flag] = runs;
    const crossing = leader!.trace.findIndex((t) => t.position >= 20);
    expect(crossing).toBeGreaterThan(0);
    expect(flag!.trace.findIndex((t) => t.state === 1)).toBe(crossing + 1);
    const reverse = flag!.trace.findIndex(
      (t) => t.feedback.unit === "deg/s" && t.feedback.value <= -20,
    );
    expect(reverse).toBeGreaterThan(crossing);
    expect(flag!.trace.findIndex((t) => t.state === 2)).toBe(reverse + 1);
    expect(flag!.trace.at(-1)!.position).toBeCloseTo(10, 0);
    expect((await runPrograms(axes, [follower, program])).reverse()).toEqual(runs);
    await expect(runPrograms(axes, [program, program])).rejects.toThrow("Duplicate");
    await expect(
      runPrograms(axes, [
        {
          ...follower,
          states: [
            {
              ...follower.states[0],
              next: 0,
              sensor: { joint: "missing", measurement: "position" },
            },
          ],
        },
      ]),
    ).rejects.toThrow("sensor");
  });

  it("uses actual joint feedback, waits a fixed number of ticks and reverses repeatably", async () => {
    const run = await runComputer(model, program);
    expect(run.engineering_verification).toBe(false);
    expect(run.trace).toHaveLength(90);
    const crossing = run.trace.findIndex((t) => t.position >= 45);
    expect(crossing).toBeGreaterThan(0);
    expect(run.trace.findIndex((t) => t.state === 1)).toBe(crossing + 1);
    expect(run.trace.filter((t) => t.state === 1)).toHaveLength(5);
    expect(run.trace.at(-1)?.position).toBeLessThan(10);
    expect(await runComputer(model, program)).toEqual(run);
  });
  it("rejects unknown bindings, unbounded programs and commands outside the physical stops", async () => {
    for (const change of [
      { box: "missing" },
      { joint: "missing" },
      { ticks: 3601 },
      { states: [] },
      ...[{ target: 95 }, { when: "eval" }, { next: 3 }].map((change) => ({
        states: program.states.map((s) => ({ ...s, ...change })),
      })),
    ]) {
      await expect(runComputer(model, { ...program, ...change })).rejects.toThrow();
    }
  });
});

describe("measureLift", () => {
  it("tracks transient base tilt through acceleration and braking in a peak lift", async () => {
    const model = {
      pieces: [
        block("base", [-10, -10, -80], [10, 10, -5], 140),
        block("arm", [-5, 0, -2], [5, 60, 2], 50),
      ],
      joints: servo([0, 90]),
      mounted: false,
    };
    for (const stepHz of [240, 480] as const) {
      const { measurements } = await measureLift(model, "arm", stepHz, 0, { stepHz });
      expect(measurements.peak_mm).toBeGreaterThan(25);
      if (!("base_tilt" in measurements) || !measurements.base_tilt)
        throw new Error("missing tilt");
      expect(measurements.base_tilt.max_deg).toBeGreaterThan(1);
      expect(measurements.base_tilt.final_deg).toBeLessThan(0.1);
      expect(measurements.base_tilt.max_step).toBeGreaterThan(measurements.peak_step);
    }
  });
  it("includes the deadline sample in the hold minimum even when the lift keeps rising", async () => {
    const model = { pieces, joints: servo([0, 90]), mounted: false };
    const deadline = await measureLift(model, "arm", 12);
    const hold = await measureLift(model, "arm", 12, 1);
    expect(hold.stepsRun).toBe(13);
    expect(hold.measurements.final_mm).toBeGreaterThan(deadline.measurements.final_mm);
    expect(hold.measurements.peak_step).toBe(12);
    expect(hold.measurements).toMatchObject({
      peak_mm: deadline.measurements.final_mm,
      min_hold_mm: deadline.measurements.final_mm,
    });
  });

  it("records separation from a named support even when the payload starts above it", async () => {
    const cup = { ...block("cup", [-2, 20, 8], [2, 25, 12], 5), contact: true, supportId: "arm" };
    const joints = servo([0, 90]).map((joint) => ({ ...joint, moves: ["arm", "cup"] }));
    const model = { pieces: [...pieces, cup], joints, mounted: false };
    const { measurements } = await measureLift(model, "cup", 12, 24);
    expect(measurements).toMatchObject({
      unsupported_steps: expect.any(Number),
      max_support_slip_mm: expect.any(Number),
    });
    if (!("unsupported_steps" in measurements)) throw new Error("Missing hold measurements");
    expect(measurements.unsupported_steps).toBeGreaterThan(0);
    expect(measurements.max_support_slip_mm).toBeGreaterThan(4);
    await expect(
      measureLift({ ...model, pieces: [...pieces, { ...cup, supportId: null }] }, "cup", 12, 24),
    ).rejects.toThrow(/support/);
  });

  it("measures how far a driven hinge raises the payload's centre", async () => {
    const { stepsRun, measurements } = await measureLift(
      { pieces, joints: servo([0, 90]), mounted: true },
      "arm",
      240,
    );
    expect(stepsRun).toBe(240);
    expect(measurements.peak_mm).toBeGreaterThan(29);
    expect(measurements.peak_mm).toBeLessThan(31);
    expect(measurements.mass_g).toBe(50);
  });

  it("refuses a hinge stopped at half a turn or beyond rather than measure it at the wrong stop", async () => {
    for (const range of [
      [0, 270],
      [-90, 200],
      [-180, 90],
    ] as const) {
      await expect(
        measureLift({ pieces, joints: servo(range), mounted: true }, "arm", 240),
      ).rejects.toThrow(/half a turn/);
    }
  });
});

it("preserves one-step extrema, the deadline and the last tick in bounded rise samples", () => {
  const rise = new Array<number>(57601).fill(0);
  rise[184] = 32;
  rise[28800] = 17;
  rise[28801] = -8;
  const samples = sampleRise(rise, 28800);
  expect(samples.length).toBeLessThanOrEqual(99);
  expect(samples).toEqual(
    expect.arrayContaining([
      [0, 0],
      [184, 32],
      [28800, 17],
      [28801, -8],
      [57600, 0],
    ]),
  );
  expect(sampleRise([0, -5], 1)).toEqual([
    [0, 0],
    [1, -5],
  ]);
});

describe("answer", () => {
  const bytes = new TextEncoder().encode("not a model").buffer;
  const request = {
    protocol: "alberti.lift/4",
    model: { path: "model.glb", sha256: "0".repeat(64) },
    units: { length: "mm", mass: "g", angle: "deg", time: "s" },
    frame: "design, Z up",
    sampling: { step_hz: 240, steps: 120, hold_steps: 0 },
    scenario: { kind: "lift", piece: "arm" },
  };
  const read = async () => bytes;

  it("refuses what it cannot run as asked", async () => {
    for (const [refused, reason] of [
      [{ ...request, protocol: "alberti.lift/5" }, /Unsupported protocol/],
      [{ ...request, sampling: { ...request.sampling, step_hz: 120 } }, /Unsupported step rate/],
      [{ ...request, units: { ...request.units, length: "m" } }, /Unsupported units/],
      [{ ...request, frame: "glTF, Y up" }, /Unsupported frame/],
      [{ ...request, scenario: { kind: "hold", piece: "arm" } }, /Unsupported scenario/],
      [{ ...request, gravity_m_s2: 1.62 }, /Expected a request/],
      [request, /do not match the requested sha256/],
    ] as const) {
      await expect(answer(refused, read)).rejects.toThrow(reason);
    }
  });
});
