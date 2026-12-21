import { BoxGeometry, Matrix4 } from "three";
import { expect, it } from "vite-plus/test";

import { closedConvex, readCollisionHulls } from "./contactFilter.ts";
import { readJoints } from "./joints.ts";
import { measureLift } from "./lift.ts";
import { createSimulation, loadRapier, type PhysicsPiece } from "./physics.ts";

it("accepts a segmented keeper and bearing up to the CAD export limit", () => {
  const hull = [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1];
  const sectors = Array.from({ length: 24 }, () => hull);
  expect(readCollisionHulls(sectors, new Matrix4())).toHaveLength(24);
  expect(() => readCollisionHulls([...sectors, hull], new Matrix4())).toThrow(/collision hulls/);
});

function box(id: string, x: number, z: number, width: number, depth = 10): PhysicsPiece {
  const shape = new BoxGeometry(width, depth, 10).translate(x, 0, z).toNonIndexed();
  return {
    id,
    triangles: Float32Array.from(shape.getAttribute("position").array),
    massG: 100,
    centerOfMassMm: [x, 0, z],
  };
}

it.each([120, 240, 480, 960] as const)(
  "keeps a cross-slide on its stopped lift at %i Hz",
  async (stepHz) => {
    const model = {
      pieces: [
        box("base", 0, -20, 100),
        { ...box("cart", 0, 0, 10), massG: 10 },
        box("wall", 0, 11, 10),
        { ...box("rider", 20, 0, 10), massG: 10 },
      ],
      joints: readJoints({
        joints: [
          {
            id: "rail",
            kind: "slide",
            piece: "cart",
            moves: ["cart", "rider"],
            origin_mm: [0, 0, 0],
            axis: [0, 0, 1],
            range: [-10, 100],
            drive: "motor",
            speed: 100,
            effort: 1,
            friction: 0,
          },
          {
            id: "cross",
            kind: "slide",
            piece: "rider",
            moves: ["rider"],
            origin_mm: [0, 0, 0],
            axis: [1, 0, 0],
            range: [-10, 100],
            hold: "free",
            friction: 0,
          },
        ],
      }),
      mounted: true,
      inputs: {
        simulation_forces: [
          { piece: "cart", force_n: [0, 0, 40], duration_s: 0.02 },
          { piece: "rider", force_n: [0.2, 0, 0], duration_s: 0.02 },
        ],
      },
    };
    const { measurements } = await measureLift(model, "rider", stepHz / 20, 0, { stepHz });
    expect(measurements.peak_mm).toBeCloseTo(1, 2);
    const sim = createSimulation(
      await loadRapier(),
      { ...model, positions: new Map() },
      { stepHz },
    );
    try {
      sim.advance(1 / 60);
      expect(sim.position("rail")).toBeCloseTo(1, 2);
      expect(sim.position("cross")).toBeCloseTo((0.5 * 20000) / 60 ** 2, 1);
    } finally {
      sim.free();
    }
  },
);

it.each([120, 240, 480, 960] as const)(
  "counts the work up to a swept stop or a travel limit at %i Hz",
  async (stepHz) => {
    const joints = readJoints({
      joints: [
        {
          id: "rail",
          kind: "slide",
          piece: "cart",
          moves: ["cart"],
          origin_mm: [0, 0, 0],
          axis: [1, 0, 0],
          range: [-100, 100],
          hold: "free",
          friction: 0,
        },
      ],
    });
    for (const [loads, wall] of [
      [[1], true],
      [[-50], true],
      [[2.5, 2.5], false],
      [[-100], false],
    ] as const) {
      const force = loads.reduce<number>((sum, f) => sum + f, 0);
      const sim = createSimulation(
        await loadRapier(),
        {
          pieces: [
            box("base", 0, -20, 100),
            ...(wall ? [box("stop", Math.sign(force) * 2, 0, 1)] : []),
            { ...box("cart", 0, 0, 1), massG: 10 },
          ],
          joints: wall ? joints : [{ ...joints[0]!, range: [-1, 1] }],
          mounted: true,
          positions: new Map(),
          inputs: {
            simulation_forces: loads.map((f) => ({
              piece: "cart",
              force_n: [f, 0, 0],
              duration_s: 0.02,
            })),
          },
        },
        { stepHz },
      );
      try {
        sim.advance(1 / 60);
        expect(sim.position("rail")).toBeCloseTo(Math.sign(force), 4);
        expect(sim.energy().positiveExternalWorkJ).toBeCloseTo(Math.abs(force) * 0.001, 6);
        // A continued push against the wall must not store rebound energy.
        sim.advance(1 / 60);
        expect(sim.position("rail")).toBeCloseTo(Math.sign(force), 4);
        expect(sim.energy().translationalJ).toBeLessThan(1e-10);
        expect(sim.energy().positiveExternalWorkJ).toBeCloseTo(Math.abs(force) * 0.001, 6);
      } finally {
        sim.free();
      }
    }
  },
);

it("holds against a face initially touching the slide and still permits withdrawal and grazing", async () => {
  const rapier = await loadRapier();
  const joints = readJoints({
    joints: [
      {
        id: "rail",
        kind: "slide",
        piece: "cart",
        moves: ["cart"],
        origin_mm: [0, 0, 0],
        axis: [1, 0, 0],
        range: [-100, 100],
        friction: 0,
      },
    ],
  });
  for (const [x, z] of [
    [20, 0],
    [-20, 0],
    [0, 10],
    [20, 10],
    [20, 9.9],
  ] as const) {
    const sim = createSimulation(rapier, {
      pieces: [
        box("base", 0, -20, 100),
        box("stop", x, z, 20),
        { ...box("cart", 0, 0, 20), massG: 10 },
      ],
      joints,
      mounted: true,
      positions: new Map(),
      inputs: { simulation_forces: [{ piece: "cart", force_n: [10, 0, 0], duration_s: 0.1 }] },
    });
    try {
      sim.advance(0.5);
      const blocked = x > 0 && z < 10;
      expect(sim.position("rail")).toBeCloseTo(blocked ? 0 : 100, 4);
      if (blocked) expect(sim.energy().positiveExternalWorkJ).toBeLessThan(1e-10);
    } finally {
      sim.free();
    }
  }
});

it.each([
  [16, true],
  [45, false],
] as const)(
  "clears the plate by 0.01 mm on a %i degree slide (downstream stop %s)",
  async (degrees, stopped) => {
    const angle = (degrees * Math.PI) / 180;
    const axis = [Math.cos(angle), Math.sin(angle), 0];
    const joints = readJoints({
      joints: [
        {
          id: "rail",
          piece: "cart",
          kind: "slide",
          moves: ["cart"],
          origin_mm: [0, 0, 0],
          axis,
          range: [-100, 100],
          hold: "free",
          friction: 0,
        },
      ],
    });
    for (const start of [-25, 0, 25]) {
      // The cart and wall extend 5 and 0.5 mm along X. Their faces meet after 30 mm.
      const wall = box("wall", (start + 30) * Math.cos(angle) + 5.5, 0, 1, 200);
      const sim = createSimulation(await loadRapier(), {
        pieces: [
          { ...box("plate", 0, -10.01, 200, 200), surfaceFriction: 0 },
          { ...box("cart", 0, 0, 10), surfaceFriction: 0 },
          ...(stopped ? [wall] : []),
        ],
        joints,
        mounted: true,
        positions: new Map([["rail", start]]),
        inputs: { simulation_forces: [{ piece: "cart", force_n: axis, duration_s: 0.1 }] },
      });
      try {
        for (let i = 0; i < 24; i++) sim.advance(1 / 240);
        // 1 N on 100 g for 100 ms from rest.
        expect(Math.abs(sim.position("rail")! - start - (stopped ? 30 : 50))).toBeLessThan(0.1);
      } finally {
        sim.free();
      }
    }
  },
);

it.each([120, 240, 480, 960] as const)(
  "latches a short impact only for the struck pair and tick at %i Hz",
  async (stepHz) => {
    const joints = readJoints({
      joints: [
        {
          id: "rail",
          kind: "slide",
          piece: "cart",
          moves: ["cart"],
          origin_mm: [0, 0, 0],
          axis: [1, 0, 0],
          range: [-10, 100],
          hold: "free",
          friction: 0,
        },
        {
          id: "lever",
          kind: "hinge",
          piece: "flag",
          moves: ["flag"],
          origin_mm: [-100, 0, 0],
          axis: [0, 0, 1],
          range: [0, 90],
          drive: "motor",
          speed: 100,
          effort: 20,
        },
      ],
    });
    for (const [piece, other] of [
      ["cart", "stop"],
      ["stop", "cart"],
      ["cart", "base"],
    ] as const) {
      const samples: number[] = [];
      const sim = createSimulation(
        await loadRapier(),
        {
          pieces: [
            box("base", 0, -20, 200),
            { ...box("cart", 0, 0, 1), massG: 10 },
            box("stop", 10, 0, 1),
            box("flag", -100, 0, 10),
          ],
          joints,
          mounted: true,
          positions: new Map(),
          inputs: {
            simulation_forces: [{ piece: "cart", force_n: [50, 0, 0], duration_s: 0.001 }],
            simulation_controller: {
              version: 1,
              box: "base",
              joint: "lever",
              ticks: 3,
              states: [
                {
                  target: 0,
                  when: "at_least",
                  sensor: { measurement: "contact", piece, other },
                  value: 1,
                  next: 0,
                },
              ],
            },
          },
          onControlSample: ({ feedback }) => samples.push(feedback.value),
        },
        { stepHz },
      );
      try {
        for (let i = 0; i < stepHz / 20; i++) sim.advance(1 / stepHz);
        expect(sim.position("rail")).toBeCloseTo(9, 3);
        expect(samples).toEqual([other === "base" ? 0 : 1, 0, 0]);
      } finally {
        sim.free();
      }
    }
  },
);

it.each([240, 480] as const)(
  "stops a pushed carriage and lets it reverse at %i Hz",
  async (stepHz) => {
    const joints = readJoints({
      joints: [
        {
          id: "cart",
          piece: "cart",
          kind: "slide",
          moves: ["cart"],
          origin_mm: [0, 0, 0],
          axis: [1, 0, 0],
          range: [-100, 100],
          hold: "free",
          friction: 0,
        },
      ],
    });
    for (const sign of [-1, 1]) {
      const stop = box("stop", sign * 21, 0, 2);
      const sim = createSimulation(
        await loadRapier(),
        {
          pieces: [
            sign === 1 ? { ...stop, collisionHulls: [stop.triangles] } : stop,
            { ...box("cart", 0, 0, 10), massG: 10 },
          ],
          joints,
          mounted: true,
          positions: new Map(),
          inputs: {
            simulation_forces: [
              { piece: "cart", force_n: [1.75 * sign, 0, 0], duration_s: 0.1 },
              { piece: "cart", force_n: [-0.1 * sign, 0, 0], start_s: 0.1, duration_s: 0.05 },
            ],
          },
        },
        { stepHz },
      );
      try {
        let peak = 0;
        for (let i = 0; i < stepHz / 5; i++) {
          sim.advance(1 / stepHz);
          peak = Math.max(peak, sign * sim.position("cart")!);
        }
        expect(peak).toBeCloseTo(15, 1);
        expect(sign * sim.position("cart")!).toBeLessThan(5);
      } finally {
        sim.free();
      }
    }
  },
);

it("a rolling carriage crosses both shaft seats but still hits the separate frame stop", async () => {
  const joints = readJoints({
    joints: [
      {
        id: "travel",
        kind: "slide",
        piece: "carriage",
        moves: ["carriage"],
        origin_mm: [0, 0, 0],
        axis: [1, 0, 0],
        range: [-40, 40],
        drive: "gear",
        speed: 100,
        effort: 3,
        gear_inertia: 0.01,
      },
    ],
  });
  const sim = createSimulation(await loadRapier(), {
    joints,
    mounted: true,
    benchSweep: true,
    positions: new Map(),
    gearSeats: ["pinion", "wheel"],
    pieces: [
      box("carriage", 0, 0, 10),
      box("wheel", 12, 0, 5),
      box("pinion", -12, 0, 5),
      box("stop", 27.5, 0, 5),
    ],
  });
  try {
    for (let i = 0; i < 120; i++) sim.advance(1 / 240);
    expect(sim.position("travel")).toBeCloseTo(20, 0);
    sim.setGearDirection!(-1);
    for (let i = 0; i < 120; i++) sim.advance(1 / 240);
    expect(sim.position("travel")).toBeLessThan(-20);
  } finally {
    sim.free();
  }
});

async function peakTravel(
  pieces: PhysicsPiece[],
  span: number,
  speed: number,
  effort: number,
  seconds: number,
  stepHz: 120 | 240 | 480 = 240,
) {
  const rapier = await loadRapier();
  const joints = readJoints({
    joints: [
      {
        id: "slide",
        kind: "slide",
        piece: "carriage",
        moves: ["carriage"],
        origin_mm: [0, 0, 0],
        axis: [1, 0, 0],
        range: [0, span],
        drive: "linear",
        speed,
        effort,
      },
    ],
  });
  const sim = createSimulation(
    rapier,
    { joints, pieces, benchSweep: true, positions: new Map(), mounted: true },
    { stepHz },
  );
  try {
    let peak = 0;
    for (let i = 0; i < seconds * stepHz; i++) {
      sim.advance(1 / stepHz);
      peak = Math.max(peak, sim.position("slide") ?? NaN);
    }
    return peak;
  } finally {
    sim.free();
  }
}

it("a slide clears the overlapping guide but hits a separate stop on the same parent", async () => {
  const pieces = [box("guide", 45, -9, 110), box("carriage", 0, 0, 10)];
  expect(await peakTravel(pieces, 100, 100, 10, 1)).toBeGreaterThan(95);
  pieces.push(box("stop", 27.5, 0, 5));
  expect(Math.abs((await peakTravel(pieces, 100, 100, 10, 1)) - 20)).toBeLessThan(0.5);
});

it("preserves openings in mounted meshes during fast motion", async () => {
  const rail = box("guide", 100, -12, 1);
  const top = box("guide", 100, 12, 1);
  expect(closedConvex(rail.triangles)).toBe(true);
  expect(closedConvex(rail.triangles.slice(9))).toBe(false);
  const guide = { ...rail, triangles: Float32Array.from([...rail.triangles, ...top.triangles]) };
  expect(closedConvex(guide.triangles)).toBe(false);
  const pieces = [guide, box("carriage", 0, 0, 1)];
  expect(await peakTravel(pieces, 1000, 2000, 50, 0.25)).toBeGreaterThan(450);
});

it.each([120, 240, 480] as const)(
  "keeps a fast carriage against a thin stop at %i Hz",
  async (stepHz) => {
    const pieces = [box("base", 0, -20, 10), box("carriage", 0, 0, 1)];
    expect(await peakTravel(pieces, 1000, 2000, 50, 0.25, stepHz)).toBeGreaterThan(450);
    // At 2 m/s even the shortest tick spans 4.17 mm. The 1 mm faces first touch at 99 mm.
    for (const x of [100, 100.137, 101.096]) {
      const peak = await peakTravel(
        [...pieces, box("stop", x, 0, 1)],
        1000,
        2000,
        50,
        0.25,
        stepHz,
      );
      expect(Math.abs(peak - (x - 1))).toBeLessThan(0.5);
    }
  },
);

it("rejects a starting pose beneath the floor instead of disabling contact", async () => {
  const joints = readJoints({
    joints: [
      {
        id: "rail",
        piece: "cart",
        moves: ["cart"],
        kind: "slide",
        origin_mm: [0, 0, 0],
        axis: [0, 0, 1],
        range: [-100, 0],
        hold: "free",
      },
    ],
  });
  const rapier = await loadRapier();
  expect(() =>
    createSimulation(rapier, {
      pieces: [box("base", 100, -10, 10), box("cart", 0, 0, 10)],
      mounted: true,
      positions: new Map([["rail", -20]]),
      joints,
    }),
  ).toThrow(/penetrates the floor/);
});

it.each([
  [120, true, "fixed"],
  [240, true, "fixed"],
  [480, true, "fixed"],
  [960, true, "fixed"],
  [240, false, "fixed"],
  [240, true, "transverse"],
  [480, true, "transverse"],
  [240, true, "parallel"],
  [240, true, "short stroke"],
] as const)(
  "bounds blocked motor current at %i Hz (mounted %s, %s stop)",
  async (stepHz, mounted, support) => {
    const joints = readJoints({
      joints: [
        {
          id: "rail",
          piece: "cart",
          moves: ["cart"],
          kind: "slide",
          origin_mm: [0, 0, 0],
          axis: [1, 0, 0],
          range: [0, 50],
          speed: 100,
          effort: 10,
          drive: "motor",
        },
        ...(support === "fixed"
          ? []
          : [
              {
                id: "guide",
                piece: "stop",
                moves: ["stop"],
                kind: "slide",
                origin_mm: [0, 0, 0],
                axis: support === "transverse" ? [0, 1, 0] : [1, 0, 0],
                range: [-100, support === "short stroke" ? 2 : 100],
                hold: "free",
                friction: 0,
              },
            ]),
      ],
    });
    let peak = 0,
      jam = false,
      shutdown = false;
    const sim = createSimulation(
      await loadRapier(),
      {
        pieces: [
          { ...box("cart", 0, 0, 10), massG: 5 },
          box("stop", 15, 0, 10),
          box("base", 0, -40, mounted ? 10 : 60),
        ],
        joints,
        mounted,
        positions: new Map(),
        inputs: {
          simulation_controller: {
            version: 1,
            box: "base",
            joint: "rail",
            ticks: 120,
            states: [{ target: 50, when: "after_ticks", value: 120, next: 0 }],
          },
          simulation_power: {
            max_current_a: 4,
            actuators: [
              {
                joint: "rail",
                idle_current_a: 0.1,
                stall_current_a: 2,
                thermal: {
                  ambient_c: 20,
                  initial_c: 20,
                  winding_resistance_ohm: 1,
                  thermal_capacity_j_per_c: 1,
                  thermal_resistance_c_per_w: 10,
                  shutdown_c: 24,
                },
              },
            ],
          },
        },
        onControlSample: ({ power }) => {
          if (power?.jam_current_bound && power.current_a === 2) jam = true;
          shutdown =
            !!power?.thermal?.shutdown && !!power.jam_current_bound_seen && power.current_a === 0;
        },
      },
      { stepHz },
    );
    try {
      for (let t = 0; t < 2 * stepHz; t++) {
        sim.advance(1 / stepHz);
        peak = Math.max(peak, sim.position("rail")!);
      }
      // Only motion along the contact normal can relieve compression.
      if (support === "parallel") {
        expect(peak).toBeGreaterThan(40);
        expect(jam).toBe(false);
        expect(shutdown).toBe(false);
        return;
      }
      expect(peak).toBeCloseTo(support === "short stroke" ? 7 : 5, 0);
      expect(jam).toBe(true);
      expect(shutdown).toBe(true);
    } finally {
      sim.free();
    }
  },
);

it.each([120, 240, 480, 960] as const)(
  "does not amplify gravity with a damped guide and a free 1000:1 load at %i Hz",
  async (stepHz) => {
    const sim = createSimulation(
      await loadRapier(),
      {
        pieces: [
          box("base", 0, -200, 10),
          { ...box("guide", 0, 0, 10), massG: 1 },
          { ...box("cart", 20, 20, 10), massG: 1000 },
        ],
        joints: readJoints({
          joints: ["guide", "cart"].map((piece, i) => ({
            id: piece,
            kind: "slide",
            piece,
            moves: i ? ["cart"] : ["guide", "cart"],
            origin_mm: [0, 0, 0],
            axis: [0, 0, 1],
            range: [-100, 100],
            hold: "free",
            friction: 0,
            damping: i ? 0 : 0.01,
          })),
        }),
        mounted: true,
        positions: new Map(),
      },
      { stepHz },
    );
    try {
      const initial = sim.energy().totalJ;
      let start = 0;
      for (let i = 1; i <= stepHz / 10; i++) {
        sim.advance(1 / stepHz);
        expect(sim.energy().totalJ).toBeLessThanOrEqual(initial + 1e-6);
        if (i === stepHz / 20) start = sim.position("guide")!;
      }
      // The free cart transmits no axial force. After 500 time constants,
      // the guide travels at -m*g/c. The cart itself falls by g*t²/2.
      expect((sim.position("guide")! - start) / 0.05).toBeCloseTo(-0.981, 2);
      expect(sim.position("guide")! + sim.position("cart")!).toBeCloseTo(-49.05, 0);
    } finally {
      sim.free();
    }
  },
);

it.each([240, 480] as const)(
  "transmits the reaction of a seated slider to its guide brake at %i Hz",
  async (stepHz) => {
    for (const sign of [-1, 1])
      for (const friction of [2.5, 0.8]) {
        const sim = createSimulation(
          await loadRapier(),
          {
            pieces: [
              box("base", 0, -200, 10),
              { ...box("guide", 0, 0, 10), massG: 10 },
              box("cart", 0, 20, 10),
            ],
            joints: readJoints({
              joints: [
                {
                  id: "guide",
                  kind: "slide",
                  piece: "guide",
                  moves: ["guide", "cart"],
                  origin_mm: [0, 0, 0],
                  axis: [0, 0, 1],
                  range: [-100, 100],
                  hold: "free",
                  friction,
                },
                {
                  id: "cart",
                  kind: "slide",
                  piece: "cart",
                  moves: ["cart"],
                  origin_mm: [0, 0, 0],
                  axis: [0, 0, sign],
                  range: sign === 1 ? [0, 100] : [-100, 0],
                  hold: "free",
                  friction: 0,
                },
              ],
            }),
            mounted: true,
            positions: new Map(),
          },
          { stepHz },
        );
        try {
          // At the lower physical stop the guide carries 110 g, independently of axis convention.
          const acceleration = Math.max(0, 9.81 - friction / 0.11);
          const seconds = acceleration ? 0.2 : 1;
          for (let i = 0; i < seconds * stepHz; i++) sim.advance(1 / stepHz);
          expect(Math.abs(sim.position("guide")! + 500 * acceleration * seconds ** 2)).toBeLessThan(
            acceleration ? 0.2 : 0.01,
          );
          expect(Math.abs(sim.position("cart")!)).toBeLessThan(0.01);
        } finally {
          sim.free();
        }
      }
  },
);

it.each([
  [240, false, true, 0],
  [480, false, true, 0],
  [240, true, false, 5],
  [480, true, false, 5],
  [240, true, true, 5],
  [480, true, true, 5],
  [240, true, true, 1.2],
] as const)(
  "nested slides at %i Hz (vertical guide %s, vertical cart %s, guide friction %s N)",
  async (stepHz, verticalGuide, verticalCart, friction) => {
    const joints = readJoints({
      joints: ["guide", "cart"].map((piece, i) => ({
        id: piece,
        kind: "slide",
        piece,
        moves: i ? ["cart"] : ["guide", "cart"],
        origin_mm: [0, 0, 0],
        axis: (i ? verticalCart : verticalGuide) ? [0, 0, 1] : [1, 0, 0],
        range: [-100, 100],
        hold: "free",
        friction: i ? 5 : friction,
      })),
    });
    const sim = createSimulation(
      await loadRapier(),
      {
        pieces: [
          box("base", 0, -160, 10),
          box("guide", 20, 0, 10),
          { ...box("cart", 0, 0, 10), massG: 50 },
        ],
        joints,
        mounted: true,
        positions: new Map(),
      },
      { stepHz },
    );
    try {
      const seconds = friction === 1.2 ? 0.2 : 1;
      for (let i = 0; i < stepHz * seconds; i++) sim.advance(1 / stepHz);
      const acceleration = verticalGuide ? Math.max(0, 9.81 - friction / 0.15) : 0;
      const expected = -500 * acceleration * seconds ** 2;
      expect(Math.abs(sim.position("guide")! - expected)).toBeLessThan(acceleration ? 0.2 : 0.01);
      expect(sim.position("cart")).toBeCloseTo(0, 3);
    } finally {
      sim.free();
    }
  },
);
