import { Vector3 } from "three";
import { describe, expect, it } from "vite-plus/test";

import { readJoints } from "./joints.ts";
import { createSimulation, loadRapier, type PhysicsPiece } from "./physics.ts";

function block(
  id: string,
  x: number,
  z: number,
  w: number,
  h: number,
  massG: number,
): PhysicsPiece {
  const corner = (i: number) => [x + (i & 1 ? w : -w), i & 2 ? w : -w, z + (i & 4 ? h : -h)];
  const faces = [
    [0, 2, 3, 1],
    [4, 5, 7, 6],
    [0, 1, 5, 4],
    [2, 6, 7, 3],
    [0, 4, 6, 2],
    [1, 3, 7, 5],
  ] as const;
  const triangles = Float32Array.from(
    faces.flatMap(([a, b, c, d]) => [a, b, c, a, c, d].flatMap(corner)),
  );
  return { id, triangles, massG, centerOfMassMm: [x, 0, z] };
}

function slide(moves: string[], speed = 200, effort = 1.962) {
  return readJoints({
    joints: [
      {
        id: "lift",
        kind: "slide",
        piece: "tray",
        moves,
        origin_mm: [0, 0, 0],
        axis: [0, 0, 1],
        range: [0, 300],
        drive: "linear",
        speed,
        effort,
      },
    ],
  });
}

it.each([37, 500])(
  "resolves a %i mm drop before the cube sinks through its support",
  async (height) => {
    const base = block("base", 0, 0, 100, 5, 1000);
    const sim = createSimulation(
      await loadRapier(),
      {
        pieces: [
          { ...base, collisionHulls: [base.triangles] },
          { ...block("cube", 0, 10 + height, 5, 5, 50), contact: true },
        ],
        joints: [],
        mounted: true,
        positions: new Map(),
      },
      { stepHz: 480 },
    );
    try {
      let minimum = Infinity;
      for (let i = 0; i < 240; i++) {
        sim.advance(1 / 480);
        minimum = Math.min(
          minimum,
          new Vector3(0, 0, 10 + height).applyMatrix4(sim.motions().get("cube")!).z,
        );
      }
      expect(minimum).toBeCloseTo(10, 0);
    } finally {
      sim.free();
    }
  },
);

it.each([240, 480, 960] as const)(
  "holds a supported mass only within passive slide friction at %i Hz",
  async (stepHz) => {
    for (const [friction, force, stacked = false, trayG = 100, cupG = 50] of [
      [5, 0],
      [1.2, 0],
      [5, -2],
      [5, 0.4],
      [5, -4],
      [5, 8],
      [5, 0.6, true],
      // A light tray can rebound while its load is still descending.
      [2 * 0.101 * 9.81, 0, false, 1, 100],
      [0.101 * 9.81, 0, false, 1, 100],
      [0.99 * 0.101 * 9.81, 0, false, 1, 100],
    ] as const) {
      const joints = readJoints({
        joints: [
          {
            id: "tray",
            piece: "tray",
            kind: "slide",
            moves: ["tray"],
            origin_mm: [0, 0, 0],
            axis: [0, 0, 1],
            range: [-100, 100],
            hold: "free",
            friction,
          },
        ],
      });
      const sim = createSimulation(
        await loadRapier(),
        {
          pieces: [
            block("base", 0, -160, 10, 5, 100),
            block("tray", 0, 0, 25, 5, trayG),
            { ...block("cup", 0, 10, 5, 5, cupG), contact: true },
            ...(stacked ? [{ ...block("lid", 0, 20, 5, 5, 50), contact: true }] : []),
          ],
          joints,
          mounted: true,
          positions: new Map(),
          ...(force
            ? {
                inputs: {
                  simulation_forces: [
                    { piece: "cup", force_n: [0, 0, force], start_s: 0.1, duration_s: 0.1 },
                  ],
                },
              }
            : {}),
        },
        { stepHz },
      );
      try {
        for (let i = 0; i < stepHz / 5; i++) sim.advance(1 / stepHz);
        const trayKg = trayG / 1000;
        const payloadKg = (cupG + (stacked ? 50 : 0)) / 1000;
        const compression = payloadKg * 9.81 - force;
        expect(sim.supportedBy("cup", "tray")).toBe(compression > 0);
        // The stronger brake is initially at rest. Only the final 0.1 s is loaded.
        const net = trayKg * 9.81 + Math.max(0, compression) - friction;
        const fall = 500 * Math.max(0, net / (trayKg + payloadKg)) * (force ? 0.1 : 0.2) ** 2;
        expect(Math.abs(sim.position("tray")! + fall)).toBeLessThan(fall ? 1 : 0.1);
      } finally {
        sim.free();
      }
    }
  },
);

it("holds a 500:1 load at the substep cap and still slips below breakaway", async () => {
  const rapier = await loadRapier();
  for (const fraction of [1, 0.99]) {
    const joints = readJoints({
      joints: [
        {
          id: "tray",
          piece: "tray",
          kind: "slide",
          moves: ["tray"],
          origin_mm: [0, 0, 0],
          axis: [0, 0, 1],
          range: [-100, 100],
          hold: "free",
          friction: fraction * 0.501 * 9.81,
        },
      ],
    });
    const sim = createSimulation(
      rapier,
      {
        pieces: [
          block("base", 100, -200, 5, 5, 100),
          block("tray", 0, 0, 10, 5, 1),
          { ...block("cup", 0, 15, 10, 10, 500), contact: true },
        ],
        joints,
        mounted: true,
        positions: new Map(),
      },
      { stepHz: 120 },
    );
    try {
      for (let i = 0; i < 24; i++) sim.advance(1 / 120);
      const fall = 500 * (1 - fraction) * 9.81 * 0.2 ** 2;
      expect(sim.supportedBy("cup", "tray")).toBe(true);
      expect(Math.abs(sim.position("tray")! + fall)).toBeLessThan(0.1);
    } finally {
      sim.free();
    }
  }
});

async function lift(
  trayGrams: number,
  mode: "attached" | "resting" | "beside" | "landing" | "stacked" | "split" | "compound",
) {
  const trays =
    mode === "split"
      ? [block("tray", -6, 0, 5, 5, trayGrams / 2), block("rail", 6, 0, 5, 5, trayGrams / 2)]
      : [block("tray", 0, 0, 25, 5, trayGrams)];
  const height = mode === "landing" ? 65 : 15;
  const payload = (100 - trayGrams) / (mode === "stacked" ? 2 : 1);
  const carried = [
    ...trays,
    {
      ...block("cup", mode === "beside" ? 100 : 0, height, 10, 10, payload),
      contact: mode !== "attached",
      ...(mode === "compound"
        ? {
            collisionHulls: [5, -5].map(
              (dz) => block("half", 0, height + dz, 10, 5, payload / 2).triangles,
            ),
          }
        : {}),
    },
  ];
  // Visit the upper payload first so the test also covers out-of-order support chains.
  if (mode === "stacked")
    carried.splice(1, 0, { ...block("lid", 0, 35, 10, 10, payload), contact: true });
  const sim = createSimulation(await loadRapier(), {
    joints: slide(carried.map((piece) => piece.id)),
    pieces: [block("base", 0, -20, 20, 5, 100), ...carried],
    mounted: true,
    benchSweep: true,
    positions: new Map(),
  });
  try {
    let start = 0;
    let maxGap = 0;
    for (let step = 1; step <= 240; step++) {
      sim.advance(1 / 240);
      const travel = sim.position("lift") ?? Number.NaN;
      if (step === 120) start = travel;
      if (mode === "beside" || (mode === "landing" && step < 120)) continue;
      const motions = sim.motions();
      const motion = motions.get("cup");
      if (!motion) throw new Error("Missing cup motion");
      const bottom = new Vector3(0, 0, height - 10).applyMatrix4(motion);
      maxGap = Math.max(maxGap, Math.abs(bottom.z - (5 + travel)));
      if (mode === "stacked") {
        const lid = motions.get("lid");
        if (!lid) throw new Error("Missing lid motion");
        const interfacePoint = new Vector3(0, 0, 25);
        maxGap = Math.max(
          maxGap,
          Math.abs(
            interfacePoint.clone().applyMatrix4(lid).z - interfacePoint.applyMatrix4(motion).z,
          ),
        );
      }
    }
    if (mode === "stacked") {
      expect(sim.supportedBy("lid", "cup")).toBe(true);
      expect(sim.supportedBy("cup", "lid")).toBe(false);
      expect(sim.supportedBy("lid", "tray")).toBe(false);
    }
    return { speed: ((sim.position("lift") ?? Number.NaN) - start) / 0.5, maxGap };
  } finally {
    sim.free();
  }
}

it("transfers horizontal tray motion through friction at either contact surface", async () => {
  async function travel(tray: number, cup: number) {
    const sim = createSimulation(await loadRapier(), {
      joints: slide(["tray", "cup"], 100, 4).map((j) => ({ ...j, axis: [1, 0, 0] as const })),
      pieces: [
        block("base", 0, -20, 20, 5, 100),
        { ...block("tray", 0, 0, 60, 5, 100), surfaceFriction: tray },
        { ...block("cup", 0, 15, 10, 10, 50), contact: true, surfaceFriction: cup },
      ],
      mounted: true,
      benchSweep: true,
      positions: new Map(),
    });
    try {
      for (let i = 0; i < 12; i++) sim.advance(1 / 30);
      expect(sim.position("lift")).toBeGreaterThan(30);
      return sim.motions().get("cup")?.elements[12] ?? 0;
    } finally {
      sim.free();
    }
  }
  expect(Math.abs(await travel(0, 0))).toBeLessThan(1);
  expect(await travel(1, 0)).toBeGreaterThan(30);
  expect(await travel(0, 1)).toBeGreaterThan(30);
});

describe("load transfer on a vertical slide", () => {
  // 100 g weighs 0.981 N, half the stall force, so steady speed is half of 200 mm/s.
  it.each([10, 50, 90])("lifts 100 g total at half speed with a %i g tray", async (grams) => {
    for (const mode of ["attached", "resting", "stacked", "compound"] as const) {
      const { speed, maxGap } = await lift(grams, mode);
      expect(maxGap).toBeLessThan(0.5);
      expect(Math.abs(speed - 100)).toBeLessThanOrEqual(1);
    }
  });

  it("counts one payload only once when it bridges two rails on the same slide", async () => {
    const { speed, maxGap } = await lift(50, "split");
    expect(maxGap).toBeLessThan(0.5);
    expect(Math.abs(speed - 100)).toBeLessThanOrEqual(1);
  });

  it("lets the payload coast under gravity after a hard stop, then settle back on the tray", async () => {
    const sim = createSimulation(await loadRapier(), {
      joints: slide(["tray", "rail", "cup"], 1000, 4),
      pieces: [
        block("base", 0, -20, 20, 5, 100),
        block("stop", 20, 65, 5, 5, 100),
        block("tray", 0, 0, 25, 5, 49),
        block("rail", 0, -8, 10, 2, 1),
        { ...block("cup", 0, 15, 10, 10, 50), contact: true },
      ],
      mounted: true,
      benchSweep: true,
      positions: new Map(),
      holdAtEnd: true,
    });
    try {
      const rise = (steps: number) => {
        for (let i = 0; i < steps; i++) sim.advance(1 / 240);
        const motion = sim.motions().get("cup");
        if (!motion) throw new Error("Missing cup motion");
        return new Vector3(0, 0, 15).applyMatrix4(motion).z - 15;
      };
      expect(sim.supportedBy("cup", "tray")).toBe(false);
      rise(5);
      expect(sim.supportedBy("cup", "tray")).toBe(true);
      expect(sim.supportedBy("cup", "rail")).toBe(false);
      const before = rise(25);
      const peak = rise(10);
      expect(sim.supportedBy("cup", "tray")).toBe(false);
      const after = rise(10);
      expect(sim.position("lift")).toBeCloseTo(55, 0);
      expect(peak).toBeGreaterThan(75);
      // Second difference of the free flight trajectory is -g times the squared sample interval.
      expect(before - 2 * peak + after).toBeCloseTo(-9810 * (10 / 240) ** 2, 1);
      expect(rise(70)).toBeCloseTo(55, 0);
      expect(sim.supportedBy("cup", "tray")).toBe(true);
    } finally {
      sim.free();
    }
  });

  it("takes up the weight of a payload after it lands on the moving tray", async () => {
    const { speed, maxGap } = await lift(50, "landing");
    expect(maxGap).toBeLessThan(0.5);
    expect(Math.abs(speed - 100)).toBeLessThanOrEqual(1);
  });

  it("excludes a loose mass beside the tray even when listed in the moving assembly", async () => {
    const { speed } = await lift(50, "beside");
    expect(Math.abs(speed - 150)).toBeLessThanOrEqual(1);
  });
});

it("keeps a gap open and senses a load on the second rail without duplicating mass", async () => {
  const base = block("base", 0, -20, 30, 5, 100);
  const tray = block("tray", 0, 0, 25, 5, 50);
  const rails = [-15, 15].map((x) => block("rail", x, 0, 5, 5, 25).triangles);
  const model = {
    mounted: true,
    benchSweep: true,
    positions: new Map(),
    joints: slide(["tray", "cup"]),
  };
  const R = await loadRapier();
  const fixedRails = createSimulation(R, {
    ...model,
    joints: [],
    pieces: [
      base,
      { ...tray, collisionHulls: rails },
      { ...block("cup", 0, 8, 3, 3, 50), contact: true },
      { ...block("weight", 15, 8, 3, 3, 50), contact: true },
    ],
  });
  try {
    for (let i = 0; i < 24; i++) fixedRails.advance(1 / 240);
    expect(fixedRails.supportedBy("weight", "tray")).toBe(true);
    expect(fixedRails.motions().get("cup")!.elements[14]).toBeLessThan(-10);
  } finally {
    fixedRails.free();
  }
  function make(x: number, z: number, compound: boolean) {
    const cup = { ...block("cup", x, z, 3, 3, 50), contact: true };
    return createSimulation(R, {
      ...model,
      pieces: [base, compound ? { ...tray, collisionHulls: rails } : tray, cup],
    });
  }
  expect(() => make(0, 0, false)).toThrow(/inside/);
  const gap = make(0, 0, true);
  try {
    gap.advance(1 / 30);
    expect(gap.supportedBy("cup", "tray")).toBe(false);
    expect(gap.motions().get("cup")!.elements[14]).toBeLessThan(-3);
  } finally {
    gap.free();
  }
  const pair = make(15, 8, true);
  const solid = make(15, 8, false);
  try {
    expect(pair.energy().gravitationalJ).toBeCloseTo(solid.energy().gravitationalJ, 7);
    for (let i = 0; i < 120; i++) pair.advance(1 / 240);
    expect(pair.supportedBy("cup", "tray")).toBe(true);
    expect(pair.position("lift")).toBeGreaterThan(35);
  } finally {
    pair.free();
    solid.free();
  }
});
