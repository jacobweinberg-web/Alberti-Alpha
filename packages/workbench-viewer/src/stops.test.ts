import { BoxGeometry } from "three";
import { expect, it } from "vite-plus/test";

import { readJoints } from "./joints.ts";
import { measureLift } from "./lift.ts";
import { createPreview } from "./preview.ts";
import { createSimulation, loadRapier, type PhysicsPiece } from "./physics.ts";

function cube(id: string, x: number, massG: number, z = 0): PhysicsPiece {
  return {
    id,
    massG,
    centerOfMassMm: [x, 0, z],
    triangles: Float32Array.from(
      new BoxGeometry(10, 10, 10).translate(x, 0, z).toNonIndexed().getAttribute("position").array,
    ),
  };
}

it.each([120, 240, 480, 960] as const)(
  "transfers an inelastic elbow impulse to its rotating parent at %i Hz",
  async (stepHz) => {
    const plate = (id: string, x: number, z: number): PhysicsPiece => ({
      ...cube(id, x, 100, z),
      triangles: Float32Array.from(
        new BoxGeometry(100, 100, 10).translate(x, 0, z).toNonIndexed().getAttribute("position")
          .array,
      ),
    });
    // The child centre traces a 50 mm orbit. Its spin is independent until
    // the stop engages, then both plates share the pulse's angular momentum.
    const spin = (0.1 * 0.1 ** 2) / 6;
    const orbit = spin + 0.1 * 0.05 ** 2;
    const pulse = 0.05;
    for (const [parent, child] of [
      [25, 40],
      [-25, 25],
    ] as const) {
      const expected = ((parent + child) * 0.001 * pulse) / (orbit + spin);
      const before = 0.5 * (pulse * 0.001) ** 2 * (parent ** 2 / orbit + child ** 2 / spin);
      for (const sign of [-1, 1]) {
        const hinge = { kind: "hinge", axis: [0, 0, 1], hold: "free", damping: 0 };
        const sim = createSimulation(
          await loadRapier(),
          {
            mounted: true,
            positions: new Map(),
            pieces: [plate("parent", 0, 0), plate("child", 50, 20), cube("base", 0, 100, -200)],
            joints: readJoints({
              joints: [
                {
                  ...hinge,
                  id: "shaft",
                  piece: "parent",
                  moves: ["parent", "child"],
                  origin_mm: [0, 0, 0],
                  range: [-180, 180],
                },
                {
                  ...hinge,
                  id: "elbow",
                  piece: "child",
                  moves: ["child"],
                  origin_mm: [50, 0, 20],
                  range: sign > 0 ? [-10, 60] : [-60, 10],
                },
              ],
            }),
            inputs: {
              simulation_torques: [
                { piece: "parent", torque_n_mm: [0, 0, sign * parent], duration_s: pulse },
                { piece: "child", torque_n_mm: [0, 0, sign * child], duration_s: pulse },
                {
                  piece: "child",
                  torque_n_mm: [0, 0, -sign * 10],
                  start_s: 0.25,
                  duration_s: 0.025,
                },
              ],
            },
          },
          { stepHz },
        );
        try {
          sim.advance(0.075);
          const kinetic = () => sim.energy().translationalJ + sim.energy().rotationalJ;
          expect(Math.abs(kinetic() / before - 1)).toBeLessThan(0.005);
          sim.advance(0.125);
          const angle = sim.position("shaft")!;
          sim.advance(0.05);
          const omega = ((sim.position("shaft")! - angle) * Math.PI) / 180 / 0.05;
          expect(Math.abs(omega - sign * expected)).toBeLessThan(0.01);
          expect(Math.abs(sim.position("elbow")! - sign * 60)).toBeLessThan(0.01);
          expect(Math.abs(kinetic() - 0.5 * (orbit + spin) * expected ** 2) / before).toBeLessThan(
            0.005,
          );
          // Once unloaded, the stop transmits no reverse torque. The child
          // gains 1.5 rad/s relative to the plate, then coasts.
          sim.advance(0.025);
          const released = sim.position("elbow")!;
          sim.advance(0.025);
          const rate = ((sim.position("elbow")! - released) * Math.PI) / 180 / 0.025;
          expect(Math.abs(rate + sign * 1.5)).toBeLessThan(0.01);
        } finally {
          sim.free();
        }
      }
    }
  },
);

it.each([120, 240, 480, 960] as const)(
  "limits a torque pulse at the physical hinge stop at %i Hz",
  async (stepHz) => {
    for (const sign of [-1, 1]) {
      const model = {
        pieces: [cube("rotor", 20, 3), bar("base", 0, -40)],
        joints: readJoints({
          joints: [
            {
              id: "spin",
              kind: "hinge",
              piece: "rotor",
              moves: ["rotor"],
              origin_mm: [0, 0, 0],
              axis: [0, -sign, 0],
              range: [-10, 10],
              drive: "motor",
              speed: 100,
              effort: 1,
              friction: 0,
            },
          ],
        }),
        mounted: true,
        inputs: {
          simulation_torques: [{ piece: "rotor", torque_n_mm: [0, -100, 0], duration_s: 0.02 }],
        },
      };
      const { measurements } = await measureLift(model, "rotor", stepHz / 20, 0, { stepHz });
      expect(measurements.peak_mm).toBeCloseTo(20 * Math.sin(Math.PI / 18), 4);
      const sim = createSimulation(
        await loadRapier(),
        { ...model, positions: new Map() },
        { stepHz },
      );
      try {
        sim.advance(1 / 60);
        expect(sim.position("spin")).toBeCloseTo(sign * 10, 4);
        // A single-step impact can have zero speed at both ends but still do work.
        expect(Math.abs(sim.energy().positiveExternalWorkJ - (0.1 * Math.PI) / 18)).toBeLessThan(
          0.0006,
        );
        sim.advance(1 / 30);
        expect(sign * sim.position("spin")!).toBeLessThan(10);
      } finally {
        sim.free();
      }
    }
  },
);

it.each([240, 480] as const)(
  "keeps the same coaxial response with an unrelated loose mass at %i Hz",
  async (stepHz) => {
    const rotor = cube("rotor", 1, 5);
    const tip: PhysicsPiece = {
      id: "tip",
      massG: 100,
      centerOfMassMm: [0, 20, 0],
      triangles: Float32Array.from(
        new BoxGeometry(50, 10, 50).translate(0, 20, 0).toNonIndexed().getAttribute("position")
          .array,
      ),
    };
    const extra = { ...cube("extra", 40, 1, -30), contact: true, supportId: "base" };
    for (const [friction, range] of [
      [0, [-179, 179]],
      [0.000001, [-179, 179]],
      [0, [-90, 0]],
    ] as const) {
      const joints = readJoints({
        joints: [
          {
            id: "spin",
            kind: "hinge",
            piece: "rotor",
            moves: ["rotor", "tip"],
            origin_mm: [0, 0, 0],
            axis: [0, -1, 0],
            range: [0, 90],
            drive: "motor",
            speed: 100,
            effort: 10,
            friction: 0,
          },
          {
            id: "tip",
            kind: "hinge",
            piece: "tip",
            moves: ["tip"],
            origin_mm: [0, 20, 0],
            axis: [0, -1, 0],
            range,
            hold: "free",
            friction,
          },
        ],
      });
      for (const loose of [false, true]) {
        const model = {
          joints,
          mounted: true,
          pieces: [rotor, tip, bar("base", 0, -40), ...(loose ? [extra] : [])],
          inputs: {
            simulation_controller: {
              version: 1,
              box: "base",
              joint: "spin",
              ticks: 12,
              states: [{ target: 90, when: "after_ticks", value: 12, next: 0 }],
            },
          },
        };
        const { measurements } = await measureLift(model, "rotor", stepHz / 5, 0, { stepHz });
        // The 1 mm arm can turn at most 20 degrees in 0.2 s.
        expect(measurements.peak_mm).toBeLessThanOrEqual(Math.sin(Math.PI / 9));
        expect(measurements.peak_mm).toBeGreaterThan(0.33);
      }
    }
  },
);

it("keeps a driven guide within its speed rating when a heavy carriage slides freely along it", async () => {
  const joints = readJoints({
    joints: [
      {
        id: "guide",
        kind: "slide",
        piece: "guide",
        moves: ["guide", "cart"],
        origin_mm: [0, 0, 0],
        axis: [1, 0, 0],
        range: [-100, 100],
        drive: "motor",
        speed: 100,
        effort: 5,
      },
      {
        id: "cart",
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
  for (const stepHz of [240, 480] as const) {
    const sim = createSimulation(
      await loadRapier(),
      {
        pieces: [cube("guide", 0, 1), cube("cart", 150, 100), bar("base", 0, -200)],
        joints,
        mounted: true,
        positions: new Map(),
        inputs: {
          simulation_controller: {
            version: 1,
            box: "base",
            joint: "guide",
            ticks: 12,
            states: [{ target: 80, when: "after_ticks", value: 12, next: 0 }],
          },
        },
      },
      { stepHz },
    );
    try {
      let prev = 0;
      for (let tick = 0; tick < stepHz / 5; tick++) {
        sim.advance(1 / stepHz);
        const pos = sim.position("guide")!;
        expect((pos - prev) * stepHz).toBeLessThan(100.1);
        prev = pos;
      }
      expect(prev).toBeCloseTo(20, 1);
    } finally {
      sim.free();
    }
  }
});

it.each([-200, -1000])(
  "conserves yaw momentum and bounds motor energy with the floor datum at %i mm",
  async (datum) => {
    const axis = { kind: "hinge", origin_mm: [0, 0, 0], axis: [0, 0, 1], friction: 0 };
    const joints = readJoints({
      joints: [
        {
          ...axis,
          id: "shaft",
          piece: "rotor",
          moves: ["rotor", "tip"],
          range: [-150, 150],
          speed: 90,
          effort: 50,
          drive: "motor",
        },
        { ...axis, id: "tip", piece: "tip", moves: ["tip"], range: [0, 360], hold: "free" },
      ],
    });
    const pieces = [
      cube("base", 0, 1, -20),
      cube("rotor", 0, 100),
      cube("tip", 0, 50, 20),
      { ...cube("floor", 100, 1, datum), contact: true },
    ];
    const reduced = (((0.001 * 0.1) / 0.101) * 0.01 ** 2) / 6;
    for (const stepHz of [120, 240, 480, 960] as const) {
      const sim = createSimulation(
        await loadRapier(),
        {
          pieces,
          joints,
          positions: new Map(),
          mounted: false,
          inputs: {
            simulation_controller: {
              version: 1,
              box: "base",
              joint: "shaft",
              ticks: 6,
              states: [{ target: 90, when: "after_ticks", value: 6, next: 0 }],
            },
          },
        },
        { stepHz },
      );
      try {
        for (let i = 0; i < stepHz / 10; i++) {
          sim.advance(1 / stepHz);
          expect(sim.energy().rotationalJ).toBeLessThanOrEqual(
            (1.001 * reduced * (Math.PI / 2) ** 2) / 2,
          );
        }
        // No external yaw torque. The free tip stays inertially still,
        // and equal size cubes rotate in inverse proportion to their mass.
        const motions = sim.motions();
        const yaw = (id: string) => {
          const m = motions.get(id)!.elements;
          return Math.atan2(m[1]!, m[0]!);
        };
        expect(yaw("tip")).toBeCloseTo(0, 5);
        expect(yaw("base") + 100 * yaw("rotor")).toBeCloseTo(0, 4);
        expect(sim.position("shaft")).toBeCloseTo(9, 1);
      } finally {
        sim.free();
      }
    }
  },
);

it("a shaft hitting a stop cannot spin a free coaxial rotor", async () => {
  const axis = { kind: "hinge", origin_mm: [0, 0, 0], axis: [0, 0, 1], hold: "free", friction: 0 };
  for (const stepHz of [120, 240, 480, 960] as const) {
    const sim = createSimulation(
      await loadRapier(),
      {
        pieces: [cube("base", 0, 1, -20), cube("shaft", 0, 10), cube("tip", 0, 100, 20)],
        joints: readJoints({
          joints: [
            { ...axis, id: "shaft", piece: "shaft", moves: ["shaft", "tip"], range: [-10, 10] },
            { ...axis, id: "tip", piece: "tip", moves: ["tip"], range: [0, 360] },
          ],
        }),
        mounted: true,
        positions: new Map(),
        inputs: {
          simulation_torques: [
            { piece: "shaft", torque_n_mm: [0, 0, 100], duration_s: 0.02 },
            // A later return stroke cannot affect the first impact's work.
            { piece: "shaft", torque_n_mm: [0, 0, -100], start_s: 0.2, duration_s: 0.02 },
          ],
        },
      },
      { stepHz },
    );
    try {
      for (let i = 0; i < stepHz / 10; i++) {
        sim.advance(1 / stepHz);
        const m = sim.motions().get("tip")!.elements;
        expect(Math.abs(Math.atan2(m[1], m[0]))).toBeLessThan(1e-5);
      }
      expect(sim.energy().rotationalJ).toBeLessThan(1e-9);
      expect(sim.energy().positiveExternalWorkJ).toBeCloseTo((0.1 * Math.PI) / 18, 4);
    } finally {
      sim.free();
    }
  }
});

it("counts whole turns through rapid acceleration and reversal of a geared wheel", async () => {
  const dt = 1 / 960;
  const turn = 2 * Math.PI;
  const wheel: PhysicsPiece = {
    id: "wheel",
    massG: 0.1,
    centerOfMassMm: [0, 0, 0],
    triangles: Float32Array.from(
      new BoxGeometry(10, 10, 10).toNonIndexed().getAttribute("position").array,
    ),
  };
  // Equal wheel and reflected shaft inertias. Spin up to three turns per
  // tick, coast, reverse in one tick, coast, and brake back to rest.
  const inertia = (0.0001 * 0.01 ** 2) / 6;
  const torque = (1000 * 2 * inertia * 3 * turn) / dt ** 2;
  const joints = readJoints({
    joints: [
      {
        id: "spin",
        kind: "hinge",
        piece: "wheel",
        moves: ["wheel"],
        origin_mm: [0, 0, 0],
        axis: [0, 0, 1],
        range: [-180, 180],
        drive: "gear",
        speed: (3 * 360) / dt,
        effort: 200,
        gear_inertia: inertia,
      },
    ],
  });
  const sim = createSimulation(
    await loadRapier(),
    {
      pieces: [wheel, bar("datum", 0, -30)],
      joints,
      mounted: true,
      positions: new Map(),
      inputs: {
        simulation_torques: [1, -2, 1].map((gain, i) => ({
          piece: "wheel",
          torque_n_mm: [0, 0, gain * torque],
          start_s: 2 * i * dt,
          duration_s: dt,
        })),
      },
    },
    { stepHz: 960, solverIterations: 4 },
  );
  try {
    // Four semi-implicit iterations, each advancing at the end rate.
    for (const turns of [1.875, 4.875, 4.125, 1.125, 0]) {
      sim.advance(dt);
      expect(sim.gearReading!().position / turn).toBeCloseTo(turns, 4);
    }
  } finally {
    sim.free();
  }
});

function radialSlide(sign: number, friction: number, wide: boolean) {
  const cube = (id: string, x: number): PhysicsPiece => ({
    id,
    massG: 10,
    centerOfMassMm: [x, 10, 0],
    triangles: Float32Array.from(
      new BoxGeometry(10, 10, 10).translate(x, 10, 0).toNonIndexed().getAttribute("position").array,
    ),
  });
  const limit = wide ? 270 : 150;
  return {
    mounted: true,
    pieces: [bar("datum", 0, -100), cube("wheel", 30), cube("tip", 50)],
    positions: new Map([
      ["pivot", wide ? sign * 210 : 0],
      ["extension", 5],
    ]),
    joints: readJoints({
      joints: [
        {
          id: "pivot",
          kind: "hinge",
          piece: "wheel",
          moves: ["wheel", "tip"],
          origin_mm: [30, 10, 0],
          axis: [0, 0, 1],
          range: sign > 0 ? [0, limit] : [-limit, 0],
          hold: "free",
          damping: 1,
        },
        {
          id: "extension",
          kind: "slide",
          piece: "tip",
          moves: ["tip"],
          origin_mm: [50, 10, 0],
          axis: [1, 0, 0],
          range: [0, 10],
          hold: "free",
          friction,
        },
      ],
    }),
    inputs: {
      simulation_torques: [{ piece: "wheel", torque_n_mm: [0, 0, sign * 2], duration_s: 2 }],
    },
  };
}

it.each([-1, 1])("keeps a wide hinge and child in design coordinates (sign %i)", async (sign) => {
  const sim = createPreview(await loadRapier(), radialSlide(sign, 0, true));
  if (!("position" in sim)) throw new Error("Expected a rigid body preview");
  try {
    expect(sim.position("pivot")).toBeCloseTo(sign * 210, 3);
    expect(sim.position("extension")).toBeCloseTo(5, 3);
    for (let i = 0; i < 480; i++) sim.advance(1 / 240);
    expect(sim.position("pivot")).toBeCloseTo(sign * 270, 2);
    // A free radial slide travels outward as the wheel spins.
    expect(sim.position("extension")).toBeCloseTo(10, 1);
    const tip = sim.motions().get("tip")!.elements;
    expect(50 * tip[0] + 10 * tip[4] + tip[12]).toBeCloseTo(30, 1);
    expect(50 * tip[1] + 10 * tip[5] + tip[13]).toBeCloseTo(10 - sign * 30, 1);
  } finally {
    sim.free();
  }
});

it.each([240, 960] as const)(
  "keeps parent damping continuous at zero slide friction (%i Hz)",
  async (stepHz) => {
    const rapier = await loadRapier();
    const response = (friction: number) => {
      const sim = createSimulation(rapier, radialSlide(1, friction, false), { stepHz });
      try {
        let angle = 0;
        let peak = 0;
        for (let i = 0; i < stepHz / 10; i++) {
          sim.advance(1 / stepHz);
          const next = sim.position("pivot")!;
          peak = Math.max(peak, (Math.abs(next - angle) * stepHz * Math.PI) / 180);
          angle = next;
        }
        return { angle, peak, slide: sim.position("extension")! };
      } finally {
        sim.free();
      }
    };
    const free = response(0);
    const tiny = response(1e-12);
    // At 25 mm and 2 rad/s the centrifugal load is 0.001 N.
    const slipping = response(0.0005);
    const held = response(0.002);
    expect(held.slide).toBeCloseTo(5, 2);
    expect(slipping.slide).toBeGreaterThan(5.1);
    expect(slipping.slide).toBeLessThan(free.slide);
    // Torque/damping gives 2 rad/s. Both cubes contribute to the initial inertia.
    const inertia = 0.01 * ((2 * 0.01 ** 2) / 6 + 0.025 ** 2);
    const tau = inertia / 0.001;
    const fixedRadiusAngle = (2 * (0.1 - tau * (1 - Math.exp(-0.1 / tau))) * 180) / Math.PI;
    expect(Math.abs(held.angle - fixedRadiusAngle)).toBeLessThan(0.1);
    expect(Math.abs(free.angle - held.angle)).toBeLessThan(0.05);
    expect(free.peak).toBeCloseTo(2, 1);
    expect(tiny.peak).toBeCloseTo(free.peak, 3);
    expect(tiny.angle).toBeCloseTo(free.angle, 3);
  },
);

it.each([-1, 1])(
  "holds a radial slide against centrifugal load through the hinge stop (sign %i)",
  async (sign) => {
    const sim = createSimulation(await loadRapier(), radialSlide(sign, 1, true));
    try {
      let drift = 0;
      for (let i = 0; i < 480; i++) {
        sim.advance(1 / 240);
        drift = Math.max(drift, Math.abs(sim.position("extension")! - 5));
      }
      expect(sim.position("pivot")).toBeCloseTo(sign * 270, 2);
      expect(drift).toBeLessThan(0.02);
    } finally {
      sim.free();
    }
  },
);

function bar(id: string, x: number, z: number): PhysicsPiece {
  const mesh = new BoxGeometry(200, 10, 10).translate(x, 0, z).toNonIndexed();
  return {
    id,
    massG: 100,
    centerOfMassMm: [x, 0, z],
    triangles: Float32Array.from(mesh.getAttribute("position").array),
  };
}

// From rest, I * omega² / 2 = m g r sin(theta). Substitute theta = u²
// to remove the singularity at release, then integrate with midpoint samples.
function timeToStop() {
  const inertiaPerKg = 0.1 ** 2 + (0.2 ** 2 + 0.01 ** 2) / 12;
  const du = Math.sqrt(Math.PI / 3) / 256;
  let time = 0;
  for (let i = 0; i < 256; i++) {
    const u = (i + 0.5) * du;
    time += 2 * u * du * Math.sqrt(inertiaPerKg / (2 * 9.81 * 0.1 * Math.sin(u * u)));
  }
  return time;
}

it("arrests an undamped falling bar at either hinge stop without injecting energy", async () => {
  const rapier = await loadRapier();
  const impactTime = timeToStop();
  const dropJ = 0.1 * 9.81 * 0.1 * Math.sin(Math.PI / 3);
  // The fixed datum keeps the floor well below the entire swept volume.
  const pieces = [bar("load", 100, 0), bar("datum", 0, -400)];
  for (const sign of [-1, 1]) {
    const joints = readJoints({
      joints: [
        {
          id: "pivot",
          kind: "hinge",
          piece: "load",
          moves: ["load"],
          origin_mm: [0, 0, 0],
          axis: [0, sign, 0],
          range: sign > 0 ? [-10, 60] : [-60, 10],
          hold: "free",
          damping: 0,
        },
      ],
    });
    for (const stepHz of [120, 240, 480, 960] as const) {
      for (const solverIterations of [4, 8, 16] as const) {
        const sim = createSimulation(
          rapier,
          { pieces, joints, mounted: true, benchSweep: true, positions: new Map() },
          { stepHz, solverIterations },
        );
        try {
          const initial = sim.energy().totalJ;
          let peakKinetic = 0;
          let postKinetic = 0;
          let maxGain = 0;
          let overshoot = 0;
          let rebound = 0;
          let impact = Infinity;
          for (let tick = 1; tick <= stepHz; tick++) {
            sim.advance(1 / stepHz);
            const angle = sign * (sim.position("pivot") ?? NaN);
            const e = sim.energy();
            const kinetic = e.translationalJ + e.rotationalJ;
            maxGain = Math.max(maxGain, e.totalJ - initial);
            peakKinetic = Math.max(peakKinetic, kinetic);
            overshoot = Math.max(overshoot, angle - 60);
            if (angle > 59 && kinetic < dropJ / 2) impact = Math.min(impact, tick / stepHz);
            if (Number.isFinite(impact)) {
              rebound = Math.max(rebound, 60 - angle);
              postKinetic = Math.max(postKinetic, kinetic);
            }
          }
          const label = JSON.stringify({ sign, stepHz, solverIterations });
          expect(Math.abs(impact - impactTime), label).toBeLessThan(1.5 / stepHz);
          expect(peakKinetic / dropJ, label).toBeGreaterThan(0.94);
          expect(maxGain / dropJ, label).toBeLessThan(0.001);
          expect(postKinetic / dropJ, label).toBeLessThan(0.001);
          expect(overshoot, label).toBeLessThan(0.01);
          expect(rebound, label).toBeLessThan(0.01);
        } finally {
          sim.free();
        }
      }
    }
  }
});
