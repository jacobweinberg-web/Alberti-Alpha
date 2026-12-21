import { BoxGeometry, Quaternion, Vector3 } from "three";
import { describe, expect, it } from "vite-plus/test";

import { readJoints } from "./joints.ts";
import { createPreview } from "./preview.ts";
import { travelController } from "./travelControl.ts";
import { breakaway } from "./inspectionFrames.ts";
import { loadRapier, type PhysicsPiece } from "./physics.ts";
import {
  coupledMotions,
  createGearSimulation,
  loopMarker,
  readGearTrain,
  type GearTrain,
} from "./gearTrain.ts";

const input = {
  id: "drive",
  pieces: ["pinion"],
  center_mm: [10, 20, 0],
  ratio: 1,
  inertia_kg_m2: 0.001,
} as const;
const output = {
  id: "output",
  pieces: ["wheel"],
  center_mm: [40, 20, 0],
  ratio: -0.25,
  inertia_kg_m2: 0.016,
} as const;
const pair: GearTrain = {
  shafts: [input, output],
  input_rpm: 60,
  torque_n_mm: 100,
  load_n_mm: 160,
  efficiency: 0.8,
  backlash_deg: 0,
};

const poweredTrain = (train: Parameters<typeof createGearSimulation>[0]) =>
  createGearSimulation(train, true);

it("leaves a transmission at rest until commanded", () => {
  const sim = createGearSimulation(pair);
  sim.advance(0.5);
  expect(sim.state().inputRpm).toBe(0);
  sim.setDirection(1);
  sim.advance(0.5);
  expect(sim.state().inputRpm).toBeGreaterThan(0);
});

describe("coupled rotation", () => {
  it("runs an open drive in the same direction and wraps its marker in either direction", () => {
    const loop = {
      ...pair,
      kind: "belt",
      shafts: [input, { ...output, ratio: 1 }],
      radii_mm: [5, 5],
      advance_mm_per_rad: 5,
      face_mm: 4,
      load_n_mm: 0,
    };
    const parts = new Set(["pinion", "wheel"]);
    const train = readGearTrain({ gear_train: loop }, parts)!;
    const marker = loopMarker(train)!;
    expect(marker(0)).toEqual([10, 15, 2]);
    expect(marker(6)).toEqual([40, 15, 2]);
    expect(marker(-Math.PI / 2)[0]).toBeCloseTo(5);
    expect(marker(12 + Math.PI * 2)[0]).toBeCloseTo(10);
    // Rotate the complete path through 90 degrees about the driver.
    const vertical = loopMarker({
      ...train,
      shafts: [input, { ...output, ratio: 1, center_mm: [10, 50, 0] }],
    })!;
    for (const angle of [-4, 0, 1, 7, 11]) {
      const [x, y] = marker(angle);
      const [u, v] = vertical(angle);
      expect(u).toBeCloseTo(10 - (y - 20), 11);
      expect(v).toBeCloseTo(20 + (x - 10), 11);
    }
    const sim = poweredTrain(train);
    sim.advance(20);
    expect(sim.state().outputRpm).toBeCloseTo(60);
    const chain = readGearTrain(
      { gear_train: { ...loop, kind: "chain", advance_mm_per_rad: 4.9 } },
      parts,
    )!;
    expect(loopMarker(chain)!(1)[0]).toBeCloseTo(14.9);
    expect(readGearTrain({ gear_train: { ...loop, shafts: pair.shafts } }, parts)).toBeNull();
    expect(readGearTrain({ gear_train: { ...loop, radii_mm: [20, 20] } }, parts)).toBeNull();
  });

  describe("lead screw", () => {
    const travel = -0.004 / (2 * Math.PI);
    const coupling = { joint: "travel", travel_per_rad: travel };
    const screw = { ...input, id: "screw", pieces: ["screw"], inertia_kg_m2: 1e-7 };
    const drive = {
      ...pair,
      kind: "lead_screw",
      shafts: [screw],
      coupling,
      load_n_mm: 0,
      backlash_deg: 9,
    };
    const slide = {
      id: "travel",
      kind: "slide",
      piece: "nut",
      moves: ["nut"],
      origin_mm: [10, 20, 0],
      axis: [0, 0, 1],
      range: [0, 30],
      drive: "screw",
      gear_inertia: 1e-7 / travel ** 2,
      speed: 4,
      effort: 0.08 / Math.abs(travel),
      backlash: 0.1,
    };
    const extras = { mounted: "base", gear_train: drive, joints: [slide] };
    const parts = new Set(["screw", "nut"]);
    const train = readGearTrain(extras, parts)!;
    it("matches the shaft angle to nut travel and rejects invalid couplings", () => {
      const angular = (distance: number, gap: number) => {
        const moves = coupledMotions({ ...train, coupling }, new Map(), distance, gap);
        return new Vector3(1, 0, 0).transformDirection(moves.get("screw")!);
      };
      expect(angular(0, 0.00005).y).toBeCloseTo(-Math.sin(Math.PI / 40));
      expect(angular(0.001, 0).y).toBeCloseTo(-1);
      expect(
        readGearTrain({ ...extras, joints: [{ ...slide, axis: [1, 0, 0] }] }, parts),
      ).toBeNull();
      expect(
        readGearTrain({ ...extras, gear_train: { ...drive, coupling: undefined } }, parts),
      ).toBeNull();
    });
    const preview = async (position: number, low = 0, forces?: unknown) => {
      const sim = createPreview(await loadRapier(), {
        inputs: { simulation_forces: forces },
        joints: readJoints({ joints: [{ ...slide, range: [low, 30] }] }),
        gearTrain: train,
        positions: new Map([["travel", position]]),
        mounted: true,
        pieces: [...parts].map((id, i) => ({
          id,
          massG: 3,
          centerOfMassMm: null,
          triangles: Float32Array.from(
            new BoxGeometry(5, 5, 5)
              .translate(10, 20, i * 10)
              .toNonIndexed()
              .getAttribute("position").array,
          ),
        })),
      });
      if (!("state" in sim && "free" in sim)) throw new Error("Expected coupled preview");
      return sim;
    };
    it("shares the gravity impulse with the unpowered shaft after the nut takes up play", async () => {
      const falling = await preview(20, 0, [
        { piece: "nut", force_n: [0, 0, 0.06], start_s: 0.05, duration_s: 0.1 },
      ]);
      try {
        const initial = falling.energy().totalJ;
        const shaft = () =>
          new Vector3(1, 0, 0).transformDirection(falling.motions().get("screw")!);
        const start = shaft();
        for (let i = 0; i < 12; i++) falling.advance(1 / 240);
        const state = falling.state();
        // The shaft starts at rest. After inelastic take-up the gravity impulse
        // is shared by the nut and the reflected inertia, with no motor effort.
        const acceleration = (9.81 * 0.003) / (0.003 + slide.gear_inertia);
        expect(state.engaged).toBe(true);
        expect(Math.abs(state.inputTorqueNmm)).toBe(0);
        expect(state.jointRate).toBeCloseTo(-acceleration * 50, 3);
        expect(state.inputRpm).toBeCloseTo((-state.jointRate! * 60) / 4, 4);
        expect(state.jointPosition).toBeCloseTo(20 - 0.05 - acceleration * 1.25, 2);
        expect(start.angleTo(shaft())).toBeCloseTo(
          ((20 - state.jointPosition! - 0.05) * Math.PI) / 2,
          4,
        );
        expect(falling.energy().totalJ).toBeLessThan(initial);
        // Lift the nut off the flank. The shaft coasts until the opposite face engages.
        falling.advance(1 / 240);
        expect(falling.state().engaged).toBe(false);
        expect(falling.state().inputRpm).toBeCloseTo(state.inputRpm, 4);
        for (let i = 1; i < 24; i++) falling.advance(1 / 240);
        const lifted = falling.state();
        expect(lifted.engaged).toBe(true);
        expect(lifted.inputRpm).toBeLessThan(0);
        const impulse = 0.06 * 0.1 - 0.003 * 9.81 * 0.15;
        expect(lifted.jointRate).toBeCloseTo((1000 * impulse) / (0.003 + slide.gear_inertia), 3);
      } finally {
        falling.free();
      }
    });
    it("takes up play and keeps the descending nut on the loaded flank", async () => {
      const sim = await preview(0);
      try {
        expect(sim.energy().rotationalJ).toBe(0);
        sim.setDirection(1);
        sim.advance(1 / 240);
        const free = sim.state();
        expect(free.engaged).toBe(false);
        expect(free.inputRpm).toBeCloseTo(-60, 3);
        expect(free.outputRpm).toBe(free.inputRpm);
        expect(sim.energy().rotationalJ).toBeCloseTo(
          0.5 * screw.inertia_kg_m2 * (2 * Math.PI) ** 2,
          11,
        );
        for (let i = 1; i < 240; i++) sim.advance(1 / 240);
        sim.setDirection(-1);
        for (let i = 0; i < 24; i++) sim.advance(1 / 240);
        const start = sim.state().jointPosition!;
        // One quarter turn in 0.25 s with a 4 mm lead.
        for (let i = 0; i < 60; i++) sim.advance(1 / 240);
        const state = sim.state();
        expect(state.inputRpm).toBeCloseTo(60, 2);
        expect(state.jointRate).toBeCloseTo(-4, 2);
        expect(state.jointPosition! - start).toBeCloseTo(-1, 2);
        const energy = sim.energy();
        const spin = 0.5 * screw.inertia_kg_m2 * ((state.inputRpm * Math.PI) / 30) ** 2;
        const translation = 0.5 * 0.003 * (state.jointRate! / 1000) ** 2;
        expect(energy.rotationalJ).toBeCloseTo(spin, 11);
        expect(energy.translationalJ).toBeCloseTo(translation, 11);
        expect(energy.totalJ - energy.gravitationalJ).toBeCloseTo(spin + translation, 11);
      } finally {
        sim.free();
      }
    });
    // A nonzero lower stop can leave the solver just shy of the limit,
    // with either sign of residual velocity.
    it.each([0, -0.25, -2])(
      "reports full torque and zero mechanical loss at a %s mm stop",
      async (low) => {
        const parked = await preview(0, low);
        try {
          parked.setDirection(-1);
          for (let i = 0; i < 12; i++) {
            parked.advance(0.1);
            expect(parked.state().jointPosition).toBeGreaterThanOrEqual(low - 0.00005);
          }
          const state = parked.state();
          expect(state.jointPosition).toBeCloseTo(low, 4);
          expect(state.stalled).toBe(true);
          expect(state.inputTorqueNmm).toBeCloseTo(drive.torque_n_mm, 5);
          expect(state.lossW).toBe(0);
        } finally {
          parked.free();
        }
      },
    );
  });
  it("coasts at no-load speed with no steady mesh loss and reverses a stalled drive", () => {
    const free = poweredTrain({ ...pair, load_n_mm: 0, backlash_deg: 0.1 });
    free.advance(5);
    expect(free.state().inputRpm).toBeCloseTo(60, 7);
    expect(free.state().outputRpm).toBeCloseTo(-15, 7);
    expect(free.state().lossW).toBeCloseTo(0, 8);
    const jammed = poweredTrain({ ...pair, load_n_mm: 500, backlash_deg: 9 });
    jammed.advance(2);
    expect(jammed.settled()).toBe(true);
    jammed.setDirection(-1);
    expect(jammed.settled()).toBe(false);
    jammed.advance(0.02);
    expect(jammed.state().engaged).toBe(false);
    jammed.advance(2);
    expect(jammed.state().stalled).toBe(true);
    expect(jammed.state().outputTorqueNmm).toBeCloseTo(320);
  });

  it("balances the motor curve, output torque and dissipated power at steady speed", () => {
    const sim = poweredTrain(pair);
    sim.advance(5);
    const state = sim.state();
    expect(state.inputRpm).toBeCloseTo(30, 8);
    expect(state.outputRpm).toBeCloseTo(-7.5, 8);
    expect(state.inputTorqueNmm).toBeCloseTo(50, 8);
    expect(state.outputTorqueNmm).toBeCloseTo(-160, 8);
    expect(state.lossW).toBeCloseTo(0.01 * Math.PI, 8);
    const power = (rpm: number, nmm: number) => (((rpm * Math.PI) / 30) * nmm) / 1000;
    expect(power(state.inputRpm, state.inputTorqueNmm)).toBeCloseTo(
      power(state.outputRpm, state.outputTorqueNmm) + state.lossW,
      8,
    );
  });

  it("reflects downstream inertia by ratio squared and does not drive through overload", () => {
    const light = poweredTrain(pair);
    const heavy = poweredTrain({
      ...pair,
      shafts: [input, { ...output, inertia_kg_m2: 0.16 }],
    });
    light.advance(0.1);
    heavy.advance(0.1);
    expect(heavy.state().inputRpm).toBeLessThan(light.state().inputRpm);
    const stalled = poweredTrain({ ...pair, load_n_mm: 330 });
    stalled.advance(1);
    expect(stalled.state()).toMatchObject({ engaged: true, stalled: true, inputRpm: 0, lossW: 0 });
    expect(stalled.state().outputTorqueNmm).toBeCloseTo(-320);
  });

  it("coasts through the full output-side play on reversal, including the initial half gap", () => {
    const sim = poweredTrain({ ...pair, backlash_deg: 9 });
    const sampledGap = () => {
      const moves = sim.motions();
      const spin = (piece: string) => {
        const v = new Vector3(1, 0, 0).transformDirection(moves.get(piece)!);
        return Math.atan2(v.y, v.x);
      };
      return ((spin("pinion") * 0.25 + spin("wheel")) * 180) / Math.PI;
    };
    sim.advance(0.05);
    expect(sim.state()).toMatchObject({ engaged: false, outputTorqueNmm: 0 });
    expect(Math.abs(sim.state().outputRpm)).toBe(0);
    sim.advance(0.25);
    expect(sampledGap()).toBeCloseTo(4.5);
    sim.setDirection(-1);
    sim.advance(0.01);
    expect(sim.state()).toMatchObject({ engaged: false, outputTorqueNmm: 0 });
    expect(sim.state().outputRpm).toBeLessThan(0);
    sim.advance(0.3);
    expect(sampledGap()).toBeCloseTo(-4.5);
    sim.advance(5);
    expect(sim.state().outputRpm).toBeCloseTo(7.5, 8);
    expect(sim.state().outputTorqueNmm).toBeCloseTo(160, 8);
  });

  it("turns compound shaft pieces together and uses the signed overall ratio", () => {
    const sim = poweredTrain({
      ...pair,
      shafts: [
        input,
        { ...output, id: "middle", ratio: -0.5, pieces: ["gear", "shaft"] },
        { ...output, ratio: 0.25, center_mm: [70, 20, 0] },
      ],
    });
    sim.advance(5);
    expect(sim.state().shaftRpm.get("middle")).toBeCloseTo(-15);
    expect(sim.state().outputRpm).toBeCloseTo(7.5);
    const moves = sim.motions();
    expect(moves.get("gear")).toEqual(moves.get("shaft"));
    expect(
      new Vector3(40, 20, 0).applyMatrix4(moves.get("shaft")!).distanceTo(new Vector3(40, 20, 0)),
    ).toBeLessThan(1e-8);
  });

  it("orbits planet centres with the carrier while retaining absolute planet spin and a fixed ring", () => {
    const planet = {
      ...output,
      id: "planet",
      pieces: ["planet"],
      ratio: -0.5,
      carrier_ratio: 0.25,
    };
    const ring = { ...input, id: "ring", pieces: ["ring"], ratio: 0 };
    const carrier = { ...input, id: "carrier", pieces: [], ratio: 0.25, inertia_kg_m2: 0 };
    const train = readGearTrain(
      { gear_train: { ...pair, shafts: [input, planet, ring, carrier] } },
      new Set(["pinion", "planet", "ring"]),
    );
    expect(train).not.toBeNull();
    const sim = poweredTrain(train!);
    sim.advance(0.25);
    const moves = sim.motions();
    const origin = new Vector3(...input.center_mm);
    const centre = new Vector3(...planet.center_mm).applyMatrix4(moves.get("planet")!).sub(origin);
    expect(centre.length()).toBeCloseTo(30, 8);
    const spin = (id: string) => {
      const v = new Vector3(1, 0, 0).transformDirection(moves.get(id)!);
      return Math.atan2(v.y, v.x);
    };
    expect(Math.atan2(centre.y, centre.x)).toBeCloseTo(spin("pinion") * 0.25, 8);
    expect(spin("planet")).toBeCloseTo(-0.5 * spin("pinion"), 8);
    expect(spin("ring")).toBeCloseTo(0);
  });

  it("rolls both shaft centres with the carriage while the rack stays fixed", () => {
    const coupling = {
      joint: "travel",
      travel_per_rad: -0.018,
      fixed_rack: true,
      rack_verified: true,
      translating_mass_kg: 0.01,
    };
    const shafts = [
      { ...input, center_mm: [-13.5, 0, 4] as const },
      { ...output, center_mm: [13.5, 0, 4] as const, ratio: -0.5 },
    ];
    const train = { ...pair, shafts, load_n_mm: 0, coupling };
    const joint = {
      id: "travel",
      kind: "slide",
      piece: "carriage",
      moves: ["carriage"],
      axis: [1, 0, 0],
      origin_mm: [0, 0, 0],
      range: [-14, 14],
      gear_inertia: 0.005 / 0.009 ** 2 + 0.01,
      drive: "gear",
      speed: 18 * Math.PI,
      effort: 80 / 9,
    };
    const extras = { mounted: "bolted", gear_train: train, joints: [joint] };
    const pieces = new Set(["pinion", "wheel", "rack", "carriage"]);
    expect(readGearTrain(extras, pieces)).toEqual(train);
    for (const patch of [
      { axis: [-1, 0, 0] },
      { moves: ["carriage", "rack"] },
      { gear_inertia: 0.005 / 0.009 ** 2 },
    ])
      expect(readGearTrain({ ...extras, joints: [{ ...joint, ...patch }] }, pieces)).toBeNull();
    for (const patch of [
      { travel_per_rad: 0.018 },
      { translating_mass_kg: 0 },
      { fixed_rack: "yes" },
      { rack_verified: undefined },
      { rack_verified: false },
    ])
      expect(
        readGearTrain(
          { ...extras, gear_train: { ...train, coupling: { ...coupling, ...patch } } },
          pieces,
        ),
      ).toBeNull();
    for (const mm of [12, -12, 0]) {
      const moves = coupledMotions(train, new Map(), mm / 1000, 0);
      expect(moves.has("rack")).toBe(false);
      for (const shaft of shafts) {
        const transform = moves.get(shaft.pieces[0])!;
        const centre = new Vector3(...shaft.center_mm).applyMatrix4(transform);
        expect(centre.x).toBeCloseTo(shaft.center_mm[0] + mm, 8);
        expect(centre.y).toBeCloseTo(0, 8);
        const spin = new Vector3(1, 0, 0).transformDirection(transform);
        expect(Math.atan2(spin.y, spin.x)).toBeCloseTo((mm * shaft.ratio) / 9, 8);
      }
    }
  });

  it("takes geared motion and power from the rack under load, including reversal", async () => {
    const coupling = {
      joint: "travel",
      travel_per_rad: -0.01,
      fixed_rack: true,
      rack_verified: true,
      translating_mass_kg: 0.01,
    };
    const train = {
      ...pair,
      shafts: [input, { ...output, center_mm: [22.5, 20, 0] as const }],
      load_n_mm: 0,
      backlash_deg: 9,
      coupling,
    };
    const backlash = (train.backlash_deg * Math.PI * 10) / 180;
    const extras = {
      mounted: "bolted",
      gear_train: train,
      joints: [
        {
          id: "travel",
          kind: "slide",
          piece: "carriage",
          moves: ["carriage"],
          axis: [1, 0, 0],
          origin_mm: [0, 0, 0],
          range: [-100, 100],
          gear_inertia: 320.01,
          backlash,
          drive: "gear",
          speed: 5 * Math.PI,
          effort: 32,
          friction: 16,
        },
      ],
    };
    const joints = readJoints(extras);
    const pieces = new Set(["pinion", "wheel", "rack", "carriage"]);
    const legacy = { ...train, coupling: { joint: "travel", travel_per_rad: -0.01 } };
    const oldJoint = { ...extras.joints[0]!, piece: "rack", moves: ["rack"], gear_inertia: 320 };
    expect(readGearTrain({ ...extras, joints: [oldJoint], gear_train: legacy }, pieces)).toBeNull();
    expect(readGearTrain(extras, pieces, joints)).toEqual(train);
    expect(readGearTrain({ ...extras, mounted: "" }, pieces, joints)).toBeNull();
    expect(readGearTrain({ ...extras, gear_train: pair }, pieces, joints)).toBeNull();
    expect(readGearTrain(extras, pieces, [])).toBeNull();
    expect(
      readGearTrain({ ...extras, gear_train: { ...train, torque_n_mm: 200 } }, pieces),
    ).toBeNull();
    expect(
      readGearTrain(extras, pieces, [{ ...joints[0]!, moves: ["carriage", "wheel"] }]),
    ).toBeNull();
    const sim = createPreview(await loadRapier(), {
      joints,
      gearTrain: train,
      positions: new Map(),
      mounted: true,
      pieces: [...pieces].map((id, i) => ({
        id,
        massG: 100,
        centerOfMassMm: null,
        triangles: Float32Array.from(
          new BoxGeometry(10, 10, 10)
            // The output shaft proxy sits in the travel path. It must not act as a fixed stop.
            .translate(id === "wheel" ? 11 : 0, 0, id === "wheel" ? 60 : i * 20)
            .toNonIndexed()
            .getAttribute("position").array,
        ),
      })),
    });
    if (!("state" in sim && "free" in sim)) throw new Error("Expected coupled preview");
    try {
      expect([...sim.motions().keys()].sort()).toEqual(["carriage", "pinion", "wheel"]);
      sim.setDirection(1);
      sim.advance(1 / 240);
      const free = sim.state();
      expect(free.engaged).toBe(false);
      // Half the lost travel occurs at each mesh. Only the gears move here.
      expect(free.jointRate).toBeCloseTo(0);
      expect(free.inputRpm).toBeCloseTo(60);
      expect(free.outputRpm).toBeCloseTo(-7.5);
      expect(sim.energy().rotationalJ).toBeCloseTo(
        0.5 *
          (input.inertia_kg_m2 * (2 * Math.PI) ** 2 + output.inertia_kg_m2 * (Math.PI / 4) ** 2),
        9,
      );
      for (const direction of [1, -1] as const) {
        sim.setDirection(direction);
        for (let i = 0; i < 60; i++) sim.advance(1 / 30);
        const state = sim.state();
        expect(state.outputRpm).toBeCloseTo(-7.5 * direction, 2);
        expect(state.inputRpm).toBeCloseTo(30 * direction, 2);
        expect(state.outputTorqueNmm).toBeCloseTo(-160 * direction, 1);
        expect(state.lossW).toBeCloseTo(Math.PI * 0.01, 4);
        const moves = sim.motions();
        const x = new Vector3().applyMatrix4(moves.get("carriage")!).x;
        if (direction === 1) expect(x).toBeGreaterThan(1);
        expect(state.jointKind).toBe("slide");
        expect(state.jointPosition).toBeCloseTo(x, 5);
        expect(state.jointRate).toBeCloseTo(2.5 * Math.PI * direction, 2);
        const speed = state.jointRate! / 1000;
        const energy = sim.energy();
        // Reflected inertia is 320 kg plus 10 g translating with the 100 g carriage.
        expect(energy.rotationalJ).toBeCloseTo(0.5 * 320 * speed ** 2, 9);
        expect(energy.translationalJ).toBeCloseTo(0.5 * 0.11 * speed ** 2, 9);
        expect(energy.totalJ - energy.gravitationalJ).toBeCloseTo(0.5 * 320.11 * speed ** 2, 9);
        const spin = new Vector3(1, 0, 0).transformDirection(moves.get("wheel")!);
        const angle = (x + (direction * backlash) / 4) / -10;
        expect(spin.x).toBeCloseTo(Math.cos(angle), 5);
        expect(spin.y).toBeCloseTo(Math.sin(angle), 5);
      }
    } finally {
      sim.free();
    }
  });

  it("refuses invalid or ambiguous assignments instead of partly animating a train", () => {
    const pieces = new Set(["pinion", "wheel"]);
    expect(readGearTrain({ gear_train: pair }, pieces)).toEqual(pair);
    for (const patch of [
      { efficiency: 1.1 },
      { load_n_mm: -1 },
      { backlash_deg: NaN },
      { shafts: [input, { ...output, pieces: ["missing"] }] },
      { shafts: [input, { ...output, pieces: ["pinion"] }] },
      { shafts: [input, { ...output, inertia_kg_m2: 0 }] },
      { shafts: [input, { ...output, ratio: 0 }] },
    ]) {
      expect(readGearTrain({ gear_train: { ...pair, ...patch } }, pieces)).toBeNull();
    }
  });
});

describe("two loads on a compound train", () => {
  const rpm = 30 / Math.PI;
  const middle = {
    shaft: "driven",
    piece: "flywheel",
    load_n_mm: 100,
    inertia_kg_m2: 0.004,
    engaged: true,
    jammed: false,
    events: [],
  } as const;
  const last = {
    ...middle,
    shaft: "output",
    piece: "handwheel",
    load_n_mm: 200,
    inertia_kg_m2: 0.008,
  } as const;
  // Reflected inertias in kg m^2: gears .001, middle .001, last .0005.
  const shared = {
    kind: "shared",
    input_rpm: 20 * rpm,
    torque_n_mm: 200,
    load_n_mm: 0,
    efficiency: 1,
    backlash_deg: 0,
    shafts: [
      { ...input, id: "driver", pieces: ["driver"], inertia_kg_m2: 0.0005 },
      {
        ...input,
        id: "driven",
        pieces: ["driven", "pinion"],
        ratio: -0.5,
        inertia_kg_m2: 0.001,
        center_mm: [30, 20, 0],
      },
      { ...output, pieces: ["output"], ratio: 0.25, inertia_kg_m2: 0.004 },
    ],
    branches: [middle, last],
  } as const satisfies GearTrain;
  const parts = new Set(["driver", "driven", "pinion", "output", "flywheel", "handwheel"]);

  it("matches the linear motor transient with two opposing loads and opposite shaft signs", () => {
    const train = readGearTrain({ gear_train: shared }, parts)!;
    const sim = createGearSimulation(train);
    sim.advance(2);
    expect(sim.state().work?.motorJ).toBe(0);
    sim.setDirection(1);
    sim.advance(0.25);
    // .0025 w' = .2 - .01 w - .1. Time constant .25 s.
    const w = 10 * (1 - Math.exp(-1));
    expect(sim.state().inputRpm).toBeCloseTo(w * rpm, 11);
    expect(sim.drivenAngle()).toBeCloseTo(2.5 - w / 4, 12);
    expect(sim.state().branches!.get("driven")!.rpm).toBeCloseTo((-w * rpm) / 2, 11);
    expect(sim.state().branches!.get("output")!.rpm).toBeCloseTo((w * rpm) / 4, 11);
    expect(sim.state().work!.kineticJ).toBeCloseTo(0.00125 * w * w, 12);
    expect(sim.state().work!.loadJ).toBeCloseTo(0.1 * (2.5 - w / 4), 12);
  });

  it("applies a jam on its scheduled frame even after many short steps", () => {
    const train = {
      ...shared,
      branches: [middle, { ...last, events: [{ at_s: 2, jammed: true }] }],
    };
    for (const hz of [120, 240, 480, 960]) {
      const sim = poweredTrain(train);
      for (let tick = 1; tick < 2 * hz; tick++) sim.advance(1 / hz);
      expect(sim.state().stalled).toBe(false);
      sim.advance(1 / hz);
      expect(sim.state().stalled).toBe(true);
      expect(sim.state().work!.jamLossJ).toBeCloseTo(0.00125 * (10 * (1 - Math.exp(-8))) ** 2, 11);
    }
    const split = poweredTrain({
      ...shared,
      branches: [middle, { ...last, events: [{ at_s: 0.8, jammed: true }] }],
    });
    split.advance(0.7);
    split.advance(0.1);
    expect(split.state().stalled).toBe(true);
  });

  it("changes transfer direction at near-zero torque without a repeated crossing", () => {
    const train = {
      ...shared,
      efficiency: 0.8,
      branches: [
        { ...middle, load_n_mm: 0, events: [{ at_s: 10, load_n_mm: 5 }] },
        { ...last, load_n_mm: 0, events: [{ at_s: 10, load_n_mm: 0.2 }] },
      ],
    };
    const sim = poweredTrain(train);
    sim.advance(20);
    expect(sim.state().inputRpm / rpm).toBeCloseTo(20 * (1 - 2.55 / 160), 10);
  });

  it("holds an exact decimal stall without losing a pending release", () => {
    const sim = poweredTrain({
      ...shared,
      torque_n_mm: 55,
      efficiency: 0.8,
      branches: [
        { ...middle, load_n_mm: 30 },
        { ...last, load_n_mm: 116, events: [{ at_s: 1, load_n_mm: 0 }] },
      ],
    });
    sim.advance(0.8);
    expect(sim.state().stalled).toBe(true);
    expect(sim.settled()).toBe(false);
    expect(sim.state().work!.motorJ).toBe(0);
    sim.advance(1);
    expect(sim.state().inputRpm).toBeGreaterThan(0);
  });

  it("locks the entire shaft train until the jammed rotor is isolated", () => {
    const sim = poweredTrain({
      ...shared,
      branches: [
        middle,
        {
          ...last,
          events: [
            { at_s: 1, jammed: true },
            { at_s: 2, engaged: false },
            { at_s: 3, jammed: false },
            { at_s: 12, engaged: true },
          ],
        },
      ],
    });
    sim.advance(1);
    expect(sim.state().stalled).toBe(true);
    const stopped = sim.state().work!;
    expect(stopped.jamLossJ).toBeCloseTo(0.00125 * (10 * (1 - Math.exp(-4))) ** 2, 12);
    sim.advance(1);
    expect(sim.state().work).toEqual(stopped);
    sim.advance(9);
    expect(sim.state().inputRpm).toBeCloseTo(15 * rpm, 10);
    expect(sim.state().outputRpm).toBeCloseTo((15 * rpm) / 4, 10);
    const wheel = sim.state().branches!.get("output")!;
    expect(wheel.rpm).toBe(0);
    expect(wheel.torqueNmm).toBe(0);
    const pose = sim.motions().get("handwheel");
    sim.advance(1);
    // Capture .0005 at rest with .002 spinning at 15. No phase snap.
    expect(sim.state().inputRpm).toBeCloseTo(12 * rpm, 10);
    expect(sim.motions().get("handwheel")).toEqual(pose);
    expect(sim.state().work!.clutchLossJ).toBeCloseTo(0.045, 12);
    sim.advance(0.1);
    expect(sim.state().branches!.get("output")!.angleRad).toBeGreaterThan(wheel.angleRad);
  });

  it("lets an open rotor run down independently and batches simultaneous changes", () => {
    const branches = [
      { ...middle, events: [{ at_s: 0.25, jammed: true }] },
      { ...last, events: [{ at_s: 0.25, engaged: false }] },
    ];
    const sim = poweredTrain({ ...shared, branches });
    sim.advance(0.25);
    const coast = sim.state().branches!.get("output")!;
    expect(sim.settled()).toBe(false);
    sim.advance(0.1);
    const wheel = sim.state().branches!.get("output")!;
    expect(wheel.rpm).toBe(0);
    expect(wheel.angleRad - coast.angleRad).toBeCloseTo((coast.rpm / rpm) ** 2 / 50, 12);
    expect(sim.settled()).toBe(true);
    const reordered = poweredTrain({ ...shared, branches: branches.toReversed() });
    reordered.advance(0.35);
    expect(reordered.state()).toEqual(sim.state());
  });

  it("resolves a power-flow reversal inside a frame and accounts for both directions of loss", () => {
    // Start unloaded at 12 rad/s. At t=200 apply .001 and .004 N m reflected.
    // On the return path 3.5 w' = 3.5 - w. At w=7 the first port changes
    // sign, then 5 w' = 2 - w. Compare the two exponential solutions.
    const train = {
      ...shared,
      input_rpm: 12 * rpm,
      torque_n_mm: 12,
      efficiency: 0.5,
      branches: [
        { ...middle, load_n_mm: 0, events: [{ at_s: 200, load_n_mm: 2 }] },
        { ...last, inertia_kg_m2: 0.016, load_n_mm: 0, events: [{ at_s: 200, load_n_mm: 16 }] },
      ],
    };
    const sim = poweredTrain(train);
    sim.advance(200);
    const start = sim.state().work!;
    const angle = sim.drivenAngle();
    expect(sim.state().branches!.get("driven")!.powerW).toBeLessThan(0);
    sim.advance(3.5 * Math.log(17 / 7) + 5);
    expect(sim.state().inputRpm / rpm).toBeCloseTo(2 + 5 / Math.E, 11);
    expect(sim.drivenAngle() - angle).toBeCloseTo(54.172478109475, 10);
    expect(sim.state().work!.transmissionLossJ - start.transmissionLossJ).toBeCloseTo(
      0.17029916525,
      9,
    );
    const beforeReverse = sim.state().work!.motorJ;
    expect(beforeReverse - start.motorJ).toBeCloseTo(0.24727301215, 9);
    sim.setDirection(-1);
    sim.advance(0.1);
    expect(sim.state().work!.motorJ).toBeLessThan(beforeReverse);
    sim.advance(10);
    expect(sim.state().inputRpm).toBeLessThan(0);
    const { motorJ, loadJ, kineticJ, transmissionLossJ } = sim.state().work!;
    expect(motorJ).toBeCloseTo(loadJ + kineticJ + transmissionLossJ, 11);
  });

  it("refuses incomplete, ambiguous or unsupported power paths", () => {
    for (const patch of [
      { kind: undefined },
      { loop: {} },
      { branches: undefined },
      { load_n_mm: 1 },
      { backlash_deg: 1 },
      { branches: [middle, middle] },
      { branches: [middle, { ...last, piece: "pinion" }] },
      { branches: [middle, { ...last, piece: "absent" }] },
      { branches: [middle, { ...last, inertia_kg_m2: 0 }] },
      ...[
        [{ at_s: 1 }],
        [{ at_s: 1, jammed: 1 }],
        [
          { at_s: 1, engaged: false },
          { at_s: 1, load_n_mm: 1 },
        ],
        [{ at_s: 1, load_n_mm: -1 }],
        [{ at_s: 1, jammed: true, typo: 1 }],
      ].map((events) => ({ branches: [middle, { ...last, events }] })),
    ])
      expect(readGearTrain({ gear_train: { ...shared, ...patch } }, parts)).toBeNull();
  });
});

const testMotor = {
  idle_current_a: 0.1,
  stall_current_a: 2,
  thermal: {
    initial_c: 20,
    ambient_c: 20,
    thermal_capacity_j_per_c: 4,
    thermal_resistance_c_per_w: 3,
    winding_resistance_ohm: 2,
    shutdown_c: 32,
  },
};

describe("branching shaft networks", () => {
  const rpm = 30 / Math.PI;
  // Each loaded shaft contributes .001 kg m^2 in input coordinates,
  // split evenly between the rigid wheel and its detachable load.
  const shafts = [
    { id: "input", center_mm: [0, 0, 0], ratio: 1, pieces: ["first"], inertia_kg_m2: 0.0005 },
    {
      id: "mid",
      center_mm: [27, 0, 0],
      ratio: -0.5,
      pieces: ["second", "pulley", "sprocket"],
      inertia_kg_m2: 0.002,
    },
    {
      id: "fan",
      center_mm: [107, 0, 0],
      ratio: -0.25,
      pieces: ["fan_pulley"],
      inertia_kg_m2: 0.008,
    },
    {
      id: "drum",
      center_mm: [27, 80, 0],
      ratio: -0.5,
      pieces: ["drum_sprocket"],
      inertia_kg_m2: 0.002,
    },
  ] as const;
  const edges = [
    {
      source: "input",
      target: "mid",
      driver: "first",
      driven: "second",
      kind: "gear",
      driver_teeth: 18,
      driven_teeth: 36,
      module_mm: 1,
    },
    {
      source: "mid",
      target: "fan",
      driver: "pulley",
      driven: "fan_pulley",
      kind: "belt",
      driver_diameter_mm: 20,
      driven_diameter_mm: 40,
    },
    {
      source: "mid",
      target: "drum",
      driver: "sprocket",
      driven: "drum_sprocket",
      kind: "chain",
      driver_teeth: 20,
      driven_teeth: 20,
      pitch_mm: 5,
    },
  ] as const;
  const branches = shafts.map((s, i) => ({
    shaft: s.id,
    piece: s.id + "_rotor",
    inertia_kg_m2: s.inertia_kg_m2,
    engaged: true,
    jammed: false,
    load_n_mm: 0,
    events: [{ at_s: 500, load_n_mm: [5, 2, 4, 8][i]! }],
  }));
  const network = {
    kind: "network",
    shafts,
    edges,
    branches,
    input_rpm: 36 * rpm,
    torque_n_mm: 36,
    efficiency: 0.5,
    load_n_mm: 0,
    backlash_deg: 0,
  } as const satisfies GearTrain;
  const parts = new Set<string>([
    ...shafts.flatMap((s) => [...s.pieces]),
    ...branches.map((b) => b.piece),
  ]);
  // Three equal .001 kg m² rotors and two .1 N m/rad springs. The two
  // proximal pulleys stay with the motor, even when both spans fracture.
  function fork(a: number, b: number): GearTrain {
    const leaves = ["left", "right"];
    const G = 20000 / Math.PI;
    return {
      ...network,
      efficiency: 1,
      input_rpm: 50 * rpm,
      torque_n_mm: 100,
      shafts: [
        { ...shafts[0], pieces: ["a", "b"], inertia_kg_m2: 0.0008 },
        ...leaves.map((id, i) => ({
          id,
          center_mm: [100 * (2 * i - 1), 0, 0] as const,
          pieces: [id],
          ratio: 1,
          inertia_kg_m2: 0.0001,
        })),
      ],
      edges: leaves.map((target, i) => ({
        source: "input",
        target,
        driver: i ? "b" : "a",
        driven: target,
        kind: "belt",
        driver_diameter_mm: 20,
        driven_diameter_mm: 20,
      })),
      branches: leaves.map((shaft) => ({
        ...branches[0]!,
        shaft,
        piece: shaft + "_load",
        events: [],
      })),
      spans: leaves.map((shaft, i) => ({
        shaft,
        outer_diameter_mm: 2,
        inner_diameter_mm: 0,
        length_mm: 100,
        shear_modulus_mpa: G,
        failure_shear_mpa: ((i ? b : a) * G) / 100,
        hub_inertia_kg_m2: 0.0005,
        driven_inertia_kg_m2: 0.0001,
      })),
    };
  }

  it("redistributes torque after a first failure and preserves both free rotor velocities", () => {
    const train = fork(0.25, 0.76);
    const ids = new Set(["a", "b", "left", "right", "left_load", "right_load"]);
    const sim = poweredTrain(readGearTrain({ gear_train: train }, ids)!);
    const control = poweredTrain(fork(1, 0.76));
    control.advance(0.3);
    expect(control.state().disconnected?.size).toBe(0);
    // Matrix exponential on each leg: x'=u-v, u'=100-2u-100*n*x,
    // v'=100*x, n=2 then 1. Resolve crossings to within 2 µs at 1920 Hz.
    sim.advance(0.1);
    expect(sim.state().disconnected).toEqual(new Set(["left"]));
    sim.advance(0.2);
    const { spans, shaftRpm, work } = sim.state();
    expect(Math.abs(spans!.get("left")!.brokenAtS! - 0.07845811615)).toBeLessThan(2e-6);
    expect(Math.abs(spans!.get("right")!.brokenAtS! - 0.17835605019)).toBeLessThan(2e-6);
    expect(shaftRpm.get("left")).toBeCloseTo(6.74359, 2);
    expect(shaftRpm.get("right")).toBeCloseTo(56.62096, 2);
    expect(work!.fractureJ).toBeCloseTo(0.05 * (0.25 ** 2 + 0.76 ** 2), 12);
    expect(work!.motorJ).toBeCloseTo(work!.kineticJ + work!.fractureJ!, 12);
    const pose = sim.motions();
    expect(pose.get("left")!.elements[0]).toBeCloseTo(Math.cos(sim.drivenAngle()), 12);
    expect(pose.get("left_load")!.elements[0]).not.toBeCloseTo(Math.cos(sim.drivenAngle()), 2);
    const [one, two] = train.spans!;
    for (const spans of [
      [one, one],
      [{ ...two, shaft: "input" }],
      [{ ...one, driven_inertia_kg_m2: 0.00001 }],
      [{ ...one, hub_inertia_kg_m2: 0 }],
    ])
      expect(readGearTrain({ gear_train: { ...train, spans } }, ids)).toBeNull();
  });

  it("amplifies periodic reversals near the symmetric mode sqrt(3K/J)", () => {
    // Half-period pi/sqrt(300) ≈ .1814 s. Independent RK4 at 10 µs
    // gives the two peak twists over the same 1.44 s of excitation.
    function peak(n: number) {
      const sim = poweredTrain(fork(10, 10));
      for (let i = 0; i < n; i++) {
        sim.setDirection(i % 2 ? -1 : 1);
        sim.advance(1.44 / n);
      }
      const s = sim.state().spans!;
      expect(s.get("left")!.peakStressMpa).toBeCloseTo(s.get("right")!.peakStressMpa, 10);
      return (s.get("left")!.peakStressMpa * Math.PI) / 200;
    }
    expect(peak(8)).toBeCloseTo(3.40934168, 4);
    expect(peak(16)).toBeCloseTo(0.37803964, 4);
  });

  it("holds a local jam without grounding the other branch", () => {
    const model = fork(1, 1);
    const jam = { ...branches[0]!, jammed: true, events: [] };
    const locked = poweredTrain({ ...model, branches: [jam] });
    locked.advance(0.1);
    expect(locked.state().branches!.get("input")!.torqueNmm).toBe(100);
    const sim = poweredTrain({ ...model, branches: [{ ...jam, shaft: "left" }] });
    sim.advance(0.1);
    const s = sim.state();
    expect(s.shaftRpm.get("left")).toBe(0);
    expect(s.shaftRpm.get("right")).toBeGreaterThan(0);
    expect(s.branches!.get("left")!.torqueNmm).toBeCloseTo(s.spans!.get("left")!.torqueNmm, 10);
    expect(s.stalled).toBe(false);
  });
  it("isolates a geared subtree while its own elastic energy keeps moving the loads", () => {
    const spec = fork(1, 1).spans![0]!;
    const model = {
      ...network,
      efficiency: 0.9,
      spans: [
        { ...spec, shaft: "mid", driven_inertia_kg_m2: 0.001, failure_shear_mpa: 1 },
        { ...spec, shaft: "fan", driven_inertia_kg_m2: 0.008 },
      ],
    };
    const sim = poweredTrain(model);
    sim.advance(0.2);
    const s = sim.state();
    expect(s.disconnected).toEqual(new Set(["mid", "fan", "drum"]));
    expect(s.spans!.get("mid")!.twistRad).toBeLessThan(0);
    expect(s.spans!.get("fan")).toMatchObject({ broken: false, connected: false });
    expect(s.shaftRpm.get("drum")).toBe(s.shaftRpm.get("mid"));
    expect(s.shaftRpm.get("fan")).toBeLessThan(0);
    const w = s.work!;
    expect(w.transmissionLossJ).toBeGreaterThan(0);
    expect(w.motorJ).toBeCloseTo(w.transmissionLossJ + w.kineticJ + w.storedJ! + w.fractureJ!, 12);
  });
  // Annulus with polar moment 7.5π mm^4. K = 0.1 N m/rad, motor J = .001.
  const tube = {
    outer_diameter_mm: 4,
    inner_diameter_mm: 2,
    length_mm: 100,
    shear_modulus_mpa: 10000 / (7.5 * Math.PI),
    failure_shear_mpa: 50 / 3.75 / Math.PI,
    motor_inertia_kg_m2: 0.001,
  };
  const elastic = {
    ...network,
    efficiency: 1,
    torque_n_mm: 20,
    input_rpm: 20 * rpm,
    input_shaft: tube,
    branches: [{ ...branches[0]!, events: [], jammed: true }],
  };
  const damped = { ...tube, shear_viscosity_mpa_s: 400 / (7.5 * Math.PI) };
  const fatigue = { reference_amplitude_mpa: 2, reference_cycles: 10, exponent: 3 };
  it("recognizes a damped span at equilibrium while waiting for a scheduled load", () => {
    // Refer a 100:1 speed increase to the motor: J = 0.001, K = 0.1,
    // C + motor slope = 0.031. The jammed span's input still winds at
    // 100 times the motor speed while the slower root decays.
    const r = 100;
    const sim = poweredTrain({
      ...network,
      efficiency: 1,
      torque_n_mm: 20,
      input_rpm: 20 * rpm,
      shafts: [
        shafts[0],
        { ...shafts[1], ratio: r, inertia_kg_m2: 0.0005 / r ** 2, pieces: ["second"] },
      ],
      edges: [
        {
          kind: "belt",
          source: "input",
          target: "mid",
          driver: "first",
          driven: "second",
          driver_diameter_mm: 20,
          driven_diameter_mm: 20 / r,
        },
      ],
      branches: [{ ...branches[1]!, jammed: true, events: [{ at_s: 10, load_n_mm: 1 }] }],
      spans: [
        {
          shaft: "mid",
          driven_inertia_kg_m2: 0.0005 / r ** 2,
          hub_inertia_kg_m2: 0.0005 / r ** 2,
          length_mm: 100,
          outer_diameter_mm: 4,
          inner_diameter_mm: 2,
          shear_modulus_mpa: tube.shear_modulus_mpa / r ** 2,
          shear_viscosity_mpa_s: 3000 / (7.5 * Math.PI * r ** 2),
          failure_shear_mpa: 2 * tube.failure_shear_mpa,
        },
      ],
    });
    sim.advance(5);
    const root = Math.sqrt(31 ** 2 - 400);
    const v = (20 * (Math.exp(2.5 * (root - 31)) - Math.exp(-2.5 * (root + 31)))) / root;
    expect(sim.state().spans!.get("mid")!.motorRpm).toBeCloseTo(v * r * rpm, 9);
    expect(sim.state().stalled).toBe(false);
    sim.advance(4);
    expect(sim.state().stalled).toBe(true);
    expect(sim.settled()).toBe(false);
    sim.advance(1);
    expect(sim.state().spans!.get("mid")!.torqueNmm).toBeCloseTo(20 / r, 8);
    expect(sim.settled()).toBe(true);
    sim.setDirection(-1);
    expect(sim.settled()).toBe(false);
  });
  it("dissipates the analytical viscous work and checks shear before peak twist", () => {
    const train = { ...elastic, input_shaft: damped };
    const sim = poweredTrain(readGearTrain({ gear_train: train }, parts)!);
    sim.advance(0.2);
    const { shaft, work, lossW } = sim.state();
    // x'' + 5 x' + 100 x = 20. Viscosity supplies 4/5 of the drag.
    const w = Math.sqrt(100 - 2.5 ** 2);
    const x = 0.2 * (1 - Math.exp(-0.5) * (Math.cos(0.2 * w) + (2.5 * Math.sin(0.2 * w)) / w));
    const v = (20 * Math.exp(-0.5) * Math.sin(0.2 * w)) / w;
    const heat = 0.8 * (0.02 * x - 0.05 * x * x - 0.0005 * v * v);
    expect(shaft!.twistRad).toBeCloseTo(x, 5);
    expect(shaft!.torqueNmm).toBeCloseTo(100 * x + 4 * v, 4);
    expect(shaft!.dampingLossJ).toBeCloseTo(heat, 7);
    expect(lossW).toBeCloseTo(0.004 * v * v, 6);
    expect(work!.motorJ).toBeCloseTo(work!.dampingLossJ! + work!.storedJ! + work!.kineticJ, 12);
    const weak = poweredTrain({
      ...train,
      input_shaft: { ...damped, failure_shear_mpa: 25 / (3.75 * Math.PI) },
    });
    weak.advance(0.2);
    expect(weak.state().shaft).toMatchObject({ failureMode: "overload", broken: true });
    expect(weak.state().shaft!.brokenAtS).toBeCloseTo(0.18836867654, 6);
    expect(weak.state().shaft!.twistRad).toBeCloseTo(0.20005098438, 5);
  });
  it("counts nested signed cycles and breaks below the single-load limit", () => {
    function alternate(reference_cycles: number, n: number) {
      const sim = poweredTrain({
        ...elastic,
        input_shaft: { ...damped, fatigue: { ...fatigue, reference_cycles } },
      });
      for (let i = 0; i < n; i++) {
        sim.setDirection(i % 2 ? -1 : 1);
        sim.advance(0.2);
      }
      return sim;
    }
    // Independent 10 µs RK4 and four-point count. One nested full cycle
    // and four residual half cycles, amplitudes in MPa.
    const amplitudes = [1.10741676, 2.3087564, 2.09468576, 1.62296384];
    const expected = (1.3223236 ** 3 + amplitudes.reduce((s, x) => s + 0.5 * x ** 3, 0)) / 80;
    const survivor = alternate(10, 6).state().shaft!;
    expect(survivor.cycles).toBe(3);
    expect(survivor.damage).toBeCloseTo(expected, 5);
    expect(survivor.broken).toBe(false);
    const sim = alternate(1, 3);
    const broken = sim.state().shaft!;
    expect(broken).toMatchObject({
      broken: true,
      failureMode: "fatigue",
      cycles: 1.5,
      torqueNmm: 0,
    });
    expect(broken.damage).toBeCloseTo(1, 10);
    expect(broken.peakStressMpa!).toBeLessThan(broken.failureStressMpa);
    expect(broken.brokenAtS).toBeCloseTo(0.55495792584, 5);
    sim.advance(0.6);
    const { shaft, work } = sim.state();
    expect(shaft!.damage).toBe(broken.damage);
    expect(shaft!.dampingLossJ).toBe(broken.dampingLossJ);
    expect(work!.motorJ).toBeCloseTo(work!.kineticJ + work!.dampingLossJ! + work!.fractureJ!, 11);
  });
  it("does not turn steady-state roundoff into hundreds of fatigue cycles", () => {
    const sim = poweredTrain({
      ...elastic,
      input_shaft: { ...tube, shear_viscosity_mpa_s: 3000 / (7.5 * Math.PI), fatigue },
    });
    sim.advance(5);
    const before = sim.state().shaft!;
    sim.advance(5);
    expect(sim.state().shaft!.cycles).toBe(1);
    expect(sim.state().shaft!.damage).toBeCloseTo(before.damage!, 12);
  });

  it("accounts for a jam-induced viscous torque jump at the exact schedule boundary", () => {
    const sim = poweredTrain({
      ...elastic,
      shafts: shafts.slice(0, 2),
      edges: edges.slice(0, 1),
      input_shaft: { ...damped, failure_shear_mpa: 18 / (3.75 * Math.PI) },
      branches: [
        { ...branches[0]!, engaged: false, events: [{ at_s: 0.2, jammed: true, engaged: true }] },
      ],
    });
    sim.advance(0.2);
    const { shaft, work } = sim.state();
    // The sudden stop increases total shaft torque from 13.501
    // to 20.574 N mm at unchanged twist.
    expect(shaft!.brokenAtS).toBeCloseTo(0.2, 12);
    expect(shaft!.failureMode).toBe("overload");
    expect(shaft!.twistRad).toBeCloseTo(0.12660973, 5);
    expect(work!.motorJ).toBeCloseTo(
      work!.kineticJ + work!.jamLossJ + work!.dampingLossJ! + work!.fractureJ!,
      11,
    );
  });
  it("reflects damping and fatigue through a reversing reduction to a jammed hub", () => {
    // At ratio -1/2, four times the local stiffness and damping recover
    // the locked-input equation above. Local stress doubles and reverses.
    const sim = poweredTrain({
      ...network,
      efficiency: 1,
      torque_n_mm: 20,
      input_rpm: 20 * rpm,
      shafts: [shafts[0], { ...shafts[1], pieces: ["second"] }],
      edges: [edges[0]],
      branches: [{ ...branches[1]!, jammed: true, events: [] }],
      spans: [
        {
          shaft: "mid",
          driven_inertia_kg_m2: 0.002,
          hub_inertia_kg_m2: 0.002,
          length_mm: 100,
          outer_diameter_mm: 4,
          inner_diameter_mm: 2,
          shear_modulus_mpa: 4 * tube.shear_modulus_mpa,
          shear_viscosity_mpa_s: 4 * damped.shear_viscosity_mpa_s,
          failure_shear_mpa: 2 * tube.failure_shear_mpa,
          fatigue: { ...fatigue, reference_cycles: 1, reference_amplitude_mpa: 4 },
        },
      ],
    });
    for (const sign of [1, -1, 1] as const) {
      sim.setDirection(sign);
      sim.advance(0.2);
    }
    const s = sim.state(),
      span = s.spans!.get("mid")!;
    expect(span.failureMode).toBe("fatigue");
    expect(span.brokenAtS).toBeCloseTo(0.55495792584, 5);
    expect(span.twistRad).toBeCloseTo(0.0855861065 / 2, 5);
    expect(s.disconnected).toEqual(new Set(["mid"]));
    const w = s.work!;
    expect(w.motorJ).toBeCloseTo(w.kineticJ + w.dampingLossJ! + w.fractureJ!, 11);
  });
  it("winds up against a lock and preserves positive preload through a motor reversal", () => {
    const sim = poweredTrain(readGearTrain({ gear_train: elastic }, parts)!);
    sim.advance(0.2);
    // x''+x'+100x=20 until the rotor reverses. Midpoint error at
    // 1920 Hz is 7.1e-7 rad for the exact damped step response.
    const w = Math.sqrt(99.75);
    const x = 0.2 * (1 - Math.exp(-0.1) * (Math.cos(0.2 * w) + (0.5 / w) * Math.sin(0.2 * w)));
    const state = sim.state();
    expect(state.shaft!.twistRad).toBeCloseTo(x, 5);
    expect(state.shaft!.motorRpm / rpm).toBeCloseTo(
      (20 / w) * Math.exp(-0.1) * Math.sin(0.2 * w),
      4,
    );
    expect(state.reaction?.maxNmm).toBeCloseTo(-100 * x, 3);
    expect(state.work!.motorJ).toBeCloseTo(state.work!.kineticJ + state.shaft!.storedJ, 12);
    expect(sim.drivenAngle()).toBe(0);
    expect(sim.settled()).toBe(false);
    sim.setDirection(-1);
    sim.advance(0.1);
    expect(sim.state().inputTorqueNmm).toBeLessThan(0);
    expect(sim.state().shaft!.torqueNmm).toBeCloseTo(19.31657, 3);
  });
  it("retains spring and rotor energy after thermal cutoff against a fixed lock", () => {
    const sim = poweredTrain({
      ...elastic,
      motor: { ...testMotor, thermal: { ...testMotor.thermal, shutdown_c: 20.29 } },
    });
    sim.advance(0.2);
    const initial = sim.state();
    expect(initial.motor?.shutdown).toBe(true);
    expect(initial.shaft!.storedJ).toBeGreaterThan(0);
    expect(sim.settled()).toBe(false);
    // The locked tree does no work, and the unpowered model has no
    // internal shaft damping. Only the energy partition can change.
    sim.advance(10);
    const final = sim.state();
    expect(final.work!.motorJ).toBe(initial.work!.motorJ);
    expect(final.work!.kineticJ + final.shaft!.storedJ).toBeCloseTo(initial.work!.motorJ, 11);
    expect(final.shaft!.twistRad).not.toBe(initial.shaft!.twistRad);
  });
  it.each([1, -1] as const)(
    "breaks on transient overload above motor stall and stays disconnected (%s)",
    (sign) => {
      const sim = poweredTrain({
        ...elastic,
        input_shaft: { ...tube, failure_shear_mpa: 8 / Math.PI },
      });
      sim.setDirection(sign);
      // The first 0.3 rad crossing occurs at 0.221540585 s.
      sim.advance(0.22153);
      expect(sim.state().shaft!.broken).toBe(false);
      sim.advance(0.00002);
      expect(sim.state().shaft).toMatchObject({ broken: true, storedJ: 0, torqueNmm: 0 });
      sim.advance(0.27845);
      const state = sim.state();
      expect(state.shaft!.twistRad).toBeCloseTo(sign * 0.3, 10);
      expect(state.shaft!.motorRpm / rpm).toBeCloseTo(sign * 5.94785574, 4);
      expect(state.work!.fractureJ).toBeCloseTo(0.0045, 12);
      expect(state.work!.motorJ).toBeCloseTo(state.work!.kineticJ + 0.0045, 11);
      sim.setDirection(sign === 1 ? -1 : 1);
      sim.advance(0.5);
      expect(sim.state().shaft!.torqueNmm).toBe(0);
      expect(sim.state().engaged).toBe(false);
    },
  );
  it("resolves a brief overload peaking halfway between two 1920 Hz samples", () => {
    const peakTime = 95.5 / 1920;
    const stiffnessScale = (0.25 + (Math.PI / peakTime) ** 2) / 100;
    const peak = 20 * (1 + Math.exp(-peakTime / 2));
    for (const margin of [-0.001, 0.001]) {
      const sim = poweredTrain({
        ...elastic,
        input_shaft: {
          ...tube,
          shear_modulus_mpa: tube.shear_modulus_mpa * stiffnessScale,
          failure_shear_mpa: (peak + margin) / (3.75 * Math.PI),
        },
      });
      sim.advance(peakTime * 1.9);
      expect(sim.state().shaft!.broken).toBe(margin < 0);
    }
  });
  it("converges to the two-inertia response and preserves the motor impulse balance", () => {
    const train = {
      ...elastic,
      branches: [{ ...elastic.branches[0]!, jammed: false, engaged: false }],
    };
    function run(n: number) {
      const sim = poweredTrain(train);
      for (let i = 0; i < n; i++) sim.advance(0.2 / n);
      const { shaft, work, inputRpm } = sim.state();
      const motorAngle = sim.drivenAngle() + shaft!.twistRad;
      expect((0.001 * shaft!.motorRpm + 0.002 * inputRpm) / rpm).toBeCloseTo(
        0.004 - 0.001 * motorAngle,
        12,
      );
      expect(work!.motorJ).toBeCloseTo(work!.kineticJ + shaft!.storedJ, 12);
      // Independent matrix exponential with motor and tree inertias .001 and .002.
      return Math.abs(sim.drivenAngle() - 0.052637172814695);
    }
    const coarse = run(384),
      fine = run(768);
    expect(coarse).toBeLessThan(1e-6);
    expect(coarse / fine).toBeCloseTo(4, 2);
  });
  it("rejects a hollow wall of zero thickness, unresolvable stiffness and incomplete shaft data", () => {
    for (const input_shaft of [
      { ...tube, inner_diameter_mm: 4 },
      { ...tube, shear_modulus_mpa: 1e15 },
      { ...tube, motor_inertia_kg_m2: undefined },
      { ...tube, shear_viscosity_mpa_s: -1 },
      { ...tube, shear_viscosity_mpa_s: 1e12 },
      { ...tube, fatigue: { ...fatigue, reference_amplitude_mpa: tube.failure_shear_mpa } },
      { ...tube, fatigue: { ...fatigue, reference_cycles: 0 } },
      { ...tube, fatigue: { ...fatigue, exponent: 0 } },
      { ...tube, fatigue: { ...fatigue, exponent: 1e20 } },
    ]) {
      expect(readGearTrain({ gear_train: { ...elastic, input_shaft } }, parts)).toBeNull();
    }
  });
  it("books work only up to a substep obstruction and dissipates the attached inertia", () => {
    // J=.0025, stall=.2, load=.1, free=20. From rest w=10(1-exp(-4t)).
    const hit = 2.5 / Math.E;
    const obstruction = {
      period_rad: 8 * Math.PI,
      low_rad: hit,
      high_rad: hit + 1e-8,
      pieces: ["first", "second"],
    };
    const gear_train = {
      ...network,
      efficiency: 1,
      input_rpm: 20 * rpm,
      torque_n_mm: 200,
      branches: [{ ...branches[0]!, load_n_mm: 100, events: [] }],
      obstruction,
    };
    const train = readGearTrain({ gear_train }, parts)!;
    for (const chunks of [1, 240]) {
      const sim = poweredTrain(train);
      for (let i = 0; i < chunks; i++) sim.advance(1 / chunks);
      const state = sim.state();
      const lost = 0.5 * 0.0025 * (10 * (1 - 1 / Math.E)) ** 2;
      expect(sim.drivenAngle()).toBeCloseTo(hit, 12);
      expect(state.work!.jamLossJ).toBeCloseTo(lost, 11);
      expect(state.work!.motorJ).toBeCloseTo(0.1 * hit + lost, 11);
      expect(state.work!.kineticJ).toBe(0);
      expect(state.reaction).toMatchObject({ cause: "obstruction", minNmm: -300, maxNmm: -100 });
      sim.setDirection(-1);
      sim.advance(4);
      expect(sim.drivenAngle()).toBeCloseTo(obstruction.high_rad - obstruction.period_rad, 11);
      expect(sim.state().reaction?.minNmm).toBe(100);
    }
    for (const patch of [
      { low_rad: 0 },
      { period_rad: 2 * Math.PI },
      { pieces: ["first", "missing"] },
    ]) {
      expect(
        readGearTrain(
          { gear_train: { ...gear_train, obstruction: { ...obstruction, ...patch } } },
          parts,
        ),
      ).toBeNull();
    }
    expect(readGearTrain({ gear_train: { ...gear_train, branches } }, parts)).toBeNull();
    expect(
      readGearTrain(
        { gear_train: { ...gear_train, motor: { ...testMotor, stall_current_a: 0 } } },
        parts,
      ),
    ).toBeNull();
  });

  it("changes current at the exact jam time without retroactively heating the winding", () => {
    const run = (jammed: boolean) =>
      poweredTrain({
        ...network,
        motor: testMotor,
        branches: [{ ...branches[0]!, events: [{ at_s: 0.25, jammed }] }],
      });
    const jammed = run(true),
      clear = run(false);
    jammed.advance(0.25);
    clear.advance(0.25);
    expect(jammed.state().motor?.temperatureC).toBe(clear.state().motor?.temperatureC);
    expect(jammed.state().motor?.currentA).toBe(2);
    expect(clear.state().motor!.currentA).toBeLessThan(2);
  });

  it("lets an unloaded shaft coast through shutdown even after a reverse command", () => {
    const sim = poweredTrain({
      ...network,
      efficiency: 1,
      branches: branches.map((b) => ({ ...b, events: [] })),
      motor: { ...testMotor, thermal: { ...testMotor.thermal, shutdown_c: 20.1 } },
    });
    sim.advance(0.2);
    expect(sim.state().motor?.shutdown).toBe(true);
    const rpmBefore = sim.state().inputRpm;
    expect(rpmBefore).toBeGreaterThan(0);
    const angle = sim.drivenAngle();
    sim.setDirection(-1);
    sim.advance(1);
    expect(sim.drivenAngle() - angle).toBeCloseTo(rpmBefore / rpm, 10);
    expect(sim.state().inputRpm).toBe(rpmBefore);
    expect(sim.state().motor?.currentA).toBe(0);
  });
  it("keeps a jam awake through a thermal trip, cuts current and cools without restarting", () => {
    const sim = poweredTrain({
      ...network,
      motor: testMotor,
      branches: [{ ...branches[0]!, jammed: true, events: [] }],
    });
    sim.advance(6);
    expect(sim.state().motor?.temperatureC).toBeCloseTo(20 + 24 * (1 - Math.exp(-0.5)), 8);
    expect(sim.state().motor?.lossW).toBe(8);
    expect(sim.state().lossW).toBe(0);
    expect(sim.settled()).toBe(false);
    // T=32 at t=12 ln 2. Allow a single 1920 Hz step of trip delay.
    sim.advance(12 * Math.log(2) + 6);
    expect(sim.state().motor?.temperatureC).toBeCloseTo(20 + 12 / Math.E, 3);
    expect(sim.state().motor).toMatchObject({ shutdown: true, currentA: 0, lossW: 0 });
    sim.setDirection(-1);
    sim.advance(200);
    expect(Math.abs(sim.state().inputTorqueNmm)).toBe(0);
    expect(sim.settled()).toBe(true);
  });

  it("nets returning and consuming siblings before applying their parent's efficiency", () => {
    const sim = poweredTrain(readGearTrain({ gear_train: network }, parts)!);
    sim.advance(500);
    const initial = sim.state();
    const angle = sim.drivenAngle();
    expect(initial.inputRpm / rpm).toBeCloseTo(36, 10);
    expect(initial.flows!.get("mid")!.inputW).toBeLessThan(0);
    expect(initial.flows!.get("fan")!.outputW).toBeLessThan(0);
    expect(initial.flows!.get("drum")!.outputW).toBeGreaterThan(0);
    // For the reflected 5,1,1,4 mNm step, the upstream gear stops
    // returning power at 236/7 rad/s, then the fan switches at 20.
    // Integrate the linear motor over each interval in speed coordinates.
    const legs = [
      [36, 236 / 7, 26.25, 2.75],
      [236 / 7, 20, 12, 8],
      [20, 9 + 11 / Math.E, 9, 11],
    ] as const;
    let duration = 0,
      turn = 0,
      motor = 0;
    for (const [u, v, steady, tau] of legs) {
      const t = tau * Math.log((u - steady) / (v - steady));
      const distance = steady * t + tau * (u - v);
      const squared = steady * distance + (tau * (u * u - v * v)) / 2;
      duration += t;
      turn += distance;
      motor += 0.036 * distance - 0.001 * squared;
    }
    sim.advance(duration);
    const end = sim.state();
    expect(end.inputRpm / rpm).toBeCloseTo(9 + 11 / Math.E, 10);
    expect(sim.drivenAngle() - angle).toBeCloseTo(turn, 9);
    expect(end.work!.motorJ - initial.work!.motorJ).toBeCloseTo(motor, 10);
    const stored = 0.002 * ((9 + 11 / Math.E) ** 2 - 36 ** 2);
    expect(end.work!.transmissionLossJ - initial.work!.transmissionLossJ).toBeCloseTo(
      motor - 0.011 * turn - stored,
      10,
    );
    const reordered = poweredTrain({
      ...network,
      shafts: [shafts[0], shafts[3], shafts[2], shafts[1]],
      edges: edges.toReversed(),
      branches: branches.toReversed(),
    });
    reordered.advance(500 + duration);
    expect(reordered.state()).toEqual(end);
  });
  it("keeps the unloaded junction rotating when an isolated lock releases the other outputs", () => {
    const sim = poweredTrain({
      ...network,
      branches: [
        { ...branches[2]!, load_n_mm: 4, events: [] },
        {
          ...branches[3]!,
          load_n_mm: 8,
          events: [
            { at_s: 400, jammed: true },
            { at_s: 401, engaged: false },
          ],
        },
      ],
    });
    sim.advance(399);
    // The two paths reflect 1 and 4 N mm before two 50% stages each.
    expect(sim.state().inputRpm / rpm).toBeCloseTo(16, 10);
    expect(sim.state().flows!.get("mid")!.outputW).toBeCloseTo(0.16, 10);
    sim.advance(1);
    expect(sim.state().stalled).toBe(true);
    expect(sim.settled()).toBe(false);
    sim.advance(400);
    expect(sim.state().inputRpm / rpm).toBeCloseTo(32, 10);
    expect(sim.state().shaftRpm.get("mid")).toBeCloseTo(-16 * rpm, 10);
    expect(sim.state().branches!.get("drum")!.rpm).toBe(0);
    expect(sim.state().branches!.get("fan")!.rpm).toBeCloseTo(-8 * rpm, 10);
  });
  it("does not start at exact stall after twenty transmission stages", () => {
    const stages = Array.from({ length: 21 }, (_, i) => ({
      id: "s" + i,
      pieces: ["left" + i, "right" + i],
      ratio: 1,
      inertia_kg_m2: 0.001,
      center_mm: [25 * i, 0, 0] as const,
    }));
    const links = stages.slice(1).map((s, i) => ({
      ...edges[1],
      driver_diameter_mm: 10,
      driven_diameter_mm: 10,
      source: "s" + i,
      target: s.id,
      driver: "right" + i,
      driven: "left" + (i + 1),
    }));
    const sim = poweredTrain({
      ...network,
      shafts: stages,
      edges: links,
      efficiency: 0.95,
      branches: [{ ...branches[0]!, shaft: "s20", load_n_mm: 36 * 0.95 ** 20, events: [] }],
    });
    sim.advance(1);
    expect(sim.state().stalled).toBe(true);
    expect(sim.settled()).toBe(true);
    expect(sim.drivenAngle()).toBe(0);
  });
  it("rejects ambiguous trees, missing paths and inconsistent ratios before playback", () => {
    const [gear, belt, chain] = edges;
    const decode = (patch: object) =>
      readGearTrain({ gear_train: { ...network, ...patch } }, parts);
    for (const patch of [
      { edges: [gear, belt] },
      { edges: [gear, belt, chain, gear] },
      { edges: [gear, belt, { ...chain, target: "fan", driven: "fan_pulley" }] },
      { edges: [{ ...gear, source: "fan", driver: "fan_pulley" }, belt, chain] },
      { edges: [gear, { ...belt, path_piece: "ghost" }, chain] },
      { edges: [gear, { ...belt, path_piece: "input_rotor" }, chain] },
      { edges: [gear, { ...belt, driver: "sprocket", driver_diameter_mm: 40 }, chain] },
      { edges: [gear, belt, { ...chain, pitch_mm: 0 }] },
      { edges: [{ ...gear, module_mm: 2 }, belt, chain] },
      { edges: [{ ...gear, driver: "second" }, belt, chain] },
      { shafts: [shafts[0], { ...shafts[1], ratio: 0.5 }, shafts[2], shafts[3]] },
      { branches: [{ ...branches[0], shaft: "ghost" }] },
      { branches: [branches[0], branches[0]] },
      { kind: "shared" },
      { kind: undefined },
    ])
      expect(decode(patch)).toBeNull();
  });
});

describe("one motor driving independent mechanisms", () => {
  type Triple = [number, number, number];
  function block(id: string, c: Triple, [x, y, z]: Triple, massG: number) {
    const triangles = Float32Array.from(
      new BoxGeometry(x, y, z)
        .translate(...c)
        .toNonIndexed()
        .getAttribute("position").array,
    );
    const principal = new Vector3(y * y + z * z, x * x + z * z, x * x + y * y).multiplyScalar(
      (massG * 1e-9) / 12,
    );
    return {
      id,
      triangles,
      collisionHulls: [triangles],
      massG,
      centerOfMassMm: c,
      inertia: { principal, frame: new Quaternion() },
    };
  }
  function fork({ efficiency = 1, stall = 20, payload = 0, stop = false, opposed = false } = {}) {
    const pieces: PhysicsPiece[] = [
      block("bench", [20, 50, -130], [200, 200, 10], 500),
      block("pin", [0, 0, -100], [10, 10, 5], 5),
      block("pulley", [0, 0, -85], [10, 10, 5], 5),
      block("second", [27, 0, -100], [10, 10, 5], 5),
      block("winch", [0, 80, -85], [10, 10, 5], 5),
      block("tray", [0, 80, 0], [40, 40, 10], 100),
      opposed
        ? block("arm", [0, 80, 20], [40, 40, 10], 100)
        : block("arm", [27, 0, 0], [40, 20, 10], 120),
    ];
    if (payload)
      pieces.push({
        ...block("cargo", [0, 80, 10], [10, 10, 10], payload),
        contact: true,
        supportId: "tray",
      });
    if (stop) pieces.push(block("stop", [45, -20, 0], [10, 10, 20], 500));
    const gear_train = {
      kind: "mechanism_network",
      branches: [],
      input_rpm: 600 / Math.PI,
      torque_n_mm: stall,
      efficiency,
      load_n_mm: 0,
      backlash_deg: 0,
      shafts: [
        {
          id: "motor",
          pieces: ["pin", "pulley"],
          center_mm: [0, 0, -100],
          inertia_kg_m2: 5e-6,
          ratio: 1,
        },
        {
          id: "drive",
          pieces: ["second"],
          center_mm: [27, 0, -100],
          inertia_kg_m2: 2e-5,
          ratio: -0.5,
        },
        { id: "lift", pieces: ["winch"], center_mm: [0, 80, -85], inertia_kg_m2: 2e-5, ratio: 0.5 },
      ],
      edges: [
        {
          source: "motor",
          target: "drive",
          kind: "gear",
          module_mm: 1,
          driver: "pin",
          driven: "second",
          driver_teeth: 18,
          driven_teeth: 36,
        },
        {
          source: "motor",
          target: "lift",
          kind: "belt",
          driver: "pulley",
          driven: "winch",
          driver_diameter_mm: 10,
          driven_diameter_mm: 20,
        },
      ],
      couplings: [
        { shaft: "drive", joint: "swing", travel_per_rad: opposed ? 0.02 : 1 },
        { shaft: "lift", joint: "rise", travel_per_rad: 0.02 },
      ],
    };
    const extras = {
      gear_train,
      mounted: "Bench",
      joints: [
        {
          id: "rise",
          kind: "slide",
          piece: "tray",
          moves: ["tray"],
          origin_mm: [0, 80, 0],
          axis: [0, 0, 1],
          range: [-100, 200],
          hold: "free",
          friction: 0,
          damping: 0,
        },
        {
          id: "swing",
          piece: "arm",
          moves: ["arm"],
          axis: [0, 0, 1],
          hold: "free",
          damping: 0,
          ...(opposed
            ? { kind: "slide", origin_mm: [0, 80, 20], range: [-100, 100], friction: 0 }
            : {
                kind: "hinge",
                origin_mm: [27, 0, 0],
                range: [-180, 180],
                friction: 2,
                full_turn: true,
              }),
        },
      ],
    };
    const joints = readJoints(extras);
    const ids = new Set(pieces.map((p) => p.id));
    const gearTrain = readGearTrain(extras, ids, joints);
    if (!gearTrain) throw Error("Could not decode fork");
    return {
      joints,
      pieces,
      positions: new Map<string, number>(),
      mounted: true,
      gearTrain,
      extras,
      ids,
    };
  }
  async function start(options?: Parameters<typeof fork>[0]) {
    const sim = createPreview(await loadRapier(), fork(options));
    if (!("position" in sim && "state" in sim)) throw Error("Missing coupled simulation");
    sim.setDirection(1);
    return sim;
  }
  async function withRotor(load: "jam" | "brake" | "free" | "shared") {
    const model = fork();
    const { joints, gear_train } = model.extras;
    // Horizontal slide and vertical hinge. Reflected load inertia
    // 30e-6 + 0.00788 / 4 = 0.002 kg m².
    joints[0]!.axis = [1, 0, 0];
    joints[1]!.friction = load === "shared" ? 2 : 0;
    model.pieces.push(block("rotor", [27, 0, -70], [100, 100, 10], 4728));
    model.ids.add("rotor");
    const extras = {
      mounted: model.extras.mounted,
      joints,
      gear_train: {
        ...gear_train,
        branches: [
          {
            shaft: "drive",
            piece: "rotor",
            inertia_kg_m2: 0.00788,
            load_n_mm: load === "brake" ? 80 : 0,
            engaged: true,
            jammed: load === "jam" || load === "shared",
            events: [],
          },
        ],
        ...(load === "free"
          ? {
              input_shaft: {
                outer_diameter_mm: 4,
                inner_diameter_mm: 2,
                length_mm: 100,
                shear_modulus_mpa: 2e6 / (7.5 * Math.PI),
                failure_shear_mpa: 5,
                motor_inertia_kg_m2: 0.001,
                fatigue: { reference_amplitude_mpa: 1, reference_cycles: 15, exponent: 3 },
              },
            }
          : {}),
      },
    };
    model.joints = readJoints(extras);
    model.gearTrain = readGearTrain(extras, model.ids, model.joints)!;
    const sim = createPreview(await loadRapier(), model);
    if (!("position" in sim && "state" in sim)) throw Error("Missing coupled simulation");
    return sim;
  }
  it("preserves the torsional mode that fractures a directly coupled shaft", async () => {
    const sim = await withRotor("free");
    try {
      sim.setDirection(1);
      sim.advance(0.6);
      // Independent 1 µs RK4 plus four-point rainflow on signed shear.
      // Motor torque 0.02(1 - w/20) N m, K = 20 N m/rad, no material loss.
      const shaft = sim.state().shaft!;
      expect(shaft.failureMode).toBe("fatigue");
      expect(shaft.brokenAtS).toBeCloseTo(0.470003, 3);
      expect(shaft.peakStressMpa).toBeCloseTo(2.249926, 3);
    } finally {
      sim.free();
    }
  });
  it.each(["jam", "brake", "shared"] as const)(
    "reports static torque only when determined through a reversing gear (%s)",
    async (load) => {
      const sim = await withRotor(load);
      try {
        for (const sign of [1, -1] as const) {
          sim.setDirection(sign);
          sim.advance(0.1);
          const state = sim.state();
          expect(state.stalled).toBe(true);
          expect(state.branches!.get("drive")).toMatchObject({
            torqueNmm: load === "shared" ? undefined : -40 * sign,
            powerW: 0,
          });
        }
      } finally {
        sim.free();
      }
    },
  );
  it("matches the continuous startup solution for the tray, crank and three rotors", async () => {
    const sim = await start();
    try {
      const initial = sim.energy().totalJ;
      sim.advance(0.2);
      // Total reflected inertia 30e-6 kg m², slope 0.001 N m s.
      // Gravity and dry drag consume 9.81 and 1 N mm respectively.
      const theta = 9.19 * (0.2 - 0.03 * (1 - Math.exp(-0.2 / 0.03)));
      expect(sim.position("rise")).toBeCloseTo(10 * theta, 2);
      expect(sim.position("swing")).toBeCloseTo((-90 * theta) / Math.PI, 1);
      expect(sim.state().jointPositions?.get("rise")).toBeCloseTo(sim.position("rise")!, 4);
      expect(sim.energy().totalJ - initial).toBeLessThanOrEqual((0.2 * 0.02 * 20) / 4);
    } finally {
      sim.free();
    }
  });
  it("counts loose cargo once and holds at exact gravitational breakaway", async () => {
    for (const [payload, stall, speed] of [
      [0, 20, 6.4875],
      [50, 20, 0.35625],
      [0, 6.598, 0],
    ] as const) {
      const sim = await start({ payload, stall, efficiency: 0.8 });
      try {
        sim.advance(0.4);
        // Upward: (weight * 10 mm + 1 N mm) / 0.8 at input.
        // Downward breakaway: 9.81 * 0.8 - 1 / 0.8 = 6.598 N mm.
        expect((sim.state().inputRpm * Math.PI) / 30).toBeCloseTo(speed, 2);
        if (!speed) expect(sim.position("rise")).toBe(0);
      } finally {
        sim.free();
      }
    }
  });
  it("includes supported cargo in the holding reaction without reusing the stop impulse", async () => {
    const sim = await start({ stall: 100, payload: 100 });
    try {
      sim.advance(2);
      // Two 100 g masses at 10 mm/rad offset 19.62 N mm. Static hinge
      // friction can take up to 1 N mm in either direction.
      expect(sim.position("rise")).toBeCloseTo(200, 3);
      expect(sim.state().reaction?.cause).toBe("limit");
      expect(sim.state().reaction?.pieces).toBeUndefined();
      expect(sim.state().reaction?.minNmm).toBeCloseTo(-81.38, 4);
      expect(sim.state().reaction?.maxNmm).toBeCloseTo(-79.38, 4);
    } finally {
      sim.free();
    }
  });
  it("lets a descending tray power the crank against the motor", async () => {
    const sim = await start({ stall: 5, efficiency: 0.8 });
    try {
      sim.advance(0.2);
      // The descending side supplies 7.848 N mm. The resisting crank
      // takes 1.25 N mm. Reflected inertia is (5 + 15*0.8 + 10/0.8) µkg m².
      const speed = (-0.2 * (7.848 - 1.25 - 5) * 0.001) / 29.5e-6;
      const { inputRpm, flows } = sim.state();
      expect((inputRpm * Math.PI) / 30).toBeCloseTo(speed, 4);
      const returning = flows!.get("lift")!;
      expect(returning.outputW).toBeLessThan(0);
      expect(returning.inputW).toBeCloseTo(returning.outputW * 0.8, 7);
      expect(flows!.get("drive")!.outputW).toBeGreaterThan(0);
    } finally {
      sim.free();
    }
  });
  it.each([false, true])(
    "blocks the whole drive on contact and releases on reversal (opposed slides %s)",
    async (opposed) => {
      const sim = await start({ opposed, stop: !opposed, stall: 2000 });
      try {
        sim.advance(0.25);
        // Twin slides split a 10 mm gap. The crank corner reaches y=-15
        // when 20 sin(a) + 10 cos(a) = 15, at 20 mm of lift per radian.
        const limit = opposed ? 5 : 20 * (Math.asin(15 / Math.sqrt(500)) - Math.atan(0.5));
        expect(Math.abs(sim.position("rise")! - limit)).toBeLessThan(0.05);
        expect(sim.state().reaction?.cause).toBe("contact");
        expect(new Set(sim.state().reaction?.pieces)).toEqual(
          new Set(opposed ? ["arm", "tray"] : ["arm", "stop"]),
        );
        if (opposed)
          expect(sim.state().reaction).toMatchObject({
            cause: "contact",
            minNmm: -2000,
            maxNmm: -2000,
          });
        expect(sim.state().stalled).toBe(true);
        expect(sim.settled()).toBe(true);
        sim.setDirection(-1);
        expect(sim.settled()).toBe(false);
        sim.advance(0.05);
        expect(sim.position("rise")).toBeLessThan(limit - 1);
      } finally {
        sim.free();
      }
    },
  );
  it("identifies a swept obstacle inside the stroke for either sign of slide travel", async () => {
    // At different approach speeds either the swept bound or the live
    // contact manifold can stop the motor first.
    for (const [sign, stall] of [
      [1, 100],
      [-1, 80],
    ] as const) {
      const m = fork({ stall });
      m.pieces.push(block("brace", [0, 80, 19.5], [10, 10, 10], 10));
      m.extras.joints[0]!.axis = [0, 0, sign];
      m.extras.gear_train.couplings[1]!.travel_per_rad = 0.02 * sign;
      m.joints = readJoints(m.extras);
      m.gearTrain = readGearTrain(m.extras, m.ids, m.joints)!;
      const sim = createPreview(await loadRapier(), m);
      if (!("position" in sim && "state" in sim)) throw Error("Missing coupled simulation");
      try {
        sim.setDirection(1);
        sim.advance(0.25);
        // Two 10 mm boxes 19.5 mm apart. Both software endpoints are far away.
        expect(sim.position("rise")).toBeCloseTo(9.5 * sign, 2);
        expect(sim.state().reaction).toMatchObject({ cause: "contact", pieces: ["tray", "brace"] });
        sim.setDirection(-1);
        sim.advance(0.02);
        expect(sim.state().reaction).toBeUndefined();
      } finally {
        sim.free();
      }
    }
  });
  it("distinguishes a physical rest from an opposing travel limit at the same pose", async () => {
    const m = fork({ stall: 100 });
    m.extras.joints[0]!.range = [-100, 0];
    m.joints = readJoints(m.extras);
    m.pieces.push(block("rest", [0, 80, -10], [10, 10, 10], 10));
    const sim = createPreview(await loadRapier(), m);
    if (!("position" in sim && "state" in sim)) throw Error("Missing coupled simulation");
    try {
      sim.setDirection(-1);
      sim.advance(0.1);
      expect(sim.state().reaction).toMatchObject({ cause: "contact", pieces: ["tray", "rest"] });
      sim.setDirection(1);
      sim.advance(0.1);
      expect(sim.state().reaction?.cause).toBe("limit");
      expect(sim.state().reaction?.pieces).toBeUndefined();
      expect(sim.position("rise")).toBe(0);
    } finally {
      sim.free();
    }
  });
  const travelControl = {
    joint: "rise",
    endpoint_tolerance_mm: 0.02,
    min_progress_mm: 0.1,
    window_ticks: 6,
  };
  it("keeps independent deadlines when a delayed reading catches up to a stopped shaft", () => {
    const controller = travelController(travelControl, [0, 24], 1);
    controller.start(1, 0);
    controller.sample(0, 0, 0, true);
    for (let tick = 1; tick <= 6; tick++) {
      controller.sample(tick, tick < 6 ? 0.06 : 0.18, 0.12, true);
    }
    expect(controller.reading().status).toBe("running");
    controller.sample(7, 0.18, 0.12, true);
    expect(controller.reading().status).toBe("no_progress");
  });
  function controlledFork(sign = 1, friction = 24) {
    const m = fork({ stall: 100 });
    m.extras.joints[0]!.range = sign > 0 ? [0, 24] : [-24, 0];
    m.extras.joints[0]!.axis = [0, 0, sign];
    m.extras.joints[1]!.friction = friction;
    m.extras.gear_train.couplings[1]!.travel_per_rad = 0.02 * sign;
    m.joints = readJoints(m.extras);
    const gear_train = { ...m.extras.gear_train, travel_control: travelControl };
    m.gearTrain = readGearTrain({ ...m.extras, gear_train }, m.ids, m.joints)!;
    return m;
  }
  it("reflects slide weight and dry friction in both directions before attributing a stall", () => {
    for (const sign of [1, -1]) {
      const m = controlledFork(sign, 2);
      const train = { ...m.gearTrain, efficiency: 0.8 };
      const budget = breakaway(train, m.joints, m.pieces)!;
      // One motor radian lifts 100 g by 10 mm. The hinge turns half a radian.
      expect(budget.frictionless_n_mm).toBeCloseTo(9.81 / 0.8, 10);
      expect(budget.forward_n_mm).toBeCloseTo((9.81 + 1) / 0.8, 10);
      expect(budget.reverse_n_mm).toBeCloseTo(1 / 0.8 - 9.81 * 0.8, 10);
      const slide = m.joints.map((j) => (j.id === "rise" ? { ...j, friction: 0.2 } : j));
      expect(breakaway(train, slide, m.pieces)!.forward_n_mm).toBeCloseTo((9.81 + 2 + 1) / 0.8, 10);
      expect(
        breakaway(train, m.joints, [...m.pieces, { id: "cargo", contact: true }]),
      ).toBeUndefined();
    }
  });
  it("cuts a jammed common motor on a feedback deadline and retains the first contact", async () => {
    const m = controlledFork();
    m.pieces.push(block("brace", [0, 80, 19.5], [10, 10, 10], 10));
    const sim = createPreview(await loadRapier(), m);
    if (!("position" in sim && "state" in sim)) throw Error("Missing coupled simulation");
    try {
      sim.setDirection(1);
      let stalledAt = 0;
      for (let tick = 1; tick <= 30; tick++) {
        sim.advance(1 / 60);
        const state = sim.state();
        if (state.stalled && !stalledAt) stalledAt = tick;
        if (state.travelControl?.cutoff) break;
        expect(sim.settled()).toBe(false);
        sim.setDirection(1); // A repeated command must not restart the deadline.
      }
      expect(stalledAt).toBeGreaterThan(0);
      const trip = sim.state().travelControl!;
      expect(trip).toMatchObject({
        status: "no_progress",
        targetMm: 24,
        cutoff: { inputTorqueNmm: 100, pieces: ["tray", "brace"] },
      });
      expect(trip.cutoff!.tick - stalledAt).toBeLessThanOrEqual(6);
      expect(sim.state().inputTorqueNmm).toBe(0);
      sim.setDirection(-1);
      sim.advance(0.4);
      expect(sim.state().travelControl).toEqual(trip);
      expect(sim.state().inputTorqueNmm).toBe(0);
      expect(sim.position("rise")).toBeCloseTo(9.5, 2);
      expect(sim.settled()).toBe(true);
    } finally {
      sim.free();
    }
  });
  it("uses signed slide travel, switches off at the intended end and accepts a return", async () => {
    const sim = createPreview(await loadRapier(), controlledFork(-1));
    if (!("position" in sim && "state" in sim)) throw Error("Missing coupled simulation");
    try {
      sim.setDirection(-1);
      expect(sim.state().travelControl?.status).toBe("arrived");
      for (const d of [1, -1] as const) {
        sim.setDirection(d);
        sim.advance(0.4);
        const goal = d > 0 ? -24 : 0;
        expect(sim.state().travelControl).toMatchObject({ status: "arrived", targetMm: goal });
        expect(sim.position("rise")).toBeCloseTo(goal, 2);
        expect(sim.state().inputTorqueNmm).toBe(0);
      }
    } finally {
      sim.free();
    }
  });
  it("latches a lost encoder and lets the unpowered load backdrive the mechanism", async () => {
    // Gravity reflects 9.81 N mm into the motor against only 1 N mm of crank friction.
    const sim = createPreview(await loadRapier(), {
      ...controlledFork(1, 2),
      travelEncoder: (position, tick) => (tick === 6 ? null : position),
    });
    if (!("position" in sim && "state" in sim)) throw Error("Missing coupled simulation");
    try {
      sim.setDirection(1);
      sim.advance(0.1);
      const atLoss = sim.position("rise")!;
      expect(atLoss).toBeGreaterThan(1);
      expect(sim.state().travelControl).toMatchObject({
        status: "feedback_lost",
        cutoff: { tick: 6 },
      });
      sim.setDirection(1);
      sim.advance(0.2);
      expect(sim.position("rise")).toBeLessThan(atLoss - 1);
      expect(sim.state().inputTorqueNmm).toBe(0);
      expect(sim.state().travelControl?.status).toBe("feedback_lost");
    } finally {
      sim.free();
    }
  });
  it("refuses invalid position feedback and invalid control data without silently driving", async () => {
    const m = controlledFork();
    for (const patch of [
      { joint: "swing" },
      { endpoint_tolerance_mm: 12 },
      { window_ticks: 0.5 },
      { min_progress_mm: NaN },
      { min_progress_mm: 24 },
      { unknown: 1 },
    ]) {
      const gear_train = { ...m.extras.gear_train, travel_control: { ...travelControl, ...patch } };
      expect(readGearTrain({ ...m.extras, gear_train }, m.ids, m.joints)).toBeNull();
    }
    for (const value of [null, NaN, 24, Infinity]) {
      const sim = createPreview(await loadRapier(), { ...m, travelEncoder: () => value });
      if (!("position" in sim && "state" in sim)) throw Error("Missing coupled simulation");
      try {
        sim.setDirection(1);
        sim.advance(0.1);
        expect(sim.state().travelControl).toMatchObject({
          status: "feedback_lost",
          cutoff: { tick: 0 },
        });
        expect(sim.state().inputTorqueNmm).toBe(0);
        expect(sim.position("rise")).toBe(0);
      } finally {
        sim.free();
      }
    }
  });
  it("detects a false encoder advance and a disconnected sensor even without a stall flag", async () => {
    for (const travelEncoder of [
      (mm: number, tick: number) => (tick < 3 ? mm : mm + 0.12),
      (mm: number, tick: number) => {
        if (tick === 3) throw Error("Encoder disconnected");
        return mm;
      },
    ]) {
      const sim = createPreview(await loadRapier(), { ...controlledFork(), travelEncoder });
      if (!("position" in sim && "state" in sim)) throw Error("Missing coupled simulation");
      try {
        sim.setDirection(1);
        sim.advance(0.2);
        expect(sim.state().travelControl).toMatchObject({
          status: "feedback_lost",
          cutoff: { tick: 3 },
        });
        expect(sim.state().inputTorqueNmm).toBe(0);
      } finally {
        sim.free();
      }
    }
  });
  it("withdraws arrival if a de-energized load rolls away from its endpoint", async () => {
    const sim = createPreview(await loadRapier(), controlledFork(1, 0));
    if (!("position" in sim && "state" in sim)) throw Error("Missing coupled simulation");
    try {
      sim.setDirection(1);
      for (let i = 0; i < 60 && !sim.state().travelControl?.cutoff; ++i) sim.advance(1 / 60);
      const arrival = sim.state().travelControl!;
      expect(arrival.status).toBe("arrived");
      sim.advance(0.2);
      expect(sim.state().travelControl?.status).toBe("lost_hold");
      expect(sim.position("rise")).toBeLessThan(23);
      sim.setDirection(-1);
      sim.advance(0.1);
      expect(sim.state().inputTorqueNmm).toBe(0);
      expect(sim.state().travelControl?.cutoff).toEqual(arrival.cutoff);
    } finally {
      sim.free();
    }
  });
  it("refuses to detach joints or silently animate an invalid network", async () => {
    const m = fork();
    const rapier = await loadRapier();
    expect(() => createPreview(rapier, { ...m, mounted: false })).toThrow();
    expect(() => createPreview(null, m)).toThrow();
    expect(() => createGearSimulation(m.gearTrain)).toThrow();
    m.pieces.push({
      ...block("cargo", [0, 0, -95], [5, 5, 5], 5),
      contact: true,
      supportId: "pin",
    });
    expect(() => createPreview(rapier, m)).toThrow("Invalid network mechanism");
    m.extras.gear_train.couplings.pop();
    expect(readGearTrain(m.extras, m.ids, m.joints)).toBeNull();
  });

  function linkage(rocker = false) {
    const { extras: template, pieces: base } = fork();
    const gear = template.gear_train;
    const crank: Triple = [39, 0, 0];
    // Intersection of 60 mm rod and 36 mm rocker, pivot 52 mm from pin.
    const x = (60 ** 2 - 36 ** 2 + 52 ** 2) / 104;
    const pin: Triple = rocker ? [39 + x, Math.sqrt(60 ** 2 - x ** 2), 0] : [99, 0, 0];
    const pieces = [
      ...base.filter((p) => ["bench", "pin", "second"].includes(p.id)),
      block("arm", [33, 0, -8], [16, 6, 4], 50),
      block("rod", [(39 + pin[0]) / 2, pin[1] / 2, 0], [64, 6, 3], 20),
      rocker
        ? block("tray", [(91 + pin[0]) / 2, pin[1] / 2, 8], [40, 6, 4], 125)
        : block("tray", [99, 0, 8], [18, 10, 4], 125),
    ];
    const extras = {
      mounted: "Bench",
      gear_train: {
        ...gear,
        shafts: [{ ...gear.shafts[0], pieces: ["pin"] }, gear.shafts[1]],
        edges: gear.edges.slice(0, 1),
        couplings: gear.couplings.slice(0, 1),
        linkages: [
          {
            crank: "swing",
            follower: "rise",
            rod: "rod",
            crank_pin_mm: crank,
            follower_pin_mm: pin,
          },
        ],
      },
      joints: [
        { ...template.joints[1], origin_mm: [27, 0, -8], friction: 0 },
        {
          ...template.joints[0],
          ...(rocker
            ? { kind: "hinge", origin_mm: [91, 0, 8], axis: [0, 0, 1], range: [-90, 90] }
            : { kind: "slide", axis: [1, 0, 0], origin_mm: [99, 0, 8], range: [-24, 0] }),
        },
      ],
    };
    const decode = () => {
      const joints = readJoints(extras);
      const gearTrain = readGearTrain(extras, new Set(pieces.map((p) => p.id)), joints);
      return { gearTrain, joints, mounted: true, positions: new Map<string, number>(), pieces };
    };
    return { crank, pin, decode, pieces, extras };
  }
  it.each([false, true])(
    "maintains both pins and returns kinetic energy through a reversal (rocker %s)",
    async (rocker) => {
      const { crank, pin, decode } = linkage(rocker);
      const sim = createPreview(await loadRapier(), decode());
      if (!("state" in sim && "position" in sim)) throw Error("Missing linkage");
      // Independent DOP853 integration of motor angle, bar angle and follower
      // travel with two pin constraint multipliers (rtol 1e-11, atol 1e-13).
      const reference = rocker
        ? [
            [10.148849, 20.980067],
            [0.496043, -20.549243],
          ]
        : [
            [10.344089, 20.242784],
            [0.418002, -23.850014],
          ];
      try {
        for (const [i, dir] of ([1, -1] as const).entries()) {
          sim.setDirection(dir);
          for (let n = 0; n < 30; n++) {
            sim.advance(1 / 60);
            const poses = sim.motions();
            for (const [piece, point] of [
              ["arm", crank],
              ["tray", pin],
            ] as const) {
              const moved = (id: string) => new Vector3(...point).applyMatrix4(poses.get(id)!);
              expect(moved(piece).distanceTo(moved("rod"))).toBeLessThan(0.0001);
            }
          }
          expect(sim.drivenAngle()).toBeCloseTo(reference[i]![0]!, 3);
          expect((sim.state().inputRpm * Math.PI) / 30).toBeCloseTo(reference[i]![1]!, 1);
        }
      } finally {
        sim.free();
      }
    },
  );
  it("starts a stiff motor monotonically while reflected inertia is increasing", async () => {
    const { decode, extras } = linkage();
    extras.gear_train.torque_n_mm = 2000;
    const sim = createPreview(await loadRapier(), decode());
    if (!("state" in sim && "position" in sim)) throw Error("Missing linkage");
    try {
      sim.setDirection(1);
      sim.advance(1 / 240);
      expect(sim.state().inputRpm).toBeGreaterThan(0.99 * extras.gear_train.input_rpm);
      expect(sim.state().inputRpm).toBeLessThanOrEqual(extras.gear_train.input_rpm);
    } finally {
      sim.free();
    }
  });
  it("stops on the moving rod itself and releases both pins on reverse", async () => {
    const { pieces, decode } = linkage();
    pieces.push(block("rod_stop", [57, -10, 0], [4, 4, 3], 300));
    const sim = createPreview(await loadRapier(), decode());
    if (!("state" in sim && "position" in sim)) throw Error("Missing linkage");
    try {
      sim.setDirection(1);
      sim.advance(0.3);
      expect(sim.state().stalled).toBe(true);
      // The top left obstacle corner touches the bar 3 mm below its axis.
      const corner = new Vector3(55, -8, 0).applyMatrix4(
        sim.motions().get("rod")!.clone().invert(),
      );
      expect(corner.y).toBeCloseTo(-3, 2);
      sim.setDirection(-1);
      sim.advance(0.05);
      expect(sim.state().inputRpm).toBeLessThan(0);
    } finally {
      sim.free();
    }
  });
  it("keeps a blocked linkage still as the shaft fractures and the unloaded motor spins up", async () => {
    const { decode, extras } = linkage();
    Object.assign(extras.gear_train, {
      input_shaft: {
        length_mm: 100,
        outer_diameter_mm: 4,
        inner_diameter_mm: 2,
        shear_modulus_mpa: 10000 / (7.5 * Math.PI),
        failure_shear_mpa: 1,
        motor_inertia_kg_m2: 0.001,
      },
      obstruction: {
        period_rad: 4 * Math.PI,
        low_rad: 0.00001,
        high_rad: 0.00002,
        pieces: ["rod", "bench"],
      },
      motor: testMotor,
    });
    const sim = createPreview(await loadRapier(), decode());
    if (!("state" in sim && "position" in sim)) throw Error("Missing linkage");
    try {
      sim.setDirection(1);
      sim.advance(0.05);
      expect(sim.drivenAngle()).toBeCloseTo(0.00001, 10);
      expect(sim.state().shaft!.storedJ).toBeGreaterThan(0);
      sim.advance(0.3);
      const state = sim.state();
      expect(state.shaft).toMatchObject({ broken: true, torqueNmm: 0 });
      expect(state.shaft!.stressMpa).toBeCloseTo(1, 4);
      expect(state.shaft!.motorRpm).toBeGreaterThan(0);
      expect(state.motor!.currentA).toBeLessThan(2);
      expect(sim.drivenAngle()).toBeCloseTo(0.00001, 10);
    } finally {
      sim.free();
    }
  });
  it("stops a linked drive at a thin CAD obstruction from either side and heats while stationary", async () => {
    const { decode, extras } = linkage();
    const obstruction = {
      period_rad: 4 * Math.PI,
      low_rad: 0.031,
      high_rad: 0.0310001,
      pieces: ["rod", "bench"],
    };
    Object.assign(extras.gear_train, { obstruction, motor: testMotor });
    const sim = createPreview(await loadRapier(), decode());
    if (!("state" in sim && "position" in sim)) throw Error("Missing linkage");
    try {
      sim.setDirection(1);
      sim.advance(0.5);
      expect(sim.drivenAngle()).toBeCloseTo(0.031, 10);
      expect(sim.state().motor?.currentA).toBeCloseTo(2, 9);
      expect(sim.state().reaction?.pieces).toEqual(["rod", "bench"]);
      expect(sim.settled()).toBe(false);
      sim.setDirection(-1);
      sim.advance(0.05);
      expect(sim.state().reaction).toBeUndefined();
      sim.advance(2);
      expect(sim.drivenAngle()).toBeCloseTo(obstruction.high_rad - obstruction.period_rad, 10);
      sim.advance(9);
      expect(sim.state().motor?.shutdown).toBe(true);
      expect(sim.state().reaction?.minNmm).toBe(0);
      expect(sim.state().inputTorqueNmm).toBe(0);
      sim.setDirection(1);
      sim.advance(0.1);
      expect(sim.drivenAngle()).toBeCloseTo(obstruction.high_rad - obstruction.period_rad, 10);
    } finally {
      sim.free();
    }
  });
  it("stalls the crank at a blocked piston and rejects impossible closure", async () => {
    const { pieces, decode, extras } = linkage();
    pieces.push(block("stop", [73, 0, 8], [10, 20, 6], 300));
    const sim = createPreview(await loadRapier(), decode());
    if (!("state" in sim && "position" in sim)) throw Error("Missing linkage");
    try {
      sim.setDirection(1);
      sim.advance(0.35);
      expect(sim.state().stalled).toBe(true);
      expect(sim.position("rise")).toBeCloseTo(-12, 2);
      sim.setDirection(-1);
      sim.advance(0.05);
      expect(sim.position("rise")).toBeGreaterThan(-11);
    } finally {
      sim.free();
    }
    const follower = extras.joints[1]!;
    if (!("range" in follower)) throw Error("Missing follower");
    follower.range = [-23.99, 0];
    expect(decode().gearTrain).toBeNull();
    follower.range = [-24, 0];
    extras.gear_train.linkages[0]!.follower_pin_mm = [51, 0, 0];
    expect(decode().gearTrain).toBeNull();
  });
});
