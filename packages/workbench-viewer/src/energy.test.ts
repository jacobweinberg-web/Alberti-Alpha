import { BoxGeometry, Vector3 } from "three";
import { expect, it } from "vite-plus/test";

import { commonPeaks, diagnose, hardwareEvidence } from "./diagnostics.ts";
import { classify } from "./accuracy.ts";
import { contrast, evaluate, evaluateArm } from "./rework.ts";
import { readJoints } from "./joints.ts";
import { measureLift } from "./lift.ts";
import { createSimulation, loadRapier, type PhysicsPiece } from "./physics.ts";
import protocol from "./protocol.json" with { type: "json" };

it.each([240, 480] as const)("credits the work of an external push at %i Hz", async (stepHz) => {
  const pieces: PhysicsPiece[] = [0, -20].map((z, i) => ({
    id: i ? "base" : "cart",
    massG: 10,
    centerOfMassMm: [0, 0, z],
    triangles: Float32Array.from(
      new BoxGeometry(10, 10, 10).translate(0, 0, z).toNonIndexed().getAttribute("position").array,
    ),
  }));
  const model = {
    pieces,
    mounted: true,
    joints: readJoints({
      joints: [
        {
          id: "rail",
          kind: "slide",
          piece: "cart",
          moves: ["cart"],
          origin_mm: [0, 0, 0],
          axis: [0, 0, 1],
          range: [0, 100],
          drive: "motor",
          effort: 0.1,
          speed: 10,
          friction: 0,
        },
      ],
    }),
    inputs: { simulation_forces: [{ piece: "cart", force_n: [0, 0, 2], duration_s: 0.05 }] },
  };
  const { measurements } = await measureLift(model, "cart", stepHz / 60, 0, { stepHz });
  expect(Math.abs(measurements.peak_mm - (500 * (2 / 0.01 - 9.81)) / 60 ** 2)).toBeLessThan(0.3);
});

function bar(id: string, z: number): PhysicsPiece {
  const shape = new BoxGeometry(10, 10, 180).translate(0, 0, z).toNonIndexed();
  return {
    id,
    triangles: Float32Array.from(shape.getAttribute("position").array),
    massG: 100,
    centerOfMassMm: [0, 0, z],
  };
}

it.each([120, 240, 480, 960] as const)(
  "resolves sequential torque pulses and breakaway within a tick at %i Hz",
  async (stepHz) => {
    const rapier = await loadRapier();
    const inertia = (0.1 * 0.01 ** 2) / 6;
    const pulse = (start_s: number, duration_s: number, torque: number) => ({
      piece: "rotor",
      torque_n_mm: [0, 0, torque],
      start_s,
      duration_s,
    });
    const run = (friction: number, simulation_torques: ReturnType<typeof pulse>[]) => {
      const sim = createSimulation(
        rapier,
        {
          pieces: [bar("base", -200), bar("rotor", 0)],
          mounted: true,
          positions: new Map(),
          joints: readJoints({
            joints: [
              {
                id: "pivot",
                piece: "rotor",
                moves: ["rotor"],
                kind: "hinge",
                origin_mm: [0, 0, 0],
                axis: [0, 0, 1],
                range: [-150, 150],
                friction,
              },
            ],
          }),
          inputs: { simulation_torques },
        },
        { stepHz },
      );
      try {
        sim.advance(1 / 60);
        return { angle: (sim.position("pivot")! * Math.PI) / 180, ...sim.energy() };
      } finally {
        sim.free();
      }
    };
    // Equal accelerating and braking pulses give zero final speed but finite travel.
    const dt = 1 / 480;
    const pair = run(0, [pulse(dt, dt, -40), pulse(0, dt, 40)]);
    const peakSpeed = (0.04 * dt) / inertia;
    expect(pair.angle).toBeCloseTo(peakSpeed * dt, 5);
    expect(pair.positiveExternalWorkJ).toBeCloseTo((inertia * peakSpeed ** 2) / 2, 7);
    expect(pair.rotationalJ).toBeLessThan(1e-10);
    const reversal = run(0, [pulse(0, dt, 40), pulse(dt, dt, -80)]);
    expect(reversal.positiveExternalWorkJ).toBeCloseTo(inertia * peakSpeed ** 2, 7);

    // Net 20 N mm for 1 ms, then dry friction alone stops the rotor in another 1 ms.
    const burst = run(20, [pulse(0, 0.001, 40)]);
    expect(Math.abs(burst.angle - (0.02 * 0.001 ** 2) / inertia)).toBeLessThan(0.0001);
    expect(burst.positiveExternalWorkJ).toBeCloseTo(0.00024, 7);
    expect(burst.rotationalJ).toBeLessThan(1e-10);
    expect(run(20, [pulse(0, 0.001, 19)]).angle).toBeCloseTo(0, 6);
  },
);

async function swing(
  damping: number,
  {
    reverse = false,
    seconds = 3,
    resolution,
  }: {
    reverse?: boolean;
    seconds?: number;
    resolution?: Parameters<typeof createSimulation>[2];
  } = {},
) {
  const bars = [bar("upper", -100), bar("lower", -300)];
  const joints = readJoints({
    joints: bars.map(({ id }, i) => ({
      id,
      kind: "hinge",
      piece: id,
      moves: bars.slice(i).map((piece) => piece.id),
      origin_mm: [0, 0, -200 * i],
      axis: [1, 0, 0],
      range: [-160, 160],
      hold: "free",
      damping,
    })),
  });
  const sim = createSimulation(
    await loadRapier(),
    {
      joints: reverse ? joints.toReversed() : joints,
      pieces: [...bars, bar("floorReference", -600)],
      mounted: true,
      benchSweep: true,
      positions: new Map([["upper", 45]]),
    },
    resolution,
  );
  const hz = resolution?.stepHz ?? protocol.step_hz;
  const dt = 1 / hz;
  const sample = () => {
    const motions = sim.motions();
    return bars.map(({ id, centerOfMassMm }) => {
      const motion = motions.get(id);
      if (!motion || !centerOfMassMm) throw new Error("Missing link pose");
      return {
        center: new Vector3(...centerOfMassMm).applyMatrix4(motion).multiplyScalar(0.001),
        direction: new Vector3(0, 0, 1).transformDirection(motion),
      };
    });
  };
  try {
    // The energy datum is both bars hanging straight down. Their centres then lie
    // 0.1 m and 0.3 m below the pivot. Use the solid bar inertia about its own centre.
    const kg = 0.1;
    const inertia = (kg * (0.18 ** 2 + 0.01 ** 2)) / 12;
    const initial = kg * 9.81 * 0.4 * (1 - Math.cos(Math.PI / 4));
    // The fixed reference bar sets the simulation floor 690 mm below the pivot.
    const datum = kg * 9.81 * (2 * 0.69 - 0.4);
    let maxDisagreement = 0;
    let maxGain = 0;
    let before = sample();
    sim.advance(dt);
    let current = sample();
    let maxDrift = 0;
    let peakKinetic = 0;
    let fraction = 1;
    for (let step = 1; step <= seconds * hz; step++) {
      const reported = sim.energy().totalJ - datum;
      sim.advance(dt);
      const after = sample();
      let kinetic = 0;
      let potential = kg * 9.81 * 0.4;
      for (const [index, pose] of current.entries()) {
        const prev = before[index];
        const next = after[index];
        if (!prev || !next) throw new Error("Missing sample");
        // Centred differences recover centre speed and planar angular speed from
        // poses without consulting the solver's reported velocities or inertia.
        const speed2 = next.center.distanceToSquared(prev.center) / (2 * dt) ** 2;
        const spin2 = next.direction.distanceToSquared(prev.direction) / (2 * dt) ** 2;
        kinetic += 0.5 * (kg * speed2 + inertia * spin2);
        potential += kg * 9.81 * pose.center.z;
      }
      fraction = (kinetic + potential) / initial;
      maxDisagreement = Math.max(maxDisagreement, Math.abs(reported / initial - fraction));
      maxGain = Math.max(maxGain, fraction - 1);
      peakKinetic = Math.max(peakKinetic, kinetic / initial);
      maxDrift = Math.max(maxDrift, Math.abs(fraction - 1));
      before = current;
      current = after;
    }
    return { maxDrift, peakKinetic, fraction, maxGain, maxDisagreement };
  } finally {
    sim.free();
  }
}

it("bounds energy drift in a passive two-link pendulum and dissipates energy with damping", async () => {
  const free = await swing(0);
  const damped = await swing(5);
  const reordered = await swing(5, { reverse: true });
  expect(reordered.fraction).toBeCloseTo(damped.fraction, 3);
  expect(free.peakKinetic).toBeGreaterThan(0.95);
  expect(free.maxDrift).toBeLessThan(0.02);
  expect(damped.fraction).toBeLessThan(0.4);
  expect(Math.max(free.maxGain, damped.maxGain)).toBeLessThan(0.005);
  expect(Math.max(free.maxDisagreement, damped.maxDisagreement)).toBeLessThan(0.005);
});

it("reduces 30-second pendulum energy drift with finer steps and more solver iterations", async () => {
  const previousRate = new Map<number, number>();
  for (const stepHz of [120, 240, 480] as const) {
    let previousIteration = Infinity;
    for (const solverIterations of [4, 8, 16] as const) {
      const { maxDrift, maxGain, maxDisagreement } = await swing(0, {
        seconds: 30,
        resolution: { stepHz, solverIterations },
      });
      const label = `${stepHz} Hz, ${solverIterations} iterations`;
      expect(maxGain, label).toBeLessThan(0.005);
      expect(maxDisagreement, label).toBeLessThan(0.01);
      expect(maxDrift, label).toBeLessThan(previousIteration);
      expect(maxDrift, label).toBeLessThan(previousRate.get(solverIterations) ?? Infinity);
      if (stepHz === 240 && solverIterations === 8) expect(maxDrift, label).toBeLessThan(0.1);
      if (stepHz === 480 && solverIterations === 16) expect(maxDrift, label).toBeLessThan(0.03);
      previousIteration = maxDrift;
      previousRate.set(solverIterations, maxDrift);
    }
  }
});

it("requires a complete grid, bounded spread and agreement with the analytical answer", () => {
  const rows = [120, 240, 480, 960].flatMap((stepHz) =>
    [4, 8, 16].map((solverIterations) => ({
      stepHz,
      solverIterations,
      name: "fixture",
      quantity: "x_m",
      reference: 1,
      tolerance: 0.01,
      value: 1,
    })),
  );
  expect(classify(rows).status).toBe("converged");
  expect(classify(rows.map((r) => ({ ...r, value: 2 }))).status).toBe("uncertain");
  expect(
    classify(rows.map((r) => ({ ...r, value: r.stepHz === 120 ? 1.008 : 0.992 }))).status,
  ).toBe("uncertain");
  expect(classify(rows.map((r) => ({ ...r, value: NaN }))).status).toBe("unstable");
  expect(() => classify(rows.slice(1))).toThrow(/Incomplete/);
});

it("keeps a single reference mismatch visible among converged and reference-free trials", () => {
  function metric(
    name: string,
    reference: number | null,
    value: (hz: number, n: number) => number,
  ) {
    return {
      id: name + "/peak_m",
      samples: [120, 240, 480, 960].flatMap((stepHz) =>
        [4, 8, 16].map((solverIterations) => ({
          name,
          quantity: "peak_m",
          stepHz,
          solverIterations,
          reference,
          tolerance: 0.001,
          value: value(stepHz, solverIterations),
        })),
      ),
    };
  }
  const bias = metric("fixture", 0, () => -0.0015);
  const arm = metric("arm_cycle", null, (hz) => (hz === 120 ? 0.002 : 0.003));
  const mounted = metric("arm_mounted", null, () => 0.003);
  const report = diagnose([mounted, bias, arm]);
  expect(report.summary.meanToleranceRatio).toBeLessThan(1);
  expect(report.summary.flagged).toBe(1);
  expect(report.ranked[0]?.signals).toEqual(["reference_mismatch"]);
  expect(report.ranked[0]?.worstResidual?.residual).toBe(-0.0015);
  expect(report.ranked[1]?.worstResidual).toBeNull();
  const traces = arm.samples.map((r) => ({
    ...r,
    rise_mm: Array.from({ length: r.stepHz / 2 }, (_, i) => (i === 0 && r.stepHz > 120 ? 3 : 2)),
  }));
  expect(commonPeaks([arm], traces)[0]?.spread_m).toBe(0);
  expect(() => commonPeaks([arm], traces.slice(1))).toThrow(/trace/);
  const sensitive = metric("arm_cycle", null, (_, n) => (n === 4 ? 0 : 0.003));
  const result = diagnose([mounted, sensitive]);
  expect(result.investigations[0]?.signals).toEqual(["iteration_sensitive"]);
  expect(result.controls[0]?.variantRatio).toBe(0);
  expect(() => diagnose([bias, bias])).toThrow(/distinct/);
  expect(() => diagnose([metric("overflow", 0, () => NaN)])).toThrow(/Invalid/);
});

it("binds trial evidence to its original sweep and preserves synthetic provenance", () => {
  const trial = {
    schema: "tcad.arm-comparison/1",
    trial: "test",
    scenario: "arm_cycle",
    source: "synthetic",
    archive_sha256: "a",
    model_sha256: "b",
    comparisons: [240, 480].map((hz) => ({
      hz,
      iterations: 8,
      samples: [
        { residual_m: 0, excess_m: 0 },
        { residual_m: -0.03, excess_m: hz === 240 ? 0.01 : 0 },
      ],
    })),
  };
  expect(() => hardwareEvidence(trial, "other", "b")).toThrow(/Incompatible/);
  expect(hardwareEvidence(trial, "a", "b")).toMatchObject({
    source: "synthetic",
    outsideBounds: true,
    rates: [{ outsideBounds: 1 }, { outsideBounds: 0 }],
  });
});

it("keeps the 40 mm hold failure visible when numerical flags clear", () => {
  const trial = (mounted: boolean) =>
    evaluateArm(
      { mounted, zeroElbowResistance: false },
      [120, 240, 480, 960].flatMap((stepHz) =>
        [4, 8, 16].map((solverIterations) => ({
          stepHz,
          solverIterations,
          values: {
            peak_m: mounted ? 0.04 : stepHz === 120 ? 0.039 : 0.04,
            min_hold_m: mounted ? 0.015 : stepHz === 120 ? -0.055 : -0.058,
          },
        })),
      ),
    );
  const original = trial(false);
  expect(original.armHeight.peak).toMatchObject({ outcome: "mixed", below: 3 });
  expect(contrast(original, trial(true))).toMatchObject({
    rankingBasis: "numerical stability",
    improved: true,
    remaining: 0,
    armHeight: {
      mounting: "fixed (changed from free-standing)",
      engineering_verification: false,
      peak: { outcome: "met", worstMm: 40 },
      hold: { outcome: "failed", bestMm: 15, below: 12 },
      unchecked: expect.arrayContaining(["cup tilt", "base tilt limit"]),
    },
  });
});

it("rejects a more consistent arm if a matched run loses lift beyond tolerance", () => {
  function arm(mounted: boolean, height: (hz: number) => number) {
    return evaluate(
      { mounted },
      [120, 240, 480, 960].flatMap((stepHz) =>
        [4, 8, 16].map((solverIterations) => ({
          stepHz,
          solverIterations,
          values: { peak_m: height(stepHz) },
        })),
      ),
      { peak_m: { tolerance: 0.001, reference: null } },
    );
  }
  const original = arm(false, (hz) => (hz === 120 ? 0.1 : 0.103));
  const lower = arm(true, () => 0.1);
  lower.trials.reverse();
  expect(contrast(original, lower)).toMatchObject({
    improved: false,
    remaining: 0,
    regressions: ["probe/peak_m"],
  });
  expect(
    contrast(
      original,
      arm(true, () => 0.103),
    ),
  ).toMatchObject({ improved: true, changed: ["mounted"], regressions: [] });
});
