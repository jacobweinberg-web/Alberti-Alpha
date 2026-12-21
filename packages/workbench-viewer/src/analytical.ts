import { BoxGeometry, Quaternion, Vector3 } from "three";
import { readJoints } from "./joints.ts";
import { createSimulation, loadRapier, type PhysicsPiece } from "./physics.ts";

const gravity = 9.81;

function body(id: string, z: number, height: number): PhysicsPiece {
  const shape = new BoxGeometry(10, 10, height).translate(0, 0, z).toNonIndexed();
  const transverse = (0.1 * (0.01 ** 2 + (height / 1000) ** 2)) / 12;
  return {
    id,
    triangles: Float32Array.from(shape.getAttribute("position").array),
    centerOfMassMm: [0, 0, z],
    massG: 100,
    inertia: {
      principal: new Vector3(transverse, transverse, (0.1 * 2 * 0.01 ** 2) / 12),
      frame: new Quaternion(),
    },
  };
}

// Exact finite-amplitude period via K(k) = pi / (2 AGM(1, sqrt(1-k²))).
function period(length: number, angle: number) {
  let a = 1,
    b = Math.cos(angle / 2);
  for (let i = 0; i < 6; i++) [a, b] = [(a + b) / 2, Math.sqrt(a * b)];
  return (2 * Math.PI * Math.sqrt(length / gravity)) / a;
}

export async function analytical(stepHz: 120 | 240 | 480 | 960, solverIterations: 4 | 8 | 16) {
  const rapier = await loadRapier();
  const results: {
    name: string;
    quantity: string;
    value: number;
    reference: number;
    tolerance: number;
  }[] = [];
  for (const name of ["free_fall", "sliding_carriage", "simple_pendulum", "compound_pendulum"]) {
    const fall = name === "free_fall";
    const slide = name === "sliding_carriage";
    const pendulum = !fall && !slide;
    const height = name === "compound_pendulum" ? 360 : 10;
    const load = { ...body("load", pendulum ? -200 : 0, height), contact: fall };
    const joints = readJoints({
      joints: fall
        ? []
        : [
            {
              id: "axis",
              piece: "load",
              moves: ["load"],
              kind: slide ? "slide" : "hinge",
              origin_mm: [0, 0, 0],
              axis: slide ? [Math.sqrt(3) / 2, 0, -0.5] : [1, 0, 0],
              range: slide ? [-10, 500] : [-120, 120],
              hold: "free",
              damping: 0,
            },
          ],
    });
    const sim = createSimulation(
      rapier,
      {
        pieces: [body("datum", -1000, 10), load],
        joints,
        mounted: true,
        benchSweep: true,
        positions: pendulum ? new Map([["axis", 30]]) : new Map(),
      },
      { stepHz, solverIterations },
    );
    try {
      const measure = (quantity: string, value: number, reference: number, tolerance: number) => {
        results.push({ name, quantity, value, reference, tolerance });
      };
      if (pendulum) {
        // Crossing interpolation cancels start-up phase error. The tiny bob
        // approximates a point mass. The long bar needs its own COM moment.
        let old = 30;
        let first = 0;
        for (let i = 1; i <= 2 * stepHz; i++) {
          sim.advance(1 / stepHz);
          const angle = sim.position("axis");
          if (angle === null || !Number.isFinite(angle)) throw new Error("Missing pendulum angle");
          if (old > 0 && angle <= 0) {
            const time = (i - 1 + old / (old - angle)) / stepHz;
            if (first) {
              const length =
                name === "simple_pendulum" ? 0.2 : 0.2 + (0.36 ** 2 + 0.01 ** 2) / (12 * 0.2);
              measure("period_s", time - first, period(length, Math.PI / 6), 0.003);
              break;
            }
            first = time;
          }
          old = angle;
        }
        if (results.at(-1)?.name !== name) throw new Error("No complete pendulum cycle");
      } else {
        // Sample at t = 0.25 s with a fixed 1/24 s stencil across refinements.
        // Differencing adjacent 960 Hz float32 positions amplifies roundoff.
        const samples: number[] = [];
        for (let i = 1; i <= (7 * stepHz) / 24; i++) {
          sim.advance(1 / stepHz);
          if (i >= (5 * stepHz) / 24 && i % (stepHz / 24) === 0) {
            const mm = slide ? sim.position("axis") : sim.motions().get("load")?.elements[14];
            if (mm == null || !Number.isFinite(mm)) throw new Error("Missing translation");
            samples.push((slide ? mm : -mm) / 1000);
          }
        }
        const [before = NaN, at = NaN, after = NaN] = samples;
        const a = slide ? gravity / 2 : gravity;
        measure("position_m", at, 0.5 * a * 0.25 ** 2, 0.003);
        measure("velocity_m_s", (after - before) * 12, a * 0.25, 0.012);
        measure("acceleration_m_s2", (after + before - 2 * at) * 24 ** 2, a, 0.02);
      }
    } finally {
      sim.free();
    }
  }
  return results;
}
