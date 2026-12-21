/// <reference types="node" />
import { BoxGeometry } from "three";
import { readJoints } from "./joints.ts";
import { createSimulation, loadRapier, type PhysicsPiece } from "./physics.ts";

type Trial = {
  mass_g: number;
  length_mm: number;
} & (
  | { family: "slide_speed"; effort_n: number; speed_mm_s: number }
  | { family: "hinge_hold"; friction_n_mm: number }
);

function block(id: string, length: number, massG: number, base: boolean): PhysicsPiece {
  const box = new BoxGeometry(10, length, base ? 100 : 4);
  box.translate(0, base ? 0 : length / 2, base ? -55 : 0);
  const triangles = Float32Array.from(box.toNonIndexed().getAttribute("position").array);
  return { id, triangles, massG, centerOfMassMm: null };
}

async function batch(trials: Trial[]) {
  const rapier = await loadRapier();
  return trials.map((trial) => {
    const joint =
      trial.family === "slide_speed"
        ? {
            kind: "slide",
            axis: [0, 0, 1],
            range: [0, 300],
            drive: "linear",
            speed: trial.speed_mm_s,
            effort: trial.effort_n,
          }
        : {
            kind: "hinge",
            axis: [1, 0, 0],
            range: [-45, 90],
            friction: trial.friction_n_mm,
          };
    const joints = readJoints({
      joints: [{ id: "test", piece: "load", moves: ["load"], origin_mm: [0, 0, 0], ...joint }],
    });
    if (joints.length !== 1) throw new Error("Invalid adversarial joint");
    const pieces = [
      block("base", 20, 100, true),
      block("load", trial.length_mm, trial.mass_g, false),
    ];
    return ([240, 480] as const).map((hz) => {
      const sim = createSimulation(
        rapier,
        { joints, pieces, benchSweep: true, positions: new Map(), mounted: true },
        { stepHz: hz },
      );
      try {
        let start = 0;
        let position = 0;
        const slide = trial.family === "slide_speed";
        for (let step = 1; step <= (slide ? hz : hz / 4); step++) {
          sim.advance(1 / hz);
          position = sim.position("test") ?? Number.NaN;
          if (!Number.isFinite(position)) throw new Error("Invalid simulated position");
          if (step === hz / 2) start = position;
        }
        return slide ? (position - start) / 0.5 : position;
      } finally {
        sim.free();
      }
    });
  });
}

if (import.meta.main) {
  let input = "";
  process.stdin.setEncoding("utf8");
  for await (const chunk of process.stdin) input += chunk;
  process.stdout.write(JSON.stringify(await batch(JSON.parse(input))) + "\n");
}
