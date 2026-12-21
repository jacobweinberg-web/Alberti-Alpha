/// <reference types="node" />
import { BoxGeometry } from "three";
import { readJoints } from "./joints.ts";
import { createSimulation, loadRapier } from "./physics.ts";

const rapier = await loadRapier();

function simulate(speed: number, effort: number, kg: number, hz: 240 | 480, reflectedKg?: number) {
  const joints = readJoints({
    joints: [
      {
        id: "cable",
        kind: "slide",
        piece: "payload",
        moves: ["payload"],
        origin_mm: [0, 0, 0],
        axis: [0, 0, 1],
        range: [0, 800],
        drive: "motor",
        speed,
        effort,
        // J/r² slows acceleration without adding gravitational load to the payload.
        ...(reflectedKg === undefined ? {} : { gear_inertia: reflectedKg }),
      },
    ],
  });
  if (joints.length !== 1) throw new Error("Invalid pulley drive");
  const block = (id: string, z: number, massG: number) => {
    const geometry = new BoxGeometry(20, 20, 20).translate(0, 0, z).toNonIndexed();
    return {
      id,
      massG,
      centerOfMassMm: null,
      triangles: Float32Array.from(geometry.getAttribute("position").array),
    };
  };
  const sim = createSimulation(
    rapier,
    {
      pieces: [block("mount", -100, 1000), block("payload", 0, kg * 1000)],
      benchSweep: true,
      positions: new Map(),
      mounted: true,
      joints,
      holdAtEnd: true,
    },
    { stepHz: hz, solverIterations: 8 },
  );
  try {
    const travel = [0];
    for (let tick = 0; tick < hz + 2; tick++) {
      sim.advance(1 / hz);
      const at = sim.position("cable");
      if (at === null || !Number.isFinite(at)) throw new Error("Missing pulley position");
      travel.push(at);
    }
    return travel;
  } finally {
    sim.free();
  }
}

const drives = JSON.parse(process.argv[2] ?? "null");
if (!Array.isArray(drives) || drives.length !== 2) throw new Error("Expected two drives");
process.stdout.write(
  JSON.stringify(
    drives.map(({ speed, effort, reflectedKg }) => {
      if (!Number.isFinite(speed) || !Number.isFinite(effort) || speed <= 0 || effort <= 0)
        throw new Error("Invalid ratings");
      if (reflectedKg !== undefined && (!Number.isFinite(reflectedKg) || reflectedKg <= 0))
        throw new Error("Invalid reflected inertia");
      return [3, 4].map((kg) => ({
        240: simulate(speed, effort, kg, 240, reflectedKg),
        480: simulate(speed, effort, kg, 480, reflectedKg),
      }));
    }),
  ),
);
