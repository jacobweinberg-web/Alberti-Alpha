import { Matrix4, Quaternion, Vector3 } from "three";
import { describe, expect, it } from "vite-plus/test";

import template from "../../../workbench/examples/tipping/template.json" with { type: "json" };
import { compareSession, compareTipping } from "./tipping.ts";
import { centered, takeUp } from "./backlash.ts";
import { driveEffort } from "./drive.ts";
import { readInertia } from "./inertia.ts";
import { readJoints } from "./joints.ts";
import { createPreview } from "./preview.ts";
import { createSimulation, loadRapier, mechanismOf, type PhysicsPiece } from "./physics.ts";

type Vec = readonly [number, number, number];

/** A solid block's twelve triangles, wound outward, in millimetres. */
function block(id: string, min: Vec, max: Vec, massG: number | null = null): PhysicsPiece {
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
  return { id, triangles: Float32Array.from(triangles), massG, centerOfMassMm: null };
}

it.each([240, 480, 960] as const)("resolves floor friction at launch at %i Hz", async (stepHz) => {
  const base = block("base", [-20, -20, -5], [20, 20, 5], 100);
  for (const force of [0.3, 0.6]) {
    const sim = createSimulation(
      await loadRapier(),
      {
        pieces: [{ ...base, surfaceFriction: 0.5, collisionHulls: [base.triangles] }],
        joints: [],
        mounted: false,
        positions: new Map(),
        inputs: {
          simulation_forces: [
            { piece: "base", force_n: [force, 0, 0], start_s: 0, duration_s: 0.2 },
          ],
        },
      },
      { stepHz },
    );
    try {
      for (let i = 0; i < stepHz / 5; i++) sim.advance(1 / stepHz);
      const expected = 500 * Math.max(0, force / 0.1 - 0.5 * 9.81) * 0.2 ** 2;
      expect(Math.abs(sim.motions().get("base")!.elements[12] - expected)).toBeLessThan(
        expected ? 1 : 0.01,
      );
    } finally {
      sim.free();
    }
  }
});

it.each([240, 480, 960] as const)(
  "removes normal speed and transfers the sliding impulse on landing at %i Hz",
  async (stepHz) => {
    const base = block("base", [-100, -50, 0], [100, 50, 100], 1000);
    // Vary the phase of impact within the solver step, the direction of
    // sliding and the pair coefficient (the floor contributes 0.5).
    for (const [duration, pull, surfaceFriction] of [
      [0.09, 20, 0],
      [0.1, -20, 0.5],
      [0.11, 20, 1],
    ] as const) {
      const sim = createSimulation(
        await loadRapier(),
        {
          mounted: false,
          positions: new Map(),
          joints: [],
          pieces: [{ ...base, surfaceFriction }],
          inputs: {
            simulation_forces: [{ piece: "base", force_n: [pull, 0, 19.62], duration_s: duration }],
          },
        },
        { stepHz },
      );
      try {
        // Launch acceleration g for d seconds, then free fall. At rest
        // vertically the integrated normal impulse is mg(t - 2d).
        const landing = (2 + Math.SQRT2) * duration;
        let rebound = 0,
          depth = 0;
        for (let i = 1; i <= stepHz * 0.45; i++) {
          sim.advance(1 / stepHz);
          const height = sim.motions().get("base")!.elements[14] / 1000;
          depth = Math.max(depth, -height);
          if (i / stepHz > landing + 1 / stepHz) rebound = Math.max(rebound, height);
        }
        const mu = (surfaceFriction + 0.5) / 2;
        const speed = Math.abs(pull) * duration - mu * 9.81 * (0.45 - 2 * duration);
        // All three cases are still sliding. Bound impulse error to 2%
        // and apparent normal restitution sqrt(h_rebound/h_launch) to 2%.
        const impulse = mu * 9.81 * (0.45 - 2 * duration);
        expect(Math.abs(Math.sqrt(2 * sim.energy().translationalJ) - speed)).toBeLessThan(
          0.02 * impulse,
        );
        expect(Math.sqrt(rebound / (9.81 * duration ** 2))).toBeLessThan(0.02);
        expect(depth).toBeLessThan(0.00005);
      } finally {
        sim.free();
      }
    }
  },
);

function launchBox(duration: number, restitution: unknown, pull = 0) {
  return {
    mounted: false,
    positions: new Map<string, number>(),
    joints: [],
    pieces: [block("base", [-100, -50, 0], [100, 50, 100], 1000)],
    inputs: {
      simulation_floor_restitution: restitution,
      simulation_forces: [
        { piece: "base", force_n: [pull, 0, 19.62], start_s: 0, duration_s: duration },
      ],
    },
  };
}

it.each([120, 240, 480, 960] as const)(
  "returns the specified normal energy across impact phases at %i Hz",
  async (stepHz) => {
    const rapier = await loadRapier();
    // With net acceleration +g for d seconds then -g, the launch height
    // is gdÂ² and touchdown is (2 + sqrt(2))d. Straddle a tick edge and
    // include two launches that left sub-microsecond gaps in the solver.
    const tick = Math.round(0.34 * stepHz);
    for (const d of [
      ...[-0.01, 0, 0.01, 0.5].map((phase) => (tick + phase) / (stepHz * (2 + Math.SQRT2))),
      0.10116206340906855,
      0.09978709246519431,
    ]) {
      for (const e of [0.25, 0.5, 1]) {
        const sim = createSimulation(rapier, launchBox(d, e), { stepHz });
        try {
          const hit = (2 + Math.SQRT2) * d;
          const flight = 2 * e * Math.SQRT2 * d;
          const first = Math.floor(hit * stepHz);
          sim.advance(first / stepHz);
          // Use kinetic + potential energy so missing the apex between
          // samples cannot disguise a bad impulse. Bound speed error to
          // 0.3% of incoming speed including free-flight truncation.
          for (let i = first + 1; i / stepHz < hit + 0.9 * flight; i++) {
            sim.advance(1 / stepHz);
            const z = sim.motions().get("base")!.elements[14] / 1000;
            expect(z).toBeGreaterThan(-0.00001);
            if (i / stepHz < hit + 1 / stepHz) continue;
            const energy = sim.energy();
            const ratio = (energy.translationalJ + 9.81 * z) / (9.81 * d) ** 2;
            expect(Math.abs(Math.sqrt(ratio) - e)).toBeLessThan(0.003);
            expect(energy.rotationalJ).toBeLessThan(1e-7);
          }
        } finally {
          sim.free();
        }
      }
    }
  },
);

it("keeps energy through repeated elastic impacts smaller than a millimetre", async () => {
  const sim = createSimulation(await loadRapier(), launchBox(0.01, 1));
  try {
    // Roughly 70 flights. Subtract the resting COM height by using
    // displacement, so the fixed potential offset cannot dilute the error.
    sim.advance(0.025);
    const expected = (9.81 * 0.01) ** 2;
    let worst = 0;
    for (let i = 6; i < 480; i++) {
      sim.advance(1 / 240);
      const z = sim.motions().get("base")!.elements[14] / 1000;
      const { translationalJ, rotationalJ } = sim.energy();
      const energy = translationalJ + rotationalJ + 9.81 * z;
      worst = Math.max(worst, Math.abs(energy / expected - 1));
    }
    // Half a percent corresponds to 4.9 micrometres of height drift.
    expect(worst).toBeLessThan(0.005);
  } finally {
    sim.free();
  }
});

it("resolves the sliding impulse once and the next bounce in the same flight sequence", async () => {
  const d = 0.1;
  const sim = createSimulation(await loadRapier(), launchBox(d, 0.5, -20));
  try {
    sim.advance(0.375);
    const x = sim.motions().get("base")!.elements[12];
    sim.advance(0.05);
    const vx = (sim.motions().get("base")!.elements[12] - x) / 50;
    // A flat landing with mu=0.5 removes mu*(1+e)*V from the slip speed.
    expect(Math.abs(vx - (-20 * d + 0.5 * 1.5 * Math.SQRT2 * 9.81 * d))).toBeLessThan(0.005);
    sim.advance(22 / 240);
    // The second apex is at 0.5182 s and retains e^4 of the launch height.
    expect(Math.abs(sim.motions().get("base")!.elements[14] - (9810 * d ** 2) / 16)).toBeLessThan(
      0.2,
    );
  } finally {
    sim.free();
  }
});

it("separates below the speculative margin and ignores an approach reversed before contact", async () => {
  const rapier = await loadRapier();
  for (const reverse of [false, true]) {
    const model = launchBox(0.01, 0.5);
    if (reverse)
      model.inputs.simulation_forces.push({
        ...model.inputs.simulation_forces[0]!,
        force_n: [0, 0, 39.24],
        start_s: 0.03,
      });
    const sim = createSimulation(rapier, model, { stepHz: 960 });
    try {
      sim.advance(40 / 960);
      // At 30 ms the gap is 0.4905 mm. With +3g the minimum gap
      // is 0.327 mm. Otherwise the first two peaks are 0.245 and 0.061 mm.
      const height = () => sim.motions().get("base")!.elements[14];
      expect(Math.abs(height() - (reverse ? 1.294375 : 0.24525))).toBeLessThan(0.015);
      sim.advance(10 / 960);
      if (!reverse) {
        expect(Math.abs(height() - 0.06131)).toBeLessThan(0.01);
        sim.advance(0.1);
        expect(Math.abs(height())).toBeLessThan(0.01);
      }
    } finally {
      sim.free();
    }
  }
});

it("refuses invalid floor coefficients and unsupported assemblies", async () => {
  const rapier = await loadRapier();
  for (const e of [-0.1, 1.01, NaN, Infinity, "0.5", true])
    expect(() => createSimulation(rapier, launchBox(0.1, e))).toThrow(
      /simulation_floor_restitution/,
    );
  expect(() => createSimulation(rapier, { ...launchBox(0.1, 0.5), mounted: true })).toThrow(
    /free rigid/,
  );
});

function rocker(angle: number, height: number) {
  const frame = new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), -angle);
  const piece = block("rock", [0, -50, 0], [100, 50, height], 1000);
  const vertex = new Vector3();
  for (let i = 0; i < piece.triangles.length; i += 3)
    vertex.fromArray(piece.triangles, i).applyQuaternion(frame).toArray(piece.triangles, i);
  const center = new Vector3(50, 0, height / 2).applyQuaternion(frame);
  const moment = 2500 + (height / 2) ** 2;
  const principal = new Vector3(moment, moment, 5000).divideScalar(3e6);
  return {
    ...piece,
    centerOfMassMm: center.toArray(),
    inertia: { principal, frame },
    surfaceFriction: 1,
  };
}

it.each([120, 240, 480, 960] as const)(
  "rebounds about the incoming edge without twisting at %i Hz",
  async (stepHz) => {
    // First contact times from integrating d(theta)/omega(theta) about
    // the old edge, with omega from gravitational energy release.
    for (const [angle, height, landing, tick] of [
      [0.47, 150, 0.25436, 32],
      [0.315, 200, 0.223208, 28],
      [0.245506, 250, 0.230105, 29],
    ] as const) {
      const piece = rocker(angle, height);
      const sim = createSimulation(
        await loadRapier(),
        {
          mounted: false,
          positions: new Map(),
          joints: [],
          pieces: [piece],
          inputs: { simulation_floor_restitution: 0.5 },
        },
        { stepHz },
      );
      try {
        sim.advance(tick / 120);
        const a = sim.motions().get("rock")!.clone();
        sim.advance(1 / 120);
        const b = sim.motions().get("rock")!;
        const center = new Vector3(...piece.centerOfMassMm);
        const velocity = center
          .clone()
          .applyMatrix4(b)
          .sub(center.applyMatrix4(a))
          .multiplyScalar(0.12);
        velocity.z += 9.81 * ((tick + 0.5) / 120 - landing);
        const omega =
          120 *
          (Math.atan2(b.elements[8], b.elements[0]) - Math.atan2(a.elements[8], a.elements[0]));
        // Conservation of angular momentum about the new sticking edge.
        // The incoming normal speed there is twice the vertical COM speed.
        const w = 0.05,
          h = height / 2000,
          r2 = w * w + h * h;
        const incoming = Math.sqrt(
          (2 * 9.81 * (h * Math.cos(angle) + w * Math.sin(angle) - h)) / ((4 * r2) / 3),
        );
        const ratio = 1 - (1.5 * 1.5 * w * w) / r2;
        expect(Math.abs(omega / incoming - ratio)).toBeLessThan(0.015);
        expect(Math.abs((velocity.z - w * omega) / (2 * w * incoming) - 0.5)).toBeLessThan(0.015);
        expect(Math.abs(velocity.x - h * omega)).toBeLessThan(0.003);
        expect(120 * Math.abs(b.elements[6] - a.elements[6])).toBeLessThan(0.005);
      } finally {
        sim.free();
      }
    }
  },
);

it("shares a simultaneous sliding impulse across both feet independent of their order", async () => {
  const left = block("left", [-70, -20, 0], [-50, 20, 50], 250);
  const right = block("right", [50, -20, 0.0001], [70, 20, 50], 250);
  const deck = block("deck", [-70, -20, 50], [70, 20, 60], 500);
  for (const pieces of [
    [left, right, deck],
    [right, left, deck],
  ]) {
    const sim = createSimulation(await loadRapier(), {
      mounted: false,
      joints: [],
      positions: new Map(),
      pieces,
      inputs: {
        simulation_floor_restitution: 1,
        simulation_forces: [
          { piece: "deck", force_n: [15, 0, 19.62], point_mm: [0, 0, 40.0000125], duration_s: 0.1 },
        ],
      },
    });
    try {
      sim.advance(0.375);
      const x = sim.motions().get("deck")!.elements[12];
      sim.advance(0.05);
      const vx = (sim.motions().get("deck")!.elements[12] - x) / 50;
      // At mu=.5 the centre of pressure shifts 20 mm, inside the span.
      expect(Math.abs(vx - (1.5 - Math.SQRT2 * 0.981))).toBeLessThan(0.001);
      expect(sim.energy().rotationalJ).toBeLessThan(1e-7);
    } finally {
      sim.free();
    }
  }
});

it.each([240, 480, 960] as const)(
  "transfers support to the incoming edge of a rocking block at %i Hz",
  async (stepHz) => {
    const angle = 0.47;
    const piece = rocker(angle, 150);
    const { frame } = piece.inertia;
    const sim = createSimulation(
      await loadRapier(),
      {
        mounted: false,
        positions: new Map(),
        joints: [],
        pieces: [piece],
      },
      { stepHz },
    );
    try {
      const hits: number[] = [];
      let previous = angle,
        swing = 0,
        depth = 0,
        slip = 0;
      let landing: number | undefined;
      for (let i = 1; i <= 0.42 * stepHz; i++) {
        sim.advance(1 / stepHz);
        const pose = sim.motions().get("rock")!;
        const left = new Vector3().applyMatrix4(pose);
        const right = new Vector3(100, 0, 0).applyQuaternion(frame).applyMatrix4(pose);
        const tilt = Math.atan2(right.z - left.z, right.x - left.x);
        if (tilt * previous < 0) hits.push((i - tilt / (tilt - previous)) / stepHz);
        if (tilt < 0) {
          landing ??= right.x;
          slip = Math.max(slip, Math.abs(right.x - landing));
        }
        swing = Math.max(swing, -tilt);
        depth = Math.max(depth, 50 * Math.abs(pose.elements[6]) - Math.min(left.z, right.z));
        previous = tilt;
      }
      // For sticking edges, angular momentum about the new edge gives
      // omega_after / omega_before = 1 - 3 b²/(2 R²) = 7/13.
      const alpha = Math.atan2(50, 75);
      const peak =
        alpha -
        Math.acos(Math.cos(alpha) + (7 / 13) ** 2 * (Math.cos(alpha - angle) - Math.cos(alpha)));
      // Integrating dθ / sqrt(3g/(2R) * (cos(α-a) - cos(α-θ)))
      // from 0 to a gives 0.254360 s to first contact and 0.067219 s to peak.
      expect(depth).toBeLessThan(0.1);
      expect(slip).toBeLessThan(0.025);
      expect(hits).toHaveLength(2);
      expect(Math.abs(hits[0]! - 0.25436)).toBeLessThan(1 / stepHz);
      expect(Math.abs(hits[1]! - 0.388799)).toBeLessThan(0.005);
      expect(Math.abs(swing - peak)).toBeLessThan(0.01);
      // Compare potential energy above upright at successive turning points.
      const rise = (a: number) => Math.cos(alpha - a) - Math.cos(alpha);
      expect(Math.abs(rise(swing) / rise(angle) - (7 / 13) ** 2)).toBeLessThan(
        0.03 * (7 / 13) ** 2,
      );
    } finally {
      sim.free();
    }
  },
);

const hinge = (extra: Record<string, unknown>) =>
  readJoints({
    joints: [
      {
        id: "arm_on_base",
        kind: "hinge",
        piece: "arm",
        moves: ["arm"],
        origin_mm: [0, 0, 0],
        axis: [1, 0, 0],
        range: [-45, 90],
        ...extra,
      },
    ],
  });
// Tall enough that the floor, its underside, is out of the way of the arm's whole range.
const base = block("base", [-10, -10, -80], [10, 10, -5]);
// Sticks out level along +y from the hinge line, so turning about +x lifts it.
const arm = block("arm", [-5, 0, -2], [5, 60, 2], 50);

it.each([120, 240, 480, 960] as const)(
  "transfers the landing impulse to an offset hinged arm at %i Hz",
  async (stepHz) => {
    const d = 0.1;
    const sim = createSimulation(
      await loadRapier(),
      {
        ...launchBox(d, 0.5),
        joints: hinge({ origin_mm: [0, 0, 50], axis: [0, 1, 0], friction: 0, damping: 0 }),
        pieces: [
          block("base", [-50, -50, 0], [50, 50, 100], 500),
          block("arm", [80, -20, 30], [120, 20, 70], 500),
        ],
        inputs: {
          simulation_floor_restitution: 0.5,
          simulation_forces: ["base", "arm"].map((piece) => ({
            piece,
            force_n: [0, 0, 9.81],
            duration_s: d,
          })),
        },
      },
      { stepHz },
    );
    try {
      const landing = d * (2 + Math.SQRT2);
      const time = Math.ceil((landing + 0.009) * stepHz) / stepHz;
      sim.advance(time);
      const dt = time - landing;
      const speed = Math.SQRT2 * 9.81 * d;
      // The hinge passes through the base COM. The arm gets only a
      // pivot impulse, so (I + ma²) delta-omega = ma delta-v_pivot.
      const theta = (dt * 0.1 * 1.5 * speed) / (0.1 ** 2 + 0.04 ** 2 / 6);
      const pose = sim.motions().get("arm")!.elements;
      expect(Math.abs(Math.atan2(pose[8], pose[0]) - theta)).toBeLessThan(0.001);
      // The assembly COM is ballistic while the arm rotates about the pivot.
      const rise = dt * (0.5 * speed - 4.905 * dt) + 0.05 * (Math.sin(theta) - theta);
      expect(Math.abs(sim.motions().get("base")!.elements[14] - 1000 * rise)).toBeLessThan(0.05);
    } finally {
      sim.free();
    }
  },
);

it("keeps a coaxial landing symmetric through repeated impacts with either body below", async () => {
  const rapier = await loadRapier();
  for (const piece of ["arm", "base"]) {
    const model = {
      ...launchBox(0.083, 1),
      joints: hinge({
        piece,
        moves: [piece],
        origin_mm: [0, 0, 105],
        axis: [0, 0, 1],
        friction: 0,
        damping: 0,
      }),
      pieces: [
        block("base", [-50, -50, 0], [50, 50, 100], 100),
        block("arm", [-40, -40, 110], [40, 40, 190], 900),
      ],
    };
    const sim = createSimulation(rapier, model);
    try {
      const rest = sim.energy().totalJ;
      sim.advance(0.85);
      const energy = sim.energy();
      expect(Math.abs((energy.totalJ - rest) / (9.81 * 0.083) ** 2 - 1)).toBeLessThan(0.005);
      expect(energy.rotationalJ).toBeLessThan(1e-6);
      const poses = sim.motions();
      expect(
        Math.abs(poses.get("base")!.elements[14] - poses.get("arm")!.elements[14]),
      ).toBeLessThan(0.01);
    } finally {
      sim.free();
    }
    model.pieces[0] = block("base", [-50, -50, 0], [50, 50, 100], 10);
    expect(() => createSimulation(rapier, model)).toThrow(/mass ratio/);
  }
});

it.each([240, 480, 960] as const)("loads a brake from a sliding pivot at %i Hz", async (stepHz) => {
  const sled = block("base", [-100, -100, -20], [100, 100, -5], 950);
  const post = block("arm", [-5, -2, 0], [5, 2, 60], 50);
  // 1 kg on a level floor, mu = 0.5. A pull of 1.5 mg gives a = g,
  // requiring 0.05 kg * g * 30 mm = 14.715 N mm at the upright post.
  for (const [direction, friction] of [
    [1, 30],
    [-1, 30],
    [1, 10],
  ] as const) {
    const sim = createSimulation(
      await loadRapier(),
      {
        pieces: [{ ...sled, surfaceFriction: 0.5 }, post],
        joints: hinge({ friction, range: [-80, 80] }),
        mounted: false,
        positions: new Map(),
        inputs: {
          simulation_forces: [
            { piece: "base", force_n: [0, direction * 14.715, 0], duration_s: 0.2 },
          ],
        },
      },
      { stepHz },
    );
    try {
      let peak = 0;
      for (let i = 1; i <= stepHz * 0.75; i++) {
        sim.advance(1 / stepHz);
        const angle = sim.position("arm_on_base")!;
        peak = Math.max(peak, Math.abs(angle));
        if (i === stepHz / 5) {
          if (friction === 10) expect(angle).toBeGreaterThan(10);
          else
            expect(
              Math.abs(direction * sim.motions().get("base")!.elements[13] - 196.2),
            ).toBeLessThan(1);
        }
      }
      // Includes frictional deceleration after the pull ends.
      if (friction === 30) expect(peak).toBeLessThan(0.1);
    } finally {
      sim.free();
    }
  }
});

it("transfers a brake load as the base rocks, then skids", async () => {
  const sled = block("base", [-100, -100, -20], [100, 100, -5], 950);
  const post = block("arm", [-5, -2, 0], [5, 2, 60], 50);
  for (const torque of [-1250, 1250, 3000]) {
    const sim = createSimulation(await loadRapier(), {
      pieces: [{ ...sled, surfaceFriction: 0.5 }, post],
      joints: hinge({ friction: 1000, range: [-80, 80] }),
      mounted: false,
      positions: new Map(),
      inputs: {
        simulation_torques: [{ piece: "base", torque_n_mm: [torque, 0, 0], duration_s: 0.1 }],
      },
    });
    try {
      for (let i = 0; i < 24; i++) sim.advance(1 / 240);
      const pose = sim.motions().get("base")!;
      const angle = Math.atan2(pose.elements[6], pose.elements[5]);
      const drift = Math.abs(sim.position("arm_on_base")!);
      if (torque === 3000) {
        // A stationary edge would require more friction than the floor provides.
        const corner = new Vector3(0, -100, -20).applyMatrix4(pose);
        expect(corner.y + 100).toBeGreaterThan(10);
        expect(drift).toBeLessThan(1);
      } else {
        // I_edge = 0.01338 kg m². During the first 0.1 s the gravity
        // moment drops from 0.981 to 0.966 N m, bounding the angle.
        expect(angle * Math.sign(torque)).toBeGreaterThan(0.099);
        expect(angle * Math.sign(torque)).toBeLessThan(0.107);
        expect(drift).toBeLessThan(0.1);
      }
    } finally {
      sim.free();
    }
  }
});

async function run(
  joints: ReturnType<typeof readJoints>,
  pieces: readonly PhysicsPiece[],
  seconds: number,
  positions: Record<string, number> = {},
  // These tests are about joints, so what no joint moves is held down unless a test says otherwise.
  { mounted = true, holdAtEnd = false } = {},
) {
  const simulation = createSimulation(await loadRapier(), {
    joints,
    pieces,
    benchSweep: true,
    positions: new Map(Object.entries(positions)),
    mounted,
    holdAtEnd,
  });
  try {
    // As the viewer does: a frame's worth at a time.
    for (let frame = 0; frame < seconds * 30; frame++) simulation.advance(1 / 30);
    const at = new Map(joints.map(({ id }) => [id, simulation.position(id) ?? Number.NaN]));
    const motions = simulation.motions();
    return {
      at: (id: string) => at.get(id) ?? Number.NaN,
      settled: simulation.settled(),
      tilt: (piece: string) =>
        (Math.acos(Math.min(1, Math.max(-1, motions.get(piece)?.elements[10] ?? 1))) * 180) /
        Math.PI,
      /** How far a piece has turned from rest, in degrees: 0 when it has not moved. */
      turned: (piece: string) => {
        const turn = new Quaternion().setFromRotationMatrix(motions.get(piece) ?? new Matrix4());
        return (2 * Math.acos(Math.min(1, Math.abs(turn.w))) * 180) / Math.PI;
      },
    };
  } finally {
    simulation.free();
  }
}

// An independent block on the floor exercises the loose-contact solver units.
const looseBlock = { ...block("loose", [100, 0, -80], [120, 20, -60], 50), contact: true };

describe("linear drive", () => {
  it("tracks a ramp with a seated rotor and releases the unloaded stop", async () => {
    const rapier = await loadRapier();
    for (const [offset, seated] of [
      [0, true],
      [0, false],
      [-5, true],
      [5, true],
      [-5, false],
      [5, false],
    ] as const) {
      const hinge = { kind: "hinge", axis: [0, 0, 1], origin_mm: [0, 0, 0] };
      const sim = createSimulation(rapier, {
        mounted: false,
        benchSweep: true,
        positions: new Map(),
        pieces: [
          block("base", [-100, -100, -30], [100, 100, -10], 2000),
          block("shaft", [-5, -5, 0], [5, 5, 10], 10),
          block("disk", [offset - 10, -10, 20], [offset + 10, 10, 30], 100),
        ],
        joints: readJoints({
          joints: [
            {
              ...hinge,
              id: "drive",
              piece: "shaft",
              moves: ["shaft", "disk"],
              range: [0, 90],
              drive: "motor",
              speed: 90,
              effort: 100,
            },
            {
              ...hinge,
              id: "stop",
              origin_mm: [offset, 0, 0],
              piece: "disk",
              moves: ["disk"],
              range: seated ? [0, 90] : [-90, 0],
              hold: "free",
              damping: 0,
            },
          ],
        }),
      });
      try {
        // Gravity has zero axial moment. Before reaching unloaded speed,
        // a critically damped ramp has q = v t (1 - exp(-k t)).
        sim.advance(0.025);
        const angle = 90 * 0.025 * (1 - Math.exp(-30 * 0.025));
        if (seated || !offset) {
          expect(Math.abs(sim.position("drive")! - angle)).toBeLessThan(0.03);
          expect(Math.abs(sim.position("stop")! + (seated ? 0 : angle))).toBeLessThan(0.03);
        } else {
          // The force through the free disk's centre exerts no spin torque.
          expect(sim.position("drive")!).toBeGreaterThan(0);
          expect(Math.abs(sim.position("drive")! + sim.position("stop")!)).toBeLessThan(0.03);
        }
      } finally {
        sim.free();
      }
    }
  });

  it("recovers the loaded rotor speed after one time constant across impulse partitions", () => {
    // I = 0.0002 kg m², stall = 0.2 N m, unloaded speed = 10 rad/s.
    // With 1/4 stall opposing, speed tends to 7.5 rad/s with tau = 0.01 s.
    for (const sign of [-1, 1]) {
      for (const count of [1, 3, 32]) {
        let speed = 0;
        const step = 0.01 / count;
        for (let i = 0; i < count; i++) {
          const torque = driveEffort(
            sign,
            0.2,
            10,
            speed,
            -sign * 0.05,
            0.0002,
            step,
            null,
            "mean",
          );
          speed += ((torque - sign * 0.05) * step) / 0.0002;
        }
        expect(speed).toBeCloseTo(sign * 7.5 * (1 - 1 / Math.E), 11);
      }
    }
  });

  it("counts only the driven part of a step that crosses the unloaded speed", () => {
    // Unit inertia with unit assistance reaches v=1 at log(2) seconds,
    // then coasts under the external force. The motor supplied 1 - log(2).
    for (const sign of [-1, 1]) {
      expect(driveEffort(sign, 1, 1, 0, sign, 1, 1, null, "mean")).toBeCloseTo(
        sign * (1 - Math.LN2),
        12,
      );
      // From v=-1, one second at stall brings the shaft to rest. The
      // second second follows the unloaded exponential from zero.
      expect(driveEffort(sign, 1, 1, -sign, 0, 1, 2, null, "mean")).toBeCloseTo(
        sign * (1 - 0.5 / Math.E),
        12,
      );
    }
  });

  it("bounds power in both directions and allows braking above no-load speed", () => {
    for (const sign of [-1, 1]) {
      const effort = (rate: number) => sign * driveEffort(sign * 10, 2, 4, sign * rate, 0, 1, 0);
      expect(effort(0)).toBe(2);
      expect(effort(2) * 2).toBe(2); // Peak power = stall * no-load speed / 4.
      expect(effort(5)).toBe(0);
      expect(effort(-5)).toBe(2);
    }
  });

  it("approaches no-load speed without overshoot even for a very light carriage", () => {
    const mass = 0.001;
    const dt = 1 / 240;
    let rate = 0;
    for (let i = 0; i < 10; i++) {
      const push = driveEffort(2, 2, 0.1, rate, 0, mass, dt);
      rate += (push * dt) / mass;
      expect(rate).toBeLessThanOrEqual(0.1);
    }
    expect(rate).toBeCloseTo(0.1, 8);
  });

  it.each([false, true])(
    "turns a nearly horizontal arm at half speed under half stall torque (loose contact %s)",
    async (loose) => {
      // 50 g at 30 mm needs 14.715 N mm at rest. Below 5 degrees this changes by <0.4%.
      const joints = hinge({ drive: "motor", speed: 10, effort: 29.43 });
      const pieces = loose ? [base, arm, looseBlock] : [base, arm];
      const start = await run(joints, pieces, 0.5);
      const end = await run(joints, pieces, 1);
      expect((end.at("arm_on_base") - start.at("arm_on_base")) / 0.5).toBeCloseTo(5, 1);
    },
  );

  it.each([false, true])(
    "raises a half-stall load at half no-load speed in Rapier (loose contact %s)",
    async (loose) => {
      const joints = readJoints({
        joints: [
          {
            id: "lift",
            kind: "slide",
            piece: "tray",
            moves: ["tray"],
            origin_mm: [0, 0, 0],
            axis: [0, 0, 1],
            range: [0, 300],
            drive: "linear",
            speed: 200,
            effort: 1.962,
          },
        ],
      });
      const pieces = [base, block("tray", [-5, -5, 0], [5, 5, 10], 100)];
      if (loose) pieces.push(looseBlock);
      const start = await run(joints, pieces, 0.5);
      const end = await run(joints, pieces, 1);
      // At equilibrium F = mg = 0.981 N. Eliminate the startup transient by differencing.
      expect((end.at("lift") - start.at("lift")) / 0.5).toBeCloseTo(100, 1);
    },
  );
});

it("stops a slide when only its installed hardware reaches the obstruction", async () => {
  const joints = readJoints({
    joints: [
      {
        id: "lift",
        kind: "slide",
        piece: "tray",
        moves: ["tray"],
        origin_mm: [0, 0, 0],
        axis: [0, 0, 1],
        range: [0, 100],
        drive: "linear",
        speed: 200,
        effort: 1.962,
      },
    ],
  });
  const tray = block("tray", [-5, -5, 0], [5, 5, 10], 100);
  const stop = block("stop", [8, -5, 40], [15, 5, 50], 100);
  const screw = block("screw", [4, -2, 3], [12, 2, 7]).triangles;
  const clear = await run(joints, [base, tray, stop], 0.6);
  const blocked = await run(joints, [base, { ...tray, hardware: [screw] }, stop], 0.6);
  expect(clear.at("lift")).toBeGreaterThan(50);
  expect(blocked.at("lift")).toBeCloseTo(33, 0);
});

describe("drive backlash", () => {
  it("takes half the gap from centre and the full gap on reversal, following a loaded flank", () => {
    let state = centered;
    const step = (at: number, request: number) => {
      state = takeUp(state, 4, at, request, 1, false);
      return state.free === null;
    };
    expect([step(0, 1), step(0, 1), step(0, 1)]).toEqual([false, false, true]);
    expect(step(-0.5, 1)).toBe(true);
    expect(Array.from({ length: 5 }, () => step(-0.5, -1))).toEqual([
      false,
      false,
      false,
      false,
      true,
    ]);
  });

  it("tracks relative travel across a hinge wrap and never drives through a sub-step gap", () => {
    const free = takeUp(centered, 1, Math.PI - 0.1, 1, 0.6, true);
    expect(free.free).not.toBeNull();
    const next = takeUp(free, 1, -Math.PI + 0.1, 1, 0.6, true);
    expect(next.offset).toBeCloseTo(0.4);
    expect(next.free).not.toBeNull();
  });

  it("lets gravity move a hinge while the shaft is crossing the gap", async () => {
    const drive = { drive: "motor", speed: 30, effort: 176 };
    const angle = async (params: object) =>
      (await run(hinge({ ...drive, ...params }), [base, arm], 1 / 30)).at("arm_on_base");
    expect(await angle({ backlash: 0 })).toBe(await angle({}));
    expect(await angle({})).toBeGreaterThan(0);
    expect(await angle({ backlash: 30 })).toBeLessThan(-1);
    expect(hinge({ backlash: 3 })).toHaveLength(0);
    expect(hinge({ ...drive, backlash: -1 })).toHaveLength(0);
  });

  it("coasts through a slide reversal until the opposite flank engages", async () => {
    const joints = hinge({
      kind: "slide",
      drive: "linear",
      speed: 40,
      effort: 2,
      range: [0, 40],
      backlash: 8,
    });
    const position = async (time: number) =>
      (await run(joints, [base, arm], time)).at("arm_on_base");
    expect(await position(0.1)).toBeCloseTo(0, 4);
    const turn = await position(1);
    expect(turn).toBeGreaterThan(34);
    expect(await position(1 + 2 / 30)).toBeGreaterThan(turn + 1);
    expect(await position(1.4)).toBeLessThan(turn - 1);
  });
});

describe("joint resistance", () => {
  it("adds radial bearing drag to both passive and powered hinges", async () => {
    const bearing = {
      radius_mm: 40,
      friction_coefficient: 0.8,
      radial_clearance_mm: 0.05,
      span_mm: 12,
      overhang_mm: 55,
    };
    const held = await run(hinge({ bearing }), [base, arm], 1);
    expect(Math.abs(held.at("arm_on_base"))).toBeLessThan(0.05);
    const slipping = await run(
      hinge({ bearing: { ...bearing, friction_coefficient: 0.1 } }),
      [base, arm],
      0.3,
    );
    expect(slipping.at("arm_on_base")).toBeLessThan(-5);
    const motor = { drive: "motor", speed: 10, effort: 29.43, bearing };
    const stalled = await run(hinge(motor), [base, arm], 1);
    expect(Math.abs(stalled.at("arm_on_base"))).toBeLessThan(0.05);
    const axial = await run(hinge({ ...motor, axis: [0, 0, 1] }), [base, arm], 1);
    expect(axial.at("arm_on_base")).toBeGreaterThan(9);
    expect(hinge({ bearing: { ...bearing, span_mm: 0 } })).toHaveLength(0);
    expect(hinge({ kind: "slide", bearing })).toHaveLength(0);
  });

  // The level arm needs 14.715 N mm to hold it against gravity at rest.
  it("holds an undriven hinge still while its friction exceeds the load, and lets it fall otherwise", async () => {
    const held = await run(hinge({ friction: 15 }), [base, arm], 3);
    expect(Math.abs(held.at("arm_on_base"))).toBeLessThan(0.05);
    expect(held.settled).toBe(true);
    const slips = await run(hinge({ friction: 10 }), [base, arm], 0.3);
    expect(slips.at("arm_on_base")).toBeLessThan(-5);
  });

  it.each([240, 480, 960] as const)(
    "distinguishes a floor-supported hinge from one in free fall at %i Hz",
    async (stepHz) => {
      const rapier = await loadRapier();
      const foot = block("foot", [-45, -45, -80], [45, 45, -5], 2000);
      // A separate loose block sets the floor 100 mm below the foot.
      const lower = { ...block("lower", [100, 0, -180], [120, 20, -160], 50), contact: true };
      const angle = (friction: number, falling = false) => {
        const sim = createSimulation(
          rapier,
          {
            pieces: falling ? [foot, arm, lower] : [foot, arm],
            joints: hinge({ friction }),
            benchSweep: true,
            positions: new Map(),
            mounted: false,
          },
          { stepHz, solverIterations: 8 },
        );
        try {
          const ticks = falling ? stepHz / 10 : stepHz;
          for (let i = 0; i < ticks; i++) sim.advance(1 / stepHz);
          return sim.position("arm_on_base")!;
        } finally {
          sim.free();
        }
      };
      // The 50 g arm requires 14.715 N mm on the supported pivot.
      expect(Math.abs(angle(15))).toBeLessThan(0.1);
      expect(angle(10)).toBeLessThan(-3);
      expect(Math.abs(angle(15, true))).toBeLessThan(0.1);
    },
  );

  it("lets a damped hinge creep at the rate where damping carries the load", async () => {
    // 14.715 N mm at 10 degrees a second. Over the first 5 degrees the load changes by <0.4%.
    const joints = hinge({ damping: 14.715 / ((10 * Math.PI) / 180) });
    const start = await run(joints, [base, arm], 0.1);
    const end = await run(joints, [base, arm], 0.4);
    expect((end.at("arm_on_base") - start.at("arm_on_base")) / 0.3).toBeCloseTo(-10, 0);
  });

  it("accelerates the reflected gear mass, stalls under a load and reverses from the stop", async () => {
    const rapier = await loadRapier();
    const rack = {
      kind: "slide",
      axis: [0, 0, 1],
      range: [0, 40],
      drive: "gear",
      speed: 200,
      effort: 0.981,
      gear_inertia: 0.05,
    };
    expect(hinge({ ...rack, gear_inertia: -1 })).toHaveLength(0);
    const start = (massG: number, gear_inertia: number) =>
      createSimulation(rapier, {
        joints: hinge({ ...rack, gear_inertia }),
        pieces: [base, block("arm", [-5, -5, 0], [5, 5, 10], massG)],
        benchSweep: true,
        positions: new Map(),
        mounted: true,
      });
    const sim = start(50, 0.05);
    const heavy = start(50, 0.95);
    const stall = start(100, 0.05);
    try {
      sim.advance(0.02);
      heavy.advance(0.02);
      expect(sim.gearReading!().rate).toBeGreaterThan(heavy.gearReading!().rate * 4);
      sim.advance(0.2);
      expect(sim.gearReading!().rate).toBeCloseTo(0.1, 3);
      stall.advance(0.2);
      expect(stall.gearReading!().stalled).toBe(true);
      for (let i = 0; i < 10; i++) sim.advance(0.1);
      expect(sim.gearReading!().position).toBeCloseTo(0.04, 4);
      expect(sim.gearReading!().stalled).toBe(true);
      expect(sim.gearReading!().effort).toBeCloseTo(rack.effort, 5);
      sim.setGearDirection!(-1);
      sim.advance(0.05);
      expect(sim.gearReading!().rate).toBeLessThan(0);
    } finally {
      sim.free();
      heavy.free();
      stall.free();
    }
  });

  it("brakes an overhauling screw load instead of letting it fall through the backlash", async () => {
    const sim = createSimulation(await loadRapier(), {
      joints: hinge({
        kind: "slide",
        axis: [0, 0, 1],
        range: [0, 40],
        drive: "screw",
        speed: 16,
        effort: 16.5,
        gear_inertia: 0.01,
        backlash: 0.1,
      }),
      pieces: [base, block("arm", [-5, -5, 0], [5, 5, 10], 3)],
      benchSweep: true,
      positions: new Map(),
      mounted: true,
    });
    try {
      for (let i = 0; i < 30; i++) sim.advance(0.1);
      expect(sim.gearReading!().position * 1000).toBeCloseTo(40, 1);
      sim.setGearDirection!(-1);
      for (let i = 0; i < 10; i++) sim.advance(0.1);
      expect(sim.gearReading!().position).toBeCloseTo(0.024, 3);
      expect(sim.gearReading!().rate).toBeCloseTo(-0.016, 4);
      expect(sim.gearReading!().effort).toBeGreaterThan(0);
    } finally {
      sim.free();
    }
  });

  it("tracks continuous gear turns and leaves the output unpowered through reversal play", async () => {
    const sim = createSimulation(await loadRapier(), {
      joints: hinge({
        drive: "gear",
        axis: [0, 0, 1],
        range: [0, 360],
        speed: 720,
        effort: 50,
        gear_inertia: 0.00001,
        backlash: 20,
      }),
      pieces: [base, arm],
      benchSweep: true,
      positions: new Map([["arm_on_base", 60]]),
      mounted: true,
    });
    try {
      expect(sim.gearReading!().position).toBeCloseTo(Math.PI / 3);
      for (let i = 0; i < 10; i++) sim.advance(0.1);
      expect(sim.gearReading!().position).toBeGreaterThan(4 * Math.PI);
      sim.setGearDirection!(-1);
      sim.advance(0.01);
      expect(sim.gearReading!()).toMatchObject({ engaged: false, effort: 0 });
      sim.advance(0.2);
      expect(sim.gearReading!().rate).toBeCloseTo(-4 * Math.PI, 1);
    } finally {
      sim.free();
    }
  });

  it("slows a linear drive by its friction: half stall left over runs at half no-load speed", async () => {
    const joints = readJoints({
      joints: [
        {
          id: "lift",
          kind: "slide",
          piece: "tray",
          moves: ["tray"],
          origin_mm: [0, 0, 0],
          axis: [0, 0, 1],
          range: [0, 300],
          drive: "linear",
          speed: 200,
          effort: 3.924,
          friction: 0.981,
        },
      ],
    });
    const pieces = [base, block("tray", [-5, -5, 0], [5, 5, 10], 100)];
    const start = await run(joints, pieces, 0.5);
    const end = await run(joints, pieces, 1);
    // Weight 0.981 N plus friction 0.981 N is half the 3.924 N stall.
    expect((end.at("lift") - start.at("lift")) / 0.5).toBeCloseTo(100, 0);
  });

  it("leaves a joint that states neither as it was", async () => {
    const legacy = await run(hinge({}), [base, arm], 0.5);
    const none = await run(hinge({ friction: null, damping: null }), [base, arm], 0.5);
    expect(none.at("arm_on_base")).toBe(legacy.at("arm_on_base"));
  });
});

describe("mechanismOf", () => {
  it("puts each piece on the deepest joint that moves it, and hangs each joint from the next out", () => {
    const joints = readJoints({
      joints: [
        { id: "elbow", kind: "hinge", piece: "forearm", moves: ["forearm", "cup"] },
        { id: "shoulder", kind: "hinge", piece: "arm", moves: ["arm", "forearm", "cup"] },
        { id: "lid", kind: "hinge", piece: "lid", moves: ["lid"] },
      ].map((joint) => ({ ...joint, origin_mm: [0, 0, 0], axis: [1, 0, 0], range: [0, 90] })),
    });
    const { ground, joints: bodies } = mechanismOf(joints, [
      "base",
      "arm",
      "forearm",
      "cup",
      "lid",
    ]);
    expect(ground).toEqual(["base"]);
    expect(bodies.map(({ joint, pieces, parent }) => [joint.id, pieces, parent])).toEqual([
      ["elbow", ["forearm", "cup"], "shoulder"],
      ["shoulder", ["arm"], null],
      ["lid", ["lid"], null],
    ]);
  });

  it("keeps a piece held by a lock rigid on what it is mounted to", () => {
    const joints = readJoints({
      joints: [
        { id: "elbow", kind: "hinge", piece: "forearm", moves: ["forearm"], hold: "free" },
        { id: "lift", kind: "slide", piece: "head", moves: ["head", "forearm"], hold: "lock pin" },
      ].map((joint) => ({ ...joint, origin_mm: [0, 0, 0], axis: [0, 0, 1], range: [0, 40] })),
    });
    const { ground, joints: bodies } = mechanismOf(joints, ["column", "head", "forearm"]);
    expect(ground).toEqual(["column", "head"]);
    expect(bodies.map(({ joint, parent }) => [joint.id, parent])).toEqual([["elbow", null]]);
  });
});

describe("createSimulation", () => {
  it("resolves a hand-turned pin in a blind socket without permitting a solid obstruction", async () => {
    const rapier = await loadRapier();
    // Revolve a radial section. The 50 mm insertion is clear by 6 mm at
    // the floor and 2.5 mm on the radius, but the two default hulls intersect.
    function turned(id: string, section: [number, number][], z: number): PhysicsPiece {
      const triangles: number[] = [];
      const point = ([r, h]: [number, number], i: number) => [
        r * Math.cos((i * Math.PI) / 24),
        r * Math.sin((i * Math.PI) / 24),
        h,
      ];
      for (let i = 0; i < 48; i++) {
        for (const [j, a] of section.entries()) {
          const b = section[(j + 1) % section.length]!;
          if (a[0]) triangles.push(...point(a, i), ...point(a, i + 1), ...point(b, i));
          if (b[0]) triangles.push(...point(b, i), ...point(a, i + 1), ...point(b, i + 1));
        }
      }
      return { id, triangles: Float32Array.from(triangles), massG: 100, centerOfMassMm: [0, 0, z] };
    }
    const housing = turned(
      "housing",
      [
        [0, 0],
        [80, 0],
        [80, 80],
        [27.5, 80],
        [27.5, 24],
        [0, 24],
      ],
      36,
    );
    const rotor = turned(
      "arm",
      [
        [0, 30],
        [25, 30],
        [25, 80],
        [48, 80],
        [48, 100],
        [0, 100],
      ],
      75,
    );
    const preview = (part: PhysicsPiece, angle: number, axis = 1) =>
      createPreview(rapier, {
        mounted: false,
        pieces: [part, rotor],
        joints: hinge({ axis: [0, 0, axis], range: [-35, 35], hold: "free", motion: "pass" }),
        positions: new Map([["arm_on_base", angle]]),
      });
    for (const axis of [-1, 1]) {
      for (const angle of [-35, 0, 35]) {
        const sim = preview(housing, angle, axis);
        if (!("excludedContacts" in sim)) throw Error("Expected a rigid-body preview");
        try {
          expect(sim.excludedContacts).toEqual([]);
          sim.advance(0.2);
          expect(sim.energy().rotationalJ).toBe(0);
          expect(sim.motions().get("arm")?.elements[1] ?? 0).toBeCloseTo(
            Math.sin((axis * angle * Math.PI) / 180),
            5,
          );
        } finally {
          sim.free();
        }
      }
    }
    const solid = block("housing", [-80, -80, 0], [80, 80, 80], 100);
    expect(() => preview(solid, 0)).toThrow(/overlap.*(housing.*arm|arm.*housing)/);
    expect(() => preview({ ...housing, collisionHulls: [solid.triangles] }, 0)).toThrow(/overlap/);
  });

  it("a vertical hinge only starts at rest when its posed load is supported and unforced", async () => {
    const rapier = await loadRapier();
    const stand = block("stand", [-10, -10, 0], [10, 10, 100], 100);
    const model = {
      mounted: false,
      positions: new Map([["arm_on_base", 35]]),
      joints: hinge({ axis: [0, 0, 1], range: [-35, 35], hold: "free" }),
    };
    for (const loaded of [true, false]) {
      const sim = createSimulation(rapier, {
        ...model,
        pieces: [stand, block("arm", [-5, -5, 101], [loaded ? 5 : 100, 5, 111], 100)],
        ...(loaded
          ? {
              inputs: {
                simulation_torques: [{ piece: "arm", torque_n_mm: [0, 0, -1], duration_s: 0.1 }],
              },
            }
          : {}),
      });
      try {
        expect(sim.settled()).toBe(false);
        sim.advance(0.1);
        expect(sim.energy().rotationalJ).toBeGreaterThan(0);
      } finally {
        sim.free();
      }
    }
  });

  it("detects a hinge posed inside a mounted solid but keeps an enclosed cavity empty", async () => {
    const rapier = await loadRapier();
    const solid = block("housing", [-25, -25, 25], [25, 25, 75]);
    const tip = block("arm", [-5, 45, -5], [5, 55, 5], 100);
    const overlaps = (housing: PhysicsPiece, degrees: number, hold: string) => {
      const sim = createSimulation(rapier, {
        pieces: [housing, tip],
        joints: hinge({ hold }),
        positions: new Map([["arm_on_base", degrees]]),
        mounted: true,
      });
      try {
        return sim.excludedContacts;
      } finally {
        sim.free();
      }
    };
    // Reflect the inner box about x = 0 so its normals point into the cavity.
    const inner = block("void", [-15, -15, 35], [15, 15, 65]).triangles;
    const inward = inner.map((v, i) => (i % 3 === 0 ? -v : v));
    const hollow = { ...solid, triangles: Float32Array.from([...solid.triangles, ...inward]) };
    for (const hold of ["free", "lock pin"]) {
      expect(overlaps(solid, 0, hold)).toEqual([]);
      expect(overlaps(solid, 90, hold)).toMatchObject([{ a: "housing", b: "arm" }]);
      expect(overlaps(hollow, 90, hold)).toEqual([]);
    }
  });

  it("preserves milligram slider mass in both energy and acceleration", async () => {
    const rapier = await loadRapier();
    const slider = (massG: number | null, force: number) =>
      createSimulation(rapier, {
        pieces: [base, block("arm", [-0.5, -0.5, -0.5], [0.5, 0.5, 0.5], massG)],
        joints: hinge({ kind: "slide", axis: [1, 0, 0], friction: 0 }),
        mounted: true,
        positions: new Map(),
        inputs: { simulation_forces: [{ piece: "arm", force_n: [force, 0, 0], duration_s: 0.1 }] },
      });
    // A 1 mm cube with no declared mass uses the preview's solid PLA estimate.
    for (const grams of [0.001, 0.01, null]) {
      const kg = (grams ?? 0.00124) / 1000;
      const sim = slider(grams, kg);
      try {
        expect(sim.energy().gravitationalJ / (kg * 9.81 * 0.08)).toBeCloseTo(1, 5);
        for (let tick = 0; tick < 24; tick++) sim.advance(1 / 240);
        // One m/s² for 100 ms gives 5 mm.
        expect(Math.abs(sim.position("arm_on_base")! - 5)).toBeLessThan(0.01);
      } finally {
        sim.free();
      }
    }
    for (const grams of [0, -1, NaN, 1e-38, Number.MAX_VALUE]) {
      expect(() => slider(grams, 0)).toThrow(/mass.*arm/i);
    }
  });

  it("keeps a locked arm and its force point on the rotor in either piece order", async () => {
    const rapier = await loadRapier();
    const rotor = block("rotor", [-5, -5, -5], [5, 5, 5], 100);
    const lever = block("lever", [15, -5, -5], [25, 5, 5], 100);
    const insert = block("insert", [19, -1, -1], [21, 1, 1], 2);
    const pivot = {
      kind: "hinge",
      origin_mm: [0, 0, 0],
      axis: [0, 0, 1],
      range: [-150, 150],
      friction: 0,
    };
    const joints = readJoints({
      joints: [
        { ...pivot, id: "turn", piece: "rotor", moves: ["rotor", "lever", "insert"], hold: "free" },
        { ...pivot, id: "lock", piece: "lever", moves: ["lever", "insert"], hold: "pin" },
      ],
    });
    for (const pieces of [
      [base, rotor, lever, insert],
      [base, lever, insert, rotor],
    ]) {
      const sim = createSimulation(rapier, {
        joints,
        pieces,
        mounted: true,
        positions: new Map([["lock", 90]]),
        inputs: {
          simulation_forces: [
            { piece: "lever", force_n: [0, 0.1, 0], point_mm: [25, 0, 0], duration_s: 0.05 },
          ],
        },
      });
      try {
        // The insert and lever move together despite overlapping collision hulls.
        expect(sim.excludedContacts).toEqual([]);
        expect(sim.position("turn")).toBeCloseTo(0, 5);
        const center = new Vector3(20, 0, 0).applyMatrix4(sim.motions().get("lever")!);
        expect(center.distanceTo(new Vector3(0, 20, 0))).toBeLessThan(1e-5);
        // The locked lever now lies on +Y. A radial force has no moment about Z.
        for (let i = 0; i < 12; i++) sim.advance(1 / 240);
        expect(sim.position("turn")).toBeCloseTo(0, 4);
      } finally {
        sim.free();
      }
    }
  });

  it("turns a slide axis and its mounted stop with a locked bracket", async () => {
    const joints = readJoints({
      joints: [
        {
          id: "lock",
          piece: "stop",
          moves: ["stop", "cart"],
          kind: "hinge",
          hold: "pin",
          origin_mm: [0, 0, 0],
          axis: [0, 0, 1],
          range: [0, 90],
        },
        {
          id: "rail",
          piece: "cart",
          moves: ["cart"],
          kind: "slide",
          hold: "free",
          friction: 0,
          origin_mm: [0, 0, 0],
          axis: [1, 0, 0],
          range: [0, 50],
        },
      ],
    });
    const sim = createSimulation(await loadRapier(), {
      joints,
      mounted: true,
      positions: new Map([["lock", 90]]),
      pieces: [
        base,
        block("stop", [15, -5, -5], [25, 5, 5], 100),
        block("cart", [-5, -5, -5], [5, 5, 5], 10),
      ],
      inputs: { simulation_forces: [{ piece: "cart", force_n: [0, 1, 0], duration_s: 0.1 }] },
    });
    try {
      for (let i = 0; i < 24; i++) sim.advance(1 / 240);
      const poses = sim.motions();
      expect(new Vector3(20, 0, 0).applyMatrix4(poses.get("stop")!).y).toBeCloseTo(20, 4);
      expect(new Vector3().applyMatrix4(poses.get("cart")!).y).toBeCloseTo(10, 1);
      expect(sim.position("rail")).toBeCloseTo(10, 1);
    } finally {
      sim.free();
    }
  });

  it("stops a falling carriage identically with no push, a zero push or a future push", async () => {
    const rapier = await loadRapier();
    const joints = hinge({
      kind: "slide",
      axis: [0, 0, 1],
      range: [-160, 0],
      hold: "free",
      friction: 0,
    });
    const wall = block("wall", [-15, -5, -103.5], [15, 5, -102.5], 10);
    const cart = block("arm", [-5, -5, -2.5], [5, 5, 2.5], 10);
    const drop = (simulation_forces?: unknown) => {
      const sim = createSimulation(rapier, {
        pieces: [
          block("base", [-5, -5, -195], [5, 5, -185], 100),
          { ...wall, collisionHulls: [wall.triangles] },
          cart,
        ],
        joints,
        mounted: true,
        positions: new Map(),
        inputs: { simulation_forces },
      });
      try {
        return Array.from({ length: 144 }, () => {
          sim.advance(1 / 240);
          return -sim.position("arm_on_base")!;
        });
      } finally {
        sim.free();
      }
    };
    const free = drop();
    expect(Math.max(...free)).toBeCloseTo(100, 2);
    expect(free.at(-1)).toBeCloseTo(100, 2);
    expect(drop([{ piece: "arm", force_n: [0, 0, 0], duration_s: 1 }])).toEqual(free);
    expect(drop([{ piece: "arm", force_n: [0, 0, 1], start_s: 1, duration_s: 1 }])).toEqual(free);
  });

  it.each(["slide", "hinge"])(
    "senses both %s stops at solver precision without bridging a real gap",
    async (kind) => {
      const rapier = await loadRapier();
      for (const target of [-8, 8]) {
        for (const gap of [0, 0.001]) {
          const reach = 8 + gap;
          const joint = "arm_on_base";
          const sensor = {
            measurement: "limit",
            joint,
            side: target < 0 ? "low" : "high",
            margin: 0,
          };
          let reversed = false;
          const sim = createSimulation(rapier, {
            joints: hinge({
              kind,
              axis: [0, 0, 1],
              range: target < 0 ? [-reach, 0] : [0, reach],
              drive: "motor",
              effort: kind === "slide" ? 10 : 100,
              speed: 100,
            }),
            pieces: [
              block("base", [-15, -15, -50], [15, 15, -45], 100),
              block("arm", [-15, -15, -10], [15, 15, 10], 100),
            ],
            mounted: true,
            positions: new Map(),
            inputs: {
              simulation_controller: {
                version: 1,
                box: "base",
                joint,
                ticks: 120,
                states: [
                  { target, when: "at_least", value: 1, next: 1, sensor },
                  { target: 0, when: "after_ticks", value: 120, next: 1 },
                ],
              },
            },
            onControlSample: ({ state }) => {
              reversed ||= state === 1;
            },
          });
          try {
            for (let i = 0; i < 480; i++) sim.advance(1 / 240);
            expect(reversed, `target ${target}, gap ${gap}, end ${sim.position(joint)}`).toBe(
              gap === 0,
            );
            expect(sim.position(joint)).toBeCloseTo(gap ? target : 0, 2);
          } finally {
            sim.free();
          }
        }
      }
    },
  );

  it("leaves rated actuators passive until a computer issues a target", async () => {
    const rapier = await loadRapier();
    const model = {
      joints: hinge({ drive: "servo", speed: 180, effort: 100 }),
      pieces: [block("base", [-10, -10, -80], [10, -3, -5]), arm],
      mounted: true,
      positions: new Map(),
    };
    const program = {
      version: 1,
      box: "base",
      joint: "arm_on_base",
      ticks: 60,
      states: [{ target: 30, when: "after_ticks", value: 60, next: 0 }],
    };
    for (const powered of [false, true]) {
      const sim = createSimulation(rapier, {
        ...model,
        inputs: powered ? { simulation_controller: program } : {},
      });
      try {
        for (let i = 0; i < 30; i++) sim.advance(1 / 30);
        const angle = sim.position("arm_on_base")!;
        if (powered) expect(angle).toBeCloseTo(30, 0);
        else expect(angle).toBeLessThan(-40);
      } finally {
        sim.free();
      }
    }
  });

  it.each([false, true])(
    "matches a rotated force couple to a pure torque (loose contact %s)",
    async (loose) => {
      const rapier = await loadRapier();
      const rotor = {
        ...block("arm", [-20, -20, -2], [20, 20, 2], 100),
        inertia: readInertia(
          [
            [12000, 0, 0],
            [0, 12000, 0],
            [0, 0, 20000],
          ],
          new Matrix4(),
        ),
      };
      const dt = 1 / 240;
      const pulse = { piece: "arm", start_s: dt / 4, duration_s: dt / 2 };
      const energy = (inputs: NonNullable<Parameters<typeof createSimulation>[1]["inputs"]>) => {
        const sim = createSimulation(rapier, {
          joints: hinge({ axis: [0, 0, 1], range: [-150, 150], damping: 0 }),
          pieces: loose
            ? [base, rotor, { ...block("loose", [100, 0, 0], [120, 20, 20], 50), contact: true }]
            : [base, rotor],
          mounted: true,
          positions: new Map([["arm_on_base", 90]]),
          inputs,
        });
        try {
          sim.advance(dt);
          const measured = sim.energy();
          expect(measured.positiveExternalWorkJ / expected).toBeCloseTo(
            measured.rotationalJ / expected,
            3,
          );
          return measured.rotationalJ;
        } finally {
          sim.free();
        }
      };
      // At 90 degrees the two material points lie on Y and the forces stay on world X.
      const simulation_forces = [-1, 1].map((sign) => ({
        ...pulse,
        point_mm: [sign * 20, 0, 0],
        force_n: [-sign * 0.05, 0, 0],
      }));
      const simulation_torques = [{ ...pulse, torque_n_mm: [0, 0, -2] }];
      const expected = ((0.002 * dt) / 2) ** 2 / (2 * 20000e-9);
      expect(energy({ simulation_forces }) / expected).toBeCloseTo(1, 3);
      expect(energy({ simulation_torques }) / expected).toBeCloseTo(1, 3);
      expect(energy({ simulation_forces, simulation_torques })).toBeLessThan(expected * 1e-6);
    },
  );

  it("wakes a sleeping link for a timed push and releases it afterward", async () => {
    const model = {
      joints: hinge({}),
      pieces: [block("base", [-10, -10, -80], [10, -3, -5]), arm],
      mounted: true,
      positions: new Map(),
    };
    const sim = createSimulation(await loadRapier(), {
      ...model,
      inputs: {
        simulation_forces: [{ piece: "arm", force_n: [0, 0, 1], start_s: 4, duration_s: 0.1 }],
      },
    });
    try {
      for (let i = 0; i < 120; i++) sim.advance(1 / 30);
      expect(sim.settled()).toBe(false);
      expect(sim.position("arm_on_base")!).toBeLessThan(-40);
      for (let i = 0; i < 3; i++) sim.advance(1 / 30);
      expect(sim.position("arm_on_base")!).toBeGreaterThan(-10);
      for (let i = 0; i < 90; i++) sim.advance(1 / 30);
      expect(sim.position("arm_on_base")!).toBeLessThan(-40);
    } finally {
      sim.free();
    }
  });

  it.each([false, true])(
    "uses CAD moments for a disk and ring with identical collision geometry (loose contact %s)",
    async (loose) => {
      const joints = readJoints({
        joints: [
          {
            id: "spin",
            kind: "hinge",
            piece: "rotor",
            moves: ["rotor"],
            origin_mm: [0, 0, 0],
            axis: [0, 0, 1],
            range: [0, 150],
            drive: "motor",
            effort: 1,
            speed: 360,
          },
        ],
      });
      for (const inner of [0, 18]) {
        // A 100 g rotor of radius 20 mm and thickness 4 mm, local X rotated onto Z.
        const axial = (100 * (400 + inner ** 2)) / 2;
        const radial = axial / 2 + (100 * 16) / 12;
        const inertia = readInertia(
          [
            [axial, 0, 0],
            [0, radial, 0],
            [0, 0, radial],
          ],
          new Matrix4().makeRotationY(-Math.PI / 2),
        );
        const rotor = { ...block("rotor", [-20, -20, -2], [20, 20, 2], 100), inertia };
        const sim = createSimulation(await loadRapier(), {
          joints,
          pieces: loose
            ? [base, rotor, { ...block("loose", [100, 0, 0], [120, 20, 20], 50), contact: true }]
            : [base, rotor],
          mounted: true,
          benchSweep: true,
          positions: new Map(),
        });
        try {
          const dt = 1 / 240;
          sim.advance(dt);
          const moment = axial * 1e-9;
          // Backward Euler on the linear torque-speed curve, once per solver substep.
          const steps = sim.substepsPerTick;
          const free = 2 * Math.PI;
          const omega = free * (1 - (1 + (0.001 * dt) / (steps * moment * free)) ** -steps);
          const expected = 0.5 * moment * omega ** 2;
          expect(sim.energy().rotationalJ / expected).toBeCloseTo(1, 3);
        } finally {
          sim.free();
        }
      }
    },
  );
  it("does not let friction lift a carriage while a second slide falls freely", async () => {
    const joints = readJoints({
      joints: ["carriage", "load"].map((piece, i) => ({
        id: piece,
        kind: "slide",
        piece,
        moves: i ? ["load"] : ["carriage", "load"],
        origin_mm: [0, 0, 0],
        axis: [0, 0, 1],
        range: [-100, 100],
        hold: "free",
        friction: i ? 0 : 2,
      })),
    });
    const sim = createSimulation(await loadRapier(), {
      joints,
      mounted: true,
      benchSweep: true,
      positions: new Map(),
      pieces: [
        block("base", [-5, -5, -155], [5, 5, -145], 100),
        block("carriage", [-5, -5, -5], [5, 5, 5], 10),
        // The load falls 49 mm. Offset its track so it clears the stationary carriage.
        block("load", [15, -5, 45], [25, 5, 55], 100),
      ],
    });
    try {
      const initial = sim.energy();
      expect(initial.gravitationalJ).toBeCloseTo(9.81 * (0.01 * 0.155 + 0.1 * 0.205), 6);
      for (let tick = 1; tick <= 24; tick++) {
        sim.advance(1 / 240);
        expect(sim.position("carriage")).toBeCloseTo(0, 3);
        const energy = sim.energy();
        expect(energy.totalJ).toBeLessThanOrEqual(initial.totalJ + 1e-6);
        expect(energy.translationalJ).toBeCloseTo(0.5 * 0.1 * ((9.81 * tick) / 240) ** 2, 5);
      }
      expect(sim.position("load")).toBeLessThan(-49);
    } finally {
      sim.free();
    }
  });
  it("matches worker ticks through a reversal with irregular viewer frames", async () => {
    const rapier = await loadRapier();
    const joints = hinge({
      kind: "slide",
      drive: "motor",
      speed: 40,
      effort: 2,
      backlash: 2,
      range: [0, 30],
    });
    const position = (times: number[]) => {
      const sim = createSimulation(rapier, {
        joints,
        pieces: [base, arm],
        benchSweep: true,
        positions: new Map(),
        mounted: true,
      });
      try {
        for (const seconds of times) sim.advance(seconds);
        return sim.position("arm_on_base");
      } finally {
        sim.free();
      }
    };
    const worker = position(Array.from({ length: 240 }, () => 1 / 240));
    expect(worker).toBeGreaterThan(0);
    expect(position(Array.from({ length: 20 }, (_, i) => (i % 2 ? 48 : 52) / 1000))).toBe(worker);
    expect(position([1])).toBe(worker);
    for (const invalid of [NaN, Infinity, -1, Number.MAX_VALUE])
      expect(() => position([invalid])).toThrow(RangeError);
  });

  it("preserves gravity and friction when the hinge axis and angle convention reverse", async () => {
    const friction = 4;
    const forward = await run(hinge({ friction }), [base, arm], 0.1);
    const reversed = await run(
      hinge({ friction, axis: [-1, 0, 0], range: [-90, 45] }),
      [base, arm],
      0.1,
    );
    expect(forward.at("arm_on_base")).toBeLessThan(-1);
    expect(reversed.at("arm_on_base")).toBeCloseTo(-forward.at("arm_on_base"), 3);
    expect(reversed.turned("arm")).toBeCloseTo(forward.turned("arm"), 3);
  });

  it("scores held-out releases separately using measured overhang and a 20 degree threshold", async () => {
    const session = {
      ...template,
      session: "dry run",
      source: "synthetic",
      table: "level",
      instruments: "simulated",
      base: {
        width_mm: 60,
        depth_mm: 60,
        height_mm: 40,
        mass_g: 388.8,
        material_finish: "synthetic",
      },
      load: { width_mm: 31, depth_mm: 30, height_mm: 20, mass_g: 50, material_finish: "synthetic" },
      trials: template.trials.map((row) => ({
        ...row,
        overhang_mm: 15.5 + row.target_mm,
        peak_deg: row.id === 8 ? null : row.id === 7 ? 19.9 : row.target_mm > 0 ? 20 : 0,
        clip: String(row.id),
      })),
    };
    const result = await compareSession(session);
    expect(result.baseline).toEqual({ matched: 6, mismatched: 0, missing: 0, disputed: 0 });
    expect(result.held_out).toEqual({ matched: 4, mismatched: 1, missing: 1, disputed: 0 });
    expect(result.trials[6]).toMatchObject({ offset_mm: 1, matches: false });
    expect(result.classification_evidence.accepted).toBe(false);
    const bounded = {
      ...session,
      uncertainty: { offset_mm: 0.05, peak_deg: 0.2, basis: "test fixture" },
      trials: session.trials.map((row) => ({ ...row, peak_deg: row.target_mm > 0 ? 30 : 0 })),
    };
    const practice = await compareSession(bounded);
    expect(practice.classification_evidence).toMatchObject({
      baseline_supported: true,
      held_out_supported: true,
      accepted: false,
    });
    bounded.source = "measured";
    expect((await compareSession(bounded)).classification_evidence.accepted).toBe(true);
    bounded.trials[6]!.peak_deg = 20;
    bounded.trials[7]!.overhang_mm += 0.22;
    const uncertain = await compareSession(bounded);
    expect(uncertain.held_out.matched).toBe(6);
    expect(uncertain.trials[6]?.classification_supported).toBe(false);
    expect(uncertain.trials[7]?.offset_endpoints).toBeNull();
    expect(uncertain.classification_evidence.accepted).toBe(false);
    bounded.uncertainty.peak_deg = -1;
    await expect(compareSession(bounded)).rejects.toThrow(/uncertainty/);
    session.trials[0]!.overhang_mm += 0.3;
    await expect(compareSession(session)).rejects.toThrow(/tolerance/);
    await expect(compareSession(template)).rejects.toThrow(/source/);
  });

  it("keeps missing observations separate from agreement on either side of the tipping edge", async () => {
    const { trials } = await compareTipping([
      [-1, null],
      [-1, false],
      [1, false],
      [1, true],
    ]);
    expect(trials.map((t) => t.matches)).toEqual([null, true, false, true]);
    expect(trials.every((t) => t.consistent)).toBe(true);
    await expect(compareTipping([[15, false]])).rejects.toThrow(/offset/);
    await expect(compareTipping([[1, "false"]])).rejects.toThrow(/Expected/);
  });

  it("tips a loose load only when its centre lies beyond the support edge", async () => {
    const support = block("support", [-10, -10, 0], [10, 10, 60], 2000);
    const load = (x: number, z = 60) => ({
      ...block("load", [x - 8, -8, z], [x + 8, 8, z + 20], 50),
      contact: true,
    });
    const trial = (piece: PhysicsPiece) => run([], [support, piece], 1, {}, { mounted: false });
    expect((await trial(load(5))).turned("load")).toBeLessThan(1);
    for (const side of [-1, 1]) {
      expect((await trial(load(side * 9))).tilt("load")).toBeLessThan(1);
      expect((await trial(load(side * 11))).tilt("load")).toBeGreaterThan(20);
    }
    const tipped = await trial(load(15));
    expect(tipped.tilt("load")).toBeGreaterThan(20);
    expect(tipped.tilt("support")).toBeLessThan(1);
    await expect(trial(load(0, 55))).rejects.toThrow("Loose payload starts inside");
    await expect(run([], [support, load(0, 20)], 0)).rejects.toThrow("Loose payload starts inside");
  });

  it("supports both sides of an eight-corner footprint without pinning it to the floor", async () => {
    const cross = block("foot", [-57, -22, 0], [57, 22, 2], 100);
    const web = block("web", [-26, -30, 0], [26, 30, 32], 100);
    const foot = {
      ...cross,
      triangles: Float32Array.from([...cross.triangles, ...web.triangles]),
      centerOfMassMm: [0, 0, 12] as const,
    };
    const trial = (x: number) =>
      run(
        [],
        [foot, block("load", [x - 10, -10, 32], [x + 10, 10, 60], 500)],
        1,
        {},
        { mounted: false },
      );
    expect((await trial(0)).tilt("foot")).toBeLessThan(1);
    expect((await trial(85)).tilt("foot")).toBeGreaterThan(20);
  });

  it("stands a free design on the floor: a light base tips over under what it carries, a heavy one stays", async () => {
    const tipping = await run([], [base, arm], 2, {}, { mounted: false });
    expect(tipping.turned("base")).toBeGreaterThan(20);
    expect(tipping.turned("arm")).toBeCloseTo(tipping.turned("base"), 3);

    const heavy = block("base", [-10, -10, -80], [10, 10, -5], 2000);
    const standing = await run([], [heavy, arm], 2, {}, { mounted: false });
    expect(standing.turned("base")).toBeLessThan(1);

    const mounted = await run([], [base, arm], 2);
    expect(mounted.turned("base")).toBe(0);
  });

  it("lets a joint with no drive fall to its limit, and leaves a level slide where it is", async () => {
    const clearBase = block("base", [-10, -10, -80], [10, 10, -20]);
    const fallen = await run(hinge({}), [clearBase, arm], 3);
    expect(fallen.at("arm_on_base")).toBeCloseTo(-45, 0);
    expect(fallen.settled).toBe(true);

    const slide = readJoints({
      joints: [
        {
          id: "tray_in_base",
          kind: "slide",
          piece: "tray",
          moves: ["tray"],
          origin_mm: [0, 0, 0],
          axis: [1, 0, 0],
          range: [0, 30],
        },
      ],
    });
    const tray = block("tray", [-20, -10, -4], [20, 10, 0]);
    const level = await run(slide, [base, tray], 2, { tray_in_base: 10 });
    expect(level.at("tray_in_base")).toBeCloseTo(10, 1);
  });

  it("drives a joint after its target only as hard as its effort allows", async () => {
    // Holding the 50 g arm level takes about 15 N mm; the target reaches 45° after half a second.
    const driven = { drive: "servo", speed: 90, range: [0, 90] };
    const servo = hinge({ ...driven, effort: 500 });
    const strong = await run(servo, [base, arm], 0.5);
    expect(strong.at("arm_on_base")).toBeGreaterThan(40);
    expect(strong.at("arm_on_base")).toBeLessThan(50);
    const returning = await run(servo, [base, arm], 1.5);
    const holding = await run(servo, [base, arm], 1.5, {}, { holdAtEnd: true });
    expect(returning.at("arm_on_base")).toBeGreaterThan(40);
    expect(returning.at("arm_on_base")).toBeLessThan(50);
    expect(holding.at("arm_on_base")).toBeCloseTo(90, 0);
    const weak = await run(hinge({ ...driven, effort: 2 }), [base, arm], 0.5);
    expect(weak.at("arm_on_base")).toBeLessThan(5);
  });
});
