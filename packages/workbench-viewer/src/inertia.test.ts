import { BoxGeometry, Euler, Matrix4, Quaternion, Vector3 } from "three";
import { expect, it } from "vite-plus/test";

import { combineMassProperties, readInertia } from "./inertia.ts";
import { readJoints } from "./joints.ts";
import { createSimulation, loadRapier, type PhysicsPiece } from "./physics.ts";

it("preserves a rotor's pivot, torque and work across CAD origins", async () => {
  const rapier = await loadRapier();
  for (const d of [0, 10000, -1000000]) {
    const pivot = new Vector3(d, -d, d);
    const cube = (id: string, z: number): PhysicsPiece => ({
      id,
      massG: 100,
      centerOfMassMm: [d, -d, d + z],
      triangles: Float32Array.from(
        new BoxGeometry(10, 10, 10)
          .toNonIndexed()
          .translate(d, -d, d + z)
          .getAttribute("position").array,
      ),
    });
    const sim = createSimulation(rapier, {
      pieces: [cube("base", -20), cube("rotor", 0)],
      mounted: true,
      positions: new Map(),
      joints: readJoints({
        joints: [
          {
            id: "shaft",
            piece: "rotor",
            moves: ["rotor"],
            kind: "hinge",
            origin_mm: pivot.toArray(),
            axis: [0, 0, 1],
            range: [-120, 120],
            hold: "free",
            friction: 0,
          },
        ],
      }),
      inputs: {
        simulation_forces: [
          { piece: "rotor", point_mm: [d + 5, -d, d], force_n: [0, 0.02, 0], duration_s: 0.1 },
        ],
      },
    });
    try {
      sim.advance(0.1);
      const angle = (sim.position("shaft")! * Math.PI) / 180;
      // Torque is Fr cos(angle), so the work is Fr sin(angle). Until
      // 0.3 rad the acceleration is between 60 cos(0.3) and 60 rad/s².
      expect(angle).toBeGreaterThan(0.3 * Math.cos(0.31));
      expect(angle).toBeLessThan(0.31);
      expect(sim.energy().rotationalJ).toBeCloseTo(0.0001 * Math.sin(angle), 6);
      const motion = sim.motions().get("rotor")!;
      expect(pivot.clone().applyMatrix4(motion).distanceTo(pivot)).toBeLessThan(0.0001);
    } finally {
      sim.free();
    }
  }
});

it("preserves kinetic energy when rotated unequal parts share one body", () => {
  const parts = [
    {
      kg: 1,
      center: new Vector3(1, 2, 3),
      principal: new Vector3(2, 3, 4),
      frame: new Quaternion().setFromEuler(new Euler(0.5, 0, 0.3)),
    },
    {
      kg: 2,
      center: new Vector3(-2, 2, 0),
      principal: new Vector3(6, 5, 4),
      frame: new Quaternion().setFromEuler(new Euler(0, -0.7, 0.8)),
    },
  ];
  const body = combineMassProperties(parts);
  expect(body.kg).toBe(3);
  expect(body.center.toArray()).toEqual([-1, 2, 1]);
  const twiceSpinEnergy = (omega: Vector3, { frame, principal }: typeof body) => {
    const local = omega.clone().applyQuaternion(frame.clone().invert());
    return local.multiply(local).dot(principal);
  };
  for (const axis of [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
    [1, 1, 0],
    [0, 1, 1],
    [1, 0, 1],
  ]) {
    const omega = new Vector3(...axis);
    let expected = 0;
    for (const part of parts) {
      const velocity = omega.clone().cross(part.center.clone().sub(body.center));
      expected += part.kg * velocity.lengthSq() + twiceSpinEnergy(omega, part);
    }
    expect(twiceSpinEnergy(omega, body)).toBeCloseTo(expected, 10);
  }
});

it("uses only perpendicular separation for a compound rotor's axial inertia", async () => {
  const rapier = await loadRapier();
  const cube = (id: string, x: number, z: number): PhysicsPiece => ({
    id,
    massG: 100,
    centerOfMassMm: [x, 0, z],
    triangles: Float32Array.from(
      new BoxGeometry(10, 10, 10).translate(x, 0, z).toNonIndexed().getAttribute("position").array,
    ),
    inertia: { principal: new Vector3().setScalar((0.1 * 0.01 ** 2) / 6), frame: new Quaternion() },
  });
  const joints = readJoints({
    joints: [
      {
        id: "turn",
        piece: "top",
        moves: ["top", "bottom"],
        kind: "hinge",
        origin_mm: [0, 0, 0],
        axis: [0, 0, 1],
        range: [-150, 150],
        friction: 0,
      },
    ],
  });
  for (const x of [0, 20]) {
    const sim = createSimulation(rapier, {
      pieces: [cube("base", 0, -200), cube("top", x, 50), cube("bottom", -x, -50)],
      mounted: true,
      positions: new Map(),
      joints,
      inputs: { simulation_torques: [{ piece: "top", torque_n_mm: [0, 0, 1], duration_s: 0.05 }] },
    });
    try {
      for (let i = 0; i < 12; i++) sim.advance(1 / 240);
      const inertia = 0.2 * (0.01 ** 2 / 6 + (x / 1000) ** 2);
      const omega = (0.001 * 0.05) / inertia;
      expect(sim.energy().rotationalJ / (0.5 * inertia * omega ** 2)).toBeCloseTo(1, 4);
      expect((sim.position("turn")! * Math.PI) / 180 / (0.5 * omega * 0.05)).toBeCloseTo(1, 1);
    } finally {
      sim.free();
    }
  }
});

it("preserves all products of inertia when the part rotates about its center", () => {
  const pose = new Matrix4().makeRotationFromEuler(new Euler(0.4, -0.6, 0.2));
  const local = new Matrix4().set(
    5000,
    -800,
    900,
    0,
    -800,
    6000,
    700,
    0,
    900,
    700,
    6500,
    0,
    0,
    0,
    0,
    1,
  );
  const expected = pose.clone().multiply(local).multiply(pose.clone().transpose());
  const inertia = readInertia(
    [
      [5000, -800, 900],
      [-800, 6000, 700],
      [900, 700, 6500],
    ],
    pose.setPosition(10, 20, 30),
  );
  if (!inertia) throw new Error("Missing inertia");
  const axes = new Matrix4().makeRotationFromQuaternion(inertia.frame);
  const actual = axes.clone().scale(inertia.principal).multiply(axes.clone().transpose());
  for (const i of [0, 1, 2, 4, 5, 6, 8, 9, 10] as const)
    expect(actual.elements[i]).toBeCloseTo(expected.elements[i] * 1e-9, 14);
});

it("keeps the unique axis of an axisymmetric part without picking an arbitrary sign", () => {
  // I = 2 Id + u uᵀ, u = (1,1,0)/sqrt(2).
  const inertia = readInertia(
    [
      [2.5, 0.5, 0],
      [0.5, 2.5, 0],
      [0, 0, 2],
    ],
    new Matrix4(),
  );
  if (!inertia) throw new Error("Missing inertia");
  const axes = new Matrix4().makeRotationFromQuaternion(inertia.frame);
  const tensor = axes.clone().scale(inertia.principal).multiply(axes.clone().transpose());
  expect(tensor.elements[0]).toBeCloseTo(2.5e-9, 16);
  expect(tensor.elements[1]).toBeCloseTo(0.5e-9, 16);
  expect(tensor.elements[10]).toBeCloseTo(2e-9, 16);
});

it("distinguishes missing inertia from malformed or physically impossible tensors", () => {
  const pose = new Matrix4();
  expect(readInertia(undefined, pose)).toBeNull();
  for (const tensor of [
    [
      [1, 0],
      [0, 1],
    ],
    [
      [1, 0, 0],
      [0, NaN, 0],
      [0, 0, 1],
    ],
    [
      [1, 1, 0],
      [0, 1, 0],
      [0, 0, 1],
    ],
    [
      [1, 2, 0],
      [2, 1, 0],
      [0, 0, 1],
    ],
    [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 3],
    ],
  ])
    expect(() => readInertia(tensor, pose)).toThrow(/Invalid inertia/);
});
