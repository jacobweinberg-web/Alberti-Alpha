import { Vector3 } from "three";
import { expect, it } from "vite-plus/test";

import {
  brakeCounts,
  passiveEffectiveMass,
  planarHinges,
  reduceFreeJoint,
} from "./effectiveMass.ts";
import { resistanceEffort } from "./jointResistance.ts";
import { loadRapier } from "./physics.ts";

it("transfers weight and centripetal acceleration through a rocking edge", () => {
  const axis = new Vector3(0, 1, 0);
  for (const speed of [0, -2, 2]) {
    const g = 9.81;
    const pair = planarHinges(
      axis,
      [
        {
          pivot: new Vector3(),
          center: new Vector3(-1, 0, 1),
          kg: 1,
          inertia: 1,
          speed,
          force: new Vector3(0, 0, -g),
          moment: 0,
        },
        {
          pivot: new Vector3(0, 0, 1),
          center: new Vector3(1, 0, 1),
          kg: 2,
          inertia: 1,
          speed: 0,
          force: new Vector3(0, 0, -2 * g),
          moment: 0,
        },
      ],
      "edge",
    )!;
    // Gravity gives +g about the edge and +2g about the hinge.
    // The moving pivot accelerates down at speed². Locked inertia is
    // 8 about the edge and the child shares 3 of that angular momentum.
    expect(pair.inertia).toBeCloseTo(15 / 8, 12);
    expect(pair.weight).toBeCloseTo((13 * g) / 8 - (5 * speed ** 2) / 4, 12);
  }
});

it("eliminates free translation and roll without loading an offset elbow in uniform gravity", () => {
  const zero = new Vector3();
  const body = {
    pivot: zero,
    center: zero,
    kg: 1,
    inertia: 1,
    speed: 0,
    force: new Vector3(0, -9.81, 0),
    moment: 0,
  };
  const tip = { ...body, pivot: new Vector3(1, 0, 0), center: new Vector3(1, 1, 0) };
  const axis = new Vector3(0, 0, 1);
  const floating = planarHinges(axis, [{ ...body, moment: 1 }, body, tip], "flight")!;
  // A pure 1 N m base torque rotates only the base about its own COM.
  // The arm and elbow have zero absolute acceleration.
  expect(floating.inertia).toBeCloseTo(10 / 13, 12);
  expect(floating.cross).toBeCloseTo(5 / 13, 12);
  expect(floating.tipInertia).toBeCloseTo(40 / 39, 12);
  expect(floating.weight).toBeCloseTo(-floating.inertia, 12);
  expect(floating.tipWeight).toBeCloseTo(-floating.cross, 12);
  const spinning = planarHinges(
    axis,
    [body, { ...body, inertia: 3, speed: 2 }, { ...tip, kg: 2, speed: 3, force: zero }],
    "fixed",
  )!;
  // Acceleration of the elbow is -4 X. The offset 2 kg mass
  // therefore sees a -8 N m moment despite zero gravity torque.
  expect(spinning.tipWeight).toBeCloseTo(-8, 12);
  expect(spinning.weight).toBeCloseTo(10, 12);
});

it("shares the reaction of simultaneous brakes without increasing kinetic energy", async () => {
  const R = await loadRapier();
  const world = new R.World({ x: 0, y: 0, z: 0 });
  try {
    const dt = 1 / 240;
    world.timestep = dt;
    const body = (kg: number, speed: number) => {
      const b = world.createRigidBody(R.RigidBodyDesc.dynamic().setLinvel(speed, 0, 0));
      world.createCollider(R.ColliderDesc.ball(0.01).setMass(kg).setSensor(true), b);
      return b;
    };
    const parent = body(0.01, 0);
    const children = [body(0.1, 0.001), body(0.1, 0.001), body(0.1, 0.001)];
    const links = children.map((child) => ({ child, parent }));
    const counts = brakeCounts(links);
    const axis = new Vector3(1, 0, 0);
    for (const child of children) {
      const mass = passiveEffectiveMass(child, parent, axis, "slide", 1, counts);
      const brake = resistanceEffort({ friction: 1, damping: 0 }, 0.001, 0, mass, dt);
      child.addForce(axis.clone().multiplyScalar(brake), true);
      parent.addForce(axis.clone().multiplyScalar(-brake), true);
    }
    world.step();
    const bodies = [parent, ...children];
    const momentum = bodies.reduce((p, b) => p + b.mass() * b.linvel().x, 0);
    const energy = bodies.reduce((e, b) => e + 0.5 * b.mass() * b.linvel().x ** 2, 0);
    expect(momentum).toBeCloseTo(0.0003, 9);
    expect(energy).toBeLessThan(1.5e-7);
    for (const b of bodies) expect(b.linvel().x).toBeCloseTo(0.0003 / 0.31, 8);
  } finally {
    world.free();
  }
});

it.each([1, 10])(
  "arrests a slide on a light floating parent without adding energy (%s units/m)",
  async (units) => {
    const R = await loadRapier();
    const world = new R.World({ x: 0, y: 0, z: 0 });
    try {
      const body = (kg: number) => {
        const b = world.createRigidBody(R.RigidBodyDesc.dynamic());
        world.createCollider(
          R.ColliderDesc.ball(0.01 * units)
            .setMass(kg)
            .setSensor(true),
          b,
        );
        return b;
      };
      const child = body(0.1);
      const parent = body(0.01);
      const axis = new Vector3(1, 0, 0);
      const dt = 1 / 240;
      child.setLinvel({ x: 0.001 * units, y: 0, z: 0 }, true);
      const mass = passiveEffectiveMass(child, parent, axis, "slide", units);
      const force = resistanceEffort({ friction: 0.1, damping: 0 }, 0.001, 0, mass, dt);
      const impulse = axis.clone().multiplyScalar(force * dt * units);
      child.applyImpulse(impulse, true);
      parent.applyImpulseAtPoint(impulse.negate(), child.worldCom(), true);
      const u = child.linvel().x / units;
      const v = parent.linvel().x / units;
      expect(u - v).toBeCloseTo(0, 8);
      expect(0.1 * u + 0.01 * v).toBeCloseTo(0.0001, 10);
      expect(0.1 * u ** 2 + 0.01 * v ** 2).toBeLessThan(0.1 * 0.001 ** 2);

      parent.setTranslation({ x: 0, y: 0.01 * units, z: 0 }, true);
      parent.recomputeMassPropertiesFromColliders();
      // I = 2mr²/5 for a solid ball, so an offset of r adds 5/(2m) mobility.
      expect(passiveEffectiveMass(child, parent, axis, "slide", units)).toBeCloseTo(1 / 360, 8);
      expect(passiveEffectiveMass(child, parent, axis, "hinge", units)).toBeCloseTo(
        (0.4 * 0.01 ** 2) / 110,
        11,
      );
    } finally {
      world.free();
    }
  },
);

it("predicts the driven acceleration from a two-joint mass matrix, including reversed axes", () => {
  // 2 a + b = 3 + 4, a + 2 b = -2 gives a = 16/3.
  for (const sign of [1, -1]) {
    const load = reduceFreeJoint(2, 4, sign, 2, -2 * sign);
    expect(load).toEqual({ inertia: 1.5, weight: 5 });
    expect((3 + load.weight) / load.inertia).toBeCloseTo(16 / 3, 10);
  }
  expect(reduceFreeJoint(2, 4, 0, 1, -2)).toEqual({ inertia: 2, weight: 4 });
  expect(reduceFreeJoint(2, 4, 2, 2, -2)).toEqual({ inertia: 2, weight: 4 });
});
