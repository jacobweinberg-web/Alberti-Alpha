import { describe, expect, it } from "vite-plus/test";

import { driveEffort } from "./drive.ts";
import { resistanceEffort } from "./jointResistance.ts";
import { readJoints } from "./joints.ts";

describe("resistanceEffort", () => {
  const dt = 1 / 240;

  it("holds a joint at rest against any load up to its friction, and no more", () => {
    const friction = { friction: 2, damping: 0 };
    expect(resistanceEffort(friction, 0, 1.5, 1, dt)).toBe(-1.5);
    expect(resistanceEffort(friction, 0, -2, 1, dt)).toBe(2);
    expect(resistanceEffort(friction, 0, 3, 1, dt)).toBe(-2);
    expect(resistanceEffort(friction, 0, -3, 1, dt)).toBe(2);
  });

  it("opposes sliding with the same friction, and stops a joint without reversing it", () => {
    const friction = { friction: 2, damping: 0 };
    expect(resistanceEffort(friction, 1, 0, 1, dt)).toBe(-2);
    expect(resistanceEffort(friction, -1, 0, 1, dt)).toBe(2);
    const slow = 1e-3;
    const effort = resistanceEffort(friction, slow, 0, 1, dt);
    expect(slow + effort * dt).toBeCloseTo(0, 12);
  });

  it("damps in proportion to rate and never overshoots, however stiff", () => {
    const damping = (c: number) => ({ friction: 0, damping: c });
    expect(resistanceEffort(damping(0.5), 2, 0, 1e6, dt)).toBeCloseTo(-1, 6);
    for (const c of [1, 1e3, 1e9]) {
      const rate = 3;
      const next = rate + (resistanceEffort(damping(c), rate, 0, 1e-3, dt) * dt) / 1e-3;
      expect(next).toBeGreaterThanOrEqual(0);
      expect(next).toBeLessThanOrEqual(rate);
    }
  });

  it("reaches the terminal rate where damping balances a steady load", () => {
    const resistance = { friction: 0.5, damping: 0.25 };
    let rate = 0;
    for (let i = 0; i < 2000; i++)
      rate += (resistanceEffort(resistance, rate, 1.5, 0.01, dt) + 1.5) * dt * 100;
    expect(rate).toBeCloseTo((1.5 - 0.5) / 0.25, 6);
  });

  it("does nothing when there is nothing to resist or nothing to move", () => {
    expect(Math.abs(resistanceEffort({ friction: 0, damping: 0 }, 2, 1, 1, dt))).toBe(0);
    expect(resistanceEffort({ friction: 1, damping: 1 }, 2, 1, 0, dt)).toBe(0);
  });
});

it("limits effort at the same end speed as the damped joint, including reversals", () => {
  const resistance = { friction: 0.5, damping: 20 };
  const mass = 0.01;
  const step = 1 / 240;
  for (const sign of [-1, 1]) {
    for (const speed of [-1, -0.03, 0, 0.05, 0.15, 2]) {
      const rate = sign * speed;
      const push = driveEffort(sign * 10, 2, 0.1, rate, 0, mass, step, resistance);
      const drag = resistanceEffort(resistance, rate, push, mass, step);
      const next = rate + (step * (push + drag)) / mass;
      expect(sign * push).toBeCloseTo(Math.max(0, Math.min(2, 2 * (1 - (sign * next) / 0.1))), 9);
    }
  }
});

describe("readJoints resistance", () => {
  const read = (extra: Record<string, unknown>) =>
    readJoints({
      joints: [
        {
          id: "j",
          kind: "hinge",
          piece: "a",
          moves: ["a"],
          origin_mm: [0, 0, 0],
          axis: [1, 0, 0],
          range: [0, 90],
          ...extra,
        },
      ],
    });

  it("reads friction and damping when given, and null when not", () => {
    expect(read({}).map(({ friction, damping }) => [friction, damping])).toEqual([[null, null]]);
    expect(
      read({ friction: 3, damping: 0 }).map(({ friction, damping }) => [friction, damping]),
    ).toEqual([[3, 0]]);
  });

  it("drops a joint whose resistance is negative or not a number rather than simulate it frictionless", () => {
    for (const bad of [{ friction: -1 }, { damping: "high" }, { friction: Number.NaN }]) {
      expect(read(bad)).toEqual([]);
    }
  });
});
