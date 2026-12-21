import { expect, it } from "vite-plus/test";

import { bearingTorque, clearanceBounds } from "./bearing.ts";

it("computes journal drag in N m from radial load and shaft radius", () => {
  expect(bearingTorque(0.005, 0.12, 25)).toBeCloseTo(0.015, 12);
  expect(bearingTorque(0.005, 0.12, 0)).toBe(0);
  expect(bearingTorque(0.005, 0, 25)).toBe(0);
});

it("includes the outer bearing offset and extrapolates opposite clearance extremes", () => {
  const bounds = clearanceBounds(0.05, 20, 60);
  expect(bounds.tiltDeg).toBeCloseTo(0.28647651, 7);
  expect(bounds.runoutMm).toBeCloseTo(0.35, 12);
  expect(clearanceBounds(0.05, 20, 0).runoutMm).toBe(0.05);
  expect(clearanceBounds(0, 20, 60)).toEqual({ tiltDeg: 0, runoutMm: 0 });
  expect(clearanceBounds(1, 2, 1).tiltDeg).toBeCloseTo(45, 12);
});

it("refuses unphysical or unbounded bearing inputs", () => {
  expect(() => bearingTorque(0, 0.2, 1)).toThrow(RangeError);
  expect(() => bearingTorque(0.01, -1, 1)).toThrow(RangeError);
  expect(() => bearingTorque(0.01, 0.2, NaN)).toThrow(RangeError);
  expect(() => bearingTorque(0.01, 0.2, -0.5)).toThrow(RangeError);
  expect(() => clearanceBounds(-1, 20, 5)).toThrow(RangeError);
  expect(() => clearanceBounds(1, 0, 5)).toThrow(RangeError);
  expect(() => clearanceBounds(1, 20, Infinity)).toThrow(RangeError);
});
