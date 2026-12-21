import { describe, expect, it } from "vite-plus/test";

import { type PieceBounds, spreadOffsets } from "./spread.ts";

interface Spread {
  readonly offset: { readonly x: number; readonly y: number; readonly z: number };
  readonly min: { readonly x: number; readonly y: number; readonly z: number };
  readonly max: { readonly x: number; readonly y: number; readonly z: number };
}

/** Each named piece, fully spread; the names keep the order the pieces are passed in. */
function fullySpread<Name extends string>(pieces: Record<Name, PieceBounds>): Record<Name, Spread> {
  const entries = Object.entries<PieceBounds>(pieces);
  const offsets = spreadOffsets(entries.map(([, piece]) => piece));
  return Object.fromEntries(
    entries.map(([name, piece], index) => {
      const [x, y, z] = offsets[index] ?? [Number.NaN, Number.NaN, Number.NaN];
      const spread: Spread = {
        offset: { x, y, z },
        min: { x: piece.min[0] + x, y: piece.min[1] + y, z: piece.min[2] + z },
        max: { x: piece.max[0] + x, y: piece.max[1] + y, z: piece.max[2] + z },
      };
      return [name, spread];
    }),
  ) as Record<Name, Spread>;
}

describe("spreadOffsets", () => {
  it("pulls a stack apart in order along its axis, nested pieces included", () => {
    // The turbine demo, y-up: the rotor sits on the base's spindle inside the housing.
    const { base, housing, rotor, cover } = fullySpread({
      base: { min: [-64, 0, -64], max: [64, 29, 64] },
      housing: { min: [-64, 8, -64], max: [64, 36, 64] },
      rotor: { min: [-48, 10, -48], max: [48, 31, 48] },
      cover: { min: [-64, 36, -64], max: [64, 42, 64] },
    });
    for (const piece of [base, housing, rotor, cover]) {
      expect(Math.hypot(piece.offset.x, piece.offset.z)).toBeCloseTo(0);
    }
    expect(base.max.y).toBeLessThan(rotor.min.y);
    expect(rotor.max.y).toBeLessThan(housing.min.y);
    expect(housing.max.y).toBeLessThan(cover.min.y);
  });

  it("moves pieces apart along the line between them", () => {
    const { plate, bracket } = fullySpread({
      plate: { min: [-40, 0, -30], max: [40, 6, 30] },
      bracket: { min: [-30, 6, -15], max: [30, 51, 15] },
    });
    expect(plate.offset.y).toBeLessThan(0);
    expect(bracket.min.y).toBeGreaterThan(plate.max.y);
    expect(Math.hypot(bracket.offset.x, bracket.offset.z)).toBeCloseTo(0);

    const { left, right } = fullySpread({
      left: { min: [-20, 0, -10], max: [0, 10, 10] },
      right: { min: [0, 0, -10], max: [20, 10, 10] },
    });
    expect(left.max.x).toBeLessThan(right.min.x);
    expect(Math.hypot(left.offset.y, right.offset.y)).toBeCloseTo(0);
  });
});
