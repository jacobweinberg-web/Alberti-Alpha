import type { GearTrain } from "./gearTrain.ts";

export interface Obstruction {
  readonly period_rad: number;
  readonly low_rad: number;
  readonly high_rad: number;
  readonly pieces: readonly [string, string];
}

export function validObstruction(
  value: unknown,
  pieces: ReadonlySet<string>,
  train: GearTrain,
): value is Obstruction {
  if (!value || typeof value !== "object" || Object.keys(value).length !== 4) return false;
  const { period_rad, low_rad, high_rad, pieces: pair } = value as Obstruction;
  const turns = period_rad / (2 * Math.PI);
  return (
    [period_rad, low_rad, high_rad].every(Number.isFinite) &&
    turns >= 1 &&
    turns <= 256 &&
    Math.abs(turns - Math.round(turns)) < 1e-9 &&
    train.shafts.every((s) => Math.abs(turns * s.ratio - Math.round(turns * s.ratio)) < 1e-8) &&
    low_rad > 0 &&
    low_rad <= high_rad &&
    high_rad < period_rad &&
    Array.isArray(pair) &&
    pair.length === 2 &&
    pair[0] !== pair[1] &&
    pair.every((p) => pieces.has(p))
  );
}

export type StopCause = "obstruction" | "contact" | "limit" | "jam";

// Static virtual work in motor coordinates. The contact normal and
// distribution of static friction cannot be inferred from a stopped pose.
export function stopReaction(
  cause: StopCause,
  driveNmm: number,
  frictionNmm: number,
  side: number,
  obstruction?: Obstruction,
) {
  const reaction = -driveNmm;
  // An upper stop can only push toward smaller input angles, and vice versa.
  const minNmm = Math.max(side < 0 ? 0 : -Infinity, reaction - frictionNmm);
  const maxNmm = Math.min(side > 0 ? 0 : Infinity, reaction + frictionNmm);
  if (minNmm > maxNmm) return undefined;
  return {
    cause,
    ...(cause === "obstruction" && obstruction ? { pieces: obstruction.pieces } : {}),
    minNmm,
    maxNmm,
  };
}
