import type { JointResistance } from "./jointResistance.ts";

/** Joint output in SI (N, m/s, kg or N m, rad/s, kg m²). */
export const LINEAR_DRIVE_VERSION = 1;

// In the requested direction let u = stall * (1 - speed / unloadedSpeed).
// With a constant load, tau * du/dt = -clamp(u, 0, cap) - load. Motion is
// monotone, with at most one linear interval between constant-effort tails.
function meanEffort(u: number, cap: number, load: number, tau: number, dt: number) {
  const start = Math.min(cap, Math.max(0, u));
  let remaining = dt;
  if (start !== u) {
    const entry = (tau * (u - start)) / (start + load);
    if (!(entry > 0 && entry < dt)) return start;
    remaining -= entry;
  }
  const tail = load > 0 ? 0 : cap;
  const exit =
    load > 0 || load < -cap ? tau * Math.log1p((start - tail) / (tail + load)) : Infinity;
  const duration = Math.min(remaining, exit);
  const x = duration / tau;
  const decay = x > 0 ? -Math.expm1(-x) / x : 1;
  const linear = decay * start - (1 - decay) * load;
  const impulse = (dt - remaining) * start + duration * linear + (remaining - duration) * tail;
  return Math.max(0, Math.min(cap, impulse / dt));
}

/** Limit a controller request without commanding regenerative braking on overspeed. */
export function driveEffort(
  request: number,
  stall: number,
  noLoadSpeed: number | null,
  rate: number,
  external: number,
  inertia: number,
  dt: number,
  resistance?: JointResistance | null,
  integration: "implicit" | "mean" = "implicit",
): number {
  const direction = Math.sign(request);
  // Unspecified ratings are for interactive previews only.
  if (noLoadSpeed === null) return direction * Math.min(Math.abs(request), stall);
  if (inertia <= 0 || stall === 0 || direction === 0) return 0;

  if (integration === "mean" && !resistance?.friction && !resistance?.damping && dt > 0) {
    return (
      direction *
      meanEffort(
        stall * (1 - (direction * rate) / noLoadSpeed),
        Math.min(Math.abs(request), stall),
        direction * external,
        (inertia * noLoadSpeed) / stall,
        dt,
      )
    );
  }

  // Solve F = stall * (1 - vNext / noLoadSpeed) in the requested direction.
  // Backward Euler avoids alternating stall and coast for lightweight, fast-responding loads.
  // On the motoring branch, friction opposes the requested direction and damping
  // acts at vNext. If this branch predicts reverse motion, the stall cap applies.
  const effective = inertia + dt * (resistance?.damping ?? 0);
  const load = external - direction * (resistance?.friction ?? 0);
  const freeRate =
    direction *
    (resistance?.damping ? (inertia * rate + dt * load) / effective : rate + (dt * load) / inertia);
  const limit = (stall * (noLoadSpeed - freeRate)) / (noLoadSpeed + (dt * stall) / effective);
  return direction * Math.max(0, Math.min(Math.abs(request), stall, limit));
}
