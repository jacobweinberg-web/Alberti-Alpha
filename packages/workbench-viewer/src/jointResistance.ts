/** Joint friction and damping, in SI: N or N m, and N s/m or N m s/rad. */
export const JOINT_RESISTANCE_VERSION = 10;

export interface JointResistance {
  /** Coulomb friction: holds the joint still up to this load and opposes sliding with the same. */
  readonly friction: number;
  /** Viscous damping, per unit of joint rate. */
  readonly damping: number;
}

/**
 * The force friction and damping put on a joint over the next step, given its rate, every other
 * force along it and the inertia it moves. Solved implicitly, so it stops a joint rather than
 * reversing it, however stiff the damping or short the step.
 */
export function resistanceEffort(
  { friction, damping }: JointResistance,
  rate: number,
  external: number,
  inertia: number,
  dt: number,
): number {
  if (!(inertia > 0) || !(dt > 0)) return 0;
  const stop = -(inertia * rate) / dt - external;
  if (Math.abs(stop) <= friction) return stop;
  const sliding = Math.sign(stop) * friction;
  const next = (rate + (dt * (external + sliding)) / inertia) / (1 + (dt * damping) / inertia);
  return sliding - damping * next;
}

interface BrakeRow {
  rate: number;
  weight: number;
  minRate: number;
  maxRate: number;
  resistance: JointResistance | null;
}

// The free principal submatrix of M/h + D must be positive definite.
function solveFree(matrix: number[][], rhs: number[]) {
  for (let i = 0; i < rhs.length; i++) {
    const row = matrix[i]!;
    for (let j = 0; j < i; j++) {
      const scale = row[j]! / matrix[j]![j]!;
      for (let k = j + 1; k < rhs.length; k++) row[k] = row[k]! - scale * matrix[j]![k]!;
      rhs[i] = rhs[i]! - scale * rhs[j]!;
    }
    if (!(row[i]! > 0)) throw new Error("Singular joint inertia");
  }
  for (let i = rhs.length - 1; i >= 0; i--) {
    for (let j = i + 1; j < rhs.length; j++) rhs[i] = rhs[i]! - matrix[i]![j]! * rhs[j]!;
    rhs[i] = rhs[i]! / matrix[i]![i]!;
  }
  return rhs;
}

/** Backward Euler in joint coordinates. Minimize ½ vᵀ(M/h + D)v − bᵀv + Σ f|v|
 * over the available travel. A stopped joint transmits reaction through M,
 * but only its brake effort is applied here. Rapier supplies the stop impulse. */
export function coupledBrakes(rows: BrakeRow[], mass: number[][], dt: number) {
  const matrix = mass.map((row, i) =>
    row.map((m, j) => m / dt + (i === j ? (rows[i]!.resistance?.damping ?? 0) : 0)),
  );
  const rhs = rows.map((row, i) =>
    mass[i]!.reduce((b, m, j) => b + (m * rows[j]!.rate) / dt, row.weight),
  );
  const friction = rows.map((row) => row.resistance?.friction ?? 0);
  const v = rows.map(() => 0);
  // Zero denotes a bound or sticking joint. A released joint moves on one
  // friction branch until it crosses zero or reaches a travel bound.
  const branch: number[] = rows.map((row) => (row.resistance?.friction ? 0 : 1));
  const residual = (i: number) => matrix[i]!.reduce((b, a, j) => b - a * v[j]!, rhs[i]!);
  for (let pass = 0; pass < 8 * rows.length + 8; pass++) {
    const free = rows.flatMap((_, i) => (branch[i] ? [i] : []));
    const delta = solveFree(
      free.map((i) => free.map((j) => matrix[i]![j]!)),
      free.map((i) => residual(i) - branch[i]! * friction[i]!),
    );
    let fraction = 1,
      hit = -1,
      bound = 0;
    for (const [k, i] of free.entries()) {
      const change = delta[k]!;
      const row = rows[i]!;
      const stop =
        friction[i] && change * branch[i]! < 0 ? 0 : change > 0 ? row.maxRate : row.minRate;
      if (!change) continue;
      const reach = (stop - v[i]!) / change;
      if (reach <= fraction) {
        fraction = Math.max(0, reach);
        hit = i;
        bound = stop;
      }
    }
    for (const [k, i] of free.entries()) v[i] = v[i]! + fraction * delta[k]!;
    if (hit !== -1) {
      v[hit] = bound;
      branch[hit] = 0;
      continue;
    }
    let release = -1;
    for (const [i, row] of rows.entries()) {
      const speed = v[i]!;
      const drive = residual(i);
      const scale = matrix[i]!.reduce(
        (s, a, j) => s + Math.abs(a * v[j]!),
        Math.abs(rhs[i]!) + friction[i]!,
      );
      const eps = 64 * rows.length * Number.EPSILON * scale;
      if (!Number.isFinite(scale) || !Number.isFinite(drive))
        throw new Error("Nonfinite brake response");
      const positive = speed < row.maxRate && drive > (speed < 0 ? -1 : 1) * friction[i]! + eps;
      const negative = speed > row.minRate && drive < (speed > 0 ? 1 : -1) * friction[i]! - eps;
      if (!positive && !negative) continue;
      if (branch[i]) throw new Error("Inaccurate coupled brake solve");
      release = i;
      branch[i] = Math.sign(speed) || (positive ? 1 : -1);
      break;
    }
    if (release === -1)
      return rows.map(({ resistance }, i) => {
        if (!resistance) return 0;
        const { friction: f, damping } = resistance;
        const speed = v[i]!;
        return speed
          ? -Math.sign(speed) * f - damping * speed
          : -Math.max(-f, Math.min(f, residual(i)));
      });
  }
  throw new Error("Coupled brakes did not converge");
}
