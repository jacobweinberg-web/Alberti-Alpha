type Axis = 0 | 1 | 2;
type Vec3 = [number, number, number];

/** A piece's axis-aligned bounds in the viewer's world frame, which is y-up like glTF. */
export interface PieceBounds {
  readonly min: Readonly<Vec3>;
  readonly max: Readonly<Vec3>;
}

const AXES: readonly Axis[] = [0, 1, 2];
const UP: Axis = 1;
/** Fully spread, each piece sits this much further from the assembly's centre than assembled. */
const OUTWARD = 0.5;
/** Fully spread, pieces pushed apart along the stack are this share of the assembly's size apart. */
const GAP = 0.12;

const vec = (of: (axis: Axis) => number): Vec3 => [of(0), of(1), of(2)];
const centre = (box: PieceBounds, axis: Axis) => (box.min[axis] + box.max[axis]) / 2;

/**
 * How far each piece moves when the design is fully spread apart. Every piece moves away from the
 * assembly's centre in proportion to its distance from it. That leaves stacked and nested pieces,
 * whose centres nearly coincide, still overlapping, so those are also pushed apart in order along
 * the axis the piece centres spread out on most (up when they all coincide).
 */
export function spreadOffsets(pieces: readonly PieceBounds[]): Vec3[] {
  const whole = {
    min: vec((axis) => Math.min(...pieces.map((piece) => piece.min[axis]))),
    max: vec((axis) => Math.max(...pieces.map((piece) => piece.max[axis]))),
  };
  const size = Math.max(...AXES.map((axis) => whole.max[axis] - whole.min[axis]));
  if (pieces.length < 2 || !(size > 0 && Number.isFinite(size))) {
    return pieces.map(() => [0, 0, 0]);
  }
  const tolerance = size * 1e-3;

  const placed = pieces.map((piece) => {
    const outward = vec((axis) => OUTWARD * (centre(piece, axis) - centre(whole, axis)));
    return {
      outward,
      min: vec((axis) => piece.min[axis] + outward[axis]),
      max: vec((axis) => piece.max[axis] + outward[axis]),
      lift: 0,
    };
  });

  const centreSpread = (axis: Axis) => {
    const centres = pieces.map((piece) => centre(piece, axis));
    return Math.max(...centres) - Math.min(...centres);
  };
  const stack = AXES.reduce(
    (best, axis) => (centreSpread(axis) > centreSpread(best) + tolerance ? axis : best),
    UP,
  );
  const overlapAcross = (a: PieceBounds, b: PieceBounds) =>
    AXES.every(
      (axis) =>
        axis === stack ||
        Math.min(a.max[axis], b.max[axis]) - Math.max(a.min[axis], b.min[axis]) > tolerance,
    );

  // In centre order, each piece clears every earlier piece it would otherwise sit inside or on.
  const order = placed.toSorted((a, b) => centre(a, stack) - centre(b, stack));
  for (const [rank, piece] of order.entries()) {
    for (const below of order.slice(0, rank)) {
      if (!overlapAcross(piece, below)) continue;
      const clear = below.max[stack] + below.lift + size * GAP - piece.min[stack];
      piece.lift = Math.max(piece.lift, clear);
    }
  }

  // Lifting only goes one way, so the stack is shifted back to stay centred where it was.
  const midline = (lifted: boolean) => {
    const raise = (piece: (typeof placed)[number]) => (lifted ? piece.lift : 0);
    const bottom = Math.min(...placed.map((piece) => piece.min[stack] + raise(piece)));
    const top = Math.max(...placed.map((piece) => piece.max[stack] + raise(piece)));
    return (bottom + top) / 2;
  };
  const recentre = midline(false) - midline(true);
  return placed.map(({ outward, lift }) =>
    vec((axis) => outward[axis] + (axis === stack ? lift + recentre : 0)),
  );
}
