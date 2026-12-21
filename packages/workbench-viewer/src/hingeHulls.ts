import { Plane, Ray, Vector3 } from "three";
import type { Joint } from "./joints.ts";
import type { PhysicsPiece, Simulation } from "./physics.ts";

const SECTORS = 8;
const MAX_TRIANGLES = 65_536;

// A clipped face needs all its new edge intersections, not just the original vertices
// on that side. Coplanar seat faces belong to the adjoining material, not the pin.
function clip(polygon: Vector3[], plane: Plane) {
  const clipped: Vector3[] = [];
  let previous = polygon.at(-1)!;
  let before = plane.distanceToPoint(previous);
  for (const point of polygon) {
    const after = plane.distanceToPoint(point);
    if (before > 0 !== after > 0)
      clipped.push(previous.clone().lerp(point, before / (before - after)));
    if (after > 0) clipped.push(point);
    previous = point;
    before = after;
  }
  return clipped;
}

function volumetric(points: Float32Array) {
  if (points.length < 12 || !points.every(Number.isFinite)) return false;
  const first = new Vector3().fromArray(points);
  const edge = new Vector3();
  const normal = new Vector3();
  const delta = new Vector3();
  let length = 0;
  let width = 0;
  for (let i = 3; i < points.length; i += 3) {
    delta.fromArray(points, i).sub(first);
    if (delta.lengthSq() > length) {
      length = delta.lengthSq();
      edge.copy(delta);
    }
  }
  edge.normalize();
  for (let i = 3; i < points.length; i += 3) {
    delta.fromArray(points, i).sub(first).cross(edge);
    if (delta.lengthSq() > width) {
      width = delta.lengthSq();
      normal.copy(delta);
    }
  }
  normal.normalize();
  const tolerance = Math.sqrt(length) * 8 * 2 ** -23;
  if (Math.sqrt(width) <= tolerance) return false;
  for (let i = 3; i < points.length; i += 3)
    if (Math.abs(delta.fromArray(points, i).sub(first).dot(normal)) > tolerance) return true;
  return false;
}

function decompose(piece: PhysicsPiece, cells: Plane[][]) {
  const t = piece.triangles;
  const groups = cells.map((): number[] => []);
  const triangle = [new Vector3(), new Vector3(), new Vector3()];
  for (let i = 0; i < t.length; i += 9) {
    for (const [j, point] of triangle.entries()) point.fromArray(t, i + j * 3);
    for (const [j, planes] of cells.entries()) {
      let polygon = triangle;
      for (const plane of planes) {
        polygon = clip(polygon, plane);
        if (!polygon.length) break;
      }
      for (const p of polygon) groups[j]!.push(p.x, p.y, p.z);
    }
  }
  const hulls = groups.map((group) => Float32Array.from(group));
  return hulls.every(volumetric) ? hulls : null;
}

function extent(piece: PhysicsPiece, origin: Vector3, axis: Vector3) {
  let low = Infinity;
  let high = -Infinity;
  const delta = new Vector3();
  const center = new Vector3();
  const t = piece.triangles;
  for (let i = 0; i < t.length; i += 3) {
    delta.fromArray(t, i).sub(origin);
    const height = delta.dot(axis);
    low = Math.min(low, height);
    high = Math.max(high, height);
    center.add(delta);
  }
  // A part entirely beside the axle can bridge empty space between two arms.
  const radial = axis.clone().cross(center).cross(axis).normalize();
  for (let i = 0; i < t.length; i += 3)
    if (delta.fromArray(t, i).sub(origin).dot(radial) <= 0) return { piece, low, high, side: null };
  return {
    piece,
    low,
    high,
    side: new Plane().setFromNormalAndCoplanarPoint(radial.cross(axis), origin),
  };
}

// Cutting a solid by one plane introduces no vertices away from its surface.
// With an axial cut and two sector walls the sole possible interior corner is
// their common apex. Only cut if a ray from it can exit through the open bore.
function clearBore(piece: PhysicsPiece, apex: Vector3, axis: Vector3) {
  const ray = new Ray(apex, axis);
  const t = piece.triangles;
  const a = new Vector3(),
    b = new Vector3(),
    c = new Vector3(),
    hit = new Vector3();
  for (let i = 0; i < t.length; i += 9) {
    if (
      ray.intersectTriangle(
        a.fromArray(t, i),
        b.fromArray(t, i + 3),
        c.fromArray(t, i + 6),
        false,
        hit,
      )
    )
      return false;
  }
  return true;
}

function halve(plane: Plane) {
  return [[plane], [plane.clone().negate()]];
}

function socket(apex: Vector3, axis: Vector3) {
  const mouth = new Plane().setFromNormalAndCoplanarPoint(axis, apex);
  const radial = (Math.abs(axis.x) < 0.8 ? new Vector3(1, 0, 0) : new Vector3(0, 1, 0))
    .cross(axis)
    .normalize();
  const walls = Array.from({ length: SECTORS }, (_, i) =>
    new Plane().setFromNormalAndCoplanarPoint(
      radial.clone().applyAxisAngle(axis, (i * 2 * Math.PI) / SECTORS),
      apex,
    ),
  );
  return [
    [mouth.clone().negate()],
    ...walls.map((wall, i) => [mouth, wall, walls[(i + 1) % SECTORS]!.clone().negate()]),
  ];
}

// A convex contact query at millimetre scale can miss a small interference.
// Prove a separating plane for every sector against the pin's entire rotation.
function clearsPin(
  pin: Float32Array,
  sectors: Float32Array[],
  walls: Plane[][],
  axis: Vector3,
  origin: Vector3,
) {
  const delta = new Vector3();
  let radius = 0;
  for (let i = 0; i < pin.length; i += 3)
    radius = Math.max(radius, delta.fromArray(pin, i).sub(origin).cross(axis).length());
  for (let i = 1; i < sectors.length; i++) {
    const cell = walls[i]!;
    const inward = cell[1]!.normal.clone().add(cell[2]!.normal).normalize();
    const points = sectors[i]!;
    for (let j = 0; j < points.length; j += 3)
      if (!(delta.fromArray(points, j).sub(origin).dot(inward) > radius)) return false;
  }
  return true;
}

/** Narrow the default convex envelopes of a single pin joint, then let the caller
 * recheck every contact. Never replace a declared collision proxy or a fastener. */
export function refineHingeHulls(
  pieces: readonly PhysicsPiece[],
  joint: Joint,
  overlaps: Simulation["excludedContacts"],
): readonly PhysicsPiece[] | null {
  if (joint.kind !== "hinge" || !overlaps.length || overlaps.length > 4) return null;
  const axis = new Vector3(...joint.axis).normalize();
  const origin = new Vector3(...joint.originMm);
  if (!axis.lengthSq()) return null;
  const ids = new Set(overlaps.flatMap(({ a, b }) => [a, b]));
  const involved = pieces.filter((p) => ids.has(p.id));
  if (
    involved.length !== ids.size ||
    involved.reduce((n, p) => n + p.triangles.length, 0) > 9 * MAX_TRIANGLES ||
    involved.some(
      (p) =>
        p.contact ||
        p.hardware?.length ||
        p.collisionHulls ||
        p.triangles.length < 36 ||
        p.triangles.length % 9 ||
        !p.triangles.every(Number.isFinite),
    )
  )
    return null;
  const spans = new Map(involved.map((p) => [p.id, extent(p, origin, axis)]));
  const splits = new Map<PhysicsPiece, Float32Array[]>();
  for (const { a, b } of overlaps) {
    if (!a || !b || joint.moves.includes(a) === joint.moves.includes(b)) return null;
    const first = spans.get(a),
      second = spans.get(b);
    if (!first || !second) return null;
    if (first.side || second.side) {
      for (const part of [first, second]) {
        if (!part.side || splits.has(part.piece)) continue;
        const sides = decompose(part.piece, halve(part.side));
        if (!sides) return null;
        splits.set(part.piece, sides);
      }
      continue;
    }
    if (splits.has(first.piece) || splits.has(second.piece)) return null;
    const [lower, upper] = first.low < second.low ? [first, second] : [second, first];
    if (!(lower.low < upper.low && upper.low < lower.high && lower.high < upper.high)) return null;
    const bottom = origin.clone().addScaledVector(axis, upper.low);
    const top = origin.clone().addScaledVector(axis, lower.high);
    const reverse = axis.clone().negate();
    const forward = clearBore(lower.piece, bottom, axis);
    if (!forward && !clearBore(upper.piece, top, reverse)) return null;
    const [housing, shaft, tip, seat, direction] = forward
      ? ([lower.piece, upper.piece, bottom, top, axis] as const)
      : ([upper.piece, lower.piece, top, bottom, reverse] as const);
    const walls = socket(tip, direction);
    const sectors = decompose(housing, walls);
    const pin = decompose(shaft, halve(new Plane().setFromNormalAndCoplanarPoint(direction, seat)));
    if (!sectors || !pin || !clearsPin(pin[1]!, sectors, walls, axis, origin)) return null;
    splits.set(housing, sectors);
    splits.set(shaft, pin);
  }
  return pieces.map((piece) => {
    const collisionHulls = splits.get(piece);
    return collisionHulls ? { ...piece, collisionHulls } : piece;
  });
}
