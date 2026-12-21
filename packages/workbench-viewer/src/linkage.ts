import { Vector2 } from "three";
import type { Point } from "./entity.ts";
import { turnsFreely, type Joint } from "./joints.ts";

export interface Linkage {
  readonly crank: string;
  readonly follower: string;
  readonly rod: string;
  readonly crank_pin_mm: Point;
  readonly follower_pin_mm: Point;
}

const pin = (p: unknown): p is Point =>
  Array.isArray(p) && p.length === 3 && p.every(Number.isFinite);
const xy = (p: Point) => new Vector2(p[0], p[1]);
const zero = new Vector2();
const perpendicular = (p: Vector2) => new Vector2(-p.y, p.x);
const angle = (a: Vector2, b: Vector2) => Math.atan2(a.cross(b), a.dot(b));
const rad = Math.PI / 180;
const tolerance = 1e-6;

export function validLinkages(raw: unknown, joints: readonly Joint[]): raw is readonly Linkage[] {
  return (
    Array.isArray(raw) &&
    raw.length > 0 &&
    raw.length <= 64 &&
    raw.every((l) => {
      if (
        !l ||
        typeof l !== "object" ||
        Object.keys(l).length !== 5 ||
        typeof l.rod !== "string" ||
        !pin(l.crank_pin_mm) ||
        !pin(l.follower_pin_mm)
      )
        return false;
      const crank = joints.find((j) => j.id === l.crank),
        follower = joints.find((j) => j.id === l.follower);
      return !!crank && !!follower && !!geometry(l, crank, follower);
    })
  );
}

// Intersect the rod circle with the guide line or the rocker's circle.
// Strict reach bounds keep the two assembly branches apart through every turn.
export function geometry(l: Linkage, crank: Joint, follower: Joint) {
  if (!turnsFreely(crank) || Math.abs(l.crank_pin_mm[2] - l.follower_pin_mm[2]) > tolerance)
    return null;
  const o = xy(crank.originMm),
    a0 = xy(l.crank_pin_mm),
    b0 = xy(l.follower_pin_mm);
  const rod = b0.clone().sub(a0),
    length = rod.length(),
    radius = a0.distanceTo(o);
  if (!(radius > tolerance && length > tolerance && Number.isFinite(length + radius))) return null;
  const [low, high] = follower.range;
  const covers = (a: number, b: number) =>
    Math.min(a, b) >= low - tolerance && Math.max(a, b) <= high + tolerance;
  const pivot = xy(follower.originMm);
  const slide = follower.kind === "slide";
  const guide = xy(follower.axis).normalize();
  const arm = b0.clone().sub(pivot),
    s = arm.length(),
    d = o.distanceTo(pivot);
  const hand = Math.sign(follower.axis[2]);
  let side: number;
  if (slide) {
    if (Math.abs(follower.axis[2]) > tolerance) return null;
    const offset = b0.clone().sub(o);
    const e = guide.cross(offset);
    if (length - radius - Math.abs(e) <= tolerance) return null;
    side = Math.sign(guide.dot(rod));
    const limit = (r: number) => side * Math.sqrt(r * r - e * e) - guide.dot(offset);
    if (!covers(limit(length - radius), limit(length + radius))) return null;
  } else {
    if (
      Math.hypot(follower.axis[0], follower.axis[1]) > tolerance ||
      Math.abs(d - radius) - Math.abs(length - s) <= tolerance ||
      length + s - (d + radius) <= tolerance
    )
      return null;
    side = Math.sign(a0.clone().sub(pivot).cross(arm));
    if (!turnsFreely(follower)) {
      if (d < radius) return null;
      const initial = angle(o.clone().sub(pivot), arm);
      const limit = (r: number) =>
        ((side * Math.acos(Math.max(-1, Math.min(1, (d * d + s * s - r * r) / (2 * d * s)))) -
          initial) *
          hand) /
        rad;
      if (!covers(limit(length - radius), limit(length + radius))) return null;
    }
  }
  if (!side) return null;
  return (theta: number) => {
    const a = a0.clone().rotateAround(o, theta);
    const da = perpendicular(a.clone().sub(o));
    let at: number, b: Vector2, tangent: Vector2;
    if (slide) {
      const delta = a.clone().sub(b0);
      const q = guide.dot(delta) + side * Math.sqrt(length ** 2 - guide.cross(delta) ** 2);
      b = b0.clone().addScaledVector(guide, q);
      tangent = guide.clone().multiplyScalar(1000);
      at = q / 1000;
    } else {
      const ray = a.clone().sub(pivot),
        h = ray.length();
      const along = (s * s + h * h - length * length) / (2 * h);
      ray.divideScalar(h);
      const swung = perpendicular(ray)
        .multiplyScalar(side * Math.sqrt(s * s - along * along))
        .addScaledVector(ray, along);
      b = swung.clone().add(pivot);
      tangent = perpendicular(swung).multiplyScalar(hand);
      // If the crank surrounds the rocker pivot its polar angle winds too.
      if (d < radius) {
        const center = o.clone().sub(pivot);
        const start = a0.clone().sub(pivot);
        const rotating = ray.clone().rotateAround(zero, -theta);
        at =
          hand *
          (theta +
            angle(start.clone().sub(center), rotating) -
            angle(start.clone().sub(center), start) +
            angle(ray, swung) -
            angle(start, arm));
      } else at = hand * angle(arm, swung);
    }
    // Differentiating |B-A|² gives the follower speed without subtracting
    // successive poses, including at the slider's dead centres.
    const delta = b.sub(a);
    const derivative = delta.dot(da) / delta.dot(tangent);
    const spin = delta.cross(tangent.multiplyScalar(derivative).sub(da)) / (length * length);
    return { at, derivative, spin, rotation: angle(rod, delta), a, da };
  };
}

export interface RodBody {
  readonly center: Vector2;
  readonly kg: number;
  readonly iz: number;
  align(pin: Vector2, rotation: number, velocity: Vector2, spin: number): void;
}

export function linkagePath(l: Linkage, joints: readonly Joint[], ratio: number, body: RodBody) {
  const crank = joints.find((j) => j.id === l.crank)!;
  const follower = joints.find((j) => j.id === l.follower)!;
  const pose = geometry(l, crank, follower)!;
  const lever = body.center.clone().sub(xy(l.crank_pin_mm));
  return (q: number) => {
    const { at, derivative, spin, rotation, a, da } = pose(q * ratio);
    const velocity = perpendicular(lever)
      .rotateAround(zero, rotation)
      .multiplyScalar(spin)
      .add(da)
      .multiplyScalar(ratio);
    const inertia = body.kg * velocity.lengthSq() * 1e-6 + body.iz * (spin * ratio) ** 2;
    return {
      at,
      k: derivative * ratio,
      inertia,
      align: (rate: number) =>
        body.align(a, rotation, velocity.clone().multiplyScalar(rate), spin * ratio * rate),
    };
  };
}
