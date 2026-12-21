import { Matrix4, Vector3 } from "three";

import type { Point } from "./entity.ts";

/** A joint as the engine writes it into the model: one piece, and all it carries, moves on a line. */
export interface Joint {
  readonly id: string;
  /** A hinge turns about the line, in degrees. A slide moves along it, in millimetres. */
  readonly kind: "hinge" | "slide";
  readonly piece: string;
  /** Every piece that moves with the joint, the joint's own piece included. */
  readonly moves: readonly string[];
  /** A point on the line and its direction, in the design's frame with every joint at rest. */
  readonly originMm: Point;
  readonly axis: Point;
  /** How far it may go either way from 0, the pose the design is built and checked in. */
  readonly range: readonly [number, number];
  /** How fast its drive moves it, in degrees or millimetres a second. Null when none is set. */
  readonly speed: number | null;
  /** What moves it, in the design's own words, such as "micro servo". Null when moved by hand. */
  readonly drive: string | null;
  /** The most it takes to hold against gravity anywhere in its range: N mm for a hinge, N for a slide. */
  readonly needs: number | null;
  /** The most its drive can give: N mm for a hinge, N for a slide. Null when not known. */
  readonly effort: number | null;
  /** What keeps it where it is left without a drive: "free", or such as "lock pin". Null when unsaid. */
  readonly hold: string | null;
  /** The bought piece that drives it, such as a servo. Null when none is named. */
  readonly drivenBy: string | null;
  /** What is missing between a servo and what it turns, in the build's words. Null when whole. */
  readonly attachment: string | null;
  /** The ratio of a gearbox built into the drive, such as 100 for 100:1. Null when none. */
  readonly gearboxRatio: number | null;
  /** The piece whose shaft it turns on, when that is not the drive's own. Null when direct. */
  readonly via: string | null;
  readonly fullTurn: boolean;
  /** How the motion check went, such as "pass" or "fail". Null when it did not run. */
  readonly motion: string | null;
  /** What it works against while running, and how that check went. Null when it was not asked. */
  readonly work: { readonly against: string | null; readonly status: string } | null;
  readonly bearing?: Bearing;
  /** Coulomb friction, static and sliding alike: N mm for a hinge, N for a slide. Null when unsaid. */
  readonly friction: number | null;
  /** Viscous damping: N mm per rad/s for a hinge, N per mm/s for a slide. Null when unsaid. */
  readonly damping: number | null;
  /** Total lost travel at the drive output, in degrees or millimetres. */
  readonly backlash?: number | null;
  /** Gear inertia reflected to this joint in kg m² (hinge) or kg (slide). */
  readonly gearInertia?: number;
}

const isRecord = (value: unknown): value is Record<string, unknown> =>
  typeof value === "object" && value !== null;
const isNumbers = (value: unknown, length: number): value is number[] =>
  Array.isArray(value) && value.length === length && value.every((part) => Number.isFinite(part));

function readJoint(value: unknown): Joint | null {
  if (!isRecord(value)) return null;
  const {
    id,
    kind,
    piece,
    moves,
    origin_mm,
    axis,
    range,
    speed,
    drive,
    needs,
    effort,
    hold,
    driven_by: drivenBy,
    attachment,
    gearbox_ratio: gearboxRatio,
    via,
    full_turn: fullTurn,
    motion,
    work,
    friction,
    damping,
    backlash,
    gear_inertia: gearInertia,
    bearing,
  } = value;
  if (typeof id !== "string" || typeof piece !== "string") return null;
  if (kind !== "hinge" && kind !== "slide") return null;
  if (!Array.isArray(moves) || !moves.every((name) => typeof name === "string")) return null;
  if (!isNumbers(origin_mm, 3) || !isNumbers(axis, 3) || !isNumbers(range, 2)) return null;
  const [ox = 0, oy = 0, oz = 0] = origin_mm;
  const [ax = 0, ay = 0, az = 0] = axis;
  const [low = 0, high = 0] = range;
  if (Math.hypot(ax, ay, az) === 0 || low > high) return null;
  // A resistance that is given but unreadable drops the joint rather than simulate it frictionless.
  if (!isNonnegative(friction) || !isNonnegative(damping) || !isNonnegative(backlash)) return null;
  if (bearing !== undefined && (kind !== "hinge" || !isBearing(bearing))) return null;
  if (backlash != null && (typeof drive !== "string" || !drive)) return null;
  if (
    gearInertia !== undefined &&
    (typeof gearInertia !== "number" ||
      !Number.isFinite(gearInertia) ||
      gearInertia <= 0 ||
      typeof drive !== "string" ||
      !drive.trim() ||
      low === high ||
      typeof effort !== "number" ||
      !Number.isFinite(effort) ||
      effort <= 0 ||
      typeof speed !== "number" ||
      !Number.isFinite(speed) ||
      speed <= 0)
  )
    return null;
  return {
    id,
    kind,
    piece,
    moves,
    originMm: [ox, oy, oz],
    axis: [ax, ay, az],
    range: [low, high],
    speed: typeof speed === "number" && Number.isFinite(speed) && speed > 0 ? speed : null,
    drive: typeof drive === "string" && drive !== "" ? drive : null,
    needs: typeof needs === "number" && Number.isFinite(needs) ? needs : null,
    effort: typeof effort === "number" && Number.isFinite(effort) && effort >= 0 ? effort : null,
    hold: typeof hold === "string" && hold.trim() !== "" ? hold : null,
    drivenBy: typeof drivenBy === "string" && drivenBy !== "" ? drivenBy : null,
    attachment: typeof attachment === "string" && attachment.trim() !== "" ? attachment : null,
    gearboxRatio:
      typeof gearboxRatio === "number" && Number.isFinite(gearboxRatio) && gearboxRatio > 0
        ? gearboxRatio
        : null,
    via: typeof via === "string" && via !== "" ? via : null,
    fullTurn: fullTurn === true,
    motion: typeof motion === "string" ? motion : null,
    work:
      isRecord(work) && typeof work.status === "string"
        ? { against: typeof work.against === "string" ? work.against : null, status: work.status }
        : null,
    friction: friction ?? null,
    damping: damping ?? null,
    ...(bearing ? { bearing } : {}),
    backlash: backlash ?? null,
    ...(gearInertia === undefined ? {} : { gearInertia }),
  };
}

const fields = [
  "radius_mm",
  "friction_coefficient",
  "radial_clearance_mm",
  "span_mm",
  "overhang_mm",
] as const;
type Bearing = Readonly<Record<(typeof fields)[number], number>>;
function isBearing(value: unknown): value is Bearing {
  if (!value || typeof value !== "object" || Object.keys(value).length !== fields.length)
    return false;
  const b = value as Bearing;
  return (
    fields.every((k) => Number.isFinite(b[k]) && b[k] >= 0) &&
    b.span_mm > 0 &&
    b.radius_mm > b.radial_clearance_mm
  );
}

export function readSurfaceFriction(value: unknown) {
  if (value === undefined) return 0.5;
  if (typeof value !== "number" || !Number.isFinite(value) || value < 0)
    throw new Error("Invalid surface friction");
  return value;
}

const isNonnegative = (value: unknown): value is number | null | undefined =>
  value === undefined ||
  value === null ||
  (typeof value === "number" && Number.isFinite(value) && value >= 0);

/** The joints in a model's `asset.extras`. A record that does not read as a joint is left out. */
export function readJoints(extras: unknown): Joint[] {
  if (!isRecord(extras) || !Array.isArray(extras.joints)) return [];
  return extras.joints.map(readJoint).filter((joint) => joint !== null);
}

/** Moved by hand and held where it is left, by a lock, a detent or a spring: it does not move by itself. */
export const heldInPlace = (joint: Joint): boolean =>
  joint.drive === null && joint.hold !== null && joint.hold.trim().toLowerCase() !== "free";

/** A hinge free to go all the way round, like a wheel on a plain motor: it has no ends to stop at. */
export const turnsFreely = (joint: Joint): boolean =>
  joint.kind === "hinge" && joint.range[1] - joint.range[0] >= 360;

export const clampToRange = (joint: Joint, position: number): number =>
  Number.isFinite(position) ? Math.min(joint.range[1], Math.max(joint.range[0], position)) : 0;

function motionOf(joint: Joint, position: number): Matrix4 {
  const axis = new Vector3(...joint.axis).normalize();
  if (joint.kind === "slide") {
    return new Matrix4().makeTranslation(axis.multiplyScalar(position));
  }
  const origin = new Vector3(...joint.originMm);
  return new Matrix4()
    .makeTranslation(origin)
    .multiply(new Matrix4().makeRotationAxis(axis, (position * Math.PI) / 180))
    .multiply(new Matrix4().makeTranslation(origin.negate()));
}

/**
 * Where each moving piece goes, in the design's frame, for the given joint positions. A joint is
 * written at rest, so one further down a chain (a hand on a moving arm) is moved first and then
 * carried by the joints above it. A joint above another always moves more pieces.
 */
export function jointMotions(
  joints: readonly Joint[],
  positions: ReadonlyMap<string, number>,
): Map<string, Matrix4> {
  const motions = new Map<string, Matrix4>();
  const outermostFirst = joints.toSorted((a, b) => b.moves.length - a.moves.length);
  for (const joint of outermostFirst) {
    const position = clampToRange(joint, positions.get(joint.id) ?? 0);
    if (position === 0) continue;
    const motion = motionOf(joint, position);
    for (const piece of joint.moves) {
      motions.set(piece, (motions.get(piece) ?? new Matrix4()).clone().multiply(motion));
    }
  }
  return motions;
}

/**
 * Rapier compares the sine of half a hinge's angle with its limits, so it cannot stop a hinge at
 * half a turn or beyond either way: a stop at 270 degrees holds it at 90.
 */
export const stopsWhereDesigned = (joint: Joint): boolean =>
  joint.kind !== "hinge" || turnsFreely(joint) || (joint.range[0] > -180 && joint.range[1] < 180);
