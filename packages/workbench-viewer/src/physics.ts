import { createSupply } from "./supply.ts";
import { createControllers, type ControlSample } from "./controller.ts";
import { readLoads } from "./simulationForces.ts";
import type * as Rapier from "@dimforge/rapier3d-compat";
import type { RodBody } from "./linkage.ts";
import { Box3, Matrix4, Quaternion, Vector2, Vector3 } from "three";

import { bearingTorque } from "./bearing.ts";
import { BACKLASH_VERSION, type Backlash, centered, takeUp } from "./backlash.ts";
import {
  closedConvex,
  contactFilter,
  linkageContacts,
  separatedAlongSlide,
} from "./contactFilter.ts";
import { driveEffort, LINEAR_DRIVE_VERSION } from "./drive.ts";
import {
  brakeCounts,
  freePairLoad,
  passiveEffectiveMass,
  hingeResponse,
  planarHinges,
  reduceFreeJoint,
} from "./effectiveMass.ts";
import type { Point } from "./entity.ts";
import type { mechanismNetwork } from "./mechanismNetwork.ts";
import { combineMassProperties, type MassProperties } from "./inertia.ts";
import {
  JOINT_RESISTANCE_VERSION,
  type JointResistance,
  coupledBrakes,
  resistanceEffort,
} from "./jointResistance.ts";
import {
  clampToRange,
  heldInPlace,
  type Joint,
  jointMotions,
  stopsWhereDesigned,
  turnsFreely,
} from "./joints.ts";
import protocol from "./protocol.json" with { type: "json" };
import { supportShares } from "./support.ts";

type RapierModule = typeof Rapier;

/** A joint and the pieces that ride on it alone, with the joint it hangs from (null: the ground). */
export interface MechanismJoint {
  readonly joint: Joint;
  readonly pieces: readonly string[];
  readonly parent: string | null;
}

/** The design as rigid bodies: the ground, which stays put, and one body per joint. */
export interface Mechanism {
  readonly ground: readonly string[];
  readonly joints: readonly MechanismJoint[];
}

/**
 * Which rigid body each piece is on: the deepest joint that moves it, or ground. A joint hangs from
 * the next joint out. A joint with no piece of its own is left out, and so is one held in place
 * with no drive, whose pieces then ride rigidly on what it is mounted to.
 */
export function mechanismOf(all: readonly Joint[], pieces: readonly string[]): Mechanism {
  const joints = all.filter((joint) => !heldInPlace(joint));
  const deepestFirst = joints.toSorted((a, b) => a.moves.length - b.moves.length);
  const ground: string[] = [];
  const carried = new Map<string, string[]>();
  for (const piece of pieces) {
    const owner = deepestFirst.find((joint) => joint.moves.includes(piece));
    if (!owner) ground.push(piece);
    else carried.set(owner.id, [...(carried.get(owner.id) ?? []), piece]);
  }
  const moving = deepestFirst.filter((joint) => carried.has(joint.id));
  const holds = (outer: Joint, inner: Joint) =>
    outer.moves.length > inner.moves.length &&
    inner.moves.every((piece) => outer.moves.includes(piece));
  return {
    ground,
    joints: joints
      .filter((joint) => carried.has(joint.id))
      .map((joint) => ({
        joint,
        pieces: carried.get(joint.id) ?? [],
        parent: moving.find((outer) => holds(outer, joint))?.id ?? null,
      })),
  };
}

/** A piece as physics sees it. */
export interface PhysicsPiece {
  readonly surfaceFriction?: number;
  readonly hardware?: readonly Float32Array[];
  /** Principal moments in kg m² and their orientation in the design frame at rest. */
  readonly collisionHulls?: readonly Float32Array[] | undefined;
  readonly inertia?: { readonly principal: Vector3; readonly frame: Quaternion } | null;
  readonly contact?: boolean;
  readonly supportId?: string | null;
  readonly id: string;
  /** Its triangles, three corners of x, y, z each, in the design's frame at rest, in millimetres. */
  readonly triangles: Float32Array;
  readonly massG: number | null;
  /** In the design's frame at rest. */
  readonly centerOfMassMm: Point | null;
}

export interface Simulation {
  readonly setGearDirection?: (direction: 1 | -1) => void;
  /** Output coordinates in SI. Effort is at the drive, before accelerating the gears. */
  readonly gearReading?: () => {
    position: number;
    rate: number;
    motorRate: number;
    effort: number;
    gap: number;
    engaged: boolean;
    stalled: boolean;
  };
  readonly substepsPerTick: number;
  readonly excludedContacts: readonly { a: string | null; b: string | null; overlap_mm: number }[];
  /** Instantaneous rigid-body energy in joules, with zero potential at the floor. */
  readonly energy: () => {
    /** Cumulative positive net work by prescribed forces and torques. */
    positiveExternalWorkJ: number;
    translationalJ: number;
    rotationalJ: number;
    gravitationalJ: number;
    totalJ: number;
  };
  /** Runs the world on by this much simulated time, in fixed steps. */
  readonly advance: (seconds: number) => void;
  /** How far each moving piece has moved from rest, in the design's frame, in millimetres. */
  readonly motions: () => Map<string, Matrix4>;
  /** Where a joint is now, in degrees or millimetres, or null when it is not simulated. */
  readonly position: (jointId: string) => number | null;
  /** Direct upward normal impulse on a loose payload in the latest solver step. */
  readonly supportedBy: (payloadId: string, supportId: string) => boolean;
  /** True once nothing can move again: no drive runs and every body is asleep. */
  readonly settled: () => boolean;
  readonly free: () => void;
}

let rapierLoad: Promise<RapierModule> | null = null;

/** Rapier and its WebAssembly, fetched and started the first time physics is played. */
export function loadRapier(): Promise<RapierModule> {
  rapierLoad ??= import("@dimforge/rapier3d-compat")
    .then(async (rapier) => {
      await rapier.init();
      return rapier;
    })
    .catch((error: unknown) => {
      // A failed load is not kept, so the next play tries again.
      rapierLoad = null;
      throw error;
    });
  return rapierLoad;
}

const MM = 0.001;
const RAD = Math.PI / 180;
const GRAVITY = protocol.gravity_m_s2;
export const STEP_S = 1 / protocol.step_hz;
const MAX_ADVANCE_S = protocol.max_steps / protocol.step_hz;
// Printed in PLA unless the design says otherwise: 1.24 g/cm³, in g/mm³.
const PLA_G_PER_MM3 = 1.24e-3;
const DEFAULT_SPEED = { hinge: 90, slide: 20 } as const;
/** Like the joint playback, a drive never makes a pass through its range quicker than this. */
const FASTEST_PASS_S = protocol.min_sweep_s;
/**
 * A drive the design gives no effort is strong but not unlimited, so a jam cannot fling pieces:
 * 20 N m (a large hobby servo is 1-3) or 500 N.
 */
const STRONG_EFFORT = { hinge: 20, slide: 500 } as const;
const { drive_stiffness_rad_s: DRIVE_STIFFNESS, free_damping_per_s: FREE_DAMPING } =
  protocol.controller;
const {
  overlap_m: OVERLAP_M,
  allowed_linear_error_m: ALLOWED_LINEAR_ERROR_M,
  chain_error_m: CHAIN_ERROR_M,
  chain_erp: CHAIN_ERP,
  chain_pgs_iterations: CHAIN_PGS,
  chain_substeps: CHAIN_SUBSTEPS,
  chain_min_hz: CHAIN_MIN_HZ,
  prediction_distance_m: PREDICTION_DISTANCE_M,
  solver_iterations: SOLVER_ITERATIONS,
} = protocol.numerics;

// Echo the actual implementation versions so drift from the protocol is detectable.
export const SOLVER_PARAMETERS = {
  gravity_m_s2: GRAVITY,
  min_sweep_s: FASTEST_PASS_S,
  ...protocol.controller,
  ...protocol.numerics,
  ...protocol.versions,
  linear_drive_version: LINEAR_DRIVE_VERSION,
  backlash_version: BACKLASH_VERSION,
  joint_resistance_version: JOINT_RESISTANCE_VERSION,
} as const;

export { stopsWhereDesigned } from "./joints.ts";

/** Mass in kg and centre of mass in metres, from the design's numbers or the piece's own volume. */
function massOf(piece: PhysicsPiece): { kg: number; center: Vector3 } {
  let grams = piece.massG;
  let center = piece.centerOfMassMm ? new Vector3(...piece.centerOfMassMm) : null;
  if (grams == null || !center) {
    // A vertex near the solid keeps tiny tetrahedra accurate far from world zero.
    const t = piece.triangles;
    const origin = new Vector3(t[0], t[1], t[2]);
    const a = new Vector3(),
      b = new Vector3(),
      c = new Vector3();
    const cross = new Vector3(),
      moment = new Vector3();
    let volume = 0;
    for (let i = 0; i + 8 < t.length; i += 9) {
      a.fromArray(t, i).sub(origin);
      b.fromArray(t, i + 3).sub(origin);
      c.fromArray(t, i + 6).sub(origin);
      const v = a.dot(cross.crossVectors(b, c)) / 6;
      volume += v;
      moment.addScaledVector(a.add(b).add(c), v / 4);
    }
    center ??= volume ? moment.divideScalar(volume).add(origin) : averageOf(t);
    // Preview assumes solid PLA, with a token gram for a mesh enclosing no volume.
    grams ??= volume ? Math.abs(volume) * PLA_G_PER_MM3 : 1;
  }
  const kg = grams / 1000;
  const solverMass = Math.fround(kg);
  if (
    !(solverMass > 0) ||
    !Number.isFinite(solverMass) ||
    !Number.isFinite(Math.fround(1 / solverMass))
  )
    throw new Error(`Invalid or unsupported mass on ${piece.id}`);
  return { kg, center: center.multiplyScalar(MM) };
}

function averageOf(t: Float32Array): Vector3 {
  const sum = new Vector3();
  for (let i = 0; i + 2 < t.length; i += 3) sum.add(new Vector3(t[i], t[i + 1], t[i + 2]));
  return t.length < 3 ? sum : sum.divideScalar(t.length / 3);
}

const toVector3 = ({ x, y, z }: Rapier.Vector) => new Vector3(x, y, z);
function inertiaAlong(body: Rapier.RigidBody, { x, y, z }: Rapier.Vector) {
  const m = body.effectiveAngularInertia();
  return (
    m.m11 * x * x +
    m.m22 * y * y +
    m.m33 * z * z +
    2 * (m.m12 * x * y + m.m13 * x * z + m.m23 * y * z)
  );
}
const toQuaternion = ({ x, y, z, w }: Rapier.Rotation) => new Quaternion(x, y, z, w);

function alignedBox(c: Rapier.Collider) {
  const { x, y, z } = c.rotation();
  return x === 0 && y === 0 && z === 0 && "halfExtents" in c.shape;
}

// At an edge Rapier can choose the end normal even when a transverse
// separating plane prevents penetration along the entire guide.
function grazingBoxes(moving: Rapier.Collider, fixed: Rapier.Collider, axis: Vector3) {
  if (!alignedBox(moving) || !alignedBox(fixed)) return false;
  const a = moving.translation(),
    b = fixed.translation();
  const half = toVector3(moving.halfExtents()).add(fixed.halfExtents());
  for (const k of ["x", "y", "z"] as const) {
    const eps = 2 ** -23 * (Math.abs(a[k]) + Math.abs(b[k]) + half[k]);
    if (axis[k] === 0 && Math.abs(Math.abs(b[k] - a[k]) - half[k]) <= eps) return true;
  }
  return false;
}

function slideHit(
  moving: Rapier.Collider,
  fixed: Rapier.Collider,
  direction: Vector3,
  distance: number,
  units: number,
) {
  if (alignedBox(moving) && alignedBox(fixed)) {
    // At touching faces Rapier's cast can return either no hit or a normal
    // parallel to the query. Boxes overlap only inside all three open slabs.
    const a = moving.translation(),
      b = fixed.translation();
    const half = toVector3(moving.halfExtents()).add(fixed.halfExtents());
    let entry = -Infinity,
      exit = Infinity;
    for (const k of ["x", "y", "z"] as const) {
      const v = direction[k],
        d = b[k] - a[k];
      const eps = 2 ** -23 * (Math.abs(a[k]) + Math.abs(b[k]) + half[k]);
      if (Math.abs(d) >= half[k] - eps && d * v <= 0) return null;
      if (!v) continue;
      const radius = Math.sign(v) * half[k];
      entry = Math.max(entry, (d - radius) / v);
      exit = Math.min(exit, (d + radius) / v);
    }
    // Within the initial overlap allowance, permit motion toward the nearer exit.
    return Math.abs(entry) < exit && entry <= distance ? Math.max(0, entry) : null;
  }
  let impact = moving.castCollider(direction, fixed, new Vector3(), distance, true);
  if (impact?.toi === 0) {
    // Verify entry from the clear side. Tangent motion or withdrawal may
    // still encounter another face later on the same mesh.
    const intersects = (sign: number) =>
      fixed.intersectsShape(
        moving.shape,
        toVector3(moving.translation()).addScaledVector(
          direction,
          sign * ALLOWED_LINEAR_ERROR_M * units,
        ),
        moving.rotation(),
      );
    if (intersects(-1) || !intersects(1))
      impact = moving.castCollider(direction, fixed, new Vector3(), distance, false);
  }
  if (!impact) return null;
  const normal = toVector3(impact.normal1).applyQuaternion(toQuaternion(moving.rotation()));
  if (normal.dot(direction) < 1e-5 || separatedAlongSlide(moving, fixed, direction, normal))
    return null;
  return impact.toi;
}

const corners = (count: number) => Uint32Array.from({ length: count }, (_, index) => index);

interface Link {
  readonly kind: Joint["kind"];
  readonly parent: Rapier.RigidBody;
  readonly child: Rapier.RigidBody;
  /** The joint's axis in the frame both bodies share at rest. */
  readonly axis: Vector3;
}

interface Loaded extends Link {
  readonly low: number;
  readonly high: number;
  /** The child body and everything that hangs from it: what moves on the joint. */
  readonly load: readonly Rapier.RigidBody[];
  readonly origin: Vector3;
  /** Null when the design gives neither friction nor damping. */
  readonly bearing?: Joint["bearing"];
  readonly carried: Loaded["load"];
  readonly resistance: JointResistance | null;
}

interface Driver extends Loaded {
  readonly id: string;
  readonly gearInertia: number;
  readonly command: (() => number) | null;
  setpoint: number;
  readonly gap: number;
  readonly unloadedSpeed: number;
  backlash: Backlash;
  readonly low: number;
  readonly span: number;
  readonly speed: number;
  readonly noLoadSpeed: number | null;
  readonly effort: number;
  readonly round: boolean;
  /** Where the target starts in its cycle: 0 to 1 going out, 1 to 2 coming back. */
  readonly cycle: number;
}

type XY = [number, number];

function floorFootprint(vertices: Float32Array, bottom: number, motion?: Matrix4) {
  const points: XY[] = [];
  const point = new Vector3();
  for (let i = 0; i < vertices.length; i += 3) {
    point.fromArray(vertices, i);
    if (motion) point.applyMatrix4(motion);
    if (point.z === bottom) points.push([point.x, point.y]);
  }
  return footprint(points);
}

function floorExtremes(vertices: Float32Array, bottom: number, motion?: Matrix4) {
  const boundary = floorFootprint(vertices, bottom, motion);
  if (boundary.length <= 4) return [];
  // Bound the number of extra colliders even on a finely tessellated cylinder.
  return boundary.length <= 16
    ? boundary
    : Array.from({ length: 16 }, (_, i) => boundary[Math.floor((i * boundary.length) / 16)]!);
}

function footprint(points: XY[]) {
  points.sort(([x, y], [u, v]) => x - u || y - v);
  const half = () => {
    const hull: XY[] = [];
    for (const p of points) {
      while (hull.length >= 2) {
        const a = hull[hull.length - 2]!,
          b = hull[hull.length - 1]!;
        if ((b[0] - a[0]) * (p[1] - a[1]) > (b[1] - a[1]) * (p[0] - a[0])) break;
        hull.pop();
      }
      hull.push(p);
    }
    hull.pop();
    return hull;
  };
  const lower = half();
  points.reverse();
  return lower.concat(half());
}

// A uniform sliding impulse can pass through the COM only if its centre
// of pressure lies inside the supporting polygon. Otherwise allow tipping.
function flatLanding(
  body: Rapier.RigidBody,
  contacts: XY[],
  height: number,
  mu: number,
  e: number,
) {
  const v = body.linvel();
  if (v.z >= 0 || contacts.length < 3 || !Number.isFinite(mu)) return false;
  const normal = -(1 + e) * v.z;
  const speed = Math.hypot(v.x, v.y);
  const fraction = speed ? Math.min(1, (mu * normal) / speed) : 0;
  const shift = (height * fraction) / normal;
  const x = shift * v.x,
    y = shift * v.y;
  const hull = footprint(contacts);
  if (
    hull.length < 3 ||
    !hull.every(([a, b], i) => {
      const [c, d] = hull[(i + 1) % hull.length]!;
      return (c - a) * (y - b) >= (d - b) * (x - a);
    })
  )
    return false;
  body.setLinvel({ x: v.x * (1 - fraction), y: v.y * (1 - fraction), z: -e * v.z }, true);
  return true;
}

// Cache rigid-body-local hull vertices once. The incoming edge may still
// be outside the floor manifold at the start of the impact step.
function floorApproach(
  rapier: RapierModule,
  base: Rapier.RigidBody,
  floorZ: number,
  resolution: number,
  hinged = false,
) {
  const points: { local: Vector3; friction: number }[] = [];
  const inverse = toQuaternion(base.rotation()).invert();
  const position = base.translation();
  for (let i = 0; i < base.numColliders(); i++) {
    const shape = base.collider(i);
    if (shape.isSensor()) continue;
    const origin = toVector3(shape.translation()).sub(position).applyQuaternion(inverse);
    const rotation = toQuaternion(shape.rotation()).premultiply(inverse);
    const friction = shape.friction();
    const add = (p: Vector3) =>
      points.push({ local: p.applyQuaternion(rotation).add(origin), friction });
    if (shape.shapeType() === rapier.ShapeType.Cuboid) {
      const r = shape.halfExtents();
      for (let k = 0; k < 8; k++)
        add(new Vector3(k & 1 ? r.x : -r.x, k & 2 ? r.y : -r.y, k & 4 ? r.z : -r.z));
    } else if (shape.shapeType() === rapier.ShapeType.ConvexPolyhedron) {
      const vertices = shape.vertices();
      for (let j = 0; j < vertices.length; j += 3) add(new Vector3().fromArray(vertices, j));
    }
  }
  const point = new Vector3();
  const minSpeed = Math.sqrt(2 * GRAVITY * resolution);
  const contacts: XY[] = [];
  const result = {
    reach: 0,
    hit: Infinity,
    gap: Infinity,
    flight: false,
    margin: resolution,
    rotating: false,
    contacts,
    friction: NaN,
  };
  return (dt: number, downwardAcceleration?: number) => {
    result.reach = 0;
    result.hit = Infinity;
    result.gap = Infinity;
    result.flight = downwardAcceleration !== undefined;
    result.margin = resolution;
    contacts.length = 0;
    const w = base.angvel();
    const vz = base.linvel().z;
    if (downwardAcceleration === undefined && !w.x && !w.y && -vz * dt <= resolution) return result;
    const origin = toVector3(base.translation());
    const rotation = toQuaternion(base.rotation());
    const center = base.worldCom();
    // The origin and the COM both round to float32. A fixed target depth
    // can leave a tall part hovering at the same representable position.
    result.rotating = Math.hypot(w.x, w.y) * Math.abs(center.z - floorZ) > minSpeed;
    const depth = Math.max(
      result.rotating ? 1e-6 : hinged ? 1e-7 : 1e-8,
      2 ** -22 * Math.max(Math.abs(center.z), Math.abs(origin.z)),
    );
    for (const { local, friction } of points) {
      point.copy(local).applyQuaternion(rotation).add(origin);
      const speed = vz + w.x * (point.y - center.y) - w.y * (point.x - center.x);
      const travel = -speed * dt;
      const distance = point.z - floorZ;
      if (downwardAcceleration === undefined) {
        if (travel > resolution && distance <= 2 * travel)
          result.reach = Math.max(result.reach, travel);
        continue;
      }
      result.gap = Math.min(result.gap, distance);
      // Guard the gap at the end of the approach step. The manifold is
      // cached there, before the next contact solve.
      if (speed < -minSpeed)
        result.margin = Math.min(result.margin, Math.max(0, (distance + (speed * STEP_S) / 8) / 2));
      if (distance <= 2e-6 && speed < -minSpeed) {
        result.friction = !contacts.length || result.friction === friction ? friction : NaN;
        contacts.push([point.x - center.x, point.y - center.y]);
      }
      if (distance <= 0) {
        // A departing surface can still be inside the rounding allowance.
        if (speed <= 0 || speed ** 2 <= 2 * GRAVITY * resolution) result.flight = false;
        if (speed < -minSpeed) {
          result.reach = Math.max(result.reach, travel);
          result.hit = 0;
        }
        continue;
      }
      // Ballistic normal travel with the instantaneous angular velocity.
      const gap = distance + depth;
      if (speed >= 0 && downwardAcceleration <= 0) continue;
      const discriminant = speed * speed + 2 * downwardAcceleration * gap;
      if (discriminant <= 0) continue;
      const closing = Math.sqrt(discriminant);
      const hit =
        speed > 0 ? (speed + closing) / downwardAcceleration : (2 * gap) / (closing - speed);
      // Keep the rocking support in the refined solve for the same physical
      // time at every sampling rate, before the manifold switches edges.
      if (
        hit <= 2 * (result.rotating ? STEP_S : dt) &&
        (result.rotating ? speed < -minSpeed : closing > minSpeed)
      ) {
        result.reach = Math.max(result.reach, closing * dt);
        result.hit = Math.min(result.hit, hit);
      }
    }
    return result;
  };
}

function localVertices(points: Float32Array, origin: Vector3) {
  return points.map((coordinate, i) => coordinate - origin.getComponent(i % 3));
}

export function hasDrivenChain(joints: readonly Joint[]) {
  return joints.some(
    (joint) =>
      joint.kind === "hinge" &&
      joint.drive !== null &&
      joints.some((other) => other !== joint && joint.moves.includes(other.piece)),
  );
}

// Rapier stores poses and contact points in float32. Keep a remote assembly
// within its own span of zero, without moving the caller's CAD geometry.
function localFrame(model: Parameters<typeof createSimulation>[1]) {
  const bounds = new Box3();
  for (const piece of model.pieces) bounds.union(new Box3().setFromArray(piece.triangles));
  const offset = bounds.getCenter(new Vector3());
  const span = bounds.getSize(new Vector3());
  for (let i = 0; i < 3; i++)
    if (Math.abs(offset.getComponent(i)) <= span.getComponent(i)) offset.setComponent(i, 0);
  // Keep the support plane at zero so resolving a tiny penetration does
  // not require subtracting two large world-space heights.
  if (!model.mounted && !bounds.isEmpty()) offset.z = bounds.min.z;
  if (!offset.lengthSq()) return { model, offset };
  const local = (point: Point): Point => new Vector3(...point).sub(offset).toArray();
  const vertices = (points: Float32Array) => localVertices(points, offset);
  const pieces = model.pieces.map((piece) => ({
    ...piece,
    triangles: vertices(piece.triangles),
    centerOfMassMm: piece.centerOfMassMm && local(piece.centerOfMassMm),
    collisionHulls: piece.collisionHulls?.map(vertices),
    ...(piece.hardware && { hardware: piece.hardware.map(vertices) }),
  }));
  const joints = model.joints.map((joint) => ({ ...joint, originMm: local(joint.originMm) }));
  return { model: { ...model, pieces, joints }, offset };
}

/**
 * Builds the world with every joint where it is shown now: SI units inside, the design's z up.
 * Bodies take their frame from the design at rest, so both sides of a joint share its anchor and
 * axis and the joint reads 0 at rest, the same as the design's ranges.
 */
export function createSimulation(
  rapier: RapierModule,
  model: {
    readonly joints: readonly Joint[];
    readonly pieces: readonly PhysicsPiece[];
    readonly positions: ReadonlyMap<string, number>;
    /** Held down, as the design says: what does not move on a joint stays put. Otherwise it stands free on the floor. */
    readonly mounted: boolean;
    /** Prescribed actuator sweeps belong to explicit engineering experiments only. */
    readonly benchSweep?: boolean;
    readonly inputs?: {
      readonly simulation_floor_restitution?: unknown;
      readonly simulation_forces?: unknown;
      readonly simulation_torques?: unknown;
      readonly simulation_controller?: unknown;
      readonly simulation_power?: unknown;
      readonly simulation_controllers?: unknown;
    };
    readonly onControlSample?: (sample: ControlSample) => void;
    /** A drive still draws power while holding the last target of a finished program. */
    readonly onPowerSample?: (
      joint: string,
      tick: number,
      power: NonNullable<ControlSample["power"]>,
    ) => void;
    readonly gearSeats?: readonly string[] | undefined;
    readonly network?: ReturnType<typeof mechanismNetwork>;
    readonly freeShaft?: { inertia: number; coupling: number } | undefined;
    /** A lift trial stops the drive target at the upper limit instead of reversing it. */
    readonly holdAtEnd?: boolean;
    /** Optional experimental position command in degrees or mm, sampled at each substep. */
    readonly command?: { readonly jointId: string; readonly target: () => number };
  },
  // Numerical experiments only. The viewer and lift worker use protocol defaults.
  resolution?: { readonly stepHz: 120 | 240 | 480 | 960; readonly solverIterations?: 4 | 8 | 16 },
): Simulation {
  const stepHz = resolution?.stepHz ?? protocol.step_hz;
  const iterations = resolution?.solverIterations ?? SOLVER_ITERATIONS;
  if (resolution && (![120, 240, 480, 960].includes(stepHz) || ![4, 8, 16].includes(iterations)))
    throw new Error("Unsupported simulation resolution");
  // At millimetre scales Rapier loses contact points near support edges.
  const coupled = hasDrivenChain(model.joints);
  const units =
    coupled ||
    model.joints.some((j) => j.kind === "slide" && !j.gearInertia) ||
    model.pieces.some((piece) => piece.contact)
      ? 10
      : 1;
  const world = new rapier.World({ x: 0, y: 0, z: -GRAVITY * units });
  try {
    const local = localFrame(model);
    return build(rapier, world, local.model, units, 1 / stepHz, iterations, coupled, local.offset);
  } catch (error) {
    world.free();
    throw error;
  }
}

function build(
  rapier: RapierModule,
  world: Rapier.World,
  model: Parameters<typeof createSimulation>[1],
  units: number,
  tickS: number,
  iterations: number,
  coupled: boolean,
  offsetMm: Vector3,
): Simulation {
  const mm = MM * units;
  const vertices = (t: Float32Array) => t.map((value) => value * mm);
  // The defaults suit metre-sized things; these parts are tens of millimetres.
  world.integrationParameters.allowedLinearError =
    (coupled ? CHAIN_ERROR_M : ALLOWED_LINEAR_ERROR_M) * units;
  // Penetration allowance lets a resting base accelerate sideways before
  // the floor supplies its normal reaction. Resolve support from tick one.
  if (!model.mounted && !coupled) {
    world.integrationParameters.allowedLinearError = protocol.numerics.free_base_error_m * units;
    world.integrationParameters.erp = protocol.numerics.free_base_erp;
  }
  const freeChain = coupled && !model.mounted;
  if (coupled) {
    world.integrationParameters.erp = CHAIN_ERP;
    // Rapier advances time in each outer iteration. On a recoiling chain,
    // refine the constraint solve without shrinking those float32 increments.
    world.integrationParameters.numInternalPgsIterations = freeChain ? iterations : CHAIN_PGS;
  }
  world.integrationParameters.predictionDistance = PREDICTION_DISTANCE_M * units;
  const smallSteps = freeChain ? protocol.numerics.free_chain_small_steps : iterations;
  world.integrationParameters.numSolverIterations = smallSteps;

  const rods = new Map(model.network?.linkages?.map((l) => [l.rod, l]));
  const mechanism = mechanismOf(
    model.joints,
    model.pieces.filter((piece) => !piece.contact && !rods.has(piece.id)).map((piece) => piece.id),
  );
  const pieces = new Map(model.pieces.map((piece) => [piece.id, piece]));
  const shown = jointMotions(model.joints, model.positions);
  const controls = createControllers(
    model,
    model.command || model.benchSweep ? undefined : model.inputs,
  );
  let subdivisions = 1;
  // Bound free-fall travel near impact to one tenth of the payload height.
  // An overlapping bounding box is only a potential support, never proof of contact.
  if (model.pieces.some((piece) => piece.contact)) {
    // In flight a passive brake learns about a new support one step after impact.
    if (model.joints.some((joint) => joint.friction)) subdivisions = Math.max(subdivisions, 2);
    // Limit how far a light tray could move under the brake's reaction
    // before the solver transfers the impulse to a heavy loose payload.
    if (model.mounted) {
      let looseMass: number | undefined;
      for (const { joint, pieces: carried, parent } of mechanism.joints) {
        if (parent || joint.kind !== "slide" || !joint.friction || !joint.axis[2]) continue;
        if (
          joint.drive &&
          (joint.gearInertia ||
            model.benchSweep ||
            model.command?.jointId === joint.id ||
            controls.has(joint.id))
        )
          continue;
        // Transfer the load through both constraints within one substep.
        world.integrationParameters.allowedLinearError = CHAIN_ERROR_M * units;
        looseMass ??= model.pieces.reduce((sum, p) => sum + (p.contact ? massOf(p).kg : 0), 0);
        const mass = carried.reduce((sum, id) => {
          const piece = pieces.get(id);
          return piece ? sum + massOf(piece).kg : sum;
        }, 0);
        if (!mass) continue;
        const acceleration =
          Math.min(joint.friction, GRAVITY * looseMass * Math.abs(joint.axis[2])) / mass;
        // Keep the default refinement in higher-rate convergence runs.
        const steps = Math.ceil(
          Math.max(tickS, STEP_S) * Math.sqrt(acceleration / (2 * ALLOWED_LINEAR_ERROR_M)),
        );
        subdivisions = Math.max(subdivisions, Math.min(32, steps));
        // At the substep cap, spend the remaining solver budget on contact convergence.
        world.integrationParameters.numInternalPgsIterations = Math.max(
          world.integrationParameters.numInternalPgsIterations,
          steps > 32 ? SOLVER_ITERATIONS : CHAIN_PGS,
        );
      }
    }
    const boxes = model.pieces.map((piece) => new Box3().setFromArray(piece.triangles));
    const floor = boxes.reduce((min, box) => Math.min(min, box.min.z), Infinity);
    for (const [i, piece] of model.pieces.entries()) {
      const pose = shown.get(piece.id);
      if (pose) boxes[i]!.applyMatrix4(pose);
    }
    for (const [i, piece] of model.pieces.entries()) {
      if (!piece.contact) continue;
      const { min, max } = boxes[i]!;
      let support = floor;
      for (const [j, box] of boxes.entries()) {
        if (
          box === boxes[i] ||
          box.min.z >= min.z ||
          box.min.x >= max.x ||
          box.max.x <= min.x ||
          box.min.y >= max.y ||
          box.max.y <= min.y
        )
          continue;
        // Thin, stacked loose pieces can lose a whole contact face before
        // the reaction reaches the base. Iterate through the stack before
        // advancing positions again.
        // Powered chains already refine time and vary this count independently.
        if (!model.mounted && !freeChain && model.pieces[j]?.contact) {
          world.integrationParameters.numInternalPgsIterations = Math.max(
            world.integrationParameters.numInternalPgsIterations,
            SOLVER_ITERATIONS,
          );
        }
        support = Math.max(support, box.max.z);
      }
      if (support >= min.z || max.z <= min.z) continue;
      const speed = Math.sqrt(2 * GRAVITY * (min.z - support) * MM);
      subdivisions = Math.max(
        subdivisions,
        Math.min(32, Math.ceil((10 * speed * tickS) / ((max.z - min.z) * MM))),
      );
    }
  }
  let hasSlide = false;
  for (const { joint } of mechanism.joints) {
    if (joint.kind !== "slide") continue;
    if (!joint.gearInertia) {
      hasSlide = true;
      // Coarse free-recoil estimates can cap the motor below floor breakaway
      // force. Use the mounted refinement to resolve the contact response
      // while keeping convergence runs at distinct integration rates.
      const driven =
        joint.drive &&
        (model.benchSweep || model.command?.jointId === joint.id || controls.has(joint.id));
      if (model.mounted || driven)
        subdivisions = Math.max(subdivisions, protocol.numerics.slide_substeps);
      if (model.mounted && mechanism.joints.some(({ parent }) => parent === joint.id))
        subdivisions = Math.max(subdivisions, Math.ceil(CHAIN_MIN_HZ * tickS));
    }
    // Limit powered travel to half the moving collider's projected width.
    if (!joint.drive) continue;
    const axis = new Vector3(...joint.axis).normalize();
    const slidePose = shown.get(joint.piece);
    if (slidePose) axis.transformDirection(slidePose);
    const travel =
      tickS *
      Math.min(
        joint.speed ?? DEFAULT_SPEED.slide,
        joint.gearInertia ? Infinity : (joint.range[1] - joint.range[0]) / FASTEST_PASS_S,
      );
    for (const id of joint.moves) {
      const piece = pieces.get(id);
      if (!piece || piece.contact) continue;
      const t = piece.triangles;
      // A locked descendant can present a different face to the direction of travel.
      const pose = shown.get(id);
      const { x, y, z } = pose ? axis.clone().transformDirection(pose.clone().invert()) : axis;
      let min = Infinity,
        max = -Infinity;
      for (let i = 0; i < t.length; i += 3) {
        const p = (t[i] ?? 0) * x + (t[i + 1] ?? 0) * y + (t[i + 2] ?? 0) * z;
        min = Math.min(min, p);
        max = Math.max(max, p);
      }
      if (max > min)
        subdivisions = Math.max(subdivisions, Math.min(32, Math.ceil((2 * travel) / (max - min))));
    }
  }
  const useBoxProxy = hasSlide || subdivisions > 1;
  if (
    !model.mounted &&
    model.joints.length === 1 &&
    model.joints.some((j) => j.kind === "hinge" && (j.friction || j.damping))
  ) {
    // Resolve both the floor friction and hinge reaction within a brake update.
    world.integrationParameters.numInternalPgsIterations = CHAIN_PGS;
    subdivisions = Math.max(subdivisions, Math.ceil(480 * tickS));
  }
  // A shoulder can accelerate much faster than its rigid-load estimate
  // when a downstream joint swings. Recompute feedback within the tick.
  if (coupled) {
    // The refinement trial must at least double the primary integration rate.
    // A finer diagnostic grid can meet that rate with fewer steps per tick.
    const minimum = freeChain ? protocol.numerics.free_chain_min_hz : CHAIN_MIN_HZ;
    const primary = Math.max(CHAIN_SUBSTEPS, Math.ceil(minimum * STEP_S));
    const minHz = tickS < STEP_S ? (2 * primary) / STEP_S : minimum;
    subdivisions = Math.max(subdivisions, CHAIN_SUBSTEPS, Math.ceil(minHz * tickS));
  }
  // Resolve light shaft impacts and free-base recoil within a motor update.
  if (
    model.joints.some(
      (j) =>
        j.gearInertia ||
        (!model.mounted &&
          j.kind === "hinge" &&
          j.drive !== null &&
          (model.benchSweep || model.command?.jointId === j.id || controls.has(j.id))),
    )
  )
    subdivisions = Math.max(subdivisions, Math.ceil(960 * tickS));
  if (model.network)
    subdivisions = Math.max(subdivisions, Math.ceil(model.network.minimumHz * tickS));
  const nominalStepS = tickS / subdivisions;
  let stepS = nominalStepS;
  world.timestep = stepS;
  // Rapier folds angular limits outside ±pi. Use the middle of a wide
  // swing as solver zero. Descendants inherit the same change of frame.
  const midpoints = new Map<string, number>();
  for (const { joint } of mechanism.joints) {
    if (!stopsWhereDesigned(joint)) {
      midpoints.set(joint.id, (joint.range[0] + joint.range[1]) / 2);
    }
  }
  // A lock fixes a piece in its selected pose relative to its carrier.
  // Two pieces on one rigid body can therefore have different local frames.
  const offsets = new Map(midpoints);
  for (const joint of model.joints) {
    if (heldInPlace(joint)) offsets.set(joint.id, model.positions.get(joint.id) ?? 0);
  }
  const reference = offsets.size ? jointMotions(model.joints, offsets) : null;
  const frames = new Map<string, Matrix4>();
  reference?.forEach((frame, id) => {
    frames.set(
      id,
      frame.clone().setPosition(new Vector3().setFromMatrixPosition(frame).multiplyScalar(mm)),
    );
  });
  const zeroAngles = new Map<Rapier.RigidBody, number>();
  const colliderFrames = new Map<number, Matrix4>();
  const attach = (desc: Rapier.ColliderDesc, body: Rapier.RigidBody, id: string) => {
    const frame = frames.get(id);
    if (frame) {
      const p = toVector3(desc.translation).applyMatrix4(frame);
      desc.setTranslation(p.x, p.y, p.z);
      desc.setRotation(
        new Quaternion().setFromRotationMatrix(frame).multiply(toQuaternion(desc.rotation)),
      );
    }
    const collider = world.createCollider(desc, body);
    if (frame) colliderFrames.set(collider.handle, frame);
    return collider;
  };

  const owner = new Map<number, Rapier.RigidBody>();
  const colliders = new Map<string, Rapier.Collider[]>();
  // The floor is the design's lowest point at rest, as the build's stand check takes it.
  let floorMm = Infinity;
  let baseBottomMm = Infinity;
  const initialBottom = new Map<string, number>();
  for (const piece of model.pieces) {
    let bottom = Infinity;
    for (let i = 2; i < piece.triangles.length; i += 3)
      bottom = Math.min(bottom, piece.triangles[i] ?? Infinity);
    floorMm = Math.min(floorMm, bottom);
    initialBottom.set(piece.id, bottom);
    if (mechanism.ground.includes(piece.id) && !shown.has(piece.id))
      baseBottomMm = Math.min(baseBottomMm, bottom);
  }
  if (shown.size) {
    const point = new Vector3();
    for (const piece of model.pieces) {
      const motion = shown.get(piece.id);
      if (!motion) continue;
      let bottom = Infinity;
      for (let i = 0; i < piece.triangles.length; i += 3) {
        bottom = Math.min(bottom, point.fromArray(piece.triangles, i).applyMatrix4(motion).z);
        if (bottom < floorMm - OVERLAP_M / MM)
          throw new Error("Initial pose penetrates the floor: " + piece.id);
      }
      if (mechanism.ground.includes(piece.id)) baseBottomMm = Math.min(baseBottomMm, bottom);
      initialBottom.set(piece.id, bottom);
    }
  }
  const restitution = model.inputs?.simulation_floor_restitution ?? 0;
  if (typeof restitution !== "number" || !(restitution >= 0 && restitution <= 1))
    throw new Error("Invalid simulation_floor_restitution, expected a number from 0 to 1");
  if (
    restitution &&
    (model.mounted ||
      !mechanism.ground.length ||
      model.joints.length > 1 ||
      model.joints.some(
        (j) => j.kind !== "hinge" || j.drive || j.bearing || j.gearInertia || heldInPlace(j),
      ) ||
      model.pieces.some((p) => p.contact))
  )
    throw new Error(
      "Floor restitution requires a free rigid assembly with at most one passive hinge and no loose pieces",
    );
  const floor = world.createRigidBody(rapier.RigidBodyDesc.fixed());
  if (Number.isFinite(floorMm)) {
    // Large floor boxes can produce spurious impulses against millimetre-scale hulls.
    const collider = world.createCollider(
      new rapier.ColliderDesc(new rapier.HalfSpace({ x: 0, y: 0, z: 1 })).setTranslation(
        0,
        0,
        floorMm * mm,
      ),
      floor,
    );
    if (restitution) {
      collider.setRestitutionCombineRule(rapier.CoefficientCombineRule.Max);
      world.integrationParameters.allowedLinearError = 2e-6;
    }
    owner.set(collider.handle, floor);
  }

  // Hull triangulation of a flat rail can depend on point order. All eight
  // bounding corners prove the convex envelope is exactly a cuboid.
  function boxProxy(points: Float32Array) {
    const box = new Box3().setFromArray(points);
    const half = box.getSize(new Vector3()).multiplyScalar(mm / 2);
    if (Math.min(half.x, half.y, half.z) <= 0) return null;
    const corner = new Vector3();
    let mask = 0;
    for (let i = 0; i < points.length; i += 3) {
      corner.fromArray(points, i);
      if (
        (corner.x === box.min.x || corner.x === box.max.x) &&
        (corner.y === box.min.y || corner.y === box.max.y) &&
        (corner.z === box.min.z || corner.z === box.max.z)
      ) {
        const index =
          Number(corner.x === box.max.x) +
          2 * Number(corner.y === box.max.y) +
          4 * Number(corner.z === box.max.z);
        mask |= 1 << index;
      }
    }
    if (mask !== 255) return null;
    const c = box.getCenter(new Vector3()).multiplyScalar(mm);
    return rapier.ColliderDesc.cuboid(half.x, half.y, half.z).setTranslation(c.x, c.y, c.z);
  }

  // Hardware mass and inertia are already in the parent CAD tensor.
  const fittings = (piece: PhysicsPiece, body: Rapier.RigidBody) =>
    (piece.hardware ?? []).map((points) => {
      const hull = rapier.ColliderDesc.convexHull(vertices(points));
      if (!hull) throw new Error("Hardware needs a solid hull");
      const collider = attach(hull.setDensity(0), body, piece.id);
      if (piece.surfaceFriction !== undefined) collider.setFriction(piece.surfaceFriction);
      owner.set(collider.handle, body);
      return collider;
    });

  const addPieces = (body: Rapier.RigidBody, carried: readonly string[]) => {
    const masses: MassProperties[] = [];
    for (const id of carried) {
      const piece = pieces.get(id);
      if (!piece) continue;
      const { kg, center } = massOf(piece);
      if (piece.collisionHulls && !piece.collisionHulls.length)
        throw new Error("Empty collision hulls");
      const shapes = (piece.collisionHulls ?? [piece.triangles]).map((points) => {
        const hull =
          (piece.collisionHulls || useBoxProxy ? boxProxy(points) : null) ??
          rapier.ColliderDesc.convexHull(vertices(points));
        if (!hull && (piece.contact || piece.collisionHulls))
          throw new Error("Collision part needs a solid hull");
        return hull;
      });
      const hull = shapes[0];
      // Older preview models lack CAD moments. Keep their hull estimate local to preview.
      const inertia =
        piece.inertia ?? (hull ? inertiaOf(rapier, world, piece.triangles, kg) : null);
      const principal = inertia ? toVector3(inertia.principal) : new Vector3().setScalar(kg * 1e-6);
      const frame = inertia ? toQuaternion(inertia.frame) : new Quaternion();
      center.multiplyScalar(units);
      principal.multiplyScalar(units ** 2);
      const desc = hull ?? rapier.ColliderDesc.ball(mm).setSensor(true);
      if (carried.length === 1) {
        desc.setMassProperties(kg, center.sub(toVector3(desc.translation)), principal, frame);
      } else {
        const pose = frames.get(id);
        if (pose) {
          center.applyMatrix4(pose);
          frame.premultiply(new Quaternion().setFromRotationMatrix(pose));
        }
        masses.push({ kg, center, principal, frame });
        desc.setDensity(0);
      }
      colliders.set(
        id,
        shapes
          .map((shape, i) => {
            const collider = attach(i === 0 ? desc : shape!.setDensity(0), body, id);
            if (piece.surfaceFriction !== undefined) collider.setFriction(piece.surfaceFriction);
            owner.set(collider.handle, body);
            return collider;
          })
          .concat(fittings(piece, body)),
      );
    }
    // Rapier 0.12 adds spurious axial inertia when combining offset colliders.
    // Give it a single mass tensor, independent of the collision decomposition.
    if (body.isDynamic() && masses.length) {
      const { kg, center, principal, frame } = combineMassProperties(masses);
      body.setAdditionalMassProperties(kg, center, principal, frame, false);
      body.recomputeMassPropertiesFromColliders();
    }
  };

  // What no joint moves is one body: held still when mounted, else free to tip, slide and fall.
  const ground = world.createRigidBody(
    model.mounted || mechanism.ground.length === 0
      ? rapier.RigidBodyDesc.fixed()
      : rapier.RigidBodyDesc.dynamic(),
  );
  if (model.mounted) {
    for (const id of mechanism.ground) {
      const piece = pieces.get(id);
      if (piece?.collisionHulls) {
        addPieces(ground, [id]);
        continue;
      }
      const t = piece?.triangles;
      if (!t || t.length < 9) continue;
      const mesh = vertices(t);
      // A triangle shell misses a fully embedded payload or posed joint, even at rest.
      const solid = closedConvex(t)
        ? ((useBoxProxy ? boxProxy(t) : null) ?? rapier.ColliderDesc.convexHull(mesh))
        : null;
      const collider = attach(
        solid ?? rapier.ColliderDesc.trimesh(mesh, corners(t.length / 3)),
        ground,
        id,
      );
      const friction = piece.surfaceFriction;
      if (friction !== undefined) collider.setFriction(friction);
      owner.set(collider.handle, ground);
      colliders.set(id, [collider, ...fittings(piece, ground)]);
    }
  } else {
    addPieces(ground, mechanism.ground);
  }

  const bodies = new Map<string, Rapier.RigidBody>();
  const loose = new Map<string, Rapier.RigidBody>();
  const bodyAtPose = (id: string) => {
    const position = new Vector3();
    const rotation = new Quaternion();
    const frame = reference?.get(id);
    const pose = shown.get(id);
    if (frame) {
      (pose?.clone() ?? new Matrix4())
        .multiply(frame.clone().invert())
        .decompose(position, rotation, new Vector3());
    } else pose?.decompose(position, rotation, new Vector3());
    const body = world.createRigidBody(
      rapier.RigidBodyDesc.dynamic()
        .setCcdEnabled(true)
        .setTranslation(position.x * mm, position.y * mm, position.z * mm)
        .setRotation(rotation),
    );
    return body;
  };
  const rodBodies = new Map<string, Rapier.RigidBody>();
  const rodPorts = new Map<string, RodBody>();
  for (const [id, l] of rods) {
    const body = bodyAtPose(id);
    rodBodies.set(id, body);
    addPieces(body, [id]);
    const axis = new Vector3(0, 0, 1);
    const anchor = new Vector3(...l.crank_pin_mm).sub(offsetMm).multiplyScalar(mm);
    const center = pieces.get(id)!.centerOfMassMm!;
    rodPorts.set(id, {
      center: new Vector2(center[0] + offsetMm.x, center[1] + offsetMm.y),
      kg: pieces.get(id)!.massG! / 1000,
      iz: inertiaAlong(body, axis) / units ** 2,
      align(pin, rotation, velocity, spin) {
        const turn = new Quaternion().setFromAxisAngle(axis, rotation);
        const at = new Vector3((pin.x - offsetMm.x) * mm, (pin.y - offsetMm.y) * mm, anchor.z);
        body.setRotation(turn, false);
        body.setTranslation(at.sub(anchor.clone().applyQuaternion(turn)), false);
        body.setLinvel({ x: velocity.x * mm, y: velocity.y * mm, z: 0 }, false);
        body.setAngvel({ x: 0, y: 0, z: spin }, false);
      },
    });
  }
  for (const piece of model.pieces) {
    if (!piece.contact) continue;
    const body = bodyAtPose(piece.id);
    loose.set(piece.id, body);
    addPieces(body, [piece.id]);
  }
  for (const { joint, pieces: carried } of mechanism.joints) {
    const body = bodyAtPose(joint.piece);
    bodies.set(joint.id, body);
    addPieces(body, carried);
  }

  const bodyOf = (id: string | null) => (id === null ? ground : (bodies.get(id) ?? ground));
  const below = (id: string): string[] => [
    id,
    ...mechanism.joints
      .filter((other) => other.parent === id)
      .flatMap((other) => below(other.joint.id)),
  ];
  const freeTips: Loaded[] = [];
  const elbowStops: {
    link: Loaded;
    unit: Rapier.UnitImpulseJoint;
    impact: boolean;
    powered: boolean;
  }[] = [];
  const supply = createSupply(
    model.command || model.benchSweep ? undefined : model.inputs?.simulation_power,
    controls,
  );

  const contacts = new Set<string>();
  const controlSteps = Math.round(1 / (60 * nominalStepS));
  const drivers: Driver[] = [];
  const resisted: Loaded[] = [];
  const passive: Loaded[] = [];
  const links = new Map<string, Loaded>();
  for (const { joint, parent: parentId } of mechanism.joints) {
    const child = bodyOf(joint.id);
    const parent = bodyOf(parentId);
    const scale = joint.kind === "hinge" ? RAD : MM;
    const origin = new Vector3(...joint.originMm).multiplyScalar(mm);
    const axis = new Vector3(...joint.axis).normalize();
    // The moving piece inherits every lock above this axis. Its own
    // mid-travel rotation leaves the hinge line invariant.
    const parentFrame = frames.get(joint.piece);
    if (parentFrame) {
      origin.applyMatrix4(parentFrame);
      axis.transformDirection(parentFrame);
    }
    const data =
      joint.kind === "hinge"
        ? rapier.JointData.revolute(origin, origin, axis)
        : rapier.JointData.prismatic(origin, origin, axis);
    const unit = world.createImpulseJoint(data, parent, child, true) as Rapier.UnitImpulseJoint;
    unit.setContactsEnabled(true);
    const round = turnsFreely(joint);
    const limitScale = joint.kind === "hinge" ? RAD : mm;
    const middle = midpoints.get(joint.id) ?? 0;
    if (middle) zeroAngles.set(child, middle * RAD);
    if (!round)
      unit.setLimits(
        (joint.range[0] - middle) * limitScale,
        (joint.range[1] - middle) * limitScale,
      );

    // Friction is N mm for a hinge, N for a slide; damping per rad/s or per mm/s.
    const resistance =
      joint.friction === null && joint.damping === null && !joint.bearing
        ? null
        : {
            friction: (joint.friction ?? 0) * (joint.kind === "hinge" ? MM : 1),
            damping: (joint.damping ?? 0) * (joint.kind === "hinge" ? MM : 1 / MM),
          };
    const carried = below(joint.id).map(bodyOf);
    const loaded = {
      low: round ? -Infinity : joint.range[0] * scale,
      high: round ? Infinity : joint.range[1] * scale,
      kind: joint.kind,
      parent,
      child,
      axis,
      load: carried,
      carried,
      bearing: joint.bearing,
      origin,
      resistance,
    };
    links.set(joint.id, loaded);
    if (model.network) {
      if (parent !== ground || !parent.isFixed())
        throw new Error("Network outputs need a fixed parent");
      continue;
    }
    const span = (joint.range[1] - joint.range[0]) * scale;
    const command = model.command?.jointId === joint.id ? model.command : controls.get(joint.id);
    if (
      joint.drive === null ||
      !(span > 0) ||
      (!model.benchSweep && !command && !joint.gearInertia)
    ) {
      if (span > 0 && loaded.load.length === 1) {
        freeTips.push(loaded);
        if (!round && joint.kind === "hinge" && parent !== ground)
          elbowStops.push({ link: loaded, unit, impact: false, powered: false });
      }
      // A design that states its resistance gets that, not the stand-in damping.
      passive.push(loaded);
      if (resistance) {
        // Independent descendants can fall without loading their parent.
        if (joint.bearing?.friction_coefficient || resistance.friction || resistance.damping)
          resisted.push({ ...loaded, load: [child] });
        continue;
      }
      unit.configureMotorModel(rapier.MotorModel.AccelerationBased);
      unit.configureMotorVelocity(0, FREE_DAMPING);
      continue;
    }
    const speed = (joint.speed ?? DEFAULT_SPEED[joint.kind]) * scale;

    drivers.push({
      id: joint.id,
      gearInertia: joint.gearInertia ?? 0,
      command: command ? () => command.target() * scale : null,
      setpoint: (model.positions.get(joint.id) ?? 0) * scale,
      ...loaded,
      gap: (joint.backlash ?? 0) * scale,
      unloadedSpeed: speed,
      backlash: centered,
      low: joint.range[0] * scale,
      span,
      speed: Math.min(speed, span / FASTEST_PASS_S),
      noLoadSpeed: joint.speed === null || joint.effort === null ? null : speed,
      // Effort is N mm for a hinge, N for a slide.
      effort:
        joint.effort === null
          ? STRONG_EFFORT[joint.kind]
          : joint.effort * (joint.kind === "hinge" ? MM : 1),
      round,
      cycle:
        (clampToRange(joint, model.positions.get(joint.id) ?? 0) * scale - joint.range[0] * scale) /
        span,
    });
  }

  // A mounted chain of prismatic guides cannot rotate or recoil along a
  // direction perpendicular to every guide. Use fixed-axis braking there.
  const guided = new Set<Loaded>();
  const byChild = new Map(Array.from(links.values(), (link) => [link.child, link]));
  const initiallySupported = new Set(
    mechanism.joints
      .filter(({ pieces }) => pieces.some((id) => initialBottom.get(id) === floorMm))
      .map(({ joint }) => bodyOf(joint.id)),
  );
  if (baseBottomMm === floorMm) initiallySupported.add(ground);
  const supportedBodies = new Set<Rapier.RigidBody>();
  let airborne = false;
  // A moving parent must receive the opposite impulse. Leave that coupled
  // impact to Rapier so a one-sided correction cannot prop up a tipping base.
  const hingeStops = mechanism.joints.flatMap(({ joint }) => {
    const link = links.get(joint.id)!;
    if (joint.kind !== "hinge" || turnsFreely(joint) || !link.parent.isFixed()) return [];
    return [{ link, low: joint.range[0] * RAD, high: joint.range[1] * RAD, projected: false }];
  });
  for (const link of resisted) {
    let body = link.parent;
    while (body !== ground) {
      const guide = byChild.get(body);
      if (
        !guide ||
        guide.kind !== "slide" ||
        (link.kind === "slide" && Math.abs(guide.axis.dot(link.axis)) > 1e-10)
      )
        break;
      body = guide.parent;
    }
    if (body === ground && ground.isFixed()) guided.add(link);
  }

  const gearDrivers = drivers.filter((d) => d.gearInertia > 0);
  if (gearDrivers.length > 1) throw new Error("Only one gear output is supported");
  const geared = gearDrivers[0];
  let gearPosition = geared?.setpoint ?? 0;
  let previousGearRate = 0;
  let gearDirection: 1 | -1 | 0 = model.benchSweep ? 1 : 0;
  let gearEffort = 0;
  let shaftRate = 0;
  const shaft = model.freeShaft ?? { inertia: geared?.gearInertia ?? 0, coupling: 0 };
  const passiveGear = (driver: Driver) =>
    driver === geared && !driver.command && !gearDirection && driver.gap > 0;
  // Float32 limit corrections can leave a stationary output on either side
  // of the stop, even with a residual velocity of the opposite sign.
  const settledAtLimit = (driver: Driver, at: number, rate: number, effort: number) => {
    if (driver.round || !effort) return false;
    const stop = effort > 0 ? driver.low + driver.span : driver.low;
    const precision = 4 * 2 ** -23 * Math.max(Math.abs(stop), driver.span);
    return Math.abs(at - stop) <= precision && Math.abs(rate) * stepS <= precision;
  };
  const looseBodies = new Set(loose.values());
  const output = model.joints.find((j) => j.gearInertia);
  const seat =
    model.gearSeats && output
      ? {
          gear: model.gearSeats.flatMap((piece) => colliders.get(piece) ?? []),
          driven: (model.gearSeats.length > 1 ? output.moves : [output.piece]).flatMap(
            (piece) => colliders.get(piece) ?? [],
          ),
        }
      : undefined;
  const { hooks, events, excluded, ignoredPair } = contactFilter(
    rapier,
    world,
    owner,
    looseBodies,
    OVERLAP_M * units,
    colliderFrames,
    seat
      ? [seat]
      : model.network?.outputs.map((o) => ({
          gear: o.seats.flatMap((piece) => colliders.get(piece) ?? []),
          driven: model.joints
            .find((j) => j.id === o.joint)!
            .moves.flatMap((piece) => colliders.get(piece) ?? []),
        })),
    (a, b, bodyA, bodyB) => {
      if (bodyA !== ground && bodyB !== ground) return false;
      const slide = byChild.get(bodyA === ground ? bodyB : bodyA);
      return (
        slide?.kind === "slide" &&
        slide.parent === ground &&
        ground.isFixed() &&
        slide.child !== geared?.child &&
        grazingBoxes(a, b, slide.axis)
      );
    },
  );
  // Rapier can truncate an n-gon's floor manifold to four consecutive vertices,
  // leaving an entire side unsupported. Retain actual boundary contacts on the
  // floor only, without changing the CAD mass or collisions with moving parts.
  if (ground.isDynamic() && baseBottomMm === floorMm) {
    const contacts = mechanism.ground.flatMap((id) => {
      const piece = pieces.get(id)!;
      return (piece.collisionHulls ?? [piece.triangles]).flatMap((points) =>
        floorExtremes(points, floorMm, shown.get(id)).map(([x, y]) => ({
          x,
          y,
          friction: piece.surfaceFriction,
        })),
      );
    });
    if (contacts.length) {
      // Group one contains solids, group two contains supplemental contacts.
      world.forEachCollider((c) => c.setCollisionGroups(0x00010001));
      floor.collider(0).setCollisionGroups(0x00030003);
      for (const { x, y, friction } of contacts) {
        const point = rapier.ColliderDesc.ball(0)
          .setDensity(0)
          .setTranslation(x * mm, y * mm, floorMm * mm)
          .setCollisionGroups(0x00020002);
        if (friction !== undefined) point.setFriction(friction);
        world.createCollider(point, ground);
      }
    }
  }
  const names = new Map(
    Array.from(colliders).flatMap(([id, group]) => group.map((c) => [c.handle, id] as const)),
  );
  const excludedContacts = excluded.map(({ a, b, depth }) => ({
    a: names.get(a) ?? null,
    b: names.get(b) ?? null,
    overlap_mm: depth / mm,
  }));

  /** Where a joint is, from its two bodies: radians or metres, and how fast it is moving. */
  const measure = (driver: Link) => {
    const parentTurn = toQuaternion(driver.parent.rotation());
    const parentAt = toVector3(driver.parent.translation());
    const axis = driver.axis.clone().applyQuaternion(parentTurn);
    const parentSpin = toVector3(driver.parent.angvel());
    const childSpin = toVector3(driver.child.angvel());
    if (driver.kind === "hinge") {
      const turn = parentTurn.clone().invert().multiply(toQuaternion(driver.child.rotation()));
      const along = new Vector3(turn.x, turn.y, turn.z).dot(driver.axis);
      const at = 2 * Math.atan2(along, turn.w);
      return {
        at:
          (at > Math.PI ? at - 2 * Math.PI : at <= -Math.PI ? at + 2 * Math.PI : at) +
          (zeroAngles.get(driver.child) ?? 0),
        rate: childSpin.sub(parentSpin).dot(axis),
        axis,
      };
    }
    const childAt = toVector3(driver.child.translation());
    const offset = childAt.clone().sub(parentAt).applyQuaternion(parentTurn.clone().invert());
    const childCom = toVector3(driver.child.worldCom());
    const carried = toVector3(driver.parent.linvel()).add(
      parentSpin.cross(childCom.sub(toVector3(driver.parent.worldCom()))),
    );
    return {
      at: offset.dot(driver.axis) / units,
      rate: toVector3(driver.child.linvel()).sub(carried).dot(axis) / units,
      axis,
    };
  };

  const withBearing = (link: Loaded, axis: Vector3, base: JointResistance) => {
    const b = link.bearing;
    if (!b?.friction_coefficient) return base;
    // Quasi-static radial load. Axial thrust and dynamic reactions are excluded.
    let kg = link.carried.reduce((sum, body) => sum + body.mass(), 0);
    if (looseBodies.size)
      for (const [body, share] of supportShares(world, looseBodies, link.carried))
        kg += body.mass() * share;
    const radial = airborne ? 0 : kg * GRAVITY * Math.hypot(axis.x, axis.y);
    return {
      ...base,
      friction: base.friction + bearingTorque(b.radius_mm * MM, b.friction_coefficient, radial),
    };
  };
  // Keep the mobility bound continuous as a declared brake approaches zero.
  const counts = brakeCounts(passive.filter((link) => link.resistance));
  type SlideGroup = { link: Loaded; shared: { index: number; descendant: boolean }[] }[];
  const slideGroups: SlideGroup[] = [];
  const coupledSlides = new Set<Rapier.RigidBody>();
  for (const root of passive) {
    if (!ground.isFixed() || root.parent !== ground || root.carried.length < 2) continue;
    // A mounted pivot can carry direct slides. Deeper rotating chains need
    // additional velocity terms between overlapping translating subtrees.
    const group = [
      root,
      ...passive.filter(
        (link) =>
          link !== root &&
          link.kind === "slide" &&
          root.carried.includes(link.child) &&
          (root.kind === "slide" || link.parent === root.child),
      ),
    ];
    if (group.length !== root.carried.length || !group.some((link) => link.resistance)) continue;
    const rows = group.map((link) => {
      coupledSlides.add(link.child);
      const shared = group.flatMap((other, index) => {
        if (other === link) return [];
        if (link.carried.includes(other.child)) return [{ index, descendant: true }];
        if (other.carried.includes(link.child)) return [{ index, descendant: false }];
        return [];
      });
      return { link, shared };
    });
    slideGroups.push(rows);
  }
  const independent = resisted.filter((link) => !coupledSlides.has(link.child));
  const drivenBodies = new Set(
    [...drivers, ...resisted].flatMap(({ child, parent }) =>
      parent.isDynamic() ? [child, parent] : [child],
    ),
  );
  if (model.network) for (const body of bodies.values()) drivenBodies.add(body);
  const external = (
    model.benchSweep
      ? []
      : [
          ...readLoads(model.inputs?.simulation_forces, "force_n"),
          ...readLoads(model.inputs?.simulation_torques, "torque_n_mm"),
        ]
  ).map((load) => {
    const group = mechanism.joints.find((j) => j.pieces.includes(load.piece));
    const body = loose.get(load.piece) ?? (group ? bodyOf(group.joint.id) : ground);
    if (!pieces.has(load.piece) || !body.isDynamic())
      throw new Error("Load requires a movable body");
    drivenBodies.add(body);
    if (load.torque) load.vector.multiplyScalar(MM);
    const restPoint = load.torque
      ? null
      : (load.pointMm?.sub(offsetMm).multiplyScalar(mm) ??
        massOf(pieces.get(load.piece)!).center.multiplyScalar(units));
    const frame = frames.get(load.piece);
    if (frame && restPoint) restPoint.applyMatrix4(frame);
    const hinge = hingeStops.find(({ link }) => link.child === body);
    const guide = byChild.get(body);
    return {
      ...load,
      body,
      restPoint,
      point: new Vector3(),
      hinge,
      link:
        hinge?.link ??
        (restPoint && guide?.kind === "slide" && guide.parent.isFixed() ? guide : null),
      startAt: 0,
      startRate: 0,
      approachWorkError: 0,
      startPower: 0,
      active: new Vector3(),
      moment: new Vector3(),
    };
  });
  let positiveExternalWorkJ = 0;
  const sweptBodies = new Set<Rapier.RigidBody>();
  const powerOf = (load: (typeof external)[number]) =>
    (load.restPoint ? load.active.dot(toVector3(load.body.linvel())) / units : 0) +
    load.moment.dot(toVector3(load.body.angvel()));
  const recordWork = () => {
    const singleLoad = external.filter((load) => load.active.lengthSq() > 0).length === 1;
    let impacted = false;
    let startPower = 0,
      endPower = 0,
      work = 0;
    for (const load of external) {
      if (load.active.lengthSq() === 0) continue;
      const endWatts = powerOf(load);
      startPower += load.startPower;
      endPower += endWatts;
      if (load.link && !sweptBodies.has(load.body)) {
        const { at, axis, rate } = measure(load.link);
        const travel = at - load.startAt;
        const slide = load.link.kind === "slide";
        const axial = slide || !load.restPoint;
        const reconcile = slide || (singleLoad && axial);
        if (!reconcile) load.approachWorkError = 0;
        // Rapier may stop the joint inside a step without needing projection.
        // Monotone velocity would bound the travel by the two endpoint rates.
        const extent = slide ? Math.max(Math.abs(load.link.low), Math.abs(load.link.high)) : 1;
        const eps = 4 * 2 ** -23 * Math.max(extent, Math.abs(at), Math.abs(load.startAt));
        if (
          load.hinge?.projected ||
          (slide &&
            ((travel >= 0 && at >= load.link.high - eps) ||
              (travel <= 0 && at <= load.link.low + eps))) ||
          travel < stepS * Math.min(load.startRate, rate) - eps ||
          travel > stepS * Math.max(load.startRate, rate) + eps
        ) {
          impacted = true;
          if (axial) {
            work += load.active.dot(axis) * travel + load.approachWorkError;
            load.approachWorkError = 0;
            continue;
          }
        } else {
          const smooth = ((load.startPower + endWatts) * stepS) / 2;
          work += smooth;
          // The semi-implicit position leads the velocity trapezoid during
          // acceleration. A fixed guide gives every force point the same
          // displacement, even when the push is split among several loads.
          if (reconcile)
            load.approachWorkError =
              load.startPower >= 0 && endWatts >= 0
                ? load.approachWorkError + load.active.dot(axis) * travel - smooth
                : 0;
          continue;
        }
      }
      if (load.restPoint && (sweptBodies.has(load.body) || load.hinge)) {
        // Both endpoint velocities can be zero across an impact. Use the
        // actual displacement of the force application point up to the stop.
        const end = load.restPoint
          .clone()
          .applyQuaternion(toQuaternion(load.body.rotation()))
          .add(toVector3(load.body.translation()));
        work += load.active.dot(end.sub(load.point)) / units;
      } else work += ((load.startPower + endWatts) * stepS) / 2;
    }
    // A reversing pulse can brake and accelerate in one interval. Integrate
    // just the positive portion of a continuous linear power ramp.
    const high = Math.max(startPower, endPower);
    const low = Math.min(startPower, endPower);
    if (high > 0 && low < 0 && !stops.some((stop) => stop.impacted) && !impacted)
      work = (high / 2) * (high / (high - low)) * stepS;
    positiveExternalWorkJ += Math.max(0, work);
  };
  const loadedStops = hingeStops
    .filter(
      (stop) =>
        passive.includes(stop.link) &&
        !stop.link.resistance?.friction &&
        !stop.link.resistance?.damping &&
        !stop.link.bearing?.friction_coefficient &&
        external.some((load) => load.hinge === stop),
    )
    .map((stop) => ({
      ...stop,
      loads: external.filter((load) => load.hinge === stop),
      rotor: { ...stop.link, load: [stop.link.child] },
      lastSplit: -1,
    }));
  // A slider directly on a fixed frame sweeps the same line on every stroke.
  // Find the first obstruction in either direction independently of time sampling.
  const stops: {
    body: Rapier.RigidBody;
    descendants: Loaded[];
    direction: Vector3;
    limit: number;
    pairs: [string, string][];
    impacted: boolean;
    projected: boolean;
  }[] = [];
  for (const [id, link] of links) {
    if (link.kind !== "slide" || !link.parent.isFixed()) continue;
    const joint = model.joints.find((j) => j.id === id)!;
    const loaded = external.some((load) => load.link === link);
    const { axis, at } = measure(link);
    for (const sign of [-1, 1]) {
      const direction = axis.clone().multiplyScalar(sign);
      let distance = (sign > 0 ? joint.range[1] * MM - at : at - joint.range[0] * MM) * units;
      const pairs: [string, string][] = [];
      // Shaft seats are handled by the transmission. Its mechanical limits
      // still apply even without a separate collider at the end of the rail.
      for (let i = 0; !joint.gearInertia && distance > 0 && i < link.child.numColliders(); i++) {
        const moving = link.child.collider(i);
        if (moving.isSensor()) continue;
        for (let j = 0; j < ground.numColliders(); j++) {
          const fixed = ground.collider(j);
          if (fixed.isSensor() || ignoredPair(moving.handle, fixed.handle)) continue;
          const hit = slideHit(moving, fixed, direction, distance, units);
          if (hit === null) continue;
          if (hit < distance) pairs.length = 0;
          distance = hit;
          pairs.push([names.get(moving.handle)!, names.get(fixed.handle)!]);
        }
      }
      // A strong push can overshoot a mechanical stop for one step, then
      // snap back. Project before recording the work of the applied load.
      if (pairs.length || joint.gearInertia || loaded) {
        if (pairs.length) for (const body of link.carried) sweptBodies.add(body);
        stops.push({
          body: link.child,
          descendants: link.carried.slice(1).map((body) => byChild.get(body)!),
          direction,
          limit: sign * at * units + distance,
          pairs,
          impacted: false,
          projected: false,
        });
      }
    }
  }
  // Restore the constrained components after an impact, parent first. An
  // independent slide keeps its velocity along its own axis, even if coaxial.
  function alignToParent(link: Loaded, { at, rate }: { at: number; rate: number } = measure(link)) {
    const { parent, child, origin, kind } = link;
    const turn = toQuaternion(parent.rotation());
    const axis = link.axis.clone().applyQuaternion(turn);
    const pos = toVector3(parent.translation());
    const spin = toVector3(parent.angvel());
    if (kind === "slide") pos.addScaledVector(axis, at * units);
    else {
      pos.add(origin.clone().applyQuaternion(turn));
      turn.multiply(
        new Quaternion().setFromAxisAngle(link.axis, at - (zeroAngles.get(child) ?? 0)),
      );
      pos.sub(origin.clone().applyQuaternion(turn));
    }
    const com = toVector3(child.localCom()).applyQuaternion(turn).add(pos);
    const velocity = toVector3(parent.linvel()).add(
      spin.clone().cross(com.sub(toVector3(parent.worldCom()))),
    );
    if (kind === "slide") velocity.addScaledVector(axis, rate * units);
    else {
      spin.addScaledVector(axis, rate);
      const radius = toVector3(child.localCom()).sub(origin).applyQuaternion(turn);
      velocity.addScaledVector(axis.cross(radius), rate);
    }
    child.setTranslation(pos, false);
    child.setRotation(turn, false);
    child.setLinvel(velocity, false);
    child.setAngvel(spin, false);
  }
  let elapsedSteps = 0;
  let time = 0;
  let owed = 0;
  /** Where a joint is and how fast it moves, with the inertia it carries and gravity's pull along it. */
  const loadOf = (
    driver: Loaded,
    mode: "supported" | "braking" | "bare" = "supported",
    upstream?: { axis: Vector3; origin: Vector3 },
  ) => {
    const { at, rate, axis } = measure(driver);
    const origin = driver.origin.clone().applyQuaternion(toQuaternion(driver.parent.rotation()));
    origin.add(toVector3(driver.parent.translation()));
    let inertia = 0;
    let weight = 0;
    for (const body of driver.load) {
      const mass = body.mass();
      const lever = toVector3(body.worldCom()).sub(origin).divideScalar(units);
      const down = new Vector3(0, 0, airborne ? 0 : -GRAVITY * mass);
      for (const load of external) {
        if (load.body !== body) continue;
        if (load.torque) {
          if (driver.kind === "hinge") weight += load.active.dot(axis);
          continue;
        }
        weight +=
          driver.kind === "hinge"
            ? load.point.clone().sub(origin).divideScalar(units).cross(load.active).dot(axis)
            : load.active.dot(axis);
      }
      if (driver.kind === "hinge") {
        inertia +=
          inertiaAlong(body, axis) / units ** 2 + mass * lever.clone().cross(axis).lengthSq();
        weight += lever.cross(down).dot(axis);
      } else {
        inertia += mass;
        weight += down.dot(axis);
      }
    }
    // Only the vertical motion is constrained by support. Rapier still applies
    // the actual contact forces, including slip and separation.
    let brakingRate = rate;
    let supportCross = 0;
    let carryingPayload = false;
    if (looseBodies.size && mode !== "bare") {
      let momentum = inertia * rate;
      const downward = (payload: Rapier.RigidBody) => {
        let force = airborne ? 0 : GRAVITY * payload.mass();
        for (const load of external) {
          if (load.body === payload && !load.torque) force -= load.active.z;
        }
        return force;
      };
      const shares = supportShares(
        world,
        looseBodies,
        driver.load,
        external.length ? downward : undefined,
        mode === "braking" && time === 0,
      );
      for (const [payload, share] of shares) {
        if (!share) continue;
        carryingPayload = true;
        const verticalSpeed = ({ axis, origin }: { axis: Vector3; origin: Vector3 }) =>
          driver.kind === "slide"
            ? axis.z
            : axis.clone().cross(toVector3(payload.worldCom()).sub(origin).divideScalar(units)).z;
        const vertical = verticalSpeed({ axis, origin });
        if (upstream) supportCross += share * payload.mass() * vertical * verticalSpeed(upstream);
        inertia += share * payload.mass() * vertical ** 2;
        // Contact compression can send a light tray and its payload in
        // opposite directions. Brake their actual combined momentum.
        if (mode === "braking")
          momentum += (share * payload.mass() * vertical * payload.linvel().z) / units;
        weight -= share * downward(payload) * vertical;
      }
      if (mode === "braking" && inertia > 0) brakingRate = momentum / inertia;
    }
    return { at, rate: brakingRate, axis, inertia, weight, origin, supportCross, carryingPayload };
  };

  // A short pulse can break static friction and come to rest within the
  // same tick. Stop at zero speed instead of spreading braking over the tail.
  const pulseBrakes = independent.flatMap((link) => {
    if (!link.parent.isFixed() || !link.resistance?.friction || link.carried.length !== 1)
      return [];
    const starts = external
      .filter((load) => load.body === link.child && load.vector.lengthSq() > 0)
      .map((load) => load.start);
    return starts.length ? [{ link, start: Math.min(...starts), stoppedUntil: 0 }] : [];
  });
  const brakeBoundary = (end: number) => {
    let earliest = end;
    let stopping;
    for (const brake of pulseBrakes) {
      if (time < brake.start || time < brake.stoppedUntil) continue;
      const { link } = brake;
      const { rate, axis, inertia, weight } = loadOf(link, "braking");
      const drag = withBearing(link, axis, link.resistance!).friction - Math.sign(rate) * weight;
      if (!(drag > 0)) continue;
      const stop = time + (inertia * Math.abs(rate)) / drag;
      // Ignore residual float32 velocities after braking.
      if (stop > time + nominalStepS * 1e-6 && stop < earliest - nominalStepS * 1e-6) {
        earliest = stop;
        stopping = brake;
      }
    }
    if (stopping) stopping.stoppedUntil = end;
    return earliest;
  };

  const hingeMargin = 0.001;
  for (const stop of elbowStops)
    stop.powered = drivers.some((driver) => driver.load.includes(stop.link.child));
  const normalPasses = world.integrationParameters.numInternalPgsIterations;
  const isolatedBase = !links.size && !looseBodies.size;
  const hinged = restitution > 0 && bodies.size === 1;
  const impactBodies = hinged ? [ground, ...bodies.values()] : [ground];
  const mass = impactBodies.reduce((sum, body) => sum + body.mass(), 0);
  const lightest = Math.min(...impactBodies.map((body) => body.mass()));
  // Large mass contrasts can converge on the first strike yet inject
  // energy on later bounces. Limit this experimental path to tested ratios.
  if (hinged && (!(lightest > 0) || mass > (11 + 2 ** -19) * lightest))
    throw new Error("Floor restitution requires a hinge mass ratio of at most 10 to 1");
  const impactPasses = hinged ? 256 : 64;
  const rockingChain = freeChain && drivers.length > 0 && !looseBodies.size;
  const approach =
    ground.isDynamic() && floor.numColliders() && (isolatedBase || rockingChain || hinged)
      ? floorApproach(rapier, ground, floorMm * mm, CHAIN_ERROR_M * units, hinged)
      : undefined;
  const childApproach = hinged
    ? floorApproach(rapier, impactBodies[1]!, floorMm * mm, CHAIN_ERROR_M, true)
    : undefined;
  const pivot = hinged ? links.values().next().value : undefined;
  const landFlat = (
    first: ReturnType<ReturnType<typeof floorApproach>>,
    second: typeof first | undefined,
    friction: number,
  ) => {
    if (!impactBodies.every((body) => toVector3(body.angvel()).lengthSq() < 1e-10)) return false;
    let body = ground;
    let patch = first;
    if (pivot && second) {
      // A common vertical impulse through both COMs and the hinge has
      // no angular component. Any offset requires the coupled solve.
      const anchor = pivot.origin
        .clone()
        .applyQuaternion(toQuaternion(ground.rotation()))
        .add(ground.translation());
      for (const part of impactBodies) {
        const center = part.worldCom();
        const v = part.linvel();
        if (
          Math.hypot(center.x - anchor.x, center.y - anchor.y) > 1e-6 ||
          Math.hypot(v.x, v.y, v.z - ground.linvel().z) > 1e-6
        )
          return false;
      }
      if (second.gap < first.gap) {
        body = pivot.child;
        patch = second;
      }
    }
    if (
      !flatLanding(
        body,
        patch.contacts,
        body.worldCom().z - floorMm * mm,
        (patch.friction + friction) / 2,
        restitution,
      )
    )
      return false;
    if (pivot) {
      const other = body === ground ? pivot.child : ground;
      other.setLinvel(body.linvel(), true);
    }
    return true;
  };
  let landingCorrection = 0;
  let refineThrough = -1;
  let flight = false;
  let previousImpact = false;
  const acceleration = new Vector3();
  const impactBoundary = (end: number, epsilon: number) => {
    if (restitution) {
      acceleration.set(0, 0, -GRAVITY);
      const inverseMass = 1 / mass;
      for (const load of external)
        if (load.restPoint) acceleration.addScaledVector(load.active, inverseMass);
    }
    const incoming = approach?.(nominalStepS, restitution ? -acceleration.z : undefined);
    const child = childApproach?.(nominalStepS, -acceleration.z);
    if (incoming && child) {
      incoming.hit = Math.min(incoming.hit, child.hit);
      incoming.reach = Math.max(incoming.reach, child.reach);
      incoming.margin = Math.min(incoming.margin, child.margin);
      incoming.rotating ||= child.rotating;
      incoming.flight &&= child.flight;
    }
    const reach = incoming?.reach ?? 0;
    if ((isolatedBase || hinged) && approach) {
      // A speculative impulse across a positive gap destroys the closing
      // speed needed for restitution. Suppress chatter when the estimated
      // rebound height is below the contact resolution.
      const hit = incoming?.hit ?? Infinity;
      const impacting = hit === 0;
      let limit = reach ? STEP_S / 8 : STEP_S / 2;
      if (restitution && incoming) {
        flight = incoming.flight && !ground.isSleeping();
        const reboundSpeed = (restitution * reach) / nominalStepS;
        // Rapier caches restitution when the contact manifold first forms.
        const bounce = (hit <= limit || hinged) && reboundSpeed ** 2 > 2 * GRAVITY * CHAIN_ERROR_M;
        const plane = floor.collider(0);
        const flat = impacting && bounce && landFlat(incoming, child, plane.friction());
        plane.setRestitution(bounce && !flat ? restitution : 0);
        world.integrationParameters.predictionDistance = incoming.rotating
          ? incoming.margin
          : reach || flight
            ? 0
            : 1e-6;
        world.integrationParameters.erp = reach ? 1 : protocol.numerics.free_base_erp;
        // Only shorten the initial impulse. Deep or persistent contact
        // needs time to resolve penetration without a large bias velocity.
        if (!reach) limit = STEP_S / 4;
        if (impacting) {
          const shallow =
            Math.min(incoming.gap, child?.gap ?? Infinity) >=
            -world.integrationParameters.allowedLinearError;
          // Joint and rocking constraints amplify float32 position error
          // in very short steps. Reserve those for pure translation.
          limit = STEP_S / 64;
          if (!previousImpact && bounce && shallow && !incoming.rotating)
            limit = hinged ? 1e-5 : 1e-7;
        }
        previousImpact = impacting;
      } else {
        const prediction = reach ? reach + GRAVITY * units * nominalStepS ** 2 : 0;
        world.integrationParameters.predictionDistance = Math.max(
          PREDICTION_DISTANCE_M * units,
          prediction,
        );
      }
      // Rapier advances time between solver iterations. At impact refresh
      // the manifold each increment and solve normal and friction impulses
      // together before advancing past the new supporting edge.
      world.integrationParameters.numSolverIterations = reach ? 1 : smallSteps;
      world.integrationParameters.numInternalPgsIterations = impacting
        ? impactPasses
        : reach
          ? 32
          : normalPasses;
      const spin = ground.angvel();
      if (!restitution && !reach && !spin.x && !spin.y) return end;
      // Even a sub-microsecond positive gap needs its own flight interval.
      landingCorrection = 0;
      if (hit > epsilon && hit <= limit && hit < end - time - epsilon) {
        if (!hinged) return time + hit;
        // An impulse joint turns accumulated position error into velocity
        // proportional to 1/dt. Bound both sides, even on a rotating part.
        const interval = end - time;
        const split = interval - Math.max(hit, 1e-5) < 1e-5 ? interval : Math.max(hit, 1e-5);
        // Coalesce a near-boundary landing without sinking either body
        // through the plane or changing their relative pose.
        if (flight && !incoming?.rotating)
          landingCorrection =
            -(ground.linvel().z + (acceleration.z * (split + hit)) / 2) * (split - hit);
        return split === interval ? end : time + split;
      }
      // Keep a finite remainder even when a scheduled load splits the step.
      if (end - time <= limit + Math.max(epsilon, limit * 1e-9)) return end;
      return time + Math.min(limit, (end - time) * 0.75);
    }
    if (reach) refineThrough = elapsedSteps + 1;
    const half = nominalStepS / 2;
    const landingEnd =
      rockingChain && end - time > half + epsilon
        ? time + Math.min(half, (end - time) * 0.75)
        : end;
    // Bound both sides of a split. A vanishing timestep converts residual
    // anchor error into a large correction velocity on an eccentric hinge.
    let boundary = end;
    for (const stop of elbowStops) {
      const { link, powered } = stop;
      const shortest = nominalStepS / (powered ? 16 : 64);
      const { at, rate } = measure(link);
      stop.impact = false;
      // Repeated splits inside the powered hinge seating tolerance feed contact
      // corrections back into the motor. Leave that creep to the joint limit.
      if (Math.abs(rate) * nominalStepS <= (powered ? hingeMargin : 1e-5)) continue;
      const gap = rate > 0 ? link.high - at : at - link.low;
      const hit = gap / Math.abs(rate);
      if (hit > 2 * nominalStepS) continue;
      refineThrough = elapsedSteps + 1;
      if (hit > landingEnd - time) continue;
      if (hit <= shortest || landingEnd - time <= 2 * shortest) stop.impact = true;
      else boundary = Math.min(boundary, time + Math.min(hit, landingEnd - time - shortest));
    }
    if (rockingChain) {
      // A stop impulse can switch edges before the next manifold update.
      // Halve the contact allowance with the step to preserve its velocity scale.
      const landing = elapsedSteps <= refineThrough;
      world.integrationParameters.allowedLinearError = CHAIN_ERROR_M * units * (landing ? 0.5 : 1);
      if (landing) boundary = Math.min(boundary, landingEnd);
    }
    return boundary;
  };

  const coaxial = (parent: Loaded, child: Loaded) =>
    child.kind === "hinge" &&
    child.axis.clone().cross(parent.axis).lengthSq() < 1e-20 &&
    child.origin.clone().sub(parent.origin).cross(parent.axis).lengthSq() < 1e-20;

  // Project the actual loaded contacts onto the rocking plane. Several
  // points along a single edge still leave rotation about that edge free.
  const footContacts = (axis: Vector3) => {
    if (!supportedBodies.has(ground) || !floor.numColliders()) return;
    const across = new Vector3(0, 0, 1).cross(axis);
    across.normalize();
    let foot: Vector3 | undefined;
    let min = Infinity,
      max = -Infinity;
    let normal = 0,
      friction = 0;
    const plane = floor.collider(0);
    for (let i = 0; i < ground.numColliders(); i++) {
      const collider = ground.collider(i);
      if (collider.isSensor()) continue;
      world.contactPair(collider, plane, (manifold, flipped) => {
        for (let k = 0; k < manifold.numContacts(); k++) {
          const impulse = manifold.contactImpulse(k);
          if (!(impulse > 0)) continue;
          normal += impulse;
          friction += impulse * collider.friction();
          const point = flipped ? manifold.localContactPoint2(k) : manifold.localContactPoint1(k);
          if (!point) continue;
          foot = toVector3(point)
            .applyQuaternion(toQuaternion(collider.rotation()))
            .add(toVector3(collider.translation()))
            .divideScalar(units);
          const x = across.dot(foot);
          min = Math.min(min, x);
          max = Math.max(max, x);
        }
      });
    }
    if (!normal) {
      for (const id of mechanism.ground) {
        if (initialBottom.get(id) !== floorMm) continue;
        friction += colliders.get(id)?.[0]?.friction() ?? plane.friction();
        normal++;
      }
    }
    return {
      edge: max - min < ALLOWED_LINEAR_ERROR_M && Math.abs(axis.z) < 1e-3 ? foot : undefined,
      friction: ((normal ? friction / normal : plane.friction()) + plane.friction()) / 2,
    };
  };

  const planarBody = (body: Rapier.RigidBody, axis: Vector3, pivot: Vector3) => {
    const kg = body.mass();
    const force = new Vector3(0, 0, airborne ? 0 : -GRAVITY * kg);
    let moment = 0;
    for (const load of external) {
      if (load.body !== body || !load.active.lengthSq()) continue;
      if (load.restPoint) force.add(load.active);
      moment += load.moment.dot(axis);
    }
    return {
      pivot,
      kg,
      center: toVector3(body.worldCom()).divideScalar(units),
      inertia: inertiaAlong(body, axis) / units ** 2,
      speed: axis.dot(body.angvel()),
      force,
      moment,
    };
  };

  type JointLoad = ReturnType<typeof loadOf>;
  const offsetResponse = (
    driver: Driver,
    load: JointLoad,
    joint: Loaded,
    tip: JointLoad,
    chase: number,
  ) => {
    if (
      !freeChain ||
      links.size !== 2 ||
      looseBodies.size ||
      driver.kind !== "hinge" ||
      driver.gearInertia ||
      driver.gap ||
      coaxial(driver, joint) ||
      (!airborne && !supportedBodies.has(ground))
    )
      return;
    const n = load.axis;
    const alignment = n.dot(tip.axis);
    if (Math.abs(alignment) < 1 - 1e-6) return;
    const sign = Math.sign(alignment);
    const edge = footContacts(n)?.edge;
    const base = edge ?? toVector3(ground.worldCom()).divideScalar(units);
    const pair = planarHinges(
      n,
      [
        planarBody(ground, n, base),
        planarBody(driver.child, n, load.origin.clone().divideScalar(units)),
        planarBody(joint.child, n, tip.origin.clone().divideScalar(units)),
      ],
      airborne ? "flight" : edge ? "edge" : "fixed",
    );
    if (!pair) return;
    const { inertia, weight, tipInertia } = pair;
    const cross = sign * pair.cross;
    const tipWeight = sign * pair.tipWeight + movingBrake(joint, tip.rate, tip.axis);
    // Project the relative momentum onto a seated stop. Only compression
    // can transmit the tip's inertia. A folded elbow can reverse the sign.
    const rate = load.rate + (cross * tip.rate) / inertia;
    const k = DRIVE_STIFFNESS;
    const gain = Math.min(load.inertia, inertia / (2 * k * stepS));
    const request = gain * (chase - 2 * k * (rate - load.rate)) - load.weight;
    const resistance = driver.resistance && withBearing(driver, n, driver.resistance);
    const torque = driveEffort(
      request,
      driver.effort,
      driver.noLoadSpeed,
      load.rate,
      weight,
      inertia,
      stepS,
      resistance,
      "mean",
    );
    const drag = resistance
      ? resistanceEffort(resistance, load.rate, torque + weight, inertia, stepS)
      : 0;
    const closing =
      tipWeight -
      (cross * (torque + drag + weight)) / inertia +
      ((tipInertia - cross ** 2 / inertia) * tip.rate) / stepS;
    if (
      (tip.at <= joint.low + hingeMargin && closing < 0) ||
      (tip.at >= joint.high - hingeMargin && closing > 0)
    )
      return { inertia, weight, rate, planar: true };
    return {
      ...reduceFreeJoint(inertia, weight, cross, tipInertia, tipWeight),
      rate: load.rate,
      planar: true,
    };
  };

  const driveCounts = brakeCounts(drivers);
  const responseOf = (driver: Driver, load: ReturnType<typeof loadOf>, chase: number) => {
    if (!freeTips.length) return load;
    let rate = load.rate;
    let response = { inertia: load.inertia, weight: load.weight };
    for (const joint of freeTips) {
      if (joint.parent !== driver.child || joint.kind !== driver.kind) continue;
      const tip = loadOf(joint, "supported", load);
      const offset = offsetResponse(driver, load, joint, tip, chase);
      if (offset) return offset;
      // A loaded stop can transmit the full reaction. Proximity alone
      // must not weld an unloaded tip to a light motor as it starts moving.
      const margin =
        joint.kind === "hinge" && freeChain
          ? hingeMargin
          : Math.max(joint.kind === "hinge" ? hingeMargin : 1e-6, Math.abs(tip.rate) * stepS);
      const body = joint.child;
      let cross = body.mass() * load.axis.dot(tip.axis);
      if (joint.kind === "hinge") {
        const com = toVector3(body.worldCom());
        const shoulderVelocity = load.axis.clone().cross(com.clone().sub(load.origin));
        const elbowVelocity = tip.axis.clone().cross(com.sub(tip.origin));
        // Polarization of the world inertia tensor gives a^T I b for arbitrary axes.
        const angular =
          (inertiaAlong(body, load.axis.clone().add(tip.axis)) -
            inertiaAlong(body, load.axis.clone().sub(tip.axis))) /
          4;
        cross = (angular + body.mass() * shoulderVelocity.dot(elbowVelocity)) / units ** 2;
      }
      const lower = tip.at <= joint.low + margin;
      const upper = tip.at >= joint.high - margin;
      if (lower || upper) {
        let closing = tip.weight;
        const shaftPair =
          freeChain &&
          driver.load.length === 2 &&
          coaxial(driver, joint) &&
          !driver.gearInertia &&
          !driver.gap &&
          !load.carryingPayload &&
          load.inertia > 0;
        if (shaftPair) {
          // Trial with the stop seated. For a relative hinge coordinate the
          // free momentum after h is B*v + h*(H - C*alpha). Only a compressive
          // reaction can keep the tip seated, including in free fall.
          const torque = driveEffort(
            load.inertia * chase - load.weight,
            driver.effort,
            driver.noLoadSpeed,
            load.rate,
            load.weight,
            load.inertia,
            stepS,
            driver.resistance,
            "mean",
          );
          const acceleration = (torque + load.weight) / load.inertia;
          closing -= cross * acceleration - (tip.inertia * tip.rate) / stepS;
        }
        if ((lower && closing < 0) || (upper && closing > 0)) {
          // Estimate the common shaft rate by conserving angular momentum.
          // Using only the lighter rotor amplifies residual stop velocity.
          if (shaftPair) rate += (cross * tip.rate) / load.inertia;
          continue;
        }
      }
      const brake = movingBrake(joint, tip.rate, tip.axis);
      response = reduceFreeJoint(
        response.inertia,
        response.weight,
        cross + tip.supportCross,
        tip.inertia,
        tip.weight + brake,
      );
    }
    return { ...response, rate };
  };

  /**
   * Rapier 0.12 motors have no force limit, so a joint's own forces are applied as equal and
   * opposite pushes on its two bodies.
   */
  const push = (link: Link, axis: Vector3, effort: number, wake: boolean) => {
    const force = axis.multiplyScalar(effort * (link.kind === "hinge" ? units ** 2 : units));
    const opposite = force.clone().negate();
    if (link.kind === "hinge") {
      link.child.addTorque(force, wake);
      if (link.parent.isDynamic()) link.parent.addTorque(opposite, wake);
    } else {
      link.child.addForce(force, wake);
      if (link.parent.isDynamic()) {
        link.parent.addForceAtPoint(opposite, link.child.worldCom(), wake);
      }
    }
  };

  // A guided stop can yield only through the motion allowed by its guides.
  // Walk back to the common frame, testing the contact normal in each frame.
  const blocksNormal = (body: Rapier.RigidBody, frame: Rapier.RigidBody, normal: Vector3) => {
    let travel = 0;
    while (body !== frame) {
      const guide = byChild.get(body);
      if (!guide || guide.kind !== "slide") return false;
      const { axis, at } = measure(guide);
      // Contact normals include small solver rotations. Bound the possible
      // normal travel left in the yielding direction against the allowance.
      const along = axis.dot(normal);
      travel += Math.max(0, along * ((along > 0 ? guide.high : guide.low) - at));
      if (travel > world.integrationParameters.allowedLinearError / units) return false;
      body = guide.parent;
    }
    return true;
  };

  const opposingStop = (driver: Driver, axis: Vector3, direction: number, momentum: number) => {
    const origin = driver.origin
      .clone()
      .applyQuaternion(toQuaternion(driver.parent.rotation()))
      .add(toVector3(driver.parent.translation()));
    let opposingImpulse = 0;
    for (let i = 0; i < driver.child.numColliders(); i++) {
      const collider = driver.child.collider(i);
      let blocked = false;
      world.contactPairsWith(collider, (other) => {
        const support = other.parent();
        if (!support) return;
        world.contactPair(collider, other, (manifold, flipped) => {
          const normal = toVector3(manifold.normal()).multiplyScalar(flipped ? -1 : 1);
          if (!support.isFixed() && !blocksNormal(support, driver.parent, normal)) return;
          for (let j = 0; j < manifold.numContacts(); j++) {
            const impulse = manifold.contactImpulse(j);
            if (!(impulse > 0)) continue;
            let projection = normal.dot(axis) * direction;
            if (driver.kind === "hinge") {
              const local = flipped
                ? manifold.localContactPoint2(j)
                : manifold.localContactPoint1(j);
              if (!local) continue;
              const lever = toVector3(local)
                .applyQuaternion(toQuaternion(collider.rotation()))
                .add(toVector3(collider.translation()))
                .sub(origin);
              const radius = lever.length();
              projection = lever.cross(normal).dot(axis) * direction;
              if (projection <= 1e-6 * radius) continue;
              projection /= units;
            } else if (projection <= 1e-6) continue;
            // A rocking base can tilt the travel axis into the floor while the
            // joint keeps moving. A separate support must supply enough
            // projected impulse to arrest that relative motion.
            if (!support.isFixed() || driver.parent.isFixed()) blocked = true;
            else opposingImpulse += (projection * impulse) / units;
          }
        });
      });
      if (blocked) return true;
    }
    return opposingImpulse > 0 && opposingImpulse >= momentum;
  };

  /**
   * The drive pushes towards its target as a stiff, damped spring that also holds up the weight it
   * carries, and never harder than its effort.
   */
  const drive = (driver: Driver) => {
    const load = loadOf(driver);
    // In flight the controller, torque-speed curve, brake and power limit
    // all see the same relative load. Gravity accelerates both bodies equally.
    if (ground.isDynamic() && !driver.gearInertia) {
      if (airborne && links.size === 1)
        load.weight = freePairLoad(driver, load.axis, units, external);
      else if (supportedFromChild(driver))
        load.weight = -loadOf({ ...driver, load: [ground] }).weight;
    }
    const { at, rate, axis, inertia, weight } = load;
    const travel = driver.cycle + (time * driver.speed) / driver.span;
    const holding = model.holdAtEnd && !driver.round && travel >= 1;
    const phase = holding ? 1 : travel % (driver.round ? 1 : 2);
    const back = phase > 1;
    let targetRate = holding ? 0 : back ? -driver.speed : driver.speed;
    let target = driver.low + driver.span * (back ? 2 - phase : phase);
    if (driver.command) {
      const requested = driver.command();
      if (!Number.isFinite(requested) || driver.round) throw new Error("Invalid position command");
      const bounded = Math.min(driver.low + driver.span, Math.max(driver.low, requested));
      const delta = bounded - driver.setpoint;
      targetRate = Math.max(-driver.speed, Math.min(driver.speed, delta / stepS));
      driver.setpoint += targetRate * stepS;
      target = driver.setpoint;
    }
    const k = DRIVE_STIFFNESS;
    const chase = driver.round
      ? 2 * k * (targetRate - rate)
      : k * k * (target - at) + 2 * k * (targetRate - rate);
    const response = responseOf(driver, load, chase);
    const planar = "planar" in response;
    const hingeRecoil = planar
      ? response.inertia
      : driver.parent.isDynamic() && driver.kind === "hinge"
        ? driver.load.length > 1
          ? hingeResponse(driver.parent, axis, units, response.inertia, driveCounts)
          : passiveEffectiveMass(driver.child, driver.parent, axis, driver.kind, units, driveCounts)
        : 0;
    // The velocity feedback impulse 2*k*h*I*deltaV must not reverse
    // the entire velocity error in one update on a light, recoiling base.
    const feedbackInertia = hingeRecoil
      ? // A changing elbow reaction must not retune the position controller.
        // Use the rigid gain, bounded by the actual instantaneous mobility.
        Math.min(planar ? inertia : response.inertia, hingeRecoil / (2 * k * stepS))
      : inertia;
    let request =
      driver === geared && !driver.command
        ? gearDirection * driver.effort
        : feedbackInertia * (chase - 2 * k * (response.rate - rate)) - weight;
    // Gravity can carry a descending nut faster than the shaft. The opposite
    // flank then carries the load, even while the command is still downward.
    const lowering =
      driver === geared &&
      driver.kind === "slide" &&
      !driver.command &&
      gearDirection * response.weight > 0 &&
      driver.noLoadSpeed !== null;
    const resistance = driver.resistance && withBearing(driver, axis, driver.resistance);
    const coasting = passiveGear(driver);
    if (coasting) {
      const { offset } = driver.backlash;
      const drag = resistance
        ? resistanceEffort(
            resistance,
            rate,
            response.weight,
            response.inertia + driver.gearInertia,
            stepS,
          )
        : 0;
      // A flank can push but cannot pull the departing load.
      if (
        driver.backlash.free ||
        Math.abs(offset) < driver.gap / 2 ||
        offset * (response.weight + drag) > 0
      ) {
        driver.backlash = { offset, free: { from: gearPosition, travel: shaftRate * stepS } };
      }
    } else if (driver.gap > 0) {
      driver.backlash = takeUp(
        driver.backlash,
        driver.gap,
        driver === geared ? gearPosition : at,
        request,
        driver.unloadedSpeed * stepS,
        driver.kind === "hinge" && driver !== geared,
      );
      if (
        lowering &&
        driver.backlash.free &&
        driver.backlash.offset * gearDirection <= -driver.gap / 2 &&
        // Rapier stores velocity in float32. A few ulps of error at matched
        // speed must not release the load-bearing flank for a full step.
        rate * gearDirection >= driver.noLoadSpeed! * (1 - 1e-6)
      ) {
        driver.backlash = { offset: driver.backlash.offset, free: null };
      }
      if (driver.backlash.free) request = 0;
    }
    const reflected = !driver.backlash.free
      ? driver.gearInertia
      : coasting
        ? Math.max(0, driver.gearInertia - shaft.inertia * (1 + shaft.coupling))
        : 0;
    // The motor and brake apply the same action/reaction pair. Use the two-body
    // mobility for a single link, retaining the coupled mass model for a chain.
    const recoil =
      hingeRecoil ||
      (driver.parent.isDynamic()
        ? passiveEffectiveMass(
            driver.child,
            driver.parent,
            axis,
            driver.kind,
            units,
            driveCounts,
            driver.parent === ground &&
              driver.kind === "slide" &&
              request * axis.z > 0 &&
              supportedBodies.has(ground),
          )
        : 0);
    const effective =
      (recoil > 0 && (driver.load.length === 1 || driver.kind === "hinge")
        ? Math.min(response.inertia, recoil)
        : response.inertia) + reflected;
    // At a hard stop there is no forward acceleration to reduce motor torque.
    const blocked =
      driver === geared &&
      !driver.round &&
      !driver.command &&
      (settledAtLimit(driver, at, rate, request) ||
        (request > 0
          ? at >= Math.fround(driver.low + driver.span)
          : at <= Math.fround(driver.low))) &&
      request * (request + response.weight) > 0;
    const atVoltage = (ratio: number) =>
      blocked
        ? request
        : driveEffort(
            request,
            driver.effort * ratio,
            driver.noLoadSpeed === null ? null : driver.noLoadSpeed * ratio,
            rate,
            response.weight,
            effective,
            stepS,
            resistance,
            // A loose contact can unload within the step. Its reaction cannot
            // be extrapolated as a constant torque over the motor transient.
            freeChain && driver.kind === "hinge" && driver.load.length > 1 && !load.carryingPayload
              ? "mean"
              : "implicit",
          );
    let effort = supply && driver.command ? 0 : atVoltage(1);
    if (lowering && !blocked && request && effort === 0) {
      // Assume a speed-regulated motor with braking effort bounded by its stall rating.
      const speed = driver.noLoadSpeed!;
      const drag = (resistance?.friction ?? 0) + (resistance?.damping ?? 0) * speed;
      const brake =
        gearDirection * response.weight -
        drag +
        (effective * (gearDirection * rate - speed)) / stepS;
      effort = -gearDirection * Math.min(driver.effort, Math.max(0, brake));
    }
    const apply = (effort: number, freeSpeedRatio = 1) => {
      const { free, offset } = driver.backlash;
      if (free && freeSpeedRatio !== 1) {
        driver.backlash = {
          offset,
          free: { from: free.from, travel: free.travel * freeSpeedRatio },
        };
      }
      const resisting = resistance
        ? ((!driver.gearInertia
            ? releasedBrake(driver, axis, rate, resistance, effort)
            : undefined) ??
          resistanceEffort(resistance, rate, response.weight + effort, effective, stepS))
        : 0;
      if (driver === geared) gearEffort = effort;
      // Rapier already accelerates the moving bodies. Reserve only the effort to
      // accelerate the gear shafts at the same estimated joint acceleration.
      const reaction =
        reflected && !blocked
          ? reflected * ((effort + resisting + response.weight) / effective)
          : 0;
      // Apply continuously alongside gravity. An upfront impulse biases travel across substeps.
      push(driver, axis, effort + resisting - reaction, true);
    };
    if (supply && driver.command) {
      // A loaded stop prevents free acceleration. Bound current at stall
      // without injecting full stall force into an already constrained body.
      const jam =
        request * (target - at) > 0 &&
        request * targetRate >= 0 &&
        Math.abs(target - at) > driver.speed * stepS &&
        opposingStop(driver, axis, Math.sign(request), effective * Math.abs(rate));
      supply.request(
        driver.id,
        driver.effort,
        atVoltage,
        apply,
        {
          noLoadSpeed: driver.noLoadSpeed,
          rate,
          inertia: effective,
          external: response.weight,
          recoil,
        },
        jam,
      );
    } else apply(effort);
  };

  // Resolve passive backlash after the actual output motion, including contact.
  // At a flank the shaft and output share momentum in joint coordinates.
  function finishCoast(driver: Driver, rate: number) {
    const { offset, free } = driver.backlash;
    if (!free) {
      shaftRate = rate;
      return;
    }
    const travel = gearPosition - free.from;
    const gap =
      offset + free.travel - travel + shaft.coupling * (previousGearRate * stepS - travel);
    shaftRate += shaft.coupling * (previousGearRate - rate);
    const half = driver.gap / 2;
    const flank = Math.sign(gap) * half;
    if (Math.abs(gap) < half || (shaftRate - rate) * flank < 0) {
      driver.backlash = {
        offset: Math.abs(gap) < half ? gap : flank,
        free: { from: gearPosition, travel: 0 },
      };
      return;
    }
    const load = loadOf(driver);
    const share = shaft.inertia / (responseOf(driver, load, 0).inertia + driver.gearInertia);
    const correction = (gap - flank) * share;
    const change = (shaftRate - rate) * share;
    const { axis, origin } = load;
    const turn = new Quaternion().setFromAxisAngle(axis, correction);
    for (const body of driver.load) {
      const position = toVector3(body.translation());
      const velocity = toVector3(body.linvel());
      if (driver.kind === "slide") {
        position.addScaledVector(axis, correction * units);
        velocity.addScaledVector(axis, change * units);
      } else {
        const lever = toVector3(body.worldCom()).sub(origin);
        position.sub(origin).applyQuaternion(turn).add(origin);
        body.setRotation(toQuaternion(body.rotation()).premultiply(turn), false);
        body.setAngvel(
          toVector3(body.angvel()).applyQuaternion(turn).addScaledVector(axis, change),
          false,
        );
        velocity.addScaledVector(axis.clone().cross(lever), change).applyQuaternion(turn);
      }
      body.setTranslation(position, false);
      body.setLinvel(velocity, false);
    }
    gearPosition += correction;
    shaftRate = rate + change;
    driver.backlash = { offset: flank, free: null };
  }

  let baseLoaded = initiallySupported.has(ground);
  const directSupport = (body: Rapier.RigidBody) => {
    if (!floor.numColliders()) return false;
    // Before the first step only the input geometry has reliable world coordinates.
    if (time === 0) return initiallySupported.has(body);
    const plane = floor.collider(0);
    let touching = false;
    for (let i = 0; i < body.numColliders(); i++) {
      const collider = body.collider(i);
      if (collider.isSensor()) continue;
      let loaded = false;
      world.contactPair(collider, plane, (manifold) => {
        for (let j = 0; j < manifold.numContacts(); j++) {
          if (manifold.contactImpulse(j) > 0) loaded = true;
          else if (manifold.contactDist(j) <= world.integrationParameters.allowedLinearError)
            touching = true;
        }
      });
      if (loaded) {
        if (body === ground) baseLoaded = true;
        return true;
      }
    }
    // A rocking foot can unload on Rapier's last internal increment. Keep
    // the previous support estimate for one update while still touching.
    if (body === ground && baseLoaded) {
      baseLoaded = false;
      return freeChain && drivers.length > 0 && touching;
    }
    return false;
  };

  const floorSupports = (body: Rapier.RigidBody) =>
    directSupport(body) ||
    (looseBodies.size > 0 &&
      (supportShares(world, looseBodies, [floor], undefined, time === 0, body).get(body) ?? 0) > 0);

  // If the child rests on the floor, a positive displacement lifts the
  // child relative to the base by lowering the base instead.
  const supportedFromChild = (link: Loaded) =>
    links.size === 1 &&
    link.kind === "slide" &&
    !supportedBodies.has(ground) &&
    supportedBodies.has(link.child);

  // A vertical slide can lift off before the previous contact manifold
  // clears. Solve without the floor first. If the foot separates, holding
  // it down would require a tensile normal impulse.
  const releasedBrake = (
    link: Loaded,
    axis: Vector3,
    rate: number,
    resistance: JointResistance,
    effort: number,
  ) => {
    if (
      links.size !== 1 ||
      link.kind !== "slide" ||
      !ground.isDynamic() ||
      airborne ||
      Math.abs(axis.z) < 1 - 1e-6
    )
      return;
    const childDown = supportedFromChild(link);
    const foot = childDown ? link.child : link.parent;
    const mass = passiveEffectiveMass(link.child, link.parent, axis, link.kind, units);
    const load = freePairLoad(link, axis, units, external);
    const brake = resistanceEffort(resistance, rate, load + effort, mass, stepS);
    let vertical = (childDown ? 1 : -1) * axis.z * (brake + effort);
    for (const force of external)
      if (force.body === foot && force.restPoint) vertical += force.active.z;
    if (foot.linvel().z / units + stepS * (vertical / foot.mass() - GRAVITY) > 0) return brake;
  };

  const resistSlides = (group: SlideGroup) => {
    // For nested translations Mij is the shared subtree mass times the axis dot
    // product. Solve M*a = weight + friction implicitly in joint coordinates.
    const rows = group.map(({ link, shared }) => {
      const load = loadOf(link);
      return {
        ...load,
        link,
        shared,
        resistance: link.resistance && withBearing(link, load.axis, link.resistance),
        coupling: 0,
        // Bound slide travel using the remaining gap. The root pivot uses
        // the pre-impact damping until its separate angular stop acts.
        minRate: link.kind === "slide" ? Math.min(0, link.low - load.at) / stepS : -Infinity,
        maxRate: link.kind === "slide" ? Math.max(0, link.high - load.at) / stepS : Infinity,
      };
    });
    const pivot = rows[0]!;
    if (pivot.link.kind === "hinge") {
      for (const slide of rows) {
        if (slide === pivot) continue;
        const radius = toVector3(slide.link.child.worldCom()).sub(pivot.origin).divideScalar(units);
        radius.addScaledVector(pivot.axis, -radius.dot(pivot.axis));
        // Loose payloads can add vertical support inertia without co-rotating.
        const mass = slide.link.child.mass();
        const moment = mass * radius.dot(slide.axis);
        // Centrifugal load on the guide and reaction to the changing moment of inertia.
        slide.weight += moment * pivot.rate ** 2;
        pivot.weight -= 2 * moment * pivot.rate * slide.rate;
        slide.coupling = mass * pivot.axis.clone().cross(radius).dot(slide.axis);
      }
    }
    const mass = rows.map((row, i) => {
      const entries = rows.map(() => 0);
      entries[i] = row.inertia;
      for (const { index, descendant } of row.shared) {
        const other = rows[index]!;
        entries[index] =
          pivot.link.kind === "hinge"
            ? (descendant ? other : row).coupling
            : (descendant ? other.inertia : row.inertia) * row.axis.dot(other.axis);
      }
      return entries;
    });
    const efforts = coupledBrakes(rows, mass, stepS);
    for (const [i, row] of rows.entries())
      if (efforts[i]) push(row.link, row.axis, efforts[i]!, false);
  };

  const supportedHingeLoad = (link: Loaded, load: JointLoad) => {
    const { axis } = load;
    const pivot = load.origin.clone().divideScalar(units);
    const contacts = footContacts(axis);
    if (!contacts) return load.weight;
    const { edge, friction } = contacts;
    if (edge) {
      const velocity = toVector3(ground.angvel())
        .cross(edge.clone().sub(toVector3(ground.worldCom()).divideScalar(units)))
        .addScaledVector(toVector3(ground.linvel()), 1 / units);
      const pair = planarHinges(
        axis,
        [planarBody(ground, axis, edge), planarBody(link.child, axis, pivot)],
        "edge",
        { velocity, friction, stepS },
      );
      if (pair) return pair.weight;
    }
    // Trial with the brake sticking. Friction can cancel at most the
    // tangential momentum of the assembly, including this step's loads.
    const child = link.child;
    const kg = ground.mass() + child.mass();
    const acceleration = new Vector3();
    for (const force of external)
      if (force.restPoint) acceleration.addScaledVector(force.active, 1 / kg);
    const normal = Math.max(0, GRAVITY - acceleration.z);
    acceleration.z = 0;
    const slip = toVector3(ground.linvel())
      .multiplyScalar(ground.mass())
      .addScaledVector(toVector3(child.linvel()), child.mass())
      .divideScalar(kg * units * stepS)
      .add(acceleration);
    slip.z = 0;
    acceleration.sub(slip.clampLength(0, friction * normal));
    const lever = toVector3(child.worldCom()).divideScalar(units).sub(pivot);
    return load.weight - child.mass() * lever.cross(acceleration).dot(axis);
  };

  const movingBrake = (link: Loaded, rate: number, axis: Vector3) => {
    if (!link.resistance) return 0;
    const resistance = withBearing(link, axis, link.resistance);
    const released = releasedBrake(link, axis, rate, resistance, 0);
    if (released !== undefined) return released;
    const mass = passiveEffectiveMass(link.child, link.parent, axis, link.kind, units, counts);
    if (
      link.kind === "hinge" &&
      links.size === 1 &&
      !looseBodies.size &&
      supportedBodies.has(ground) &&
      ground.numColliders() &&
      floor.numColliders()
    ) {
      return resistanceEffort(
        resistance,
        rate,
        supportedHingeLoad(link, loadOf(link)),
        mass,
        stepS,
      );
    }
    // Uniform gravity cancels in free fall. On a supported base approximate the
    // static reaction at the pivot, retaining two-body mobility for braking.
    const weight =
      link.parent === ground && supportedBodies.has(ground)
        ? loadOf(link).weight
        : supportedFromChild(link)
          ? -loadOf({ ...link, load: [ground] }).weight
          : freePairLoad(link, axis, units, external);
    return resistanceEffort(resistance, rate, weight, mass, stepS);
  };
  /** Friction and damping on a joint with no drive. A joint it holds still may fall asleep. */
  const resist = (link: Loaded) => {
    if (!link.resistance) return;
    if (link.parent.isDynamic() && !guided.has(link)) {
      const { rate, axis } = measure(link);
      push(link, axis, movingBrake(link, rate, axis), false);
      return;
    }
    const { rate, axis, inertia, weight } = loadOf(
      link,
      link.parent.isFixed() ? "braking" : "supported",
    );
    const share = counts.get(link.child) ?? 1;
    push(
      link,
      axis,
      resistanceEffort(
        withBearing(link, axis, link.resistance),
        rate,
        weight,
        inertia / share,
        stepS,
      ),
      false,
    );
  };

  // Compare both position conditions and limit switches at Rapier's float32
  // precision without rounding the measurements exposed to callers.
  const comparePosition = (joint: string, reading: number, threshold: number) => {
    const link = links.get(joint)!;
    const hinge = link.kind === "hinge";
    const scale = hinge ? RAD : mm;
    const stop = Math.fround(threshold * scale);
    const difference = Math.fround(reading * scale) - stop;
    // Both relative quaternion rotation and projecting a translation onto
    // an oblique guide compound rounding. Include travel back to a zero stop.
    const extent = hinge ? 1 : Math.max(Math.abs(link.low), Math.abs(link.high)) * units;
    const roundoff = 4 * 2 ** -23 * Math.max(extent, Math.abs(stop));
    return Math.abs(difference) <= roundoff ? 0 : difference;
  };

  const inContact = (piece: string, other: string) => {
    for (const stop of stops) {
      if (!stop.impacted) continue;
      for (const [a, b] of stop.pairs)
        if ((piece === a && other === b) || (piece === b && other === a)) return true;
    }
    for (const first of colliders.get(piece) ?? []) {
      for (const second of colliders.get(other) ?? []) {
        let loaded = false;
        world.contactPair(first, second, (manifold) => {
          for (let i = 0; i < manifold.numContacts(); i++) {
            if (manifold.contactImpulse(i) > 0) {
              loaded = true;
              break;
            }
          }
        });
        if (loaded) return true;
      }
    }
    return false;
  };

  const networkLinks = new Map(
    model.network?.outputs.map((o) => {
      const link = links.get(o.joint)!;
      return [link.child, { link, k: o.k }];
    }),
  );
  const obstructed = rods.size ? linkageContacts(world, ignoredPair, 0.002 * mm) : () => false;
  const network = model.network?.bind(
    [...links].map(([id, link]) => {
      let { low, high } = link;
      let lowContact: [string, string] | undefined, highContact: [string, string] | undefined;
      for (const stop of stops) {
        if (stop.body !== link.child) continue;
        const limit = stop.limit / units;
        if (stop.direction.dot(link.axis) > 0) {
          if (limit < high) {
            high = limit;
            highContact = stop.pairs[0];
          }
        } else if (-limit > low) {
          low = -limit;
          lowContact = stop.pairs[0];
        }
      }
      const bare = loadOf(link, "bare");
      if (link.kind === "slide") {
        // Breakaway depends on a small difference between motor thrust and
        // weight. Keep CAD precision instead of Rapier's float32 mass.
        bare.inertia = model.joints
          .find((j) => j.id === id)!
          .moves.reduce((sum, piece) => sum + pieces.get(piece)!.massG! / 1000, 0);
        bare.weight = -GRAVITY * bare.inertia * link.axis.z;
      }
      const self = networkLinks.get(link.child)!;
      const velocity = (item: typeof self, point: Vector3) =>
        item.link.kind === "slide"
          ? item.link.axis.clone().multiplyScalar(item.k * units)
          : item.link.axis
              .clone()
              .cross(point.clone().sub(item.link.origin))
              .multiplyScalar(item.k);
      return {
        id,
        low,
        high,
        lowContact,
        highContact,
        bare,
        position: () => measure(link).at,
        friction: link.resistance?.friction ?? 0,
        damping: link.resistance?.damping ?? 0,
        load: () => (looseBodies.size ? loadOf(link, "braking") : bare),
        push: (effort) => push(link, link.axis.clone(), effort, true),
        sample(direction) {
          let contact = false,
            blocked = false;
          let pair: [string, string] | undefined;
          for (let i = 0; i < link.child.numColliders(); i++) {
            const collider = link.child.collider(i);
            world.contactPairsWith(collider, (other) =>
              world.contactPair(collider, other, (manifold, flipped) => {
                const support = other.parent();
                const partner = support && networkLinks.get(support);
                for (let j = 0; j < manifold.numContacts(); j++) {
                  // A constrained pair can be touching before Rapier reports
                  // an impulse. A loose payload only transmits actual impulse.
                  const loaded = manifold.contactImpulse(j) > 0;
                  contact ||= loaded;
                  if (!loaded && manifold.contactDist(j) > 0) continue;
                  if (!partner && !support?.isFixed()) continue;
                  const local = flipped
                    ? manifold.localContactPoint2(j)
                    : manifold.localContactPoint1(j);
                  if (!local) continue;
                  const point = toVector3(local)
                    .applyQuaternion(toQuaternion(collider.rotation()))
                    .add(toVector3(collider.translation()));
                  const relative = velocity(self, point);
                  if (partner) relative.sub(velocity(partner, point));
                  // Two attached outputs share a single degree of freedom.
                  // A closing normal blocks it even when both bodies move.
                  const closing =
                    relative.dot(manifold.normal()) *
                    (flipped ? -1 : 1) *
                    Math.sign(self.k) *
                    direction;
                  if (closing > 1e-6 * relative.length()) {
                    blocked = true;
                    const moving = names.get(collider.handle),
                      obstacle = names.get(other.handle);
                    if (moving && obstacle) pair ??= [moving, obstacle];
                  }
                }
              }),
            );
          }
          return { rate: measure(link).rate, contact, blocked, pair };
        },
        align: (at, rate) => alignToParent(link, { at, rate }),
      };
    }),
    rodPorts,
  );
  if (network?.closed && obstructed()) throw Error("Linkage starts inside another collision shape");
  // A vertical pin sees zero gravity torque. At a travel limit the solver can
  // rectify the first floor impulse into spurious yaw. Start asleep only when
  // the posed assembly is strictly supported and nothing can disturb it.
  const passiveHinge = passive[0];
  if (
    ground.isDynamic() &&
    baseBottomMm === floorMm &&
    !excluded.length &&
    model.joints.length === 1 &&
    passiveHinge?.kind === "hinge" &&
    passiveHinge.axis.x === 0 &&
    passiveHinge.axis.y === 0 &&
    passiveHinge.parent === ground &&
    !network &&
    !geared &&
    !loose.size &&
    !external.length &&
    !drivers.length &&
    !model.command &&
    !controls.size &&
    !restitution
  ) {
    const contacts = mechanism.ground.flatMap((id) => {
      const piece = pieces.get(id)!;
      return (piece.collisionHulls ?? [piece.triangles]).flatMap((points) =>
        floorFootprint(points, floorMm, shown.get(id)),
      );
    });
    const hull = footprint(contacts);
    const { child } = passiveHinge;
    const { x, y } = toVector3(ground.worldCom())
      .multiplyScalar(ground.mass())
      .addScaledVector(toVector3(child.worldCom()), child.mass())
      .divideScalar(mm * (ground.mass() + child.mass()));
    const margin = world.integrationParameters.allowedLinearError / mm;
    if (
      hull.length >= 3 &&
      hull.every(([a, b], i) => {
        const [c, d] = hull[(i + 1) % hull.length]!;
        return (c - a) * (y - b) - (d - b) * (x - a) > margin * Math.hypot(c - a, d - b);
      })
    ) {
      ground.sleep();
      child.sleep();
    }
  }
  return {
    substepsPerTick: subdivisions,
    ...(geared
      ? {
          setGearDirection(direction: 1 | -1) {
            gearDirection = direction;
          },
          gearReading() {
            const { rate } = measure(geared);
            const { free, offset } = geared.backlash;
            const engaged = !free && (geared.gap === 0 || Math.abs(offset) >= geared.gap / 2);
            return {
              position: gearPosition,
              rate,
              motorRate: free ? (passiveGear(geared) ? shaftRate : free.travel / stepS) : rate,
              effort: gearEffort,
              gap: offset,
              engaged,
              stalled:
                engaged &&
                gearEffort !== 0 &&
                (Math.abs(rate) < 1e-5 * geared.noLoadSpeed! ||
                  settledAtLimit(geared, gearPosition, rate, gearEffort)),
            };
          },
        }
      : {}),
    excludedContacts,
    energy() {
      let translationalJ = 0;
      let rotationalJ = 0;
      let gravitationalJ = 0;
      world.forEachRigidBody((body) => {
        if (!body.isDynamic()) return;
        const mass = body.mass();
        const { x, y, z } = body.linvel();
        translationalJ += (0.5 * mass * (x * x + y * y + z * z)) / units ** 2;
        rotationalJ += (0.5 * inertiaAlong(body, body.angvel())) / units ** 2;
        gravitationalJ += mass * GRAVITY * (body.worldCom().z / units - floorMm * MM);
      });
      return {
        positiveExternalWorkJ,
        translationalJ,
        rotationalJ,
        gravitationalJ,
        totalJ: translationalJ + rotationalJ + gravitationalJ,
      };
    },
    advance(seconds) {
      if (!Number.isFinite(seconds) || seconds < 0 || seconds > MAX_ADVANCE_S)
        throw new RangeError(
          "Invalid simulation interval, expected 0 to " + MAX_ADVANCE_S + " seconds",
        );
      owed += seconds;
      // A frame sequence can land a few ulps below an exact tick boundary.
      const ticks = Math.floor(owed / tickS + 1e-12);
      owed = Math.max(0, owed - ticks * tickS);
      const until = elapsedSteps + ticks * subdivisions;
      while (elapsedSteps < until) {
        const boundary = (elapsedSteps + 1) * nominalStepS;
        if (network?.closed) {
          network.closed(nominalStepS, obstructed);
          time = boundary;
          elapsedSteps++;
          if (elapsedSteps % controlSteps === 0) network.controlTick?.();
          continue;
        }
        let end = boundary;
        // Coalesce floating-point representations of the same instant (e.g. 0.1 + 0.2).
        const epsilon = 4 * Number.EPSILON * boundary;
        // Rapier retains applied forces. Clear once per body before summing adjacent drives.
        for (const body of drivenBodies) {
          body.resetForces(false);
          body.resetTorques(false);
        }
        for (const load of external) {
          // Apply full loads between events. Averaging across an edge can hide
          // breakaway or cancel two successive impulses before either acts.
          load.active.set(0, 0, 0);
          if (load.end <= time + epsilon || load.vector.lengthSq() === 0) continue;
          if (load.start > time + epsilon) {
            end = Math.min(end, load.start);
            continue;
          }
          end = Math.min(end, load.end);
          load.active.copy(load.vector);
          if (load.link && !sweptBodies.has(load.body)) {
            const { at, rate } = measure(load.link);
            load.startAt = at;
            load.startRate = rate;
          }
          if (!load.restPoint) {
            load.moment.copy(load.active);
            load.body.addTorque(load.active.clone().multiplyScalar(units ** 2), true);
          } else {
            load.point
              .copy(load.restPoint)
              .applyQuaternion(toQuaternion(load.body.rotation()))
              .add(toVector3(load.body.translation()));
            load.moment
              .copy(load.point)
              .sub(toVector3(load.body.worldCom()))
              .divideScalar(units)
              .cross(load.active);
            load.body.addForceAtPoint(load.active.clone().multiplyScalar(units), load.point, true);
          }
        }
        if (boundary - end <= epsilon) end = boundary;
        if (ground.isDynamic() && (drivers.length || independent.length)) {
          supportedBodies.clear();
          if (floorSupports(ground)) supportedBodies.add(ground);
          else
            for (const body of bodies.values()) if (floorSupports(body)) supportedBodies.add(body);
          airborne = supportedBodies.size === 0;
        }
        if (pulseBrakes.length) end = brakeBoundary(end);
        for (const stop of loadedStops) {
          if (stop.lastSplit === elapsedSteps || !stop.loads.some((load) => load.active.lengthSq()))
            continue;
          const { at, rate, inertia, weight } = loadOf(stop.rotor);
          const gap = weight > 0 ? stop.high - at : at - stop.low;
          if (!weight || rate * weight < 0 || gap <= 4 * 2 ** -23 * Math.max(1, Math.abs(at)))
            continue;
          // Split at the estimated collision time under the current moment.
          // A shorter interval keeps large pulses from wrapping past a stop.
          const hit =
            (2 * gap) /
            (Math.abs(rate) + Math.sqrt(rate ** 2 + (2 * Math.abs(weight) * gap) / inertia));
          if (time + hit < end - epsilon && hit > nominalStepS * 1e-6) {
            end = time + hit;
            stop.lastSplit = elapsedSteps;
          }
        }
        if (approach || elbowStops.length) end = impactBoundary(end, epsilon);
        if (network?.refine) {
          const dt = network.refine(end - time);
          if (dt < end - time) end = time + dt;
        }
        const duration =
          end === boundary && time === elapsedSteps * nominalStepS ? nominalStepS : end - time;
        if (duration !== stepS) {
          stepS = duration;
          world.timestep = stepS;
        }
        network?.before(stepS);
        for (const driver of drivers) drive(driver);
        supply?.allocate(stepS);
        for (const group of slideGroups) resistSlides(group);
        for (const link of independent) resist(link);
        // At rest a seated stop balances an outward moment. Reapplying that
        // moment as a fresh impact every step can create rebound and work.
        for (const stop of loadedStops) {
          if (!stop.loads.some((load) => load.active.lengthSq())) continue;
          const { link, low, high } = stop;
          const { at, rate, axis } = measure(link);
          const eps = 4 * 2 ** -23 * Math.max(1, Math.abs(at));
          if (Math.abs(rate) * stepS > eps || (at > low + eps && at < high - eps)) continue;
          const net = loadOf(stop.rotor).weight;
          if ((at <= low + eps && net < 0) || (at >= high - eps && net > 0))
            push(link, axis, -net, false);
        }
        for (const load of external) if (load.active.lengthSq()) load.startPower = powerOf(load);
        // An inelastic impact removes relative speed. Solve it together with
        // the pivot and floor reactions so both bodies receive the impulse.
        const refining = elapsedSteps <= refineThrough;
        if (refining) {
          world.integrationParameters.numInternalPgsIterations = Math.max(32, normalPasses);
          for (const { unit, impact } of elbowStops) {
            if (!impact) continue;
            unit.configureMotorModel(rapier.MotorModel.AccelerationBased);
            unit.configureMotorVelocity(0, 1e6 / stepS);
          }
        }
        if (events) world.step(events, hooks);
        else world.step();
        if (flight) {
          // Rapier uses the final velocity of each of n equal substeps.
          // In free flight the exact constant-acceleration displacement
          // differs by -a*dt²/(2n). Never apply this to a contact impulse.
          const correction = -(stepS ** 2) / (2 * world.integrationParameters.numSolverIterations);
          for (const body of impactBodies) {
            const position = toVector3(body.translation()).addScaledVector(
              acceleration,
              correction,
            );
            position.z += landingCorrection;
            body.setTranslation(position, false);
          }
        }
        if (refining) {
          world.integrationParameters.numInternalPgsIterations = normalPasses;
          // Once a Rapier 0.12 motor is enabled, a zero coefficient can lock
          // the shaft. One float32 epsilon per second lets it release.
          for (const { unit, impact, link } of elbowStops)
            if (impact) unit.configureMotorVelocity(0, link.resistance ? 2 ** -23 : FREE_DAMPING);
        }
        for (const stop of stops) {
          stop.impacted = false;
          const { body, direction, limit } = stop;
          const pos = toVector3(body.translation());
          const penetration = pos.dot(direction) - limit;
          const sustained = stop.projected;
          const roundoff = stop.pairs.length ? 0 : 4 * 2 ** -23 * Math.abs(limit);
          stop.projected = penetration > roundoff;
          if (!stop.projected) continue;
          // Preserve separation on first impact. Repeated penetration from
          // contact is sustained compression, not a source of rebound energy.
          body.setTranslation(direction.clone().multiplyScalar(limit), false);
          const inward = direction.dot(body.linvel());
          body.setLinvel(
            direction.clone().multiplyScalar(sustained ? 0 : Math.min(0, inward)),
            false,
          );
          body.setRotation(new Quaternion(), false);
          body.setAngvel(new Vector3(), false);
          stop.impacted = inward > 0;
          for (const link of stop.descendants) alignToParent(link);
        }
        for (const stop of hingeStops) {
          const { link, low, high } = stop;
          const { at, rate } = measure(link);
          // Rewriting a resting float32 pose every step prevents sleep.
          const roundoff = 4 * 2 ** -23 * Math.max(1, Math.abs(at));
          stop.projected = at < low - roundoff || at > high + roundoff;
          if (!stop.projected) continue;
          // Rapier can leave a finite hinge beyond its limit under sustained
          // torque. Restore the pivot and remove only motion into the stop.
          const upper = at > high;
          const target = upper ? high : low;
          const retained = upper ? Math.min(0, rate) : Math.max(0, rate);
          const descendants = link.carried.slice(1).map((body) => {
            const child = byChild.get(body)!;
            const pose = measure(child);
            // An ideal coaxial hinge transmits no impulse about the shaft.
            // Preserve absolute spin and orientation until its own stop acts.
            if (child.parent === link.child && coaxial(link, child)) {
              const sign = child.axis.dot(link.axis);
              pose.at = Math.max(child.low, Math.min(child.high, pose.at + sign * (at - target)));
              pose.rate += sign * (rate - retained);
              if (
                (pose.at <= child.low && pose.rate < 0) ||
                (pose.at >= child.high && pose.rate > 0)
              )
                pose.rate = 0;
            }
            return { child, pose };
          });
          alignToParent(link, { at: target, rate: retained });
          for (const { child, pose } of descendants) alignToParent(child, pose);
        }
        network?.after(stepS);
        if (external.length) recordWork();
        if (geared) {
          const { at, rate } = measure(geared);
          if (geared.round) {
            // Rapier advances by the end velocity of each solver iteration.
            // Use that estimate only to unwrap the measured angle past half a turn.
            const meanRate = (previousGearRate + rate + (rate - previousGearRate) / smallSteps) / 2;
            const turn = 2 * Math.PI;
            gearPosition = at + turn * Math.round((gearPosition + meanRate * stepS - at) / turn);
          } else gearPosition = at;
          if (passiveGear(geared)) {
            finishCoast(geared, rate);
            previousGearRate = geared.backlash.free ? rate : shaftRate;
          } else previousGearRate = rate;
        }
        time = end;
        // Latch short impacts between feedback samples.
        for (const control of controls.values()) {
          if (elapsedSteps >= control.ticks * controlSteps || contacts.has(control.jointId))
            continue;
          const sensor = control.sensor();
          if (sensor.measurement === "contact" && inContact(sensor.piece, sensor.other))
            contacts.add(control.jointId);
        }
        if (end !== boundary) continue;
        elapsedSteps++;
        if (network?.controlTick && elapsedSteps % controlSteps === 0) network.controlTick();
        if (controls.size && elapsedSteps % controlSteps === 0) {
          // Read the completed step. All new targets take effect on the next one.
          const tick = elapsedSteps / controlSteps;
          for (const control of controls.values()) {
            const power =
              supply && (model.onPowerSample || (tick <= control.ticks && model.onControlSample))
                ? supply.reading(control.jointId)
                : undefined;
            if (power) model.onPowerSample?.(control.jointId, tick, power);
            if (tick > control.ticks) continue;
            const sensor = control.sensor();
            let value: number;
            if (sensor.measurement === "contact") {
              value = Number(contacts.delete(control.jointId));
            } else {
              const link = links.get(sensor.joint)!;
              const sample = measure(link);
              const scale = link.kind === "hinge" ? RAD : MM;
              if (sensor.measurement === "limit") {
                const [low, high] = model.joints.find((j) => j.id === sensor.joint)!.range;
                const lower = sensor.side === "low";
                const threshold = lower ? low + sensor.margin : high - sensor.margin;
                const difference = comparePosition(sensor.joint, sample.at / scale, threshold);
                value = Number(lower ? difference <= 0 : difference >= 0);
              } else value = (sensor.measurement === "position" ? sample.at : sample.rate) / scale;
            }
            if (model.onControlSample) {
              const driven = links.get(control.jointId)!;
              model.onControlSample({
                tick,
                joint: control.jointId,
                state: control.state(),
                target: control.target(),
                position: measure(driven).at / (driven.kind === "hinge" ? RAD : MM),
                feedback: { ...sensor, value },
                ...(power ? { power } : {}),
              });
            }
            control.advance(value, comparePosition);
          }
        }
      }
    },
    motions() {
      const motions = new Map<string, Matrix4>();
      const motionOf = (body: Rapier.RigidBody) =>
        new Matrix4().compose(
          toVector3(body.translation()).divideScalar(mm),
          toQuaternion(body.rotation()),
          new Vector3(1, 1, 1),
        );
      const place = (piece: string, motion: Matrix4 | null) => {
        const frame = reference?.get(piece);
        if (frame) motions.set(piece, motion ? motion.clone().multiply(frame) : frame.clone());
        else if (motion) motions.set(piece, motion);
      };
      const base = ground.isDynamic() ? motionOf(ground) : null;
      for (const piece of mechanism.ground) place(piece, base);
      for (const { joint, pieces: carried } of mechanism.joints) {
        const body = bodies.get(joint.id);
        if (!body) continue;
        const motion = motionOf(body);
        for (const piece of carried) place(piece, motion);
      }
      for (const [id, body] of loose) place(id, motionOf(body));
      for (const [id, body] of rodBodies) place(id, motionOf(body));
      if (offsetMm.lengthSq()) {
        const fromLocal = new Matrix4().makeTranslation(offsetMm);
        const toLocal = fromLocal.clone().invert();
        // Several pieces can share the same rigid motion.
        for (const motion of new Set(motions.values()))
          motion.premultiply(fromLocal).multiply(toLocal);
      }
      return motions;
    },
    position(jointId) {
      const link = links.get(jointId);
      if (!link) return null;
      const { at } = measure(link);
      return link.kind === "hinge" ? at / RAD : at / MM;
    },
    supportedBy(payloadId, supportId) {
      if (!loose.has(payloadId) || payloadId === supportId) return false;
      const payload = colliders.get(payloadId);
      const support = colliders.get(supportId);
      if (!payload || !support) return false;
      let supported = false;
      for (const a of payload)
        for (const b of support) {
          world.contactPair(a, b, (manifold, flipped) => {
            if (manifold.normal().z * (flipped ? 1 : -1) <= 0) return;
            for (let i = 0; i < manifold.numContacts(); i++) {
              if (manifold.contactImpulse(i) > 0) {
                supported = true;
                return;
              }
            }
          });
          if (supported) return true;
        }
      return false;
    },
    settled: () =>
      model.network
        ? model.network.settled() && [...loose.values()].every((b) => b.isSleeping())
        : drivers.every((d) => d === geared && !d.command && !gearDirection) &&
          external.every((load) => time >= load.end) &&
          [...bodies.values(), ...loose.values(), ground].every(
            (body) => !body.isDynamic() || body.isSleeping(),
          ),
    free() {
      events?.free();
      world.free();
    },
  };
}

/**
 * The hull's inertia for this mass, as Rapier works it out, read off a body of its own. Rapier 0.12
 * gets a hull's mass properties wrong when it is millimetres across in metres (its centre and
 * inertia come out as noise), so the hull is measured in millimetres and the result scaled back.
 */
function inertiaOf(
  rapier: RapierModule,
  world: Rapier.World,
  trianglesMm: Float32Array,
  kg: number,
): { principal: Rapier.Vector; frame: Rapier.Rotation } | null {
  // Compute the central tensor near the solid. Subtracting two large
  // parallel-axis terms in float32 can erase the inertia of a small part.
  const center = new Box3().setFromArray(trianglesMm).getCenter(new Vector3());
  const hull = rapier.ColliderDesc.convexHull(localVertices(trianglesMm, center));
  if (!hull) return null;
  const probe = world.createRigidBody(rapier.RigidBodyDesc.dynamic().setEnabled(false));
  world.createCollider(hull.setMass(kg), probe);
  const { x, y, z } = probe.principalInertia();
  const frame = probe.principalInertiaLocalFrame();
  world.removeRigidBody(probe);
  const least = kg * 1e-8;
  const principal = {
    x: Math.max(x * 1e-6, least),
    y: Math.max(y * 1e-6, least),
    z: Math.max(z * 1e-6, least),
  };
  return { principal, frame };
}
