import type * as Rapier from "@dimforge/rapier3d-compat";
import { Box3, Matrix4, type Mesh, Quaternion, Vector3 } from "three";

/** Extreme coordinate along a world axis for the polyhedra used by slide sweeps. */
function support(collider: Rapier.Collider, axis: Vector3) {
  const { x, y, z, w } = collider.rotation();
  const local = axis.clone().applyQuaternion(new Quaternion(x, y, z, w).normalize().invert());
  const offset = axis.dot(collider.translation());
  const shape = collider.shape;
  if ("halfExtents" in shape) {
    const half = collider.halfExtents();
    return (
      offset + Math.abs(local.x * half.x) + Math.abs(local.y * half.y) + Math.abs(local.z * half.z)
    );
  }
  if (!("vertices" in shape) || !(shape.vertices instanceof Float32Array)) return Infinity;
  let max = -Infinity;
  const point = new Vector3();
  for (let i = 0; i < shape.vertices.length; i += 3)
    max = Math.max(max, point.fromArray(shape.vertices, i).dot(local));
  return offset + max;
}

/** A grazing cast can report a hit across an air gap. A separating plane
 * parallel to travel proves the two shapes stay apart for the entire stroke. */
export function separatedAlongSlide(
  moving: Rapier.Collider,
  fixed: Rapier.Collider,
  direction: Vector3,
  normal: Vector3,
) {
  // The reported normal can itself be noisy, especially over a flat plate.
  const axis = new Vector3();
  const separated = () => support(moving, axis) < -support(fixed, axis.clone().negate());
  for (const key of ["x", "y", "z"] as const) {
    if (direction[key] || !normal[key]) continue;
    axis.set(0, 0, 0);
    axis[key] = Math.sign(normal[key]);
    if (separated()) return true;
  }
  axis.crossVectors(direction, normal).cross(direction);
  return axis.lengthSq() > 0 && separated();
}

/** Keep complex or open meshes as triangles. Bound the quadratic plane test at build time. */
export function closedConvex(t: Float32Array): boolean {
  if (t.length < 36 || t.length % 9 || t.length > 128 * 9) return false;
  const points: Vector3[] = [];
  const edges = new Set<string>();
  for (let i = 0; i < t.length; i += 3) points.push(new Vector3().fromArray(t, i));
  const delta = new Vector3();
  for (let i = 0; i < points.length; i += 3) {
    const a = points[i],
      b = points[i + 1],
      c = points[i + 2];
    if (!a || !b || !c) return false;
    const normal = b.clone().sub(a).cross(delta.subVectors(c, a));
    if (!normal.lengthSq()) return false;
    normal.normalize();
    let side = 0;
    for (const point of points) {
      const distance = normal.dot(delta.subVectors(point, a));
      if (Math.abs(distance) < 1e-6) continue;
      if (side * distance < 0) return false;
      side = Math.sign(distance);
    }
    if (!side) return false;
    for (const [from, to] of [
      [a, b],
      [b, c],
      [c, a],
    ] as const) {
      const key = from.toArray().join(",") + "/" + to.toArray().join(",");
      if (edges.has(key)) return false;
      edges.add(key);
    }
  }
  for (const edge of edges) if (!edges.has(edge.split("/").reverse().join("/"))) return false;
  return true;
}

const pairKey = (a: number, b: number) => (a < b ? `${a}:${b}` : `${b}:${a}`);

/** Exclude only the overlapping collider pair. Other pieces on those bodies can be stops. */
export function contactFilter(
  rapier: typeof Rapier,
  world: Rapier.World,
  owner: ReadonlyMap<number, Rapier.RigidBody>,
  looseBodies: ReadonlySet<Rapier.RigidBody>,
  overlap: number,
  frames: ReadonlyMap<number, Matrix4>,
  seats: readonly { gear: Rapier.Collider[]; driven: Rapier.Collider[] }[] = [],
  grazes?: (
    a: Rapier.Collider,
    b: Rapier.Collider,
    bodyA: Rapier.RigidBody,
    bodyB: Rapier.RigidBody,
  ) => boolean,
) {
  const ignored = new Set<string>();
  const tangent = new Set<string>();
  const excluded: { a: number; b: number; depth: number }[] = [];
  // The animated shaft is fixed in Rapier. Its mating face must not brake the
  // output as if it were a stationary support. Other contacts still act as stops.
  for (const seat of seats)
    for (const a of seat.gear)
      for (const b of seat.driven) {
        ignored.add(pairKey(a.handle, b.handle));
        a.setActiveHooks(rapier.ActiveHooks.FILTER_CONTACT_PAIRS);
        b.setActiveHooks(rapier.ActiveHooks.FILTER_CONTACT_PAIRS);
      }
  const colliders: Rapier.Collider[] = [];
  world.forEachCollider((collider) => colliders.push(collider));
  for (const [index, a] of colliders.entries()) {
    for (const b of colliders.slice(index + 1)) {
      const bodyA = owner.get(a.handle);
      const bodyB = owner.get(b.handle);
      if (!bodyA || !bodyB) continue;
      if (bodyA === bodyB) {
        // A lock can move one part into its carrier before they are fused.
        // Pieces that moved together retain their original rigid interfaces.
        if (!frames.size) continue;
        const left = frames.get(a.handle);
        const right = frames.get(b.handle);
        if (left === right || (left && right && left.equals(right))) continue;
        if (ignored.has(pairKey(a.handle, b.handle))) continue;
      }
      if (a.isSensor() || b.isSensor()) continue;
      if (grazes?.(a, b, bodyA, bodyB)) {
        tangent.add(pairKey(a.handle, b.handle));
        a.setActiveHooks(rapier.ActiveHooks.FILTER_CONTACT_PAIRS);
        b.setActiveHooks(rapier.ActiveHooks.FILTER_CONTACT_PAIRS);
      }
      // The floor is already below every fixed mesh vertex. Rapier 0.12 can
      // report phantom mesh/half-space overlap when that plane is translated.
      if (bodyA.isFixed() && bodyB.isFixed()) {
        const { HalfSpace, TriMesh } = rapier.ShapeType;
        if (
          (a.shapeType() === HalfSpace && b.shapeType() === TriMesh) ||
          (b.shapeType() === HalfSpace && a.shapeType() === TriMesh)
        )
          continue;
      }
      const contact = a.contactCollider(b, 0);
      if (!contact || contact.distance > -overlap) continue;
      if (looseBodies.has(bodyA) || looseBodies.has(bodyB))
        throw new Error("Loose payload starts inside another collision shape");
      excluded.push({ a: a.handle, b: b.handle, depth: -contact.distance });
      if (bodyA === bodyB) continue;
      ignored.add(pairKey(a.handle, b.handle));
      a.setActiveHooks(rapier.ActiveHooks.FILTER_CONTACT_PAIRS);
      b.setActiveHooks(rapier.ActiveHooks.FILTER_CONTACT_PAIRS);
    }
  }
  const ignoredPair = (a: number, b: number) => ignored.has(pairKey(a, b));
  const hooks: Rapier.PhysicsHooks = {
    filterContactPair: (a, b) => {
      if (ignoredPair(a, b)) return null;
      // Keep the contact manifold for sensors, without a false blocking impulse.
      return tangent.has(pairKey(a, b))
        ? rapier.SolverFlags.EMPTY
        : rapier.SolverFlags.COMPUTE_IMPULSE;
    },
    filterIntersectionPair: () => true,
  };
  // Rapier only runs hooks on a step given an event queue.
  const events = ignored.size || tangent.size ? new rapier.EventQueue(false) : null;
  return { hooks, events, excluded, ignoredPair };
}

export function readCollisionHulls(raw: unknown, transform: Matrix4) {
  if (raw === undefined) return undefined;
  if (!Array.isArray(raw) || !raw.length || raw.length > 24)
    throw new Error("Expected 1 to 24 collision hulls");
  return raw.map((coords: unknown) => {
    if (
      !Array.isArray(coords) ||
      coords.length < 12 ||
      coords.length > 3072 ||
      coords.length % 3 ||
      !coords.every(Number.isFinite)
    )
      throw new Error("Invalid collision vertices");
    const points = new Float32Array(coords.length);
    const p = new Vector3();
    for (let i = 0; i < coords.length; i += 3)
      p.fromArray(coords, i).applyMatrix4(transform).toArray(points, i);
    if (!points.every(Number.isFinite)) throw new Error("Invalid transformed collision vertices");
    return points;
  });
}

export function hardwarePoints(mesh: Mesh, rest: Matrix4, origin = mesh.position) {
  const transform = new Matrix4().compose(origin, mesh.quaternion, mesh.scale).premultiply(rest);
  const positions = mesh.geometry.getAttribute("position");
  const points = new Float32Array(positions.count * 3);
  const point = new Vector3();
  for (let i = 0; i < positions.count; i++) {
    point
      .fromBufferAttribute(positions, i)
      .applyMatrix4(transform)
      .toArray(points, 3 * i);
  }
  if (!points.every(Number.isFinite)) throw new Error("Invalid hardware vertices");
  return points;
}

// Closed linkages have one shared coordinate. Test the assembled pose
// without letting independent contact impulses pull the pin pairs apart.
export function linkageContacts(
  world: Rapier.World,
  ignored: (a: number, b: number) => boolean,
  tolerance: number,
) {
  const shapes: { c: Rapier.Collider; body: Rapier.RigidBody; rest: Box3; box: Box3 }[] = [];
  world.forEachCollider((c) => {
    const body = c.parent();
    if (!body || c.isSensor()) return;
    const shape = c.shape;
    const rest = new Box3();
    if ("halfExtents" in shape) {
      rest.max.copy(c.halfExtents());
      rest.min.copy(rest.max).negate();
    } else if ("vertices" in shape && shape.vertices instanceof Float32Array) {
      rest.setFromArray(shape.vertices);
    } else if ("normal" in shape) {
      // Rapier 0.12 reverses some half-space distances when the plane
      // is the second shape. The only half-space is the horizontal floor.
      rest.min.setScalar(-Infinity);
      rest.max.set(Infinity, Infinity, 0);
    } else {
      rest.min.setScalar(-Infinity);
      rest.max.setScalar(Infinity);
    }
    rest.translate(new Vector3().copy(c.translation()));
    shapes.push({ body, c, rest, box: rest.clone() });
  });
  const moving = shapes.filter((s) => s.body.isDynamic());
  const pairs = moving.map(
    (a) =>
      [
        a,
        shapes.filter(
          (b) =>
            a.body !== b.body &&
            (!b.body.isDynamic() || b.c.handle > a.c.handle) &&
            !ignored(a.c.handle, b.c.handle),
        ),
      ] as const,
  );
  const pose = new Matrix4(),
    scale = new Vector3(1, 1, 1),
    turn = new Quaternion(),
    shift = new Vector3();
  return () => {
    world.propagateModifiedBodyPositionsToColliders();
    for (const { body, box, rest } of moving) {
      pose.compose(shift.copy(body.translation()), turn.copy(body.rotation()), scale);
      box.copy(rest).applyMatrix4(pose);
    }
    for (const [a, others] of pairs)
      for (const b of others) {
        if (!a.box.intersectsBox(b.box)) continue;
        if ("normal" in b.c.shape) {
          if (a.box.min.z < b.box.max.z - tolerance) return true;
          continue;
        }
        const hit = a.c.contactCollider(b.c, 0);
        if (hit && hit.distance < -tolerance) return true;
      }
    return false;
  };
}
