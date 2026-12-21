import type { RigidBody } from "@dimforge/rapier3d-compat";
import { Matrix3, Quaternion, Vector3 } from "three";

function angularMobility(body: RigidBody, { x, y, z }: Vector3) {
  const m = body.effectiveWorldInvInertiaSqrt();
  return (
    (m.m11 * x + m.m12 * y + m.m13 * z) ** 2 +
    (m.m21 * x + m.m22 * y + m.m23 * z) ** 2 +
    (m.m31 * x + m.m32 * y + m.m33 * z) ** 2
  );
}

/** A torque pair accelerates the driven subtree and its parent oppositely.
 * Use the reduced subtree inertia about the hinge, not its first body's
 * inertia at the centre of mass. Translation constraints can reduce recoil. */
export function hingeResponse(
  parent: RigidBody,
  axis: Vector3,
  units: number,
  inertia: number,
  counts: ReadonlyMap<RigidBody, number>,
) {
  return 1 / (1 / inertia + (counts.get(parent) ?? 1) * angularMobility(parent, axis) * units ** 2);
}

// For n simultaneous brake impulses on one body, the squared norm of their
// sum is at most n times the sum of their squared norms in the mass metric.
export function brakeCounts(links: readonly { child: RigidBody; parent: RigidBody }[]) {
  const counts = new Map<RigidBody, number>();
  for (const { child, parent } of links) {
    for (const body of [child, parent]) {
      if (body.isDynamic()) counts.set(body, (counts.get(body) ?? 0) + 1);
    }
  }
  return counts;
}

export function passiveEffectiveMass(
  child: RigidBody,
  parent: RigidBody,
  axis: Vector3,
  kind: "hinge" | "slide",
  units: number,
  counts?: ReadonlyMap<RigidBody, number>,
  supported = false,
) {
  const a = counts?.get(child) ?? 1;
  const b = counts?.get(parent) ?? 1;
  if (kind === "hinge") {
    const mobility = a * angularMobility(child, axis) + b * angularMobility(parent, axis);
    return mobility > 0 ? 1 / (mobility * units ** 2) : 0;
  }
  // The slide pushes through the child's center, with the reaction at that same point.
  const lever = new Vector3().subVectors(child.worldCom(), parent.worldCom());
  // A compressive floor reaction removes only vertical translation. The base
  // can still slide laterally and rotate under an off-centre load.
  const translation = parent.invMass() * (supported ? axis.x ** 2 + axis.y ** 2 : 1);
  const mobility =
    a * child.invMass() + b * (translation + angularMobility(parent, lever.cross(axis)));
  return mobility > 0 ? 1 / mobility : 0;
}

function worldInertia(body: RigidBody, units: number) {
  const m = body.effectiveAngularInertia();
  return new Matrix3()
    .set(m.m11, m.m12, m.m13, m.m21, m.m22, m.m23, m.m31, m.m32, m.m33)
    .multiplyScalar(1 / units ** 2);
}

/** Solve for the pair's common acceleration with the brake holding, then
 * remove the child's share. Uniform gravity contributes no relative load. */
export function freePairLoad(
  {
    child,
    parent,
    kind,
    origin,
  }: {
    child: RigidBody;
    parent: RigidBody;
    kind: "hinge" | "slide";
    origin: Vector3;
  },
  axis: Vector3,
  units: number,
  loads: readonly {
    body: RigidBody;
    active: Vector3;
    moment: Vector3;
    restPoint: Vector3 | null;
  }[],
) {
  const spin = new Vector3().copy(parent.angvel());
  if (
    !spin.lengthSq() &&
    !loads.some((l) => (l.body === child || l.body === parent) && l.active.lengthSq())
  )
    return 0;
  const a = child.mass();
  const b = parent.mass();
  const reduced = (a * b) / (a + b);
  const force = new Vector3();
  const torque = new Vector3();
  const childTorque = new Vector3();
  for (const load of loads) {
    if (load.body !== child && load.body !== parent) continue;
    if (!load.active.lengthSq()) continue;
    if (load.restPoint)
      force.addScaledVector(load.active, (load.body === child ? b : -a) / (a + b));
    torque.add(load.moment);
    if (load.body === child) childTorque.add(load.moment);
  }
  const delta = new Vector3().subVectors(child.worldCom(), parent.worldCom()).divideScalar(units);
  // Even at constant spin the two centers require different accelerations.
  const centripetal = new Vector3().crossVectors(spin, delta);
  force.addScaledVector(spin.cross(centripetal), -reduced);
  torque.add(new Vector3().crossVectors(delta, force));
  if (kind === "slide" && !torque.lengthSq()) return axis.dot(force);
  // Parallel-axis contribution of both bodies about their shared center.
  const { x, y, z } = delta;
  const combined = new Matrix3()
    .set(
      y * y + z * z,
      -x * y,
      -x * z,
      -x * y,
      x * x + z * z,
      -y * z,
      -x * z,
      -y * z,
      x * x + y * y,
    )
    .multiplyScalar(reduced);
  const inertia = worldInertia(child, units);
  const other = worldInertia(parent, units);
  for (let i = 0; i < 9; i++)
    combined.elements[i] = combined.elements[i]! + inertia.elements[i]! + other.elements[i]!;
  const alpha = torque.applyMatrix3(combined.invert());
  force.addScaledVector(new Vector3().crossVectors(alpha, delta), -reduced);
  if (kind === "slide") return axis.dot(force);
  const rotation = parent.rotation();
  const pivot = origin
    .clone()
    .applyQuaternion(new Quaternion().copy(rotation))
    .add(parent.translation());
  const lever = new Vector3().subVectors(child.worldCom(), pivot).divideScalar(units);
  return childTorque.sub(alpha.applyMatrix3(inertia)).add(lever.cross(force)).dot(axis);
}

type PlanarBody = {
  pivot: Vector3;
  center: Vector3;
  kg: number;
  inertia: number;
  speed: number;
  force: Vector3;
  moment: number;
};

/** SI, absolute angular speeds, relative hinge coordinates all about the
 * same oriented axis. The first pivot is the support edge or base COM.
 * Solve for the base motion before deciding whether an elbow stop is loaded. */
export function planarHinges(
  axis: Vector3,
  bodies: [PlanarBody, PlanarBody] | [PlanarBody, PlanarBody, PlanarBody],
  support: "fixed" | "edge" | "flight",
  slide?: { velocity: Vector3; friction: number; stepS: number },
) {
  const mass = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  const load = [0, 0, 0];
  const first = [new Vector3(), new Vector3(), new Vector3()];
  const net = new Vector3();
  const bias = new Vector3();
  let kg = 0;
  for (let i = 0; i < bodies.length; i++) {
    const b = bodies[i]!;
    // At zero joint accelerations each rigid span contributes -omega² r
    // to every downstream pivot. Axial components vanish under projection.
    if (i > 0) {
      const parent = bodies[i - 1]!;
      bias.addScaledVector(b.pivot.clone().sub(parent.pivot), -(parent.speed ** 2));
    }
    const acceleration = bias
      .clone()
      .addScaledVector(b.center.clone().sub(b.pivot), -(b.speed ** 2));
    acceleration.addScaledVector(axis, -acceleration.dot(axis));
    const force = b.force.clone().addScaledVector(acceleration, -b.kg);
    net.add(force);
    kg += b.kg;
    const jacobian: Vector3[] = [];
    for (let j = 0; j <= i; j++) {
      const velocity = axis.clone().cross(b.center.clone().sub(bodies[j]!.pivot));
      jacobian.push(velocity);
      first[j]!.addScaledVector(velocity, b.kg);
      load[j]! += velocity.dot(force) + b.moment;
      for (let k = 0; k <= j; k++) mass[j]![k]! += b.inertia + b.kg * velocity.dot(jacobian[k]!);
    }
  }
  // Eliminate common translation in flight, then free rotation about
  // the COM or the loaded edge. A flat, stationary foot has neither DOF.
  if (support === "flight") {
    for (let j = 0; j < bodies.length; j++) {
      load[j]! -= first[j]!.dot(net) / kg;
      for (let k = 0; k <= j; k++) mass[j]![k]! -= first[j]!.dot(first[k]!) / kg;
    }
  }
  if (support === "edge" && slide) {
    // With the brake held, eliminate roll from the force balance along
    // the floor. Both tangential and normal reaction depend on skid acceleration.
    const tangent = new Vector3(0, 0, 1).cross(axis).normalize();
    const arm = first[0]!.dot(tangent);
    const roll = mass[0]![0]!;
    if (!(roll > 0)) return;
    const alpha = load[0]! / roll;
    const drag = arm * alpha - net.dot(tangent);
    const normal = first[0]!.z * alpha - net.z;
    const slope = kg - arm ** 2 / roll;
    const transfer = (first[0]!.z * arm) / roll;
    let acceleration = -slide.velocity.dot(tangent) / slide.stepS;
    const required = drag + slope * acceleration;
    if (Math.abs(required) > slide.friction * (normal - transfer * acceleration)) {
      const mu = Math.sign(required) * slide.friction;
      if (!(slope + mu * transfer > 0)) return;
      acceleration = (mu * normal - drag) / (slope + mu * transfer);
    }
    if (normal - transfer * acceleration <= 0) return;
    for (let j = 0; j < bodies.length; j++) load[j]! -= first[j]!.dot(tangent) * acceleration;
  }
  if (support !== "fixed") {
    if (!(mass[0]![0]! > 0)) return;
    for (let j = 1; j < bodies.length; j++) {
      const ratio = mass[j]![0]! / mass[0]![0]!;
      load[j]! -= ratio * load[0]!;
      for (let k = 1; k <= j; k++) mass[j]![k]! -= ratio * mass[k]![0]!;
    }
  }
  const inertia = mass[1]![1]!,
    tipInertia = mass[2]![2]!,
    cross = mass[2]![1]!;
  if (!(inertia > 0) || (bodies.length === 3 && !(inertia * tipInertia > cross ** 2))) return;
  return { inertia, weight: load[1]!, cross, tipInertia, tipWeight: load[2]! };
}

/** Eliminate a free joint from the two coupled acceleration equations. */
export function reduceFreeJoint(
  inertia: number,
  weight: number,
  cross: number,
  freeInertia: number,
  freeWeight: number,
) {
  if (!(freeInertia > 0)) return { inertia, weight };
  const ratio = cross / freeInertia;
  const reduced = inertia - ratio * cross;
  if (!(reduced > inertia * 1e-9)) return { inertia, weight };
  return { inertia: reduced, weight: weight - ratio * freeWeight };
}
