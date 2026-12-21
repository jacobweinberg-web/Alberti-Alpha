/// <reference types="node" />
import { BoxGeometry, Quaternion, Vector3 } from "three";
import { createSimulation, loadRapier, SOLVER_PARAMETERS, type PhysicsPiece } from "./physics.ts";

type Release = {
  length_mm: number;
  width_mm: number;
  height_mm: number;
  mass_kg: number;
  angle_rad: number;
  contact_arms_mm?: [number, number];
  com_height_mm?: number;
  specific_inertia_mm2?: [number, number, number];
  pair_friction?: number;
};

function block(release: Release, friction: number): PhysicsPiece {
  const { length_mm: l, width_mm: b, height_mm: h, mass_kg: kg, angle_rad: a } = release;
  if (
    ![l, b, h, kg, a].every((v) => Number.isFinite(v) && v > 0) ||
    Math.max(l, b, h) > 1000 ||
    kg > 100 ||
    a >= Math.PI / 2
  )
    throw new Error("Invalid rocking initial condition");

  // The initial pivot is at y=0. Vary support geometry while keeping the
  // nominal mass and central inertia independent of the contact proxy.
  const arms = release.contact_arms_mm === undefined ? [b / 2, b / 2] : release.contact_arms_mm;
  if (
    !Array.isArray(arms) ||
    arms.length !== 2 ||
    !arms.every((arm) => Number.isFinite(arm) && arm > 0 && arm < b)
  )
    throw new Error("Invalid rocking contact arms");
  const span = arms[0]! + arms[1]!;
  const frame = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), a);
  const comHeight = release.com_height_mm ?? h / 2;
  if (!Number.isFinite(comHeight) || comHeight <= 0 || comHeight > h)
    throw new Error("Invalid rocking centre height");
  const center = new Vector3(0, arms[0], comHeight).applyQuaternion(frame);
  const geometry = new BoxGeometry(l, span, h)
    .translate(0, span / 2, h / 2)
    .rotateX(a)
    .toNonIndexed();
  const principal = new Vector3(b * b + h * h, l * l + h * h, l * l + b * b).multiplyScalar(
    kg / 12e6,
  );
  const moments = release.specific_inertia_mm2;
  if (moments !== undefined) {
    if (
      !Array.isArray(moments) ||
      moments.length !== 3 ||
      !moments.every((moment) => Number.isFinite(moment) && moment > 0 && moment <= 2e6) ||
      moments.some((moment, i) => moment > moments[(i + 1) % 3]! + moments[(i + 2) % 3]!)
    )
      throw new Error("Invalid rocking principal moments");
    principal.fromArray(moments).multiplyScalar(kg / 1e6);
  }
  return {
    id: "rock",
    massG: kg * 1000,
    centerOfMassMm: center.toArray(),
    inertia: { principal, frame },
    triangles: Float32Array.from(geometry.getAttribute("position").array),
    surfaceFriction: friction,
  };
}

async function trace(piece: PhysicsPiece, stepHz: 240 | 480) {
  const sim = createSimulation(
    await loadRapier(),
    { mounted: false, positions: new Map(), joints: [], pieces: [piece] },
    { stepHz },
  );
  try {
    // BED 92 column 4 matches atan2(R32, R33) in the archived rotation matrices.
    const up = new Vector3(0, 0, 1).applyQuaternion(piece.inertia!.frame);
    const transverse = new Vector3(0, 1, 0).applyQuaternion(piece.inertia!.frame);
    const axis = new Vector3();
    const angles = [Math.atan2(transverse.z, up.z)];
    let crossed = false;
    for (let i = 0; i < 3 * stepHz; i++) {
      sim.advance(1 / stepHz);
      const motion = sim.motions().get(piece.id)!;
      const r32 = axis.copy(transverse).transformDirection(motion).z;
      const angle = Math.atan2(r32, axis.copy(up).transformDirection(motion).z);
      if (!Number.isFinite(angle)) throw new Error("Invalid rocking angle");
      angles.push(angle);
      if ((crossed && angle >= 0) || Math.abs(angle) >= Math.PI / 2) break;
      if (angle < 0) crossed = true;
    }
    return angles;
  } finally {
    sim.free();
  }
}

if (import.meta.main) {
  process.stdin.setEncoding("utf8");
  let data = "";
  for await (const chunk of process.stdin) {
    data += chunk;
    if (data.length > 100000) throw new Error("Input too large");
  }
  const releases = JSON.parse(data);
  if (!Array.isArray(releases) || !releases.length || releases.length > 135)
    throw new Error("Expected 1 to 135 releases");
  const rapier = await loadRapier();
  const floor = new rapier.ColliderDesc(new rapier.HalfSpace({ x: 0, y: 0, z: 1 }));
  if (floor.frictionCombineRule !== rapier.CoefficientCombineRule.Average)
    throw new Error("Expected averaged friction");
  // The study gives a pair coefficient. The shared floor uses Rapier's default.
  const friction = 2 * 0.7 - floor.friction;
  const predictions = [];
  const blockCoefficients = [];
  for (const release of releases) {
    const pair = release.pair_friction;
    if (pair !== undefined && (!Number.isFinite(pair) || pair < floor.friction / 2 || pair > 10))
      throw new Error("Pair friction is outside the supported floor combination range");
    const blockMu = pair === undefined ? friction : 2 * pair - floor.friction;
    blockCoefficients.push(blockMu);
    const piece = block(release, blockMu);
    predictions.push({ 240: await trace(piece, 240), 480: await trace(piece, 480) });
  }
  process.stdout.write(
    JSON.stringify({
      rapier: rapier.version(),
      parameters: SOLVER_PARAMETERS,
      floor_mu: floor.friction,
      ...(blockCoefficients.every((mu) => mu === friction)
        ? { block_mu: friction }
        : { block_mu_by_release: blockCoefficients }),
      predictions,
    }),
  );
}
