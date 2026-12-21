import { Matrix4, Quaternion, Vector3 } from "three";

const invalid = () => new Error("Invalid inertia tensor");

function row(value: unknown): value is [number, number, number] {
  return (
    Array.isArray(value) &&
    value.length === 3 &&
    Number.isFinite(value[0]) &&
    Number.isFinite(value[1]) &&
    Number.isFinite(value[2])
  );
}

/** Local COM tensor in g mm² to design-frame principal axes and moments in kg m². */
export function readInertia(value: unknown, transform: Matrix4) {
  if (value == null) return null;
  if (!Array.isArray(value) || value.length !== 3) throw invalid();
  const [a, b, c]: unknown[] = value;
  if (!row(a) || !row(b) || !row(c)) throw invalid();
  const scale = Math.max(a[0], b[1], c[2]);
  if (
    !(scale > 0) ||
    Math.max(Math.abs(a[1] - b[0]), Math.abs(a[2] - c[0]), Math.abs(b[2] - c[1])) > 1e-10 * scale
  )
    throw invalid();
  const tensor = new Matrix4().set(...a, 0, ...b, 0, ...c, 0, 0, 0, 0, 1);
  const axes = new Matrix4().extractRotation(transform);
  if (!(Math.abs(axes.determinant() - 1) < 1e-8)) throw invalid();
  return principalAxes(tensor, axes, 1e-9);
}

function principalAxes(tensor: Matrix4, axes: Matrix4, conversion: number) {
  const rotation = new Matrix4();
  const m = tensor.elements;
  const scale = Math.max(m[0], m[5], m[10]);
  // Cyclic Jacobi rotations keep a right-handed frame even at repeated eigenvalues.
  // Each triple indexes two diagonal entries and their shared off-diagonal.
  for (let sweep = 0; sweep < 12; sweep++) {
    if (Math.max(Math.abs(m[6]), Math.abs(m[8]), Math.abs(m[1])) <= 1e-14 * scale) break;
    for (const [p, q, cross] of [
      [5, 10, 6],
      [10, 0, 8],
      [0, 5, 1],
    ] as const) {
      if (Math.abs(m[cross]) <= 1e-14 * scale) continue;
      const angle = Math.atan2(m[cross], (m[p] - m[q]) / 2) / 2;
      if (cross === 6) rotation.makeRotationX(angle);
      else if (cross === 8) rotation.makeRotationY(angle);
      else rotation.makeRotationZ(angle);
      axes.multiply(rotation);
      tensor.multiply(rotation).premultiply(rotation.transpose());
    }
  }
  const principal = new Vector3(m[0], m[5], m[10]).multiplyScalar(conversion);
  const { x, y, z } = principal;
  const largest = Math.max(x, y, z);
  if (
    !(Math.fround(Math.min(x, y, z)) > 0) ||
    !Number.isFinite(Math.fround(largest)) ||
    2 * largest > (x + y + z) * (1 + 1e-10)
  )
    throw invalid();
  const frame = new Quaternion().setFromRotationMatrix(axes).normalize();
  if (!Number.isFinite(frame.lengthSq())) throw invalid();
  return { principal, frame };
}

export interface MassProperties {
  kg: number;
  center: Vector3;
  principal: Vector3;
  frame: Quaternion;
}

/** All centers and principal axes must be in the same rigid-body frame. */
export function combineMassProperties(parts: readonly MassProperties[]): MassProperties {
  const kg = parts.reduce((sum, part) => sum + part.kg, 0);
  if (!(kg > 0) || !Number.isFinite(Math.fround(kg))) throw invalid();
  const center = new Vector3();
  for (const part of parts) center.addScaledVector(part.center, part.kg);
  center.divideScalar(kg);

  let xx = 0,
    yy = 0,
    zz = 0,
    xy = 0,
    xz = 0,
    yz = 0;
  for (const part of parts) {
    const axes = new Matrix4().makeRotationFromQuaternion(part.frame);
    const local = axes.clone().scale(part.principal).multiply(axes.transpose()).elements;
    const { x, y, z } = part.center.clone().sub(center);
    // Parallel-axis shift m (|r|² I − r rᵀ). Use perpendicular distances
    // directly so a large axial offset cannot erase a small radial moment.
    xx += local[0] + part.kg * (y * y + z * z);
    yy += local[5] + part.kg * (x * x + z * z);
    zz += local[10] + part.kg * (x * x + y * y);
    xy += local[1] - part.kg * x * y;
    xz += local[2] - part.kg * x * z;
    yz += local[6] - part.kg * y * z;
  }
  const tensor = new Matrix4().set(xx, xy, xz, 0, xy, yy, yz, 0, xz, yz, zz, 0, 0, 0, 0, 1);
  return { kg, center, ...principalAxes(tensor, new Matrix4(), 1) };
}
