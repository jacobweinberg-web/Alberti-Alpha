import { Vector3 } from "three";

function vector(value: unknown) {
  if (!Array.isArray(value) || value.length !== 3 || !value.every(Number.isFinite))
    throw new Error("Expected a finite three-component vector");
  return new Vector3(...value);
}

export function readLoads(raw: unknown, field: "force_n" | "torque_n_mm") {
  if (raw === undefined) return [];
  if (!Array.isArray(raw) || raw.length > 64) throw new Error("Invalid simulation loads");
  return raw.map((entry: unknown) => {
    if (!entry || typeof entry !== "object") throw new Error("Expected a load");
    const {
      piece,
      [field]: direction,
      point_mm: point,
      start_s: start = 0,
      duration_s: duration,
    } = entry as Record<string, unknown>;
    if (
      typeof piece !== "string" ||
      (field === "torque_n_mm" && point != null) ||
      typeof start !== "number" ||
      !(start >= 0) ||
      typeof duration !== "number" ||
      !(duration > 0) ||
      start + duration > 3600 ||
      start + duration <= start
    )
      throw new Error("Invalid load or time interval");
    return {
      piece,
      start,
      end: start + duration,
      torque: field === "torque_n_mm",
      vector: vector(direction),
      pointMm: point == null ? null : vector(point),
    };
  });
}
