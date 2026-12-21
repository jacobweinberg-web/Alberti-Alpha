/** Magnitude of dry journal friction in N m, based on the radial reaction at the shaft. */
export function bearingTorque(radiusM: number, coefficient: number, radialLoadN: number) {
  if (!Number.isFinite(radiusM) || radiusM <= 0)
    throw new RangeError("Expected a positive bearing radius");
  if (!Number.isFinite(coefficient) || coefficient < 0)
    throw new RangeError("Invalid bearing friction coefficient");
  if (!Number.isFinite(radialLoadN) || radialLoadN < 0)
    throw new RangeError("Invalid radial bearing load");
  const torque = radiusM * coefficient * radialLoadN;
  if (!Number.isFinite(torque)) throw new RangeError("Bearing torque overflow");
  return torque;
}

/** Rigid shaft in two identical bearings. Runout is one-sided centre displacement from nominal. */
export function clearanceBounds(radialClearanceMm: number, spanMm: number, overhangMm: number) {
  if (!Number.isFinite(radialClearanceMm) || radialClearanceMm < 0)
    throw new RangeError("Invalid radial clearance");
  if (!Number.isFinite(spanMm) || spanMm <= 0)
    throw new RangeError("Expected a positive bearing span");
  if (!Number.isFinite(overhangMm) || overhangMm < 0) throw new RangeError("Invalid overhang");
  // Worst case has the shaft touching opposite sides at the two bearing planes.
  const slope = 2 * (radialClearanceMm / spanMm);
  const runoutMm = radialClearanceMm + overhangMm * slope;
  if (!Number.isFinite(runoutMm)) throw new RangeError("Bearing runout overflow");
  return { tiltDeg: (Math.atan(slope) * 180) / Math.PI, runoutMm };
}
