import type { ShaftSection } from "./inputShaft.ts";

export interface FatigueCurve {
  readonly reference_amplitude_mpa: number;
  readonly reference_cycles: number;
  readonly exponent: number;
}

export function materialFields(s: ShaftSection) {
  return Number(Object.hasOwn(s, "fatigue")) + Number(Object.hasOwn(s, "shear_viscosity_mpa_s"));
}

// Three-point rainflow. The stack holds the unresolved reversals. Each
// prefix caches the damage of treating its open ranges as half cycles.
// A solver trial changes neither the stack nor the closed-cycle total.
export function rainflow(curve: FatigueCurve) {
  const { reference_amplitude_mpa: ref, reference_cycles: life, exponent } = curve;
  const stack = [{ stress: 0, residual: 0 }];
  let peak = 0,
    closed = 0,
    cycles = 0,
    damage = 0;
  function half(range: number) {
    return (0.5 / life) * (range / 2 / ref) ** exponent;
  }
  function sample(stress: number, commit: boolean) {
    if (!Number.isFinite(stress)) throw Error("Invalid shear stress");
    let n = stack.length;
    const last = stack[n - 1]!.stress;
    if (stress === last) return damage;
    const extendsLeg = n > 1 && Math.sign(stress - last) === Math.sign(last - stack[n - 2]!.stress);
    // At equilibrium the implicit solve can dither by a few ulps. Keep
    // the extremum until the total excursion resolves a new direction.
    if (!extendsLeg && Math.abs(stress - last) <= 1e-11 * peak) return damage;
    if (extendsLeg) n--;
    let paid = closed;
    while (n >= 2) {
      const b = stack[n - 1]!.stress;
      const range = Math.abs(b - stack[n - 2]!.stress);
      if (Math.abs(stress - b) < range) break;
      if (n === 2) {
        paid += half(range);
        if (commit) stack[0] = { stress: b, residual: 0 };
        const total = paid + half(Math.abs(stress - b));
        if (!commit) return total;
        n = 1;
        break;
      }
      paid += 2 * half(range);
      n -= 2;
    }
    const prev = stack[n - 1]!;
    const residual = prev.residual + half(Math.abs(stress - prev.stress));
    const total = paid + residual;
    if (commit) {
      peak = Math.max(peak, Math.abs(stress));
      if (!extendsLeg) cycles += 0.5;
      stack.length = n;
      stack.push({ stress, residual });
      closed = paid;
      damage = total;
    }
    return total;
  }
  return { sample, reading: () => ({ damage, cycles }) };
}

export function shaftMaterial(spec: ShaftSection, k: number, capacity: number, c: number) {
  const curve = spec.fatigue;
  const strength = spec.failure_shear_mpa;
  if (
    Object.hasOwn(spec, "fatigue") &&
    (!curve ||
      typeof curve !== "object" ||
      Object.keys(curve).length !== 3 ||
      ![curve.reference_amplitude_mpa, curve.reference_cycles, curve.exponent].every(
        Number.isFinite,
      ) ||
      !(
        curve.reference_amplitude_mpa > 0 &&
        curve.reference_amplitude_mpa < strength &&
        curve.reference_cycles >= 1 &&
        curve.exponent >= 1
      ) ||
      !Number.isFinite((strength / curve.reference_amplitude_mpa) ** curve.exponent))
  )
    throw Error("Invalid shear fatigue curve");
  const history = curve ? rainflow(curve) : undefined;
  let loss = 0,
    stress = 0,
    peak = 0,
    torque = 0;
  let failureMode: "overload" | "fatigue" | undefined;
  const effort = (twist: number, rate: number) => k * twist + c * rate;
  function sample(twist: number, rate: number, commit = false) {
    const t = effort(twist, rate);
    const signed = (t / capacity) * strength;
    if (!Number.isFinite(signed)) throw Error("Shaft stress outside numeric range");
    // A jam may jump straight past the overload limit. The fatigue
    // curve is only defined up to that first fracture.
    const damage = history?.sample(Math.max(-strength, Math.min(strength, signed)), commit) ?? 0;
    const mode = Math.abs(t) >= capacity ? "overload" : damage >= 1 ? "fatigue" : undefined;
    if (commit) {
      torque = t;
      stress = Math.abs(signed);
      peak = Math.max(peak, stress);
      failureMode = mode;
    }
    return mode !== undefined;
  }
  return {
    sample,
    torque: () => torque,
    dissipate(dt: number, relativeMid: number) {
      if (c) loss += dt * c * relativeMid ** 2;
    },
    // A viscous shaft can reach peak shear before peak twist. Test
    // slope reversal including the change in viscous effort.
    nearPeak(dt: number, twist: number, v0: number, v1: number) {
      const change = c * (v1 - v0);
      const start = k * dt * v0 + change,
        end = k * dt * v1 + change;
      return (
        start * end < 0 && (!!history || Math.abs(effort(twist, v0)) + Math.abs(start) >= capacity)
      );
    },
    reading: () => ({
      stressMpa: stress,
      peakStressMpa: peak,
      ...history?.reading(),
      ...(c ? { dampingLossJ: loss } : {}),
      ...(failureMode ? { failureMode } : {}),
    }),
    loss: () => loss,
  };
}
