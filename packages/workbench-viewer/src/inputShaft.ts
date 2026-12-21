import type { GearTrain } from "./gearTrain.ts";
import { materialFields, shaftMaterial, type FatigueCurve } from "./shaftMaterial.ts";

export interface InputShaft {
  readonly shear_viscosity_mpa_s?: number;
  readonly fatigue?: FatigueCurve;
  readonly length_mm: number;
  readonly outer_diameter_mm: number;
  readonly inner_diameter_mm: number;
  readonly shear_modulus_mpa: number;
  readonly failure_shear_mpa: number;
  readonly motor_inertia_kg_m2: number;
}
export type ShaftSection = Omit<InputShaft, "motor_inertia_kg_m2">;

export interface ShaftReading {
  readonly dampingLossJ?: number;
  readonly damage?: number;
  readonly cycles?: number;
  readonly failureMode?: "overload" | "fatigue";
  readonly brokenAtS?: number;
  readonly peakStressMpa?: number;
  readonly broken: boolean;
  readonly twistRad: number;
  readonly torqueNmm: number;
  readonly stressMpa: number;
  readonly failureStressMpa: number;
  readonly storedJ: number;
  readonly fractureJ: number;
  readonly motorRpm: number;
}

const rpm = Math.PI / 30;
export function inputShaft(train: GearTrain) {
  const spec = train.input_shaft;
  if (spec === undefined) return undefined;
  if (!spec || typeof spec !== "object" || Object.keys(spec).length !== 6 + materialFields(spec))
    throw Error("Invalid shaft parameters");
  const { k, polar, capacity, limit, c } = sectionProperties(spec);
  const material = shaftMaterial(spec, k, capacity, c);
  const { motor_inertia_kg_m2: J, failure_shear_mpa: strength } = spec;
  if (!Number.isFinite(J) || J <= 0) throw Error("Invalid motor inertia");
  const stall = train.torque_n_mm / 1000,
    free = train.input_rpm * rpm;
  const gears = train.shafts.reduce((sum, s) => sum + s.inertia_kg_m2 * s.ratio ** 2, 0);
  // Resolve the fastest unloaded relative mode and the motor's torque
  // slope. The CAD export uses the same bounds before enabling playback.
  const frequency = Math.sqrt(k * (1 / J + 1 / gears));
  const response = stall / (free * J);
  const hz = Math.max(1920, 20 * frequency, response, 10 * c * (1 / J + 1 / gears));
  if (
    ![
      polar,
      k,
      capacity,
      limit,
      0.5 * capacity * limit,
      gears,
      stall / J,
      J * free * free,
      k / J,
      frequency,
      response,
      hz,
    ].every((x) => x > 0 && Number.isFinite(x)) ||
    hz > 245760
  )
    throw Error("Input shaft exceeds simulation resolution");

  let twist = 0,
    speed = 0,
    broken = false;
  let elapsed = 0;
  let lossW = 0;
  const torque = () => (broken ? 0 : material.torque());
  const stored = () => 0.5 * k * twist * twist;
  const drive = (direction: number, w = speed) =>
    direction * stall * Math.min(1, Math.max(0, 1 - (direction * w) / free));

  // Eliminate the rotor velocity from the two midpoint equations. Each
  // motor regime gives an affine transmitted torque A - B * loadSpeed.
  // The same torque acts with opposite signs at the two shaft ends.
  function couple<T extends { velocity: number }>(
    dt: number,
    direction: number,
    solve: (A: number, B: number) => T,
  ) {
    const h = dt / 2,
      spring = broken ? 0 : k,
      impedance = broken ? 0 : k * h + c;
    function trial(push: number, drag: number) {
      const mass = J + h * drag;
      const denom = mass + impedance * h;
      const impulse = J * speed + h * push;
      const A = spring * (mass / denom) * twist + impedance * (impulse / denom);
      const B = impedance * (mass / denom);
      const load = solve(A, B);
      const mid = (impulse + h * (impedance * load.velocity - spring * twist)) / denom;
      return { load, mid };
    }
    const applied = direction * stall;
    let result = trial(applied, direction ? stall / free : 0);
    if (direction * result.mid < 0) result = trial(applied, 0);
    else if (direction * result.mid > free) result = trial(0, 0);
    return result;
  }

  function predict(dt: number, direction: number, velocity: number, finalLoad = velocity) {
    const { mid } = couple(dt, direction, () => ({ velocity }));
    const endSpeed = 2 * mid - speed;
    const endTwist = broken ? twist : twist + dt * (mid - velocity);
    const effort = drive(direction, mid);
    if (
      ![endSpeed, endTwist, effort, stored(), J * endSpeed ** 2, k * endTwist ** 2].every(
        Number.isFinite,
      )
    )
      throw Error("Shaft step exceeds numeric range");
    return {
      dt,
      relativeMid: mid - velocity,
      relativeEnd: endSpeed - finalLoad,
      endSpeed,
      endTwist,
      effort,
      work: effort * mid * dt,
      failure: !broken && material.sample(endTwist, endSpeed - finalLoad),
    };
  }
  function sync(loadSpeed: number) {
    if (!broken) {
      const rate = speed - loadSpeed;
      broken = material.sample(twist, rate, true);
      lossW = broken ? 0 : c * rate ** 2;
    }
  }
  return {
    get broken() {
      return broken;
    },
    hz,
    torque,
    drive,
    couple,
    predict,
    sync,
    dampingLoss: material.loss,
    dampingPower: () => lossW,
    nearPeak(dt: number, initialLoad: number, finalLoad: number, step: ReturnType<typeof predict>) {
      if (broken) return false;
      const before = speed - initialLoad,
        after = step.endSpeed - finalLoad;
      return material.nearPeak(dt, twist, before, after);
    },
    commit(step: ReturnType<typeof predict>) {
      speed = step.endSpeed;
      twist = step.endTwist;
      if (!broken) {
        elapsed += step.dt;
        material.dissipate(step.dt, step.relativeMid);
        broken = material.sample(twist, step.relativeEnd, true);
        lossW = broken ? 0 : c * step.relativeEnd ** 2;
      }
    },
    kinetic: () => 0.5 * J * speed ** 2,
    potential: () => (broken ? 0 : stored()),
    settled: (direction: number) =>
      Math.abs(drive(direction) - torque()) <= stall * 1e-8 &&
      (broken || Math.abs(speed) < free * 1e-8),
    reading(): ShaftReading {
      return {
        broken,
        twistRad: twist,
        torqueNmm: torque() * 1000,
        ...material.reading(),
        ...(broken && materialFields(spec) ? { brokenAtS: elapsed } : {}),
        failureStressMpa: strength,
        storedJ: broken ? 0 : stored(),
        fractureJ: broken ? stored() : 0,
        motorRpm: speed / rpm,
      };
    },
  };
}

export function sectionProperties(spec: ShaftSection) {
  const {
    length_mm: L,
    outer_diameter_mm: D,
    inner_diameter_mm: d,
    shear_modulus_mpa: G,
    failure_shear_mpa: strength,
  } = spec;
  if (
    ![L, D, d, G, strength].every(Number.isFinite) ||
    !(L > 0 && D > 0 && d >= 0 && D - d > 1e-9 * D && G > 0 && strength > 0)
  )
    throw Error("Invalid shaft geometry, strength or rotor inertia");
  const polar = (Math.PI / 32) * (D - d) * (D + d) * (D * D + d * d);
  const k = (G * polar) / L / 1000;
  const viscosity = Object.hasOwn(spec, "shear_viscosity_mpa_s") ? spec.shear_viscosity_mpa_s! : 0;
  const c = (viscosity * polar) / L / 1000;
  if (!Number.isFinite(viscosity) || viscosity < 0 || !Number.isFinite(c) || (viscosity > 0 && !c))
    throw Error("Invalid shear viscosity");
  const capacity = (strength * polar) / (D / 2) / 1000;
  const limit = capacity / k;
  if (
    ![polar, k, capacity, limit, (capacity * limit) / 2].every((x) => x > 0 && Number.isFinite(x))
  )
    throw Error("Invalid shaft section");
  return { polar, k, capacity, limit, c };
}
