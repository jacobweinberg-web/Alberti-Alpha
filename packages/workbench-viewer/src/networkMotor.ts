import { advanceThermal, readThermal, type ThermalRatings } from "./supply.ts";

export interface NetworkMotor {
  readonly idle_current_a: number;
  readonly stall_current_a: number;
  readonly thermal: ThermalRatings;
}

export interface NetworkMotorReading {
  readonly temperatureC: number;
  readonly currentA: number;
  readonly lossW: number;
  readonly shutdown: boolean;
}

/** One rated motor drives the entire tree. Use its signed shaft effort, not
 * the sum of branch powers, which vanishes even at a powered hard stop. */
export function networkMotor(raw: unknown, stallNmm: number) {
  if (raw === undefined) return undefined;
  if (!raw || typeof raw !== "object" || Array.isArray(raw) || Object.keys(raw).length !== 3)
    throw new Error("Expected shaft motor current and thermal ratings");
  const { idle_current_a: idle, stall_current_a: stall, thermal } = raw as Record<string, unknown>;
  const t = readThermal(thermal, true);
  if (
    !t ||
    !Number.isFinite(stallNmm) ||
    stallNmm <= 0 ||
    typeof idle !== "number" ||
    !(idle >= 0) ||
    typeof stall !== "number" ||
    !(stall > idle) ||
    !Number.isFinite(stall)
  )
    throw new Error("Invalid shaft motor ratings");
  const maxLoss = stall * stall * t.winding;
  if (
    !(t.capacity * t.resistance > 0) ||
    !(maxLoss > 0) ||
    !Number.isFinite(maxLoss) ||
    !Number.isFinite(t.ambient + maxLoss * t.resistance)
  )
    throw new Error("Shaft motor heating outside numeric range");

  let currentA = 0;
  return {
    shutdown: () => t.shutdown,
    settled() {
      const equilibrium = t.ambient + currentA * currentA * t.winding * t.resistance;
      return equilibrium <= t.threshold && Math.abs(t.temperature - equilibrium) <= 1e-5;
    },
    advance(dtS: number, torqueNmm: number, energized: boolean) {
      if (!Number.isFinite(dtS) || dtS < 0 || !Number.isFinite(torqueNmm))
        throw new Error("Invalid shaft motor step");
      const load = Math.min(1, Math.abs(torqueNmm) / stallNmm);
      const amps = energized && !t.shutdown ? idle + (stall - idle) * load : 0;
      if (dtS) advanceThermal(t, dtS, amps * amps * t.winding);
      currentA = t.shutdown ? 0 : amps;
    },
    reading(): NetworkMotorReading {
      return {
        temperatureC: t.temperature,
        currentA,
        lossW: currentA * currentA * t.winding,
        shutdown: t.shutdown,
      };
    },
  };
}
