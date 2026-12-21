import type { ControlSample } from "./controller.ts";

type Reading = NonNullable<ControlSample["power"]>;

function fields(raw: unknown, names: readonly string[]) {
  if (!raw || typeof raw !== "object") throw new Error("Expected power parameters");
  const data = raw as Record<string, number>;
  for (const key of names) if (!Number.isFinite(data[key])) throw new Error("Invalid " + key);
  return data;
}

function readBattery(raw: unknown) {
  if (raw === undefined) return null;
  const data = fields(raw, [
    "full_voltage_v",
    "empty_voltage_v",
    "internal_resistance_ohm",
    "capacity_ah",
    "initial_soc",
    "cutoff_v",
  ]);
  const full = data.full_voltage_v!,
    empty = data.empty_voltage_v!,
    resistance = data.internal_resistance_ohm!,
    capacity = data.capacity_ah! * 3600,
    soc = data.initial_soc!,
    threshold = data.cutoff_v!;
  if (!(
    full >= empty &&
    empty > 0 &&
    resistance >= 0 &&
    capacity > 0 &&
    Number.isFinite(capacity) &&
    soc >= 0 &&
    soc <= 1 &&
    threshold > 0 &&
    threshold < full
  ))
    throw new Error("Invalid battery");
  return {
    full,
    empty,
    resistance,
    capacity,
    soc,
    threshold,
    open: full,
    terminal: full,
    cutoff: (soc === 0 ? "empty" : null) as "empty" | "undervoltage" | null,
  };
}

const thermalFields = [
  "ambient_c",
  "initial_c",
  "winding_resistance_ohm",
  "thermal_capacity_j_per_c",
  "thermal_resistance_c_per_w",
  "shutdown_c",
] as const;

export type ThermalRatings = Readonly<Record<(typeof thermalFields)[number], number>>;

export function readThermal(raw: unknown, strict = false) {
  if (raw === undefined) return null;
  const data = fields(raw, thermalFields);
  if (strict && (Array.isArray(data) || Object.keys(data).length !== thermalFields.length))
    throw new Error("Unexpected motor thermal parameters");
  const ambient = data.ambient_c!,
    temperature = data.initial_c!,
    winding = data.winding_resistance_ohm!,
    capacity = data.thermal_capacity_j_per_c!,
    resistance = data.thermal_resistance_c_per_w!,
    threshold = data.shutdown_c!;
  if (!(
    ambient > -273.15 &&
    temperature > -273.15 &&
    winding > 0 &&
    capacity > 0 &&
    resistance > 0 &&
    threshold > ambient &&
    Number.isFinite(capacity * resistance)
  ))
    throw new Error("Invalid motor thermal parameters");
  return {
    ambient,
    temperature,
    winding,
    capacity,
    resistance,
    threshold,
    shutdown: temperature >= threshold,
    loss: 0,
  };
}

export function advanceThermal(
  t: NonNullable<ReturnType<typeof readThermal>>,
  dt: number,
  lossW: number,
) {
  // Use the smaller correction to avoid cancellation during both short
  // heating steps and long cooling intervals.
  const x = dt / (t.capacity * t.resistance);
  const equilibrium = t.ambient + lossW * t.resistance;
  const next =
    x > Math.LN2
      ? equilibrium + (t.temperature - equilibrium) * Math.exp(-x)
      : t.temperature - (t.ambient - t.temperature + lossW * t.resistance) * Math.expm1(-x);
  if (!Number.isFinite(next)) throw new Error("Invalid motor temperature");
  t.loss = lossW;
  t.temperature = next;
  if (next >= t.threshold) t.shutdown = true;
}

interface Motion {
  noLoadSpeed: number | null;
  rate: number;
  inertia: number;
  external: number;
  recoil?: number;
}

interface Motor {
  jam?: boolean;
  jamSeen?: boolean;
  idle: number;
  span: number;
  rated: number;
  thermal: ReturnType<typeof readThermal>;
  extra: number;
  current: number;
  requested: number;
  effort: number;
  command?:
    | undefined
    | {
        stall: number;
        atVoltage: (ratio: number) => number;
        apply: (effort: number, freeSpeedRatio: number) => void;
        motion: Motion;
      };
}

export function createSupply(raw: unknown, controllers: ReadonlyMap<string, unknown>) {
  if (raw === undefined) return null;
  if (!raw || typeof raw !== "object") throw new Error("Expected a power supply");
  const { max_current_a: cap, actuators } = raw as Record<string, unknown>;
  if (
    typeof cap !== "number" ||
    !Number.isFinite(cap) ||
    cap <= 0 ||
    !Array.isArray(actuators) ||
    !actuators.length ||
    actuators.length !== controllers.size
  )
    throw new Error("Expected a positive current limit and ratings for every controlled drive");
  const battery = readBattery((raw as Record<string, unknown>).battery);
  const motors = new Map<string, Motor>();
  let stallTotal = 0;
  for (const entry of actuators) {
    if (!entry || typeof entry !== "object") throw new Error("Expected actuator ratings");
    const {
      joint,
      idle_current_a: idle,
      stall_current_a: stall,
    } = entry as Record<string, unknown>;
    if (
      typeof joint !== "string" ||
      !controllers.has(joint) ||
      motors.has(joint) ||
      typeof idle !== "number" ||
      !(idle >= 0) ||
      typeof stall !== "number" ||
      !(stall > idle) ||
      !Number.isFinite(stall)
    )
      throw new Error("Each joint needs one finite stall current above its nonnegative idle draw");
    const { rated_voltage_v: rated, thermal } = entry as Record<string, unknown>;
    if (
      battery
        ? typeof rated !== "number" || !Number.isFinite(rated) || rated <= 0
        : rated !== undefined
    )
      throw new Error("Expected rated voltage only with a battery");
    motors.set(joint, {
      idle,
      span: stall - idle,
      rated: typeof rated === "number" ? rated : 1,
      thermal: readThermal(thermal),
      extra: 0,
      current: 0,
      requested: 0,
      effort: 0,
    });
    stallTotal += stall;
  }
  if (!Number.isFinite(stallTotal)) throw new Error("Total current out of range");
  // Keep the voltage solve and force application independent of rating order.
  const ordered = Array.from(motors.keys())
    .sort()
    .map((joint) => motors.get(joint)!);
  let overload = false;
  let peak = 0;
  let supply = 0;
  let limited = false;

  // Evaluate the torque-speed curve at one trial voltage for every active motor.
  const demand = (voltage: number) => {
    let idle = 0,
      extra = 0;
    let idleTerms = 0;
    for (const motor of ordered) {
      const command = motor.command;
      if (!command) throw new Error("Missing actuator command");
      const off = motor.thermal?.shutdown;
      const ratio = battery ? Math.min(1, voltage / motor.rated) : 1;
      motor.effort = off ? 0 : command.atVoltage(ratio);
      if (!Number.isFinite(motor.effort)) throw new Error("Invalid actuator demand");
      motor.extra =
        motor.span *
        (motor.jam && !off ? ratio : Math.min(1, Math.abs(motor.effort / command.stall)));
      motor.requested = off ? 0 : motor.idle + motor.extra;
      if (!off && motor.idle > 0) {
        idle += motor.idle;
        idleTerms++;
      }
      extra += motor.extra;
    }
    // Allow one relative rounding unit per addition, in either direction.
    // At the idle ceiling there is no current left for effort.
    if (idleTerms > 1 && Math.abs(idle - cap) <= (idleTerms - 1) * Number.EPSILON * cap) idle = cap;
    overload = idle > cap;
    const scale = overload ? 0 : extra > 0 ? Math.min(1, (cap - idle) / extra) : 1;
    return {
      scale,
      amps: overload ? 0 : Math.min(cap, idle + extra * scale),
      request: idle + extra,
    };
  };

  return {
    request(
      joint: string,
      stall: number,
      atVoltage: (ratio: number) => number,
      apply: (effort: number, freeSpeedRatio: number) => void,
      motion: Motion,
      jam = false,
    ) {
      const motor = motors.get(joint);
      if (!motor || !(stall > 0)) throw new Error("Invalid actuator demand");
      if (battery) {
        if (!motion.noLoadSpeed || !(motion.inertia > 0))
          throw new Error("Battery drive requires speed, effort and positive inertia");
        // At effort fraction x the rated shaft power is stall * speed * x(1-x).
        // Test the maximum excess over V * (idle + span * x) on [0, 1].
        const watts = stall * motion.noLoadSpeed;
        const x = Math.max(0, (1 - (motor.rated * motor.span) / watts) / 2);
        if (
          !Number.isFinite(watts) ||
          watts * x * (1 - x) > motor.rated * (motor.idle + motor.span * x)
        )
          throw new Error("Drive ratings exceed electrical input power for " + joint);
      }
      motor.jam = jam && !motor.thermal?.shutdown && !battery?.cutoff;
      if (motor.jam) motor.jamSeen = true;
      motor.command = { stall, atVoltage, apply, motion };
    },
    allocate(dt: number) {
      let voltage = 0;
      if (battery) {
        const b = battery;
        b.open = b.empty + (b.full - b.empty) * b.soc;
        voltage = b.open;
        if (!b.cutoff && b.threshold + b.resistance * demand(b.threshold).amps >= b.open)
          b.cutoff = "undervoltage";
        if (!b.cutoff && b.resistance > 0) {
          // I(V) is nondecreasing. Solve V = Voc - R I(V) without a one-step lag.
          let lo = 0,
            hi = b.open;
          for (let i = 0; i < 32; i++) {
            const mid = (lo + hi) / 2;
            if (mid + b.resistance * demand(mid).amps > b.open) hi = mid;
            else lo = mid;
          }
          voltage = lo;
        }
      }
      const result = demand(battery?.cutoff ? 0 : voltage);
      let duty = 1;
      if (battery) {
        const b = battery;
        if (!b.cutoff && voltage <= b.threshold) b.cutoff = "undervoltage";
        if (b.cutoff) duty = 0;
        else if (result.amps > 0) {
          duty = Math.min(1, (b.soc * b.capacity) / (result.amps * dt));
          b.soc = Math.max(0, b.soc - (result.amps * dt * duty) / b.capacity);
          if (duty < 1 || b.soc === 0) {
            b.soc = 0;
            b.cutoff = "empty";
          }
        }
        b.terminal = duty === 0 ? 0 : voltage;
      }
      if (duty > 0) peak = Math.max(peak, result.request);
      supply = result.amps * duty;
      limited = result.scale < 1 || duty < 1;
      for (const motor of ordered) {
        const t = motor.thermal;
        const amps = overload || t?.shutdown ? 0 : motor.idle + motor.extra * result.scale;
        motor.current = amps * duty;
        const command = motor.command!;
        let effort = motor.effort * result.scale * duty;
        if (battery) {
          const { rate, inertia, external, recoil } = command.motion;
          const loss = amps * amps * (t?.winding ?? 0) * duty;
          const watts = Math.min(voltage, motor.rated) * motor.current - loss;
          if (watts < -1e-10) throw new Error("Winding losses exceed supplied power");
          // Bound positive work through this step, including acceleration from rest.
          // This is a free-axis estimate before contacts and other joint impulses.
          const end = rate + ((external + effort) * dt) / inertia;
          // Also guard against the parent recoiling freely. A resisting load
          // cannot be relied on when contact breaks or an adjacent link yields.
          const free = recoil ? rate + (effort * dt) / recoil : rate;
          const output = Math.max(effort * rate, effort * end, effort * free);
          if (output > 0 && output > watts) {
            effort *= Math.max(0, watts) / output;
            limited = true;
          }
        }
        // Unloaded backlash consumes idle current. Only advance after voltage
        // and the fraction of the step with power have been resolved.
        const enabled = overload || t?.shutdown ? 0 : duty;
        command.apply(effort, enabled * (battery ? Math.min(1, voltage / motor.rated) : 1));
        motor.command = undefined;
        if (t) advanceThermal(t, dt, amps * amps * t.winding * duty);
      }
    },
    reading(joint: string): Reading {
      const motor = motors.get(joint)!;
      const t = motor.thermal;
      return {
        ...(motor.jamSeen ? { jam_current_bound: !!motor.jam, jam_current_bound_seen: true } : {}),
        requested_a: motor.requested,
        current_a: motor.current,
        supply_a: supply,
        limited,
        overload,
        peak_requested_supply_a: peak,
        ...(battery
          ? {
              battery: {
                soc: battery.soc,
                open_circuit_v: battery.open,
                terminal_v: battery.terminal,
                cutoff: battery.cutoff,
              },
            }
          : {}),
        ...(t
          ? {
              thermal: {
                temperature_c: t.temperature,
                copper_loss_w: t.loss,
                shutdown: t.shutdown,
              },
            }
          : {}),
      };
    },
  };
}
