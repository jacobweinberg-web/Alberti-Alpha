import { networkLayout, solveFlow, type PowerNode } from "./shaftNetwork.ts";
import { Matrix4 } from "three";
import type { GearState, GearTrain } from "./gearTrain.ts";
import { networkMotor } from "./networkMotor.ts";
import { stopReaction } from "./networkStop.ts";
import { inputShaft } from "./inputShaft.ts";

interface BranchControls {
  readonly engaged: boolean;
  readonly jammed: boolean;
  readonly load_n_mm: number;
}
interface BranchEvent extends Partial<BranchControls> {
  readonly at_s: number;
}
export interface PowerBranch extends BranchControls {
  readonly shaft: string;
  readonly piece: string;
  readonly inertia_kg_m2: number;
  readonly events: readonly BranchEvent[];
}
export interface BranchReading {
  readonly piece: string;
  readonly rpm: number;
  readonly angleRad: number;
  readonly engaged: boolean;
  readonly jammed: boolean;
  readonly loadNmm: number;
  /** Undefined when the stopped mechanism has no unique load split. */
  readonly torqueNmm: number | undefined;
  readonly powerW: number;
}
export interface PowerWork {
  readonly dampingLossJ?: number;
  readonly storedJ?: number;
  readonly fractureJ?: number;
  readonly motorJ: number;
  readonly loadJ: number;
  readonly transmissionLossJ: number;
  readonly clutchLossJ: number;
  readonly jamLossJ: number;
  readonly kineticJ: number;
}

const rpm = Math.PI / 30;
const positive = (x: unknown): x is number => typeof x === "number" && x > 0 && Number.isFinite(x);
const load = (x: unknown): x is number => typeof x === "number" && x >= 0 && x <= 1e12;
const record = (x: unknown): x is Record<string, unknown> =>
  !!x && typeof x === "object" && !Array.isArray(x);
function event(x: unknown): x is BranchEvent {
  return (
    record(x) &&
    positive(x.at_s) &&
    x.at_s <= 3600 &&
    Object.keys(x).length > 1 &&
    Object.entries(x).every(
      ([k, v]) =>
        k === "at_s" ||
        (k === "load_n_mm"
          ? load(v)
          : (k === "engaged" || k === "jammed") && typeof v === "boolean"),
    )
  );
}
function branch(x: unknown): x is PowerBranch {
  return (
    record(x) &&
    Object.keys(x).length === 7 &&
    typeof x.shaft === "string" &&
    typeof x.piece === "string" &&
    /^[a-z][a-z0-9_]*$/.test(x.piece) &&
    positive(x.inertia_kg_m2) &&
    load(x.load_n_mm) &&
    typeof x.engaged === "boolean" &&
    typeof x.jammed === "boolean" &&
    Array.isArray(x.events) &&
    x.events.length <= 64 &&
    x.events.every(event) &&
    x.events.every((e, i, events) => !i || events[i - 1]!.at_s < e.at_s)
  );
}
const gearInertia = (train: GearTrain) =>
  train.shafts.reduce((sum, s) => sum + s.inertia_kg_m2 * s.ratio ** 2, 0);

function layout(train: GearTrain): PowerNode[] | null {
  if (train.kind === "network" || train.kind === "mechanism_network") return networkLayout(train);
  const { shafts } = train;
  if (
    train.kind !== "shared" ||
    train.edges !== undefined ||
    shafts.length !== 3 ||
    !(shafts[1]!.ratio < 0 && shafts[2]!.ratio > 0) ||
    !shafts.every(
      (s, i) =>
        s.id === ["driver", "driven", "output"][i] &&
        s.pieces.length === (i === 1 ? 2 : 1) &&
        s.pieces.join(",") === ["driver", "driven,pinion", "output"][i] &&
        s.carrier_ratio === undefined &&
        positive(s.inertia_kg_m2),
    )
  )
    return null;
  // Legacy compound trains charge one loss per wheel, with all meshed
  // inertia upstream. Keep that convention independent of shaft depth.
  return shafts.map((shaft, i) => ({
    shaft,
    parent: i ? 0 : -1,
    inertia: i ? 0 : gearInertia(train),
    gain: i ? train.efficiency : 1,
  }));
}

export function validBranches(
  train: GearTrain,
  branches: unknown,
): branches is readonly PowerBranch[] {
  const { shafts, efficiency } = train;
  if (
    train.coupling ||
    train.loop ||
    train.backlash_deg !== 0 ||
    train.load_n_mm !== 0 ||
    shafts[0]?.ratio !== 1 ||
    !positive(train.input_rpm * rpm) ||
    train.input_rpm > 1e6 ||
    !positive(train.torque_n_mm / 1000) ||
    train.torque_n_mm > 1e12 ||
    !positive(efficiency) ||
    efficiency > 1 ||
    !Array.isArray(branches) ||
    (branches.length < 1 && train.kind !== "mechanism_network") ||
    branches.length > shafts.length ||
    !branches.every(branch) ||
    new Set(branches.map((b) => b.shaft)).size !== branches.length ||
    new Set(branches.map((b) => b.piece)).size !== branches.length ||
    (train.kind === "shared" &&
      (branches.length !== 2 || branches.some((b) => b.shaft === "driver" || b.piece === "plate")))
  )
    return false;
  const nodes = layout(train);
  if (!nodes) return false;
  const assigned = new Set(shafts.flatMap((s) => s.pieces));
  for (const e of train.edges ?? [])
    if (e.kind !== "gear" && e.path_piece) assigned.add(e.path_piece);
  let inertia = nodes.reduce((sum, n) => sum + n.inertia / n.gain, 0);
  let demand = 0;
  for (const b of branches) {
    const node = nodes.find((n) => n.shaft.id === b.shaft);
    if (!node || assigned.has(b.piece)) return false;
    const ratio = Math.abs(node.shaft.ratio);
    const m = b.inertia_kg_m2 * ratio ** 2;
    if (!positive(m)) return false;
    inertia += m / node.gain;
    const loads = [b.load_n_mm, ...b.events.map((e) => e.load_n_mm ?? 0)];
    if (loads.some((value) => value > 0 && (value * ratio) / 1000 === 0)) return false;
    demand += (ratio * Math.max(...loads)) / node.gain;
  }
  return (
    Number.isFinite(demand) &&
    positive(inertia * (train.input_rpm * rpm) ** 2) &&
    positive((inertia * (train.input_rpm * rpm)) / (train.torque_n_mm / 1000))
  );
}

/** Input angle is the only coordinate of the rigid train. Clutches constrain rates,
 * never the accumulated phase of an attached wheel. All dynamics below use SI. */
export function createSharedPower(
  train: GearTrain,
  branches: readonly PowerBranch[],
  powered: boolean,
  gearMotions: (angle: number) => Map<string, Matrix4>,
) {
  const J = gearInertia(train);
  const stall = train.torque_n_mm / 1000;
  const free = train.input_rpm * rpm;
  const eta = train.efficiency;
  const motor = networkMotor(train.motor, train.torque_n_mm);
  const shaft = inputShaft(train);
  const command = () => (motor?.shutdown() ? 0 : direction);
  const stopAt = (sign: number) =>
    !train.obstruction
      ? sign * Infinity
      : sign > 0
        ? train.obstruction.low_rad
        : train.obstruction.high_rad - train.obstruction.period_rad;
  const nodes = layout(train)!;
  // Match the CAD breakaway screen, including accumulated path roundoff.
  const stallMargin = 8 * Number.EPSILON * (train.kind === "network" ? nodes.length : 1);
  const output = nodes.at(-1)!.shaft;
  const wheels = nodes
    .filter((n) => branches.some((b) => b.shaft === n.shaft.id))
    .map(({ shaft, gain }) => {
      const b = branches.find((b) => b.shaft === shaft.id)!;
      const r = shaft.ratio;
      return {
        ...b,
        gain,
        r,
        center: shaft.center_mm,
        m: b.inertia_kg_m2 * r * r,
        rate: 0,
        angle: 0,
      };
    });
  const schedule = wheels
    .flatMap((w) => w.events.map((change) => ({ w, change })))
    .sort((a, b) => a.change.at_s - b.change.at_s);
  let next = 0;
  let time = 0;
  let clockError = 0;
  let direction: 1 | -1 | 0 = powered ? 1 : 0;
  let angle = 0;
  let rate = 0;
  let motorJ = 0,
    loadJ = 0,
    transmissionLossJ = 0,
    clutchLossJ = 0,
    jamLossJ = 0;
  const energy = () =>
    0.5 * (J * rate ** 2 + wheels.reduce((sum, w) => sum + w.inertia_kg_m2 * w.rate ** 2, 0));

  function synchronize() {
    const attached = wheels.filter((w) => w.engaged);
    for (const w of wheels) {
      if (!w.engaged && w.jammed) {
        jamLossJ += 0.5 * w.inertia_kg_m2 * w.rate ** 2;
        w.rate = 0;
      }
    }
    if (attached.some((w) => w.jammed)) {
      jamLossJ += 0.5 * J * rate ** 2;
      rate = 0;
      for (const w of attached) {
        jamLossJ += 0.5 * w.inertia_kg_m2 * w.rate ** 2;
        w.rate = 0;
      }
      return;
    }
    // Simultaneous inelastic engagement conserves generalized angular momentum.
    const delta =
      attached.reduce((sum, w) => sum + w.inertia_kg_m2 * w.r * (w.rate - w.r * rate), 0) /
      attached.reduce((sum, w) => sum + w.m, J);
    clutchLossJ += 0.5 * J * delta ** 2;
    rate += delta;
    for (const w of attached) {
      clutchLossJ += 0.5 * w.inertia_kg_m2 * (w.rate - w.r * rate) ** 2;
      w.rate = w.r * rate;
    }
  }

  function balance(offset = shaft?.torque(), slope = 0, h = 0) {
    const s = Math.sign(rate) || Math.sign(offset ?? 0) || direction;
    const u = Math.abs(rate);
    const reverse = s !== direction;
    const enabled = !!direction && !motor?.shutdown();
    const torque =
      offset !== undefined
        ? s * offset - slope * u
        : !enabled
          ? 0
          : reverse
            ? -stall
            : stall * Math.max(0, (free - u) / free);
    const ports = new Map(
      wheels
        .filter((w) => w.engaged)
        .map((w) => [w.shaft, { m: w.m, L: (w.load_n_mm * Math.abs(w.r)) / 1000 }]),
    );
    const jams = wheels.filter((w) => w.engaged && w.jammed).length;
    const obstructed = !!s && angle === stopAt(s);
    // Eliminate midpoint shaft speed u + h*a. Only the solve sees the
    // additional slope. It is not another inertia or a load doing work.
    const terms = slope ? new Map(ports) : ports;
    if (slope) {
      const root = nodes[0]!.shaft.id;
      const p = ports.get(root);
      terms.set(root, { m: (p?.m ?? 0) + slope * h, L: p?.L ?? 0 });
    }
    const solved = solveFlow(
      nodes,
      terms,
      eta,
      torque,
      shaft ? Math.abs(torque) : stall,
      !u,
      jams > 0 || obstructed || (!shaft && !enabled && !u),
      stallMargin,
    );
    return {
      s,
      u,
      torque,
      ports,
      jams,
      enabled,
      obstructed,
      ...solved,
      tau: reverse || !enabled ? Infinity : (solved.A * free) / stall,
    };
  }

  function rotate(seconds: number) {
    // On each interval the linear motor gives exponential relaxation, or a
    // constant braking torque in reverse. Split at stops and port power zeros.
    let remaining = seconds;
    let splits = 0;
    while (remaining > 0) {
      const { s, u, flow, ports, blocked, A, B, a, tau, torque, enabled } = balance();
      if (blocked) {
        motor?.advance(remaining, torque * 1000, enabled);
        return;
      }
      const linear = Number.isFinite(tau);
      const stop =
        a < 0 && (!linear || u < -a * tau)
          ? linear
            ? -tau * Math.log1p(u / (a * tau))
            : -u / a
          : Infinity;
      let dt = Math.min(remaining, stop);
      if (linear && a < 0) {
        for (const p of flow) {
          if (p.h < 1 && p.L > 0) dt = Math.min(dt, tau * Math.log((-p.M * a) / p.L));
        }
      }
      // At most one reversal and one power zero per port on each monotone leg.
      if (!(dt > 0) || ++splits > 2 * nodes.length)
        throw new Error("Shared power solver failed to resolve a transition");
      function travel(t: number) {
        const x = t / tau;
        const dv = linear ? -a * tau * Math.expm1(-x) : a * t;
        const end = t === stop ? 0 : Math.max(0, u + dv);
        const distance = linear
          ? u * t + (x < 1e-4 ? a * t * t * (0.5 - x / 6 + (x * x) / 24) : tau * (a * t - dv))
          : ((u + end) * t) / 2;
        return { end, distance };
      }
      const limit = stopAt(s);
      const gap = s * (limit - angle);
      // Compare the actual rounded pose. The increment can be smaller
      // than the remaining gap by one ulp and still land on the stop.
      const hit = s * (angle + s * travel(dt).distance - limit) >= 0;
      if (hit) {
        // This leg is monotone. Stop the energy ledger at the impact time.
        let lo = 0;
        for (let i = 0; i < 52; i++) {
          const mid = (lo + dt) / 2;
          if (travel(mid).distance < gap) lo = mid;
          else dt = mid;
        }
      }
      const end = travel(dt).end;
      const distance = hit ? gap : travel(dt).distance;
      motor?.advance(
        dt,
        1000 * (linear ? stall * Math.max(0, 1 - travel(dt / 2).end / free) : torque),
        enabled,
      );
      const dk = ((end - u) * (end + u)) / 2;
      motorJ += A * dk + B * distance;
      for (const { M, L, h } of flow)
        transmissionLossJ += Math.max(0, (h - 1) * (M * dk + L * distance));
      for (const w of wheels) {
        const p = ports.get(w.shaft);
        if (!p) continue;
        loadJ += p.L * distance;
        w.angle += w.r * s * distance;
        w.rate = w.r * s * end;
      }
      angle = hit ? limit : angle + s * distance;
      rate = s * end;
      if (hit) {
        jamLossJ += 0.5 * wheels.reduce((m, w) => m + (w.engaged ? w.m : 0), J) * rate ** 2;
        rate = 0;
        for (const w of wheels) if (w.engaged) w.rate = 0;
      }
      remaining -= dt;
    }
  }

  function elasticStep(span: number, spring: NonNullable<typeof shaft>) {
    const dir = command();
    function trial(dt: number) {
      const { load } = spring.couple(dt, dir, (A, B) => {
        const solved = balance(A, B, dt / 2);
        const end = rate + solved.s * solved.a * dt;
        return { ...solved, end, velocity: (rate + end) / 2 };
      });
      const step = spring.predict(dt, dir, load.velocity, load.end);
      const target = angle + dt * load.velocity;
      const hit = load.velocity !== 0 && load.s * (target - stopAt(load.s)) >= 0;
      const reversal = rate !== 0 && load.s * load.end <= 0;
      return { load, step, target, hit, reversal, event: hit || reversal || step.failure };
    }
    let dt = span;
    let result = trial(dt);
    while (dt > 1e-8 && !result.event && spring.nearPeak(dt, rate, result.load.end, result.step)) {
      dt /= 2;
      result = trial(dt);
    }
    if (result.event) {
      // Localize the first discontinuity. Neither a downstream jam nor
      // losing shaft stiffness applies an impulse to the motor rotor.
      let lo = 0;
      for (let i = 0; i < 42; i++) {
        const mid = (lo + dt) / 2;
        const candidate = trial(mid);
        if (candidate.event) {
          dt = mid;
          result = candidate;
        } else lo = mid;
      }
    }
    const { load, step, target, hit, reversal } = result;
    const distance = Math.abs(dt * load.velocity);
    const dk = (load.end - rate) * load.velocity;
    motorJ += step.work;
    spring.commit(step);
    motor?.advance(dt, 1000 * step.effort, !!dir);
    for (const { M, L, h } of load.flow)
      transmissionLossJ += Math.max(0, (h - 1) * (M * dk + L * distance));
    if (hit)
      jamLossJ += 0.5 * wheels.reduce((m, w) => m + (w.engaged ? w.m : 0), J) * load.end ** 2;
    angle = hit ? stopAt(load.s) : target;
    rate = hit || reversal ? 0 : load.end;
    if (hit || reversal) spring.sync(rate);
    for (const w of wheels) {
      if (!w.engaged) continue;
      loadJ += load.ports.get(w.shaft)!.L * distance;
      w.angle += w.r * load.s * distance;
      w.rate = w.r * rate;
    }
    return dt;
  }

  function run(dt: number) {
    for (const w of wheels) {
      if (w.engaged || !w.rate) continue;
      const brake = w.load_n_mm / 1000 / w.inertia_kg_m2;
      const span = brake ? Math.min(dt, Math.abs(w.rate) / brake) : dt;
      const end = Math.sign(w.rate) * Math.max(0, Math.abs(w.rate) - brake * dt);
      w.angle += ((w.rate + end) * span) / 2;
      loadJ += 0.5 * w.inertia_kg_m2 * (w.rate ** 2 - end ** 2);
      w.rate = end;
    }
    if (!motor && !shaft) return rotate(dt);
    // Bound the constant-current approximation and cutoff delay even
    // when a caller advances a whole experiment in one call.
    let remaining = dt;
    while (remaining > 0) {
      const step = shaft
        ? elasticStep(Math.min(remaining, 1 / shaft.hz), shaft)
        : motor!.shutdown()
          ? remaining
          : Math.min(remaining, 1 / 1920);
      if (remaining - step === remaining) throw Error("Motor interval outside numeric range");
      if (!shaft) rotate(step);
      remaining -= step;
    }
  }

  return {
    drivenAngle: () => angle,
    setDirection(request: 1 | -1) {
      direction = request;
    },
    advance(seconds: number) {
      if (!direction || !positive(seconds)) return;
      // Compensate repeated frame durations so exact event boundaries agree
      // with a single call even after thousands of frames.
      const step = seconds - clockError;
      const until = time + step;
      clockError = until - time - step;
      while (next < schedule.length) {
        const at = schedule[next]!.change.at_s;
        if (at > until + 2 * Number.EPSILON * until) break;
        const boundary = Math.min(at, until);
        run(boundary - time);
        time = boundary;
        do {
          const { w, change } = schedule[next++]!;
          w.engaged = change.engaged ?? w.engaged;
          w.jammed = change.jammed ?? w.jammed;
          w.load_n_mm = change.load_n_mm ?? w.load_n_mm;
        } while (schedule[next]?.change.at_s === at);
        synchronize();
        shaft?.sync(rate);
      }
      if (until > time) run(until - time);
      time = until;
      if (motor) {
        // An event at the frame boundary changes the instantaneous load
        // without adding heat to the interval that just ended.
        const { torque, enabled } = balance();
        motor.advance(0, (shaft?.drive(command()) ?? torque) * 1000, enabled);
      }
    },
    settled: () =>
      !direction ||
      (next === schedule.length &&
        balance().blocked &&
        (!shaft || shaft.settled(command())) &&
        wheels.every((w) => !w.rate) &&
        (!motor || motor.settled())),
    state(): GearState {
      const { s, u, torque, ports, jams, B, blocked, a, flow, enabled, obstructed } = balance();
      let lossW = shaft?.dampingPower() ?? 0;
      const flows = new Map(
        flow.slice(1).map((p) => {
          const outputW = (p.M * a + p.L) * u;
          const loss = Math.max(0, (p.h - 1) * outputW);
          lossW += loss;
          return [p.id, { inputW: outputW * p.h, outputW, lossW: loss }];
        }),
      );
      const readings = new Map<string, BranchReading>();
      for (const w of wheels) {
        const p = ports.get(w.shaft);
        let effort = 0;
        if (p && direction) {
          if (!blocked) effort = w.m * a + p.L;
          else if (!torque || obstructed) effort = 0;
          else if (jams) effort = w.jammed ? (torque * w.gain) / jams : 0;
          else effort = (torque * p.L) / B;
        }
        readings.set(w.shaft, {
          piece: w.piece,
          rpm: w.rate / rpm,
          angleRad: w.angle,
          engaged: w.engaged,
          jammed: w.jammed,
          loadNmm: w.load_n_mm,
          torqueNmm: (s * effort * 1000) / w.r,
          powerW: effort * u,
        });
      }
      return {
        ...(shaft ? { shaft: shaft.reading() } : {}),
        ...(motor ? { motor: motor.reading() } : {}),
        ...(obstructed || jams
          ? {
              reaction: stopReaction(
                obstructed ? "obstruction" : "jam",
                s * torque * 1000,
                wheels.reduce((sum, w) => sum + (w.engaged ? Math.abs(w.r) * w.load_n_mm : 0), 0),
                obstructed ? s : 0,
                train.obstruction,
              ),
            }
          : {}),
        inputRpm: rate / rpm,
        outputRpm: (rate * output.ratio) / rpm,
        ...(train.edges ? { flows } : {}),
        inputTorqueNmm: (shaft?.drive(command()) ?? s * torque) * 1000,
        outputTorqueNmm: readings.get(output.id)?.torqueNmm ?? 0,
        lossW,
        engaged: !shaft?.broken,
        stalled: enabled && blocked && (!shaft || (!shaft.broken && shaft.settled(command()))),
        shaftRpm: new Map(train.shafts.map((shaft) => [shaft.id, (rate * shaft.ratio) / rpm])),
        branches: readings,
        work: {
          motorJ,
          loadJ,
          transmissionLossJ,
          clutchLossJ,
          jamLossJ,
          kineticJ: energy() + (shaft?.kinetic() ?? 0),
          ...(shaft && train.input_shaft?.shear_viscosity_mpa_s
            ? { dampingLossJ: shaft.dampingLoss() }
            : {}),
          ...(shaft ? { storedJ: shaft.potential(), fractureJ: shaft.reading().fractureJ } : {}),
        },
      };
    },
    motions() {
      const motions = gearMotions(angle);
      for (const w of wheels) {
        const [x, y] = w.center;
        motions.set(
          w.piece,
          new Matrix4()
            .makeTranslation(x, y, 0)
            .multiply(new Matrix4().makeRotationZ(w.angle))
            .multiply(new Matrix4().makeTranslation(-x, -y, 0)),
        );
      }
      return motions;
    },
  };
}
