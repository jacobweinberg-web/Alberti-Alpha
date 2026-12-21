import { Matrix4 } from "three";
import { materialFields, shaftMaterial } from "./shaftMaterial.ts";
import type { GearTrain, GearState } from "./gearTrain.ts";
import {
  inputShaft,
  sectionProperties,
  type ShaftSection,
  type ShaftReading,
} from "./inputShaft.ts";
import { networkLayout, type EdgeReading } from "./shaftNetwork.ts";
import { networkMotor } from "./networkMotor.ts";
import type { PowerBranch, BranchReading } from "./sharedPower.ts";

export interface Span extends ShaftSection {
  readonly shaft: string;
  readonly hub_inertia_kg_m2: number;
  readonly driven_inertia_kg_m2: number;
}
export interface SpanReading extends ShaftReading {
  readonly connected: boolean;
  readonly peakStressMpa: number;
}

const rpm = Math.PI / 30;
const positive = (v: number) => v > 0 && Number.isFinite(v);
type Wheel = ReturnType<typeof wheel>;
function wheel(b: PowerBranch, r: number) {
  return { ...b, r, m: b.inertia_kg_m2 * r * r, rate: 0, angle: 0 };
}

// Coordinates are divided by the signed cumulative ratio. Only a flexible
// cut adds a coordinate. A proximal wheel remains on its original mesh.
interface Port {
  parent: Port | undefined;
  edge: string | undefined;
  inertia: number;
  wheel: Wheel | undefined;
  spring?: Spring;
  mass: number;
  demand: number;
  factor: number;
}
interface Group {
  ports: Port[];
  maxRatio: number;
  input?: Spring;
  bare: number;
  stiffness: number;
  damping: number;
  q: number;
  v: number;
  mid: number;
  end: number;
  acceleration: number;
  jammed: boolean;
}
interface Spring {
  up: Group;
  down: Group;
  r: number;
  k: number;
  c: number;
  material: ReturnType<typeof shaftMaterial>;
  strength: number;
  twist: number;
  twistError: number;
  torque: number;
  brokenAt?: number;
}

export function torsionNetwork(
  train: GearTrain,
  branches: readonly PowerBranch[],
  powered: boolean,
) {
  const { spans, efficiency: eta } = train;
  const nodes = networkLayout(train);
  if (
    !nodes ||
    train.kind !== "network" ||
    train.couplings ||
    train.linkages ||
    train.obstruction ||
    !Array.isArray(spans) ||
    !spans.length ||
    spans.length >= nodes.length
  )
    throw Error("Flexible spans require a standalone shaft tree");
  const byId = new Map<string, Span>();
  for (const s of spans as readonly Span[]) {
    if (
      !s ||
      typeof s !== "object" ||
      Object.keys(s).length !== 8 + materialFields(s) ||
      byId.has(s.shaft) ||
      !positive(s.hub_inertia_kg_m2) ||
      !positive(s.driven_inertia_kg_m2)
    )
      throw Error("Invalid flexible span");
    byId.set(s.shaft, s);
  }
  const free = train.input_rpm * rpm,
    stall = train.torque_n_mm / 1000;
  const motor = networkMotor(train.motor, train.torque_n_mm);
  const groups: Group[] = [],
    springs: Spring[] = [];
  function group(): Group {
    const g = {
      ports: [],
      maxRatio: 1,
      bare: 0,
      stiffness: 0,
      damping: 0,
      q: 0,
      v: 0,
      mid: 0,
      end: 0,
      acceleration: 0,
      jammed: false,
    };
    groups.push(g);
    return g;
  }
  function port(g: Group, inertia: number, parent?: Port, edge?: string): Port {
    const p = { inertia, parent, edge, mass: 0, demand: 0, factor: 1, wheel: undefined };
    g.bare += inertia;
    g.ports.push(p);
    return p;
  }
  function split(up: Group, p: Port, spec: ShaftSection, r: number) {
    const down = group();
    const { k, capacity, c } = sectionProperties(spec);
    const spring: Spring = {
      up,
      down,
      k,
      c,
      material: shaftMaterial(spec, k, capacity, c),
      r,
      strength: spec.failure_shear_mpa,
      twist: 0,
      twistError: 0,
      torque: 0,
    };
    const stiffness = k * r * r;
    if (!positive(stiffness)) throw Error("Unresolvable span stiffness");
    up.stiffness += stiffness;
    down.stiffness += stiffness;
    const damping = c * r * r;
    if (c && !positive(damping)) throw Error("Unresolvable span damping");
    up.damping += damping;
    down.damping += damping;
    p.spring = down.input = spring;
    springs.push(spring);
    return down;
  }
  const rotor = group();
  let root = rotor;
  if (train.input_shaft !== undefined) {
    inputShaft(train);
    root = split(rotor, port(rotor, train.input_shaft.motor_inertia_kg_m2), train.input_shaft, 1);
  }
  const wheels: Wheel[] = [];
  const axes: { g: Group; p: Port; proximal: Group; driven?: string }[] = [];
  for (const { shaft: s, parent, inertia } of nodes) {
    const { id, ratio: r } = s;
    const upstream = axes[parent];
    const proximal = upstream?.g ?? root;
    let g = proximal,
      p: Port,
      driven: string | undefined;
    const span = byId.get(id);
    if (span) {
      const edge = train.edges!.find((e) => e.target === id);
      const m = span.driven_inertia_kg_m2;
      if (
        !upstream ||
        !edge ||
        m > s.inertia_kg_m2 ||
        (s.pieces.length === 1) !== (m === s.inertia_kg_m2) ||
        train.edges!.some((e) => e.driver === edge.driven) ||
        !positive(m * r * r) ||
        !positive(span.hub_inertia_kg_m2 * r * r)
      )
        throw Error("Invalid driven wheel on flexible span");
      driven = edge.driven;
      g = split(proximal, port(proximal, m * r * r, upstream.p, id), span, r);
      p = port(g, (s.inertia_kg_m2 - m + span.hub_inertia_kg_m2) * r * r);
      byId.delete(id);
    } else p = port(g, inertia, upstream?.p, upstream ? id : undefined);
    // A flexible cut has a proximal wheel and a distal hub at this ratio.
    proximal.maxRatio = Math.max(proximal.maxRatio, Math.abs(r));
    g.maxRatio = Math.max(g.maxRatio, Math.abs(r));
    const b = branches.find((b) => b.shaft === id);
    if (b) {
      p.wheel = wheel(b, r);
      wheels.push(p.wheel);
    }
    axes.push({ g, p, proximal, ...(driven ? { driven } : {}) });
  }
  if (byId.size) throw Error("Unknown flexible shaft");
  // Bound the largest mode by the maximum absolute row sum of M^-1 K.
  // Allow for efficiency in both directions and every clutch being open.
  const gain = Math.min(...nodes.map((n) => n.gain));
  const hz = Math.max(
    1920,
    stall / free / (rotor.bare * gain),
    (20 * Math.sqrt(2 * Math.max(...groups.map((g) => g.stiffness / g.bare)))) / gain,
    (20 * Math.max(...groups.map((g) => g.damping / g.bare))) / gain / gain,
  );
  if (!(hz <= 245760) || groups.some((g) => !positive(g.bare * free * free)))
    throw Error("Spans exceed simulation resolution");

  const schedule = wheels
    .flatMap((w) => w.events.map((change) => ({ w, change })))
    .sort((a, b) => a.change.at_s - b.change.at_s);
  let next = 0,
    time = 0,
    clockError = 0;
  let motorJ = 0,
    loadJ = 0,
    transmissionLossJ = 0,
    clutchLossJ = 0,
    jamLossJ = 0;
  let direction: 1 | -1 | 0 = powered ? 1 : 0;
  const command = () => (motor?.shutdown() ? 0 : direction);
  const drive = (v: number) =>
    command() * stall * Math.max(0, Math.min(1, 1 - (command() * v) / free));
  const energy = () =>
    0.5 *
    (groups.reduce((s, g) => s + g.bare * g.v ** 2, 0) +
      wheels.reduce((s, w) => s + w.m * w.rate ** 2, 0));
  function synchronize() {
    for (const g of groups) {
      let mass = g.bare,
        impulse = 0;
      g.jammed = false;
      for (const { wheel: w } of g.ports) {
        if (w?.engaged) {
          mass += w.m;
          impulse += w.m * (w.rate - g.v);
          g.jammed ||= w.jammed;
        } else if (w?.jammed) {
          jamLossJ += 0.5 * w.m * w.rate ** 2;
          w.rate = 0;
        }
      }
      const v = g.jammed ? 0 : g.v + impulse / mass;
      let lost = g.bare * (v - g.v) ** 2;
      for (const { wheel: w } of g.ports)
        if (w?.engaged) {
          lost += w.m * (w.rate - v) ** 2;
          w.rate = v;
        }
      if (g.jammed) jamLossJ += 0.5 * lost;
      else clutchLossJ += 0.5 * lost;
      g.v = v;
    }
    // A clutch or jam changes damping torque immediately, with no time
    // for the dashpot to dissipate energy during the velocity jump.
    for (const s of springs)
      if (s.brokenAt === undefined && s.material.sample(s.twist, s.r * (s.up.v - s.down.v), true))
        s.brokenAt = time;
  }
  synchronize();

  // A lock supplies the residual torque of its own rigid group, including
  // spring recoil from disconnected descendants. Multiple locks share it in
  // reflected coordinates. With no lock, share across static load capacities.
  function holdingEfforts(g: Group, efforts: Map<Wheel, number>) {
    let net = g.input?.torque ?? drive(0);
    let capacity = 0,
      locks = 0;
    for (const { wheel: w, spring } of g.ports) {
      net -= spring?.torque ?? 0;
      if (w?.engaged) {
        capacity += (w.load_n_mm * Math.abs(w.r)) / 1000;
        if (w.jammed) locks++;
      }
    }
    const share = capacity ? Math.max(-1, Math.min(1, net / capacity)) : 0;
    for (const { wheel: w } of g.ports)
      if (w?.engaged)
        efforts.set(
          w,
          locks ? (w.jammed ? net / locks : 0) : (share * w.load_n_mm * Math.abs(w.r)) / 1000,
        );
  }

  // At fixed midpoint twists each group is a rigid tree. Sweep demand
  // upstream and switch returning edges deepest-first. Each switch lowers
  // acceleration along the proposed motion, so no edge switches twice.
  function balance(g: Group, sign: number, h: number) {
    const ports = g.ports;
    for (const p of ports) p.factor = p.parent ? 1 / eta : 1;
    for (;;) {
      for (const p of ports) {
        const w = p.wheel;
        p.mass = p.inertia + (w?.engaged ? w.m : 0);
        p.demand =
          sign * (p.spring?.torque ?? 0) + (w?.engaged ? (w.load_n_mm * Math.abs(w.r)) / 1000 : 0);
      }
      for (let i = ports.length - 1; i > 0; i--) {
        const p = ports[i]!,
          up = p.parent!;
        up.mass += p.mass * p.factor;
        up.demand += p.demand * p.factor;
      }
      const top = ports[0]!;
      const offset = sign * (g.input?.torque ?? 0) - top.demand;
      let a = offset / top.mass;
      if (g === rotor && command()) {
        const dir = sign * command();
        a = (offset + dir * stall - (sign * g.v * stall) / free) / (top.mass + (h * stall) / free);
        const speed = command() * (g.v + h * sign * a);
        if (speed < 0) a = (offset + dir * stall) / top.mass;
        else if (speed > free) a = offset / top.mass;
      }
      const back = ports.findLast((p) => p.factor > 1 && p.mass * a + p.demand < 0);
      if (!back) return sign * a;
      back.factor = eta;
    }
  }

  // Near equilibrium an increment can fall below one ulp of the accumulated
  // twist. Carry it forward so a high ratio cannot magnify a residual drift.
  function increment(s: Spring, dt: number) {
    return dt * s.r * (s.up.mid - s.down.mid) - s.twistError;
  }

  // Implicit midpoint gives equal and opposite spring impulses and exact
  // quadratic energy exchange. Reject a nonconverged step before committing.
  function trial(dt: number) {
    const h = dt / 2;
    for (const g of groups) g.mid = g.v;
    for (let iter = 0; iter < 20; iter++) {
      for (const s of springs)
        s.torque =
          s.brokenAt === undefined
            ? s.r * (s.k * s.twist + (h * s.k + s.c) * s.r * (s.up.mid - s.down.mid))
            : 0;
      let error = 0;
      for (const g of groups) {
        let a = 0;
        if (!g.jammed) {
          if (g.v) a = balance(g, Math.sign(g.v), h);
          else {
            a = balance(g, 1, h);
            if (a <= 0) a = Math.min(0, balance(g, -1, h));
          }
        }
        if (!Number.isFinite(a)) throw Error("Torsional acceleration exceeds numeric range");
        g.acceleration = a;
        g.end = g.v + dt * a;
        const mid = g.v + h * a;
        error = Math.max(error, Math.abs(mid - g.mid) / (1 + Math.abs(mid)));
        g.mid = mid;
      }
      if (error <= 2e-14) {
        let refine = false,
          event = false;
        // A roundoff sign change at equilibrium has no resolvable stop time.
        for (const g of groups)
          if (g.v !== 0 && Math.sign(g.v) * g.end <= 0 && !atRest(g)) event = true;
        for (const s of springs)
          if (s.brokenAt === undefined) {
            const before = s.r * (s.up.v - s.down.v),
              after = s.r * (s.up.end - s.down.end);
            if (s.material.sample(s.twist + increment(s, dt), after)) event = true;
            else if (s.material.nearPeak(dt, s.twist, before, after)) refine = true;
          }
        return { event, refine };
      }
    }
    throw Error("Torsional midpoint failed to converge");
  }

  function step(span: number, at: number) {
    let dt = span,
      result = trial(dt);
    while (dt > 1e-9 && result.refine) {
      dt /= 2;
      result = trial(dt);
    }
    if (result.event) {
      let lo = 0;
      for (let i = 0; i < 42; i++) {
        const mid = (lo + dt) / 2;
        if (trial(mid).event) dt = mid;
        else lo = mid;
      }
      trial(dt);
    }
    const effort = drive(rotor.mid);
    motorJ += dt * effort * rotor.mid;
    motor?.advance(dt, effort * 1000, !!command());
    for (const s of springs)
      if (s.brokenAt === undefined) {
        const delta = increment(s, dt);
        const twist = s.twist + delta;
        s.twistError = twist - s.twist - delta;
        s.twist = twist;
        s.material.dissipate(dt, s.r * (s.up.mid - s.down.mid));
        if (s.material.sample(s.twist, s.r * (s.up.end - s.down.end), true)) s.brokenAt = at + dt;
      }
    for (const g of groups) {
      const distance = g.mid * dt;
      g.q += distance;
      const end = g.v !== 0 && Math.sign(g.v) * g.end <= 0 ? 0 : g.end;
      for (const p of g.ports) {
        if (p.parent && distance)
          transmissionLossJ += Math.max(
            0,
            (p.factor - 1) *
              (p.mass * g.acceleration * Math.sign(distance) + p.demand) *
              Math.abs(distance),
          );
        const w = p.wheel;
        if (w?.engaged) {
          loadJ += (Math.abs(distance * w.r) * w.load_n_mm) / 1000;
          w.rate = end;
          w.angle += distance;
        }
      }
      g.v = end;
    }
    return dt;
  }
  function run(seconds: number) {
    let left = seconds;
    while (left > 0) {
      const dt = step(Math.min(left, 1 / hz), time + (seconds - left));
      if (!(left - dt < left)) throw Error("Unresolved torsional transition");
      left -= dt;
    }
    for (const w of wheels)
      if (!w.engaged && w.rate) {
        const brake = (w.load_n_mm * Math.abs(w.r)) / 1000 / w.m;
        const duration = Math.min(seconds, Math.abs(w.rate) / brake);
        const end = Math.sign(w.rate) * Math.max(0, Math.abs(w.rate) - brake * seconds);
        w.angle += (duration * (w.rate + end)) / 2;
        loadJ += 0.5 * w.m * (w.rate ** 2 - end ** 2);
        w.rate = end;
      }
  }
  function reading(s: Spring, connected: boolean): SpanReading {
    const energy = 0.5 * s.k * s.twist ** 2,
      broken = s.brokenAt !== undefined;
    return {
      broken,
      connected,
      ...(broken ? { brokenAtS: s.brokenAt } : {}),
      motorRpm: (s.up.v * s.r) / rpm,
      torqueNmm: broken ? 0 : 1000 * s.material.torque(),
      twistRad: s.twist,
      ...s.material.reading(),
      failureStressMpa: s.strength,
      storedJ: broken ? 0 : energy,
      fractureJ: broken ? energy : 0,
    };
  }
  const speedTolerance = Math.min(free, 1) * 1e-8;
  // After trial(0), the root port mass includes all reflected inertia.
  // Torque detects a slow, heavy rotor still accelerating. Bound speed
  // and its next-step change on the fastest local shaft as well.
  function atRest(g: Group) {
    return (
      Math.abs(g.v) * g.maxRatio <= speedTolerance &&
      Math.abs(g.acceleration) * g.maxRatio <= speedTolerance * hz &&
      Math.abs(g.acceleration) * g.ports[0]!.mass <= stall * 1e-8
    );
  }
  return {
    setDirection(d: 1 | -1) {
      direction = d;
    },
    drivenAngle: (source?: string) =>
      source ? axes[nodes.findIndex((n) => n.shaft.id === source)]!.g.q : root.q,
    advance(seconds: number) {
      if (!direction || !positive(seconds)) return;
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
          const { change, w } = schedule[next++]!;
          w.engaged = change.engaged ?? w.engaged;
          w.jammed = change.jammed ?? w.jammed;
          w.load_n_mm = change.load_n_mm ?? w.load_n_mm;
        } while (schedule[next]?.change.at_s === at);
        synchronize();
      }
      if (until > time) run(until - time);
      time = until;
      motor?.advance(0, drive(rotor.v) * 1000, !!command());
    },
    settled() {
      if (!direction) return true;
      if (
        next < schedule.length ||
        groups.some((g) => Math.abs(g.v) * g.maxRatio > speedTolerance) ||
        wheels.some((w) => !w.engaged && w.rate) ||
        (motor && !motor.settled())
      )
        return false;
      trial(0);
      return groups.every(atRest);
    },
    state(): GearState {
      trial(0);
      const flows = new Map<string, EdgeReading>(),
        readings = new Map<string, BranchReading>();
      const spanStates = new Map<string, SpanReading>(),
        shaftRpm = new Map<string, number>(),
        disconnected = new Set<string>();
      let lossW = 0,
        dampingLossJ = 0,
        storedJ = 0,
        fractureJ = 0;
      const isolated = new Set<Group>();
      for (const s of springs) {
        if (s.brokenAt !== undefined || isolated.has(s.up)) isolated.add(s.down);
        dampingLossJ += s.material.loss();
        if (s.brokenAt === undefined && s.c) lossW += s.c * (s.r * (s.up.v - s.down.v)) ** 2;
        const energy = 0.5 * s.k * s.twist ** 2;
        if (s.brokenAt === undefined) storedJ += energy;
        else fractureJ += energy;
      }
      const holding = new Map<Wheel, number>();
      for (const g of groups) {
        const holdingStill = atRest(g);
        if (holdingStill) holdingEfforts(g, holding);
        for (const p of g.ports) {
          if (p.edge) {
            const outputW = g.v
              ? (p.mass * g.acceleration * Math.sign(g.v) + p.demand) * Math.abs(g.v)
              : 0;
            const loss = Math.max(0, outputW * (p.factor - 1));
            lossW += loss;
            flows.set(p.edge, { inputW: outputW + loss, outputW, lossW: loss });
          }
          const w = p.wheel;
          if (!w) continue;
          let effort = 0;
          if (w.engaged) {
            if (!holdingStill)
              effort =
                w.m * g.acceleration +
                (Math.sign(g.v || g.acceleration) * w.load_n_mm * Math.abs(w.r)) / 1000;
            else effort = holding.get(w) ?? 0;
          }
          readings.set(w.shaft, {
            piece: w.piece,
            rpm: (w.rate * w.r) / rpm,
            angleRad: w.angle * w.r,
            engaged: w.engaged,
            jammed: w.jammed,
            loadNmm: w.load_n_mm,
            torqueNmm: (effort * 1000) / w.r,
            powerW: effort * w.rate,
          });
        }
      }
      for (const [i, { shaft: s }] of nodes.entries()) {
        const { g, driven } = axes[i]!;
        if (isolated.has(g)) disconnected.add(s.id);
        shaftRpm.set(s.id, (g.v * s.ratio) / rpm);
        if (driven) spanStates.set(s.id, reading(g.input!, !isolated.has(g)));
      }
      const out = nodes.at(-1)!.shaft.id;
      return {
        inputRpm: root.v / rpm,
        outputRpm: shaftRpm.get(out)!,
        inputTorqueNmm: drive(rotor.v) * 1000,
        outputTorqueNmm: readings.get(out)?.torqueNmm ?? 0,
        lossW,
        engaged: !isolated.has(root),
        stalled: !!command() && atRest(rotor),
        shaftRpm,
        branches: readings,
        flows,
        spans: spanStates,
        disconnected,
        ...(motor ? { motor: motor.reading() } : {}),
        ...(root.input ? { shaft: reading(root.input, !isolated.has(root)) } : {}),
        work: {
          motorJ,
          ...(springs.some((s) => s.c) ? { dampingLossJ } : {}),
          loadJ,
          transmissionLossJ,
          clutchLossJ,
          jamLossJ,
          kineticJ: energy(),
          storedJ,
          fractureJ,
        },
      };
    },
    motions() {
      const result = new Map<string, Matrix4>();
      for (const [i, { shaft: s }] of nodes.entries()) {
        const [x, y] = s.center_mm;
        const rotation = (angle: number) =>
          new Matrix4()
            .makeTranslation(x, y, 0)
            .multiply(new Matrix4().makeRotationZ(angle * s.ratio))
            .multiply(new Matrix4().makeTranslation(-x, -y, 0));
        const { g, p, proximal, driven } = axes[i]!;
        const distal = rotation(g.q);
        for (const id of s.pieces) result.set(id, id === driven ? rotation(proximal.q) : distal);
        if (p.wheel) result.set(p.wheel.piece, rotation(p.wheel.angle));
      }
      return result;
    },
  };
}
