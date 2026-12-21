import { linkagePath, validLinkages, type RodBody } from "./linkage.ts";
import type { GearTrain, GearState } from "./gearTrain.ts";
import type { Joint } from "./joints.ts";
import type { BranchReading } from "./sharedPower.ts";
import { networkLayout, solveFlow } from "./shaftNetwork.ts";
import { networkMotor } from "./networkMotor.ts";
import { inputShaft } from "./inputShaft.ts";
import { stopReaction, type StopCause } from "./networkStop.ts";
import { travelController, validTravelControl } from "./travelControl.ts";

export interface MechanismCoupling {
  readonly shaft: string;
  readonly joint: string;
  /** Metres or radians per local shaft radian. */
  readonly travel_per_rad: number;
}

export function validCouplings(
  train: GearTrain,
  raw: unknown,
  joints: readonly Joint[],
  pieces: ReadonlySet<string>,
  looseSupports?: ReadonlySet<string>,
): raw is readonly MechanismCoupling[] {
  if (
    train.kind !== "mechanism_network" ||
    train.spans !== undefined ||
    !Array.isArray(raw) ||
    raw.length + (train.linkages?.length ?? 0) !== joints.length ||
    (train.linkages !== undefined && !validLinkages(train.linkages, joints)) ||
    !raw.length ||
    raw.length > 64 ||
    train.branches?.some((b) => b.events.length)
  )
    return false;
  const assigned = new Set(train.shafts.flatMap((s) => s.pieces));
  for (const b of train.branches ?? []) assigned.add(b.piece);
  for (const e of train.edges ?? [])
    if (e.kind !== "gear" && e.path_piece) assigned.add(e.path_piece);
  for (const id of assigned) if (!pieces.has(id) || looseSupports?.has(id)) return false;
  const seen = new Set<string>();
  for (const c of raw) {
    if (!c || typeof c !== "object" || Object.keys(c).length !== 3 || seen.has(c.joint))
      return false;
    const j = joints.find((j) => j.id === c.joint);
    const s = train.shafts.find((s) => s.id === c.shaft);
    const k = c.travel_per_rad;
    if (
      !j ||
      !s ||
      !Number.isFinite(k) ||
      !Number.isFinite((k * s.ratio) ** 2) ||
      !((k * s.ratio) ** 2)
    )
      return false;
    if (j.kind === "hinge") {
      if (
        Math.hypot(j.axis[0], j.axis[1]) > 1e-6 ||
        k !== Math.sign(j.axis[2]) ||
        Math.hypot(j.originMm[0] - s.center_mm[0], j.originMm[1] - s.center_mm[1]) > 1e-4
      )
        return false;
    } else if (Math.abs(k) < 1e-6 || Math.abs(k) > 100) return false;
    seen.add(j.id);
  }
  const direct = new Set(seen);
  if (
    train.travel_control !== undefined &&
    (!validTravelControl(train.travel_control, joints) || !direct.has(train.travel_control.joint))
  )
    return false;
  for (const l of train.linkages ?? []) {
    if (!direct.has(l.crank) || seen.has(l.follower) || !pieces.has(l.rod) || assigned.has(l.rod))
      return false;
    seen.add(l.follower);
    assigned.add(l.rod);
  }
  if (seen.size !== joints.length) return false;
  for (const j of joints) {
    if (
      !seen.delete(j.id) ||
      j.drive ||
      j.drivenBy ||
      j.gearInertia !== undefined ||
      j.bearing ||
      j.backlash != null ||
      (j.hold && j.hold.trim().toLowerCase() !== "free") ||
      j.range[0] > 0 ||
      j.range[1] < 0 ||
      j.range[0] >= j.range[1] ||
      !j.moves.includes(j.piece) ||
      Math.abs(Math.hypot(...j.axis) - 1) > 1e-6
    )
      return false;
    for (const id of j.moves) {
      if (!pieces.has(id) || assigned.has(id)) return false;
      assigned.add(id);
    }
  }
  return true;
}

type Load = { inertia: number; weight: number };
type ContactPair = readonly [string, string];
export interface NetworkPort {
  readonly id: string;
  readonly low: number;
  readonly high: number;
  readonly lowContact: ContactPair | undefined;
  readonly highContact: ContactPair | undefined;
  readonly friction: number;
  readonly damping: number;
  readonly bare: Load;
  position(): number;
  load(): Load;
  push(effort: number): void;
  sample(direction: number): {
    rate: number;
    contact: boolean;
    blocked: boolean;
    pair: ContactPair | undefined;
  };
  align(at: number, rate: number): void;
}

const rpm = Math.PI / 30;
export function mechanismNetwork(
  train: GearTrain,
  joints: readonly Joint[],
  encoder?: (positionMm: number, tick: number) => number | null,
) {
  const nodes = networkLayout(train)!;
  const branches = train.branches ?? [];
  const stall = train.torque_n_mm / 1000;
  const free = train.input_rpm * rpm;
  const motorHeat = networkMotor(train.motor, train.torque_n_mm);
  const shaft = inputShaft(train);
  const command = () => (motorHeat?.shutdown() ? 0 : direction);
  const obstruction = train.obstruction;
  let reaction: GearState["reaction"];
  const keyed = new Map(nodes.map((n) => [n.shaft.id, n]));
  for (const b of branches) {
    if (!b.engaged) continue;
    const n = keyed.get(b.shaft)!;
    nodes[nodes.indexOf(n)] = { ...n, inertia: n.inertia + b.inertia_kg_m2 * n.shaft.ratio ** 2 };
  }
  const locked = branches.some((b) => b.jammed && b.engaged);
  const brakes = branches.filter((b) => b.engaged && (b.jammed || b.load_n_mm > 0));
  let holdingTorqueNmm: number | undefined;
  const rotorInertia = nodes.reduce((sum, n) => sum + n.inertia, 0);
  const outputs = train.couplings!.map((c) => {
    const shaft = keyed.get(c.shaft)!.shaft;
    const joint = joints.find((j) => j.id === c.joint)!;
    return {
      ...c,
      seats: joint.kind === "hinge" ? shaft.pieces : [],
      k: shaft.ratio * c.travel_per_rad,
      scale: joint.kind === "slide" ? 1000 : 180 / Math.PI,
    };
  });
  // From rest the same obstruction is approached from the opposite side
  // in reverse. A substep may cross the entire blocked arc.
  let low = obstruction ? obstruction.high_rad - obstruction.period_rad : -Infinity,
    high = obstruction?.low_rad ?? Infinity;
  let direction: 0 | 1 | -1 = 0;
  let angle = 0,
    rate = 0;
  let stalled = false;
  let effort = 0;
  let lossW = 0;
  let flows: GearState["flows"] = new Map();
  let acceleration = 0;
  let stationaryS = 0;

  const control = train.travel_control;
  const mmPerRad = control ? outputs.find((o) => o.joint === control.joint)!.k * 1000 : 0;
  const travel =
    control &&
    travelController(
      control,
      joints.find((j) => j.id === control.joint)!.range,
      Math.sign(mmPerRad),
    );
  let sensor: NetworkPort | undefined;
  let tick = 0;
  function cutPower() {
    // Save the loaded contact before removing drive effort. The passive
    // system can coast or backdrive and must continue through the solver.
    travel?.stop({
      tick,
      inputTorqueNmm: effort * 1000,
      ...(reaction?.pieces ? { pieces: reaction.pieces } : {}),
    });
    direction = 0;
    stalled = false;
    effort = 0;
    reaction = undefined;
    stationaryS = 0;
    motorHeat?.advance(0, 0, false);
  }
  function sampleControl() {
    if (!travel || (!travel.running() && travel.reading().status !== "arrived")) return;
    const mm = sensor!.position() * 1000;
    let position: number | null = mm;
    if (encoder) {
      try {
        position = encoder(mm, tick);
      } catch {
        position = null;
      }
    }
    travel.sample(tick, position, angle * mmPerRad, !motorHeat?.shutdown() && !shaft?.broken);
    if (direction && !travel.running()) cutPower();
  }
  const positions = new Map<string, number>();
  function bind(ports: readonly NetworkPort[], rods: ReadonlyMap<string, RodBody>) {
    if (control) sensor = ports.find((p) => p.id === control.joint);
    const paths = (train.linkages ?? []).map((l) => {
      const output = outputs.find((o) => o.joint === l.crank)!;
      const p = ports.find((port) => port.id === l.follower)!;
      const ratio = keyed.get(output.shaft)!.shaft.ratio;
      const path = linkagePath(l, joints, ratio, rods.get(l.rod)!);
      const scale =
        joints.find((j) => j.id === l.follower)!.kind === "slide" ? 1000 : 180 / Math.PI;
      positions.set(l.follower, 0);
      return { p, path, scale, shaft: output.shaft, ratio, start: path(0) };
    });
    // A swept collision can shorten the stroke before Rapier reports an
    // impulse. Preserve the active bound's source when mapping to motor space.
    let lowContact: ContactPair | undefined, highContact: ContactPair | undefined;
    const links = outputs.map((out) => {
      const p = ports.find((p) => p.id === out.joint)!;
      const l = p.low / out.k,
        h = p.high / out.k;
      if (Math.min(l, h) > low) {
        low = Math.min(l, h);
        lowContact = out.k > 0 ? p.lowContact : p.highContact;
      }
      if (Math.max(l, h) < high) {
        high = Math.max(l, h);
        highContact = out.k > 0 ? p.highContact : p.lowContact;
      }
      if (!(p.bare.inertia > 0) || !Number.isFinite(p.bare.inertia * out.k ** 2))
        throw new Error("Missing network output inertia");
      return { ...out, p, load: p.bare, applied: 0 };
    });
    if (low > 0 || high < 0) throw new Error("Invalid shaft travel");
    // M*u + L is the impulse required by a subtree. Solve a half impulse
    // for midpoint velocity, or the full impulse for backward Euler.
    function solve(dt: number, centered = false, target = angle, midpoint?: number) {
      const step = centered ? dt / 2 : dt;
      if (!shaft) return solveLoad(step, target, midpoint);
      return shaft.couple(dt, command(), (A, B) => {
        const result = solveLoad(step, target, midpoint, A, B);
        return { ...result, velocity: limited(result.rate) };
      }).load;
    }
    function solveLoad(dt: number, target: number, midpoint?: number, offset?: number, slope = 0) {
      // With variable reflected inertia J, the impulse (J0+J1)v1/2 - J0 v0
      // times v1 is the kinetic energy change plus J0 (v1-v0)^2/2.
      // This retains backward Euler dissipation even on the return stroke.
      const variable = paths.map(({ p, path, shaft, start }) => {
        const end = path(target);
        const m0 = start.inertia + p.bare.inertia * start.k ** 2;
        const m1 = end.inertia + p.bare.inertia * end.k ** 2;
        const k =
          Math.abs(target - angle) < 1e-9 ? start.k : (end.at - start.at) / (target - angle);
        // For midpoint speed u, require 2u times the half-step impulse
        // to equal (J1*(2u-v0)^2 - J0*v0^2)/2. Return to backward
        // Euler at a stop or reversal where dividing by u is ill-conditioned.
        return {
          shaft,
          momentum:
            midpoint === undefined
              ? m0 * rate
              : m1 * rate - ((m1 - m0) * rate ** 2) / (4 * midpoint),
          m: (midpoint === undefined ? (m0 + m1) / 2 : m1) + dt * p.damping * k * k,
          drag: dt * p.friction * Math.abs(k),
        };
      });
      const margin = 8 * nodes.length * Number.EPSILON;
      for (const s of [1, -1]) {
        const terms = new Map(nodes.map((n) => [n.shaft.id, { m: 0, L: -s * rate * n.inertia }]));
        for (const b of branches)
          if (b.engaged) {
            terms.get(b.shaft)!.L +=
              (dt * b.load_n_mm * Math.abs(keyed.get(b.shaft)!.shaft.ratio)) / 1000;
          }
        for (const { shaft, k, p, load } of links) {
          const term = terms.get(shaft)!;
          const mass = load.inertia * k * k;
          term.m += mass + dt * p.damping * k * k;
          term.L += dt * (p.friction * Math.abs(k) - s * k * load.weight) - s * rate * mass;
        }
        for (const { shaft, momentum, m, drag } of variable) {
          const term = terms.get(shaft)!;
          term.m += m;
          term.L += drag - s * momentum;
        }
        const motor = terms.get(nodes[0]!.shaft.id)!;
        const request = (offset ?? command() * stall) * s * dt;
        if (shaft) motor.m += slope * dt;
        else if (command() === s) motor.m += request / free;
        const run = (t: number) =>
          solveFlow(nodes, terms, train.efficiency, t, stall * dt, false, false, margin);
        let solution = run(request);
        if (!shaft && command() === s && solution.a > free) {
          motor.m -= request / free;
          solution = run(0);
        }
        if (solution.a * solution.A > margin * (Math.abs(request) + Math.abs(solution.B))) {
          return { rate: s * solution.a, flow: solution.flow };
        }
      }
      return { rate: 0, flow: [] };
    }
    let prediction: ReturnType<typeof direct>;
    let previousAngle = angle;
    function limited(v: number) {
      return locked || (v > 0 && angle >= high) || (v < 0 && angle <= low) ? 0 : v;
    }
    function direct(dt: number, contact = false) {
      // The rotor and driven side must use the same midpoint velocity for
      // shaft work. Contact impulses and zero crossings need a one-sided step.
      if (shaft && !shaft.broken && !contact) {
        const solved = solve(dt, true);
        const velocity = limited(solved.rate);
        const end = 2 * velocity - rate;
        if (!rate || end * rate > 0) return { solved, velocity, end, centered: true };
      }
      const solved = solve(dt);
      const velocity = limited(solved.rate);
      return { solved, velocity, end: velocity, centered: false };
    }
    function finish(
      next: number,
      dt: number,
      solved: ReturnType<typeof solve>,
      midpoint = false,
      contact = false,
      contactPair?: ContactPair,
    ) {
      const flowRate = midpoint && next !== 0 ? Math.abs(solved.rate) : Math.abs(next);
      acceleration = (next - rate) / dt;
      rate = next;
      stationaryS = rate === 0 ? stationaryS + dt : 0;
      for (const { k, p } of links) p.align(angle * k, rate * k);
      if (shaft) {
        const step = shaft.predict(dt, command(), (angle - previousAngle) / dt, next);
        shaft.commit(step);
        previousAngle = angle;
        motorHeat?.advance(dt, step.effort * 1000, !!command());
        effort = shaft.drive(command());
        motorHeat?.advance(0, effort * 1000, !!command());
      } else {
        effort = command() * stall * Math.min(1, Math.max(0, 1 - (command() * rate) / free));
        motorHeat?.advance(dt, effort * 1000, !!command());
        if (!command()) effort = 0;
      }
      stalled =
        !!command() && rate === 0 && (!shaft || (!shaft.broken && shaft.settled(command())));
      lossW = 0;
      flows = new Map(
        solved.flow.slice(1).map((p) => {
          const outputW = ((p.M * flowRate + p.L) * flowRate) / (midpoint ? dt / 2 : dt);
          const loss = Math.max(0, (p.h - 1) * outputW);
          lossW += loss;
          return [p.id, { inputW: p.h * outputW, outputW, lossW: loss }];
        }),
      );

      for (const link of paths) {
        const pose = link.path(angle);
        link.start = pose;
        link.p.align(pose.at, pose.k * rate);
        pose.align(rate);
        positions.set(link.p.id, pose.at * link.scale);
      }
      reaction = undefined;
      holdingTorqueNmm = undefined;
      if (!rate) {
        let cause: StopCause | undefined;
        if (locked) cause = "jam";
        else if (
          obstruction &&
          (angle === obstruction.low_rad || angle === obstruction.high_rad - obstruction.period_rad)
        )
          cause = "obstruction";
        else if (angle === high || angle === low) {
          // With no free travel, reversal loads the opposite restraint.
          const upper = high === low ? (solved.rate || command()) > 0 : angle === high;
          contactPair = upper ? highContact : lowContact;
          cause = contactPair ? "contact" : "limit";
        } else if (contact) cause = "contact";
        if (cause || brakes.length) {
          let gravity = 0,
            friction = 0,
            loaded = false;
          for (const { p, k } of links) {
            // Include supported cargo without counting the contact impulse
            // already recovered into link.load as an additional weight.
            const weight = p.load().weight;
            loaded ||= weight !== 0;
            gravity += weight * k;
            friction += p.friction * Math.abs(k);
          }
          for (const { p, start } of paths) friction += p.friction * Math.abs(start.k);
          const driveNmm = ((shaft?.torque() ?? effort) + gravity) * 1000;
          // At rest a single brake balances the residual torque. A second
          // restraint or competing gravity through a lossy train leaves the
          // split unknown. Keep the aggregate stop bounds in those cases.
          if (
            brakes.length === 1 &&
            !friction &&
            !contact &&
            angle !== high &&
            angle !== low &&
            (!loaded || train.efficiency === 1)
          ) {
            const { shaft: output, gain } = keyed.get(brakes[0]!.shaft)!;
            holdingTorqueNmm = (driveNmm * gain) / output.ratio;
          }
          if (!cause) return;
          for (const b of branches)
            if (b.engaged)
              friction += (Math.abs(keyed.get(b.shaft)!.shaft.ratio) * b.load_n_mm) / 1000;
          const side =
            locked || high === low
              ? 0
              : angle === high
                ? 1
                : angle === low
                  ? -1
                  : Math.sign(solved.rate);
          reaction = stopReaction(cause, driveNmm, friction * 1000, side, obstruction);
          if (reaction && cause === "contact" && contactPair)
            reaction = { ...reaction, pieces: contactPair };
        }
      }
    }

    function place(q: number) {
      for (const { p, k } of links) p.align(q * k, 0);
      for (const { path, p } of paths) {
        const pose = path(q);
        if (pose.at < p.low - 1e-9 || pose.at > p.high + 1e-9) return false;
        p.align(pose.at, 0);
        pose.align(0);
      }
      return true;
    }
    function closed(dt: number, blocked: () => boolean, depth = 0, midpoint = true): void {
      // Midpoint amplifies a stiff linear motor's speed error with the
      // wrong sign for h * stall / free > 2J. Use the monotone solve
      // there, preserving legitimate overspeed from returning inertia.
      if (!shaft && midpoint && command() && dt * stall > 2 * free * rotorInertia) {
        const inertia =
          rotorInertia +
          links.reduce((sum, l) => sum + l.p.bare.inertia * l.k ** 2, 0) +
          paths.reduce((sum, l) => sum + l.start.inertia + l.p.bare.inertia * l.start.k ** 2, 0);
        if (dt * stall > 2 * free * inertia) return closed(dt, blocked, depth, false);
      }
      const step = midpoint ? dt / 2 : dt;
      let solved = solve(step);
      let next = limited(solved.rate);
      let change = Infinity;
      for (let i = 0; i < 10; i++) {
        const goal = angle + dt * next;
        if (midpoint && (!next || next * rate < 0 || 2 * Math.abs(next) <= Math.abs(rate)))
          return closed(dt, blocked, depth, false);
        solved = solve(dt, midpoint, goal, midpoint ? next : undefined);
        const corrected = limited(solved.rate);
        change = Math.abs(corrected - next);
        next = corrected;
        if (change <= 1e-9 * (1 + Math.abs(next))) break;
      }
      if (!Number.isFinite(next)) throw Error("Invalid linkage speed");
      if (
        change > 1e-8 * (1 + Math.abs(next)) ||
        paths.some((p) => Math.abs(p.ratio * next * dt) > 0.02)
      ) {
        if (depth >= 8) throw Error("Linkage step failed to converge");
        closed(dt / 2, blocked, depth + 1);
        closed(dt / 2, blocked, depth + 1);
        return;
      }
      let target = angle + dt * next;
      if (midpoint) {
        if (!next || next * rate < 0 || 2 * Math.abs(next) <= Math.abs(rate))
          return closed(dt, blocked, depth, false);
        next = 2 * next - rate;
      }
      if (target <= low || target >= high) {
        target = Math.min(high, Math.max(low, target));
        next = 0;
      }
      const hit = target !== angle && (!place(target) || blocked());
      if (hit) {
        let clear = angle;
        for (let i = 0; i < 14; i++) {
          const mid = (clear + target) / 2;
          if (!place(mid) || blocked()) target = mid;
          else clear = mid;
        }
        target = clear;
        next = 0;
      }
      if (shaft && dt > 1e-8) {
        const trial = shaft.predict(dt, command(), (target - angle) / dt, next);
        if (trial.failure || shaft.nearPeak(dt, rate, next, trial)) {
          closed(dt / 2, blocked, depth);
          closed(dt / 2, blocked, depth);
          return;
        }
      }
      angle = target;
      finish(next, dt, solved, midpoint, hit);
    }
    return {
      closed: paths.length ? closed : undefined,
      controlTick: travel
        ? () => {
            tick++;
            sampleControl();
          }
        : undefined,
      refine: shaft
        ? (duration: number) => {
            if (shaft.broken) return duration;
            let dt = duration;
            for (const link of links) link.load = link.p.load();
            while (dt > 1e-7) {
              const { velocity, end, centered } = direct(dt);
              const target = angle + velocity * dt;
              if (centered && target >= low && target <= high) {
                const trial = shaft.predict(dt, command(), velocity, end);
                if (!trial.failure && !shaft.nearPeak(dt, rate, end, trial)) break;
              }
              dt /= 2;
            }
            return dt;
          }
        : undefined,
      before(dt: number) {
        for (const link of links) link.load = link.p.load();
        prediction = direct(dt);
        const a = (prediction.end - rate) / dt;
        for (const link of links) {
          link.applied = link.load.inertia * link.k * a - link.load.weight;
          link.p.push(link.applied);
        }
      },
      after(dt: number) {
        let contact = false,
          blocked = false;
        let pair: ContactPair | undefined;
        for (const link of links) {
          const { p, k } = link;
          const sample = p.sample(Math.sign(prediction.solved.rate * k));
          blocked ||= sample.blocked;
          pair ??= sample.pair;
          if (sample.contact || link.load.inertia !== p.bare.inertia) {
            contact = true;
            // Recover the actual net external impulse from the unconstrained
            // Rapier output. Replace the support estimate, never add it twice.
            link.load = {
              inertia: p.bare.inertia,
              weight: (p.bare.inertia * (sample.rate - k * rate)) / dt - link.applied,
            };
          }
        }
        const { solved, velocity, end, centered } =
          contact || blocked ? direct(dt, true) : prediction;
        const stop = blocked && end * prediction.solved.rate > 0;
        let next = stop ? 0 : end;
        const target = angle + (stop ? 0 : velocity * dt);
        angle = Math.min(high, Math.max(low, target));
        if (target <= low || target >= high) next = 0;
        finish(next, dt, solved, centered, blocked, pair);
      },
    };
  }
  return {
    bind,
    minimumHz: shaft?.hz ?? 1920,
    outputs,
    linkages: train.linkages,
    setDirection(d: 1 | 0 | -1) {
      if (d === 0) return cutPower();
      if (travel?.reading().status === "arrived") sampleControl();
      if (travel && !travel.start(d, tick)) return;
      direction = d;
      stalled = false;
      stationaryS = 0;
      sampleControl();
    },
    // Projection wakes Rapier bodies even at a stop. Don't sleep on a
    // single zero crossing during a reversal or the first impact step.
    settled: () =>
      !travel?.running() &&
      stationaryS >= 0.05 &&
      (!motorHeat || motorHeat.settled()) &&
      (!shaft || shaft.settled(command())),
    drivenAngle: () => angle,
    rotationalEnergy: () => 0.5 * rotorInertia * rate ** 2 + (shaft?.kinetic() ?? 0),
    elasticEnergy: () => shaft?.potential() ?? 0,
    state(): GearState {
      const readings = new Map<string, BranchReading>();
      for (const b of branches) {
        const r = keyed.get(b.shaft)!.shaft.ratio;
        const w = b.engaged ? r * rate : 0;
        const torqueNmm = w
          ? 1000 * b.inertia_kg_m2 * r * acceleration + Math.sign(w) * b.load_n_mm
          : b.engaged && (b.jammed || b.load_n_mm)
            ? holdingTorqueNmm
            : 0;
        readings.set(b.shaft, {
          piece: b.piece,
          rpm: w / rpm,
          angleRad: b.engaged ? r * angle : 0,
          engaged: b.engaged,
          jammed: b.jammed,
          loadNmm: b.load_n_mm,
          torqueNmm,
          powerW: w && torqueNmm !== undefined ? (w * torqueNmm) / 1000 : 0,
        });
      }
      return {
        ...(travel ? { travelControl: travel.reading() } : {}),
        ...(shaft ? { shaft: shaft.reading() } : {}),
        ...(motorHeat ? { motor: motorHeat.reading() } : {}),
        ...(reaction ? { reaction } : {}),
        jointPositions: new Map([
          ...positions,
          ...outputs.map((o) => [o.joint, angle * o.k * o.scale] as const),
        ]),
        inputRpm: rate / rpm,
        outputRpm: (rate * nodes.at(-1)!.shaft.ratio) / rpm,
        inputTorqueNmm: effort * 1000,
        outputTorqueNmm: readings.get(nodes.at(-1)!.shaft.id)?.torqueNmm ?? 0,
        engaged: !shaft?.broken,
        stalled,
        lossW: lossW + (shaft?.dampingPower() ?? 0),
        flows: flows!,
        branches: readings,
        shaftRpm: new Map(nodes.map((n) => [n.shaft.id, (rate * n.shaft.ratio) / rpm])),
      };
    },
  };
}
