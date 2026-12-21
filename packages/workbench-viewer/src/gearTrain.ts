import { validLinkages, type Linkage } from "./linkage.ts";
import { inputShaft, type InputShaft, type ShaftReading } from "./inputShaft.ts";
import { networkMotor, type NetworkMotor, type NetworkMotorReading } from "./networkMotor.ts";
import { validTravelControl, type TravelControl, type TravelReading } from "./travelControl.ts";
import { validObstruction, type Obstruction, type stopReaction } from "./networkStop.ts";
import { Matrix4 } from "three";
import { torsionNetwork, type Span, type SpanReading } from "./torsionNetwork.ts";

import { readJoints, type Joint } from "./joints.ts";
import type { Simulation } from "./physics.ts";
import { driveEffort } from "./drive.ts";
import { validCouplings, type MechanismCoupling } from "./mechanismNetwork.ts";
import { isNetworkEdges, type ShaftEdge, type EdgeReading } from "./shaftNetwork.ts";
import {
  createSharedPower,
  validBranches,
  type PowerBranch,
  type BranchReading,
  type PowerWork,
} from "./sharedPower.ts";

interface GearShaft {
  readonly id: string;
  readonly pieces: readonly string[];
  readonly center_mm: readonly [number, number, number];
  /** Absolute signed speed relative to the input, including any carrier motion. */
  readonly ratio: number;
  readonly inertia_kg_m2: number;
  /** Planet centres orbit the input axis at this fraction of input speed. */
  readonly carrier_ratio?: number;
}

export interface GearTrain {
  readonly travel_control?: TravelControl;
  readonly spans?: readonly Span[];
  readonly input_shaft?: InputShaft;
  readonly obstruction?: Obstruction;
  readonly motor?: NetworkMotor;
  readonly kind?: "belt" | "chain" | "lead_screw" | "shared" | "network" | "mechanism_network";
  readonly linkages?: readonly Linkage[];
  readonly couplings?: readonly MechanismCoupling[];
  readonly edges?: readonly ShaftEdge[];
  readonly branches?: readonly PowerBranch[];
  readonly loop?: {
    readonly radii_mm: readonly [number, number];
    readonly face_mm: number;
    readonly advance_mm_per_rad: number;
    readonly links?: number;
    readonly pitch_mm?: number;
  };
  /** Input first. Networks expose each output by ID. Carrier inertia includes orbiting masses. */
  readonly shafts: readonly GearShaft[];
  readonly input_rpm: number;
  readonly torque_n_mm: number;
  readonly load_n_mm: number;
  readonly efficiency: number;
  /** Total output-side lost travel, initially centred. */
  readonly backlash_deg: number;
  /** Signed radians or metres of joint travel per output shaft radian. */
  readonly coupling?: {
    readonly joint: string;
    readonly travel_per_rad: number;
    readonly fixed_rack?: boolean;
    readonly rack_verified?: boolean;
    readonly translating_mass_kg?: number;
  };
}

export interface GearState {
  readonly travelControl?: TravelReading;
  readonly spans?: ReadonlyMap<string, SpanReading>;
  readonly disconnected?: ReadonlySet<string>;
  readonly shaft?: ShaftReading;
  readonly reaction?: ReturnType<typeof stopReaction>;
  readonly motor?: NetworkMotorReading;
  /** Live position in degrees or millimetres for each network output. */
  readonly jointPositions?: ReadonlyMap<string, number>;
  /** Power across each network edge, keyed by its target shaft. */
  readonly flows?: ReadonlyMap<string, EdgeReading>;
  readonly branches?: ReadonlyMap<string, BranchReading>;
  readonly work?: PowerWork;
  readonly jointKind?: Joint["kind"];
  /** Unwrapped degrees or millimetres and the corresponding units per second. */
  readonly jointPosition?: number;
  readonly jointRate?: number;
  readonly inputRpm: number;
  readonly outputRpm: number;
  readonly inputTorqueNmm: number;
  readonly outputTorqueNmm: number;
  readonly lossW: number;
  readonly engaged: boolean;
  readonly stalled: boolean;
  readonly shaftRpm: ReadonlyMap<string, number>;
}

const RPM = Math.PI / 30;
const DT = 1 / 960;
const finite = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v);
const record = (v: unknown): v is Record<string, unknown> =>
  typeof v === "object" && v !== null && !Array.isArray(v);

function isShaft(value: unknown): value is GearShaft {
  return (
    record(value) &&
    typeof value.id === "string" &&
    value.id.trim() !== "" &&
    Array.isArray(value.pieces) &&
    value.pieces.every((id) => typeof id === "string" && id.trim()) &&
    Array.isArray(value.center_mm) &&
    value.center_mm.length === 3 &&
    value.center_mm.every(finite) &&
    finite(value.ratio) &&
    finite(value.inertia_kg_m2) &&
    value.inertia_kg_m2 >= 0 &&
    (value.carrier_ratio === undefined || finite(value.carrier_ratio))
  );
}

const reflected = (shafts: readonly GearShaft[]) =>
  shafts.slice(1).reduce((sum, shaft) => sum + shaft.inertia_kg_m2 * shaft.ratio ** 2, 0);

/** A partial decode would silently change the gear ratio or reflected inertia. */
export function readGearTrain(
  extras: unknown,
  pieces: ReadonlySet<string>,
  joints: readonly Joint[] = readJoints(extras),
): GearTrain | null {
  if (!record(extras) || !record(extras.gear_train)) return null;
  const { kind, shafts, input_rpm, torque_n_mm, load_n_mm, efficiency, backlash_deg } =
    extras.gear_train;
  const screw = kind === "lead_screw";
  const loop = kind === "belt" || kind === "chain";
  const mechanism = kind === "mechanism_network";
  const network = kind === "network" || mechanism;
  const control = extras.gear_train.travel_control;
  if (control !== undefined && (!mechanism || !validTravelControl(control, joints))) return null;
  if (
    (kind !== undefined && !screw && !loop && kind !== "shared" && !network) ||
    !Array.isArray(shafts) ||
    (screw ? shafts.length !== 1 : shafts.length < 2) ||
    !shafts.every(isShaft) ||
    !finite(input_rpm) ||
    input_rpm <= 0 ||
    !finite(torque_n_mm) ||
    torque_n_mm <= 0 ||
    !finite(load_n_mm) ||
    load_n_mm < 0 ||
    !finite(efficiency) ||
    efficiency <= 0 ||
    efficiency > 1 ||
    !finite(backlash_deg) ||
    backlash_deg < 0
  )
    return null;
  const input = shafts[0];
  const output = shafts.at(-1);
  if (
    !input ||
    input.ratio !== 1 ||
    input.inertia_kg_m2 <= 0 ||
    !output?.ratio ||
    (screw && (input.id !== "screw" || input.pieces.length !== 1 || input.pieces[0] !== "screw")) ||
    (loop && (shafts.length !== 2 || output.ratio <= 0)) ||
    (kind !== undefined && shafts.some((s) => !s.pieces.length || s.carrier_ratio !== undefined)) ||
    new Set(shafts.map((shaft) => shaft.id)).size !== shafts.length
  )
    return null;
  const assigned = shafts.flatMap((shaft) => shaft.pieces);
  if (
    !assigned.length ||
    new Set(assigned).size !== assigned.length ||
    assigned.some((id) => !pieces.has(id))
  )
    return null;
  const inertia = reflected(shafts);
  if (
    (!screw && inertia <= 0) ||
    !finite(input.inertia_kg_m2 + inertia / efficiency) ||
    !finite((load_n_mm * Math.abs(output.ratio)) / efficiency) ||
    !finite(backlash_deg / output.ratio)
  )
    return null;
  let path: GearTrain["loop"];
  if (loop) {
    const { radii_mm, face_mm, advance_mm_per_rad } = extras.gear_train;
    const [x, y, z] = input.center_mm;
    const [u, v, w] = output.center_mm;
    if (
      !Array.isArray(radii_mm) ||
      radii_mm.length !== 2 ||
      !radii_mm.every((r) => finite(r) && r > 0) ||
      !finite(face_mm) ||
      face_mm <= 0 ||
      !finite(advance_mm_per_rad) ||
      advance_mm_per_rad <= 0 ||
      y !== v ||
      z !== w ||
      u - x <= radii_mm[0] + radii_mm[1]
    )
      return null;
    path = { radii_mm: [radii_mm[0], radii_mm[1]], face_mm, advance_mm_per_rad };
    const { links, pitch_mm } = extras.gear_train;
    if (links !== undefined || pitch_mm !== undefined) {
      if (
        kind !== "chain" ||
        !finite(links) ||
        links < 8 ||
        links > 512 ||
        links % 2 !== 0 ||
        !finite(pitch_mm) ||
        pitch_mm <= 0 ||
        pitch_mm > Math.min(radii_mm[0], radii_mm[1])
      )
        return null;
      path = { ...path, links, pitch_mm };
    }
  }
  const train: GearTrain = {
    ...(control !== undefined ? { travel_control: control } : {}),
    ...(kind === undefined ? {} : { kind }),
    ...(path ? { loop: path } : {}),
    shafts,
    input_rpm,
    torque_n_mm,
    load_n_mm,
    efficiency,
    backlash_deg,
  };
  const { coupling, branches, edges, couplings, linkages, motor, obstruction, input_shaft } =
    extras.gear_train;
  if (
    (!network &&
      (edges !== undefined ||
        motor !== undefined ||
        obstruction !== undefined ||
        input_shaft !== undefined)) ||
    (!mechanism && (couplings !== undefined || linkages !== undefined))
  )
    return null;
  if (kind === "shared" || network) {
    let drive = train;
    if (network) {
      if (!isNetworkEdges(edges)) return null;
      if (linkages !== undefined && !validLinkages(linkages, joints)) return null;
      drive = { ...train, edges, ...(linkages !== undefined ? { linkages } : {}) };
      const spans = extras.gear_train.spans;
      if (spans !== undefined) drive = { ...drive, spans: spans as Span[] };
      if (input_shaft !== undefined) {
        drive = { ...drive, input_shaft: input_shaft as InputShaft };
        try {
          inputShaft(drive);
        } catch {
          return null;
        }
      }
      if (motor !== undefined) {
        try {
          networkMotor(motor, torque_n_mm);
        } catch {
          return null;
        }
        drive = { ...drive, motor: motor as NetworkMotor };
      }
      if (obstruction !== undefined) {
        if (!validObstruction(obstruction, pieces, train)) return null;
        drive = { ...drive, obstruction };
      }
    }
    if (
      Object.keys(extras.gear_train).some(
        (key) =>
          !Object.hasOwn(drive, key) && key !== "branches" && !(mechanism && key === "couplings"),
      ) ||
      (!mechanism && joints.length) ||
      (extras.joints !== undefined &&
        (!Array.isArray(extras.joints) || extras.joints.length !== joints.length)) ||
      !validBranches(drive, branches) ||
      (drive.obstruction && branches.some((b) => b.events.length || (b.engaged && b.jammed))) ||
      drive.edges?.some((e) => e.kind !== "gear" && e.path_piece && !pieces.has(e.path_piece)) ||
      branches.some((b) => !pieces.has(b.piece))
    )
      return null;
    if (drive.spans !== undefined) {
      try {
        torsionNetwork({ ...drive, branches }, branches, false);
      } catch {
        return null;
      }
    }
    if (mechanism) {
      if (
        typeof extras.mounted !== "string" ||
        !extras.mounted.trim() ||
        !Array.isArray(extras.joints) ||
        !validCouplings({ ...drive, branches }, couplings, joints, pieces)
      )
        return null;
      return { ...drive, branches, couplings };
    }
    return { ...drive, branches };
  }
  if (branches !== undefined) return null;
  if (coupling === undefined)
    return !screw &&
      joints.length === 0 &&
      (extras.joints === undefined || (Array.isArray(extras.joints) && !extras.joints.length))
      ? train
      : null;
  if (
    !record(coupling) ||
    load_n_mm !== 0 ||
    typeof extras.mounted !== "string" ||
    !extras.mounted.trim() ||
    !Array.isArray(extras.joints) ||
    extras.joints.length !== joints.length
  )
    return null;
  const { joint, travel_per_rad, fixed_rack, translating_mass_kg } = coupling;
  if (fixed_rack !== undefined && typeof fixed_rack !== "boolean") return null;
  if (fixed_rack ? coupling.rack_verified !== true : coupling.rack_verified !== undefined)
    return null;
  if (!fixed_rack && translating_mass_kg !== undefined) return null;
  const geared = joints.filter((j) => j.gearInertia !== undefined);
  const driver = geared[0];
  if (
    !finite(travel_per_rad) ||
    !finite(travel_per_rad * output.ratio) ||
    !finite(1 / (travel_per_rad * output.ratio)) ||
    !driver ||
    geared.length !== 1 ||
    driver.id !== joint ||
    (screw && (driver.kind !== "slide" || Math.hypot(driver.axis[0], driver.axis[1]) > 1e-6)) ||
    (driver.kind === "slide" && !screw && !fixed_rack) ||
    (driver.kind === "hinge" && Math.abs(travel_per_rad) !== 1) ||
    joints.some((j) => j !== driver && j.moves.includes(driver.piece)) ||
    !driver.gearInertia ||
    !driver.drive ||
    !driver.speed ||
    !driver.effort ||
    driver.range[0] === driver.range[1] ||
    new Set(joints.map((j) => j.id)).size !== joints.length ||
    joints.some(
      (j) =>
        !j.moves.includes(j.piece) ||
        j.moves.some((id) => !pieces.has(id) || assigned.includes(id)),
    )
  )
    return null;
  // The solver uses the joint ratings while the readout uses the shafts. Reject a stale pairing.
  const perInput = Math.abs(travel_per_rad * output.ratio);
  const scale = driver.kind === "hinge" ? 180 / Math.PI : 1000;
  const matches = (value: number, expected: number) =>
    finite(expected) && Math.abs(value - expected) <= Math.abs(expected) * 1e-8;
  let movingMass = 0;
  if (fixed_rack) {
    const [x, y, z] = input.center_mm;
    const [u, v, w] = output.center_mm;
    const [ax, ay, az] = driver.axis;
    // The rack lies below the wheel in XY. No slip requires dx = -R dθ.
    const radius = Math.hypot(u - x, v - y) / (1 + Math.abs(output.ratio));
    if (
      kind !== undefined ||
      !finite(translating_mass_kg) ||
      translating_mass_kg <= 0 ||
      shafts.length !== 2 ||
      output.ratio >= 0 ||
      z !== w ||
      shafts.some((s) => s.pieces.length !== 1 || s.carrier_ratio !== undefined) ||
      input.pieces[0] !== "pinion" ||
      output.pieces[0] !== "wheel" ||
      driver.kind !== "slide" ||
      driver.piece !== "carriage" ||
      !pieces.has("rack") ||
      joints.some((j) => j.moves.includes("rack")) ||
      Math.hypot(ax - 1, ay, az) > 1e-6 ||
      !matches(travel_per_rad, -radius / 1000)
    )
      return null;
    movingMass = translating_mass_kg;
  }
  if (
    !matches(driver.gearInertia, (input.inertia_kg_m2 + inertia) / perInput ** 2 + movingMass) ||
    !matches(driver.speed, input_rpm * RPM * perInput * scale) ||
    !matches(
      driver.effort,
      (torque_n_mm * efficiency) / perInput / (driver.kind === "hinge" ? 1 : 1000),
    ) ||
    !matches(
      driver.backlash ?? 0,
      ((backlash_deg * Math.PI) / 180) * Math.abs(travel_per_rad) * scale,
    )
  )
    return null;
  return {
    ...train,
    coupling: {
      joint,
      travel_per_rad,
      ...(fixed_rack ? { fixed_rack, rack_verified: true, translating_mass_kg: movingMass } : {}),
    },
  };
}

export type PitchPath = Pick<GearTrain, "kind" | "shafts" | "loop">;

export function loopLength(train: PitchPath) {
  if (!train.loop) return 0;
  const [a, b] = train.loop.radii_mm;
  const [x, y] = train.shafts[0]!.center_mm;
  const [u, v] = train.shafts[1]!.center_mm;
  const c = Math.hypot(u - x, v - y);
  const theta = Math.acos((a - b) / c);
  return 2 * (c * Math.sin(theta) + b * theta + a * (Math.PI - theta));
}

/** A point on the open pitch path, following the lower tangent, driven wrap,
 * upper tangent and driver wrap. Chain advance uses mean link speed. */
export function loopMarker(train: PitchPath) {
  if (!train.loop) return null;
  const [x, y, z] = train.shafts[0]!.center_mm;
  const [u, v] = train.shafts[1]!.center_mm;
  const lengthXY = Math.hypot(u - x, v - y);
  const dx = (u - x) / lengthXY,
    dy = (v - y) / lengthXY;
  const {
    radii_mm: [a, b],
    face_mm,
    advance_mm_per_rad,
  } = train.loop;
  const cos = (a - b) / lengthXY;
  const theta = Math.acos(cos);
  const sin = Math.sin(theta);
  const span = lengthXY * sin;
  const wrap = 2 * b * theta;
  const length = loopLength(train);
  const top = z + face_mm * (train.kind === "chain" ? 0.7 : 0.5);
  const point = (along: number, across: number): [number, number, number] => [
    x + along * dx - across * dy,
    y + along * dy + across * dx,
    top,
  ];
  return (angle: number): [number, number, number] => {
    const s = (((angle * advance_mm_per_rad) % length) + length) % length;
    if (s < span) return point(a * cos + s * sin, -a * sin + s * cos);
    if (s < span + wrap) {
      const phase = (s - span) / b - theta;
      return point(lengthXY + b * Math.cos(phase), b * Math.sin(phase));
    }
    const back = s - span - wrap;
    if (back < span) return point(lengthXY + b * cos - back * sin, b * sin + back * cos);
    const phase = theta + (back - span) / a;
    return point(a * Math.cos(phase), a * Math.sin(phase));
  };
}

function oppose(momentum: number, impulse: number) {
  return Math.sign(momentum) * Math.max(0, Math.abs(momentum) - impulse);
}

/** Two rotating groups in input coordinates, separated by one lumped backlash gap.
 * Each engaged flank transmits torque through the train with one overall efficiency. */
export function createGearSimulation(train: GearTrain, powered = false) {
  if (train.spans !== undefined) {
    if (!validBranches(train, train.branches)) throw Error("Invalid flexible power train");
    return torsionNetwork(train, train.branches, powered);
  }
  if (train.input_shaft !== undefined && train.kind !== "network")
    throw Error("An elastic shaft requires a shaft network");
  if (
    train.coupling ||
    train.couplings ||
    train.kind === "mechanism_network" ||
    train.kind === "lead_screw"
  )
    throw new Error("A coupled drive requires a mechanism");
  if (
    train.kind === "shared" ||
    train.kind === "network" ||
    train.edges !== undefined ||
    train.branches !== undefined
  ) {
    if (!validBranches(train, train.branches)) throw new Error("Invalid shared power train");
    return createSharedPower(train, train.branches, powered, (angle) =>
      gearMotions(train.shafts, angle, 0),
    );
  }
  const { shafts, efficiency } = train;
  const input = shafts[0]!;
  const ratio = shafts.at(-1)!.ratio;
  const motor = input.inertia_kg_m2;
  const driven = reflected(shafts);
  const free = train.input_rpm * RPM;
  const stall = train.torque_n_mm / 1000;
  const load = (train.load_n_mm * Math.abs(ratio)) / 1000;
  const halfGap = (train.backlash_deg * Math.PI) / 360 / Math.abs(ratio);
  let direction: 1 | -1 | 0 = powered ? 1 : 0;
  let angle = 0;
  let gap = 0;
  let motorRate = 0;
  let drivenRate = 0;
  let motorTorque = 0;
  let outputTorque = 0;
  let lossW = 0;
  let engaged = halfGap === 0;
  let remainder = 0;

  function step() {
    const request = direction * stall;
    const freeTorque = driveEffort(request, stall, free, motorRate, 0, motor, DT);
    const a = motorRate + (DT * freeTorque) / motor;
    const b = oppose(driven * drivenRate, DT * load) / driven;
    const nextGap = gap + (a - b) * DT;
    if (Math.abs(nextGap) < halfGap) {
      gap = nextGap;
      motorRate = a;
      drivenRate = b;
      motorTorque = freeTorque;
      engaged = false;
      outputTorque = lossW = 0;
    } else {
      // Reflect the driven side through the active flank. Back-driving dissipates
      // power on the return path too, rather than applying a forward gain twice.
      const flank = Math.sign(nextGap) || Math.sign(a - b) || direction;
      const transfer = (motor * a + driven * b) * flank < 0 ? 1 / efficiency : efficiency;
      const inertia = motor + driven / transfer;
      const momentum = motor * motorRate + (driven * drivenRate) / transfer;
      const resistance = load / transfer;
      motorTorque = driveEffort(request, stall, free, momentum / inertia, 0, inertia, DT, {
        friction: resistance,
        damping: 0,
      });
      const common = oppose(momentum + DT * motorTorque, DT * resistance) / inertia;
      const transmitted = motorTorque - (motor * (common - motorRate)) / DT;
      outputTorque = (transfer * transmitted) / ratio;
      lossW = Math.abs((1 - transfer) * transmitted * common);
      gap = flank * halfGap;
      engaged = true;
      motorRate = drivenRate = common;
    }
    angle += drivenRate * DT;
  }

  const settled = () =>
    engaged &&
    load >= stall * efficiency &&
    drivenRate === 0 &&
    motorRate === 0 &&
    direction * motorTorque > 0 &&
    direction * gap === halfGap;
  return {
    drivenAngle: () => angle,
    setDirection(next: 1 | -1) {
      direction = next;
    },
    advance(seconds: number) {
      if (!direction || !Number.isFinite(seconds) || seconds <= 0) return;
      remainder += seconds;
      const ticks = Math.floor(remainder / DT);
      remainder -= ticks * DT;
      for (let i = 0; i < ticks; i++) step();
    },
    state(): GearState {
      return {
        inputRpm: motorRate / RPM,
        outputRpm: (drivenRate * ratio) / RPM,
        inputTorqueNmm: motorTorque * 1000,
        outputTorqueNmm: outputTorque * 1000,
        lossW,
        engaged,
        stalled: !!direction && settled(),
        shaftRpm: new Map(
          shafts.map((shaft) => [
            shaft.id,
            ((shaft === input ? motorRate : drivenRate) * shaft.ratio) / RPM,
          ]),
        ),
      };
    },
    motions() {
      return gearMotions(shafts, angle, gap);
    },
    settled: () => !direction || settled(),
  };
}

export function gearMotions(
  shafts: readonly GearShaft[],
  angle: number,
  gap: number,
  motions = new Map<string, Matrix4>(),
  carriageX = 0,
) {
  const input = shafts[0]!;
  for (const shaft of shafts) {
    const [x, y] = shaft.center_mm;
    const spin = shaft === input ? angle + gap : angle * shaft.ratio;
    const orbit = (shaft.carrier_ratio ?? 0) * angle;
    const [ox, oy] = input.center_mm;
    const motion = new Matrix4()
      .makeTranslation(ox + carriageX, oy, 0)
      .multiply(new Matrix4().makeRotationZ(orbit))
      .multiply(new Matrix4().makeTranslation(x - ox, y - oy, 0))
      .multiply(new Matrix4().makeRotationZ(spin - orbit))
      .multiply(new Matrix4().makeTranslation(-x, -y, 0));
    for (const piece of shaft.pieces) motions.set(piece, motion);
  }

  return motions;
}

type CoupledTrain = GearTrain & { coupling: NonNullable<GearTrain["coupling"]> };

/** In the gap, only the input shaft is independent. A fixed rack shares
 * the wheel speed equally between carriage and input (see coupledMotions). */
export function freeShaft(train: CoupledTrain) {
  const perInput = train.coupling.travel_per_rad * train.shafts.at(-1)!.ratio;
  const input = train.shafts[0]!.inertia_kg_m2 / perInput ** 2;
  const shared = train.coupling.fixed_rack ? reflected(train.shafts) / (4 * perInput ** 2) : 0;
  return {
    inertia: input + 2 * shared,
    coupling: shared ? shared / (input + shared) : 0,
  };
}

export function coupledMotions(
  train: CoupledTrain,
  motions: Map<string, Matrix4>,
  position: number,
  gap: number,
) {
  const perInput = train.coupling.travel_per_rad * train.shafts.at(-1)!.ratio;
  return gearMotions(
    train.shafts,
    // Equal backlash at the pinion and the fixed rack. At either loaded
    // flank the wheel has taken up half the total lost travel.
    (position + (train.coupling.fixed_rack ? gap / 2 : 0)) / perInput,
    (train.coupling.fixed_rack ? gap / 2 : gap) / perInput,
    motions,
    train.coupling.fixed_rack ? position * 1000 : 0,
  );
}

/** The solver owns the motion. Convert its pre-inertia drive effort back to the shaft side. */
export function coupleGearSimulation(
  train: CoupledTrain,
  sim: Simulation,
  jointKind: Joint["kind"],
) {
  const { gearReading, setGearDirection } = sim;
  if (!gearReading || !setGearDirection) {
    sim.free();
    throw new Error("Missing gear driver");
  }
  const scale = jointKind === "hinge" ? 180 / Math.PI : 1000;
  const travel = train.coupling.travel_per_rad;
  const ratio = train.shafts.at(-1)!.ratio;
  const inputInertia = train.shafts[0]!.inertia_kg_m2;
  const drivenInertia = reflected(train.shafts);
  const perInput = travel * ratio;
  // Differentiate the same split of backlash as coupledMotions. The screw
  // has only one shaft, which can spin while the nut is still stationary.
  const shaftRates = (rate: number, motorRate: number) => ({
    input: motorRate / perInput,
    driven: (train.coupling.fixed_rack ? (motorRate + rate) / 2 : rate) / perInput,
  });
  return {
    advance: sim.advance,
    drivenAngle: () => gearReading().position / perInput,
    free: sim.free,
    settled: sim.settled,
    setDirection: setGearDirection,
    energy() {
      const bodies = sim.energy();
      const { rate, motorRate } = gearReading();
      const { input, driven } = shaftRates(rate, motorRate);
      // The shafts are fixed proxies in Rapier. Its dynamic bodies already
      // account for the driven mechanism, including the carriage itself.
      const spin = (inputInertia * input ** 2 + drivenInertia * driven ** 2) / 2;
      const translation = ((train.coupling.translating_mass_kg ?? 0) * rate ** 2) / 2;
      return {
        ...bodies,
        rotationalJ: bodies.rotationalJ + spin,
        translationalJ: bodies.translationalJ + translation,
        totalJ: bodies.totalJ + spin + translation,
      };
    },
    state(): GearState {
      const { position, rate, motorRate, effort, engaged, stalled } = gearReading();
      const { input, driven } = shaftRates(rate, motorRate);
      const outputTorque = effort * travel;
      // At a hard stop the sign of residual solver drift has no power-flow meaning.
      const power = stalled ? 0 : effort * rate;
      const backdriven = power < 0;
      const inputTorque =
        outputTorque * ratio * (backdriven ? train.efficiency : 1 / train.efficiency);
      const inputRpm = input / RPM;
      const outputRpm = train.shafts.length === 1 ? inputRpm : (driven * ratio) / RPM;
      return {
        jointKind,
        jointPosition: position * scale,
        jointRate: rate * scale,
        inputRpm,
        outputRpm,
        engaged,
        stalled,
        inputTorqueNmm: inputTorque * 1000,
        outputTorqueNmm: outputTorque * 1000,
        lossW: Math.abs(power) * (backdriven ? 1 - train.efficiency : 1 / train.efficiency - 1),
        shaftRpm: new Map(
          train.shafts.map((shaft, i) => [
            shaft.id,
            i === 0 ? inputRpm : (driven * shaft.ratio) / RPM,
          ]),
        ),
      };
    },
    motions() {
      const { position, gap } = gearReading();
      return coupledMotions(train, sim.motions(), position, gap);
    },
  };
}
