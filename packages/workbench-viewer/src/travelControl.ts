import type { Joint } from "./joints.ts";

export interface TravelControl {
  readonly joint: string;
  readonly endpoint_tolerance_mm: number;
  readonly min_progress_mm: number;
  readonly window_ticks: number;
}

export interface TravelReading {
  readonly joint: string;
  readonly status:
    | "idle"
    | "running"
    | "arrived"
    | "no_progress"
    | "feedback_lost"
    | "drive_off"
    | "stopped"
    | "lost_hold";
  readonly targetMm: number | null;
  readonly positionMm: number | null;
  readonly cutoff?: {
    readonly tick: number;
    readonly inputTorqueNmm: number;
    readonly pieces?: readonly [string, string];
  };
}

export function validTravelControl(raw: unknown, joints: readonly Joint[]): raw is TravelControl {
  if (!raw || typeof raw !== "object" || Array.isArray(raw) || Object.keys(raw).length !== 4)
    return false;
  const {
    joint,
    endpoint_tolerance_mm: tolerance,
    min_progress_mm: step,
    window_ticks: window,
  } = raw as TravelControl;
  const slide = joints.find((j) => j.id === joint && j.kind === "slide");
  if (!slide) return false;
  const span = slide.range[1] - slide.range[0];
  return (
    Number.isFinite(span) &&
    Number.isFinite(tolerance) &&
    tolerance > 0 &&
    Number.isFinite(step) &&
    step > 0 &&
    step < span - 2 * tolerance &&
    Number.isInteger(window) &&
    window >= 1 &&
    window <= 3600
  );
}

/** Compare the slide encoder to travel inferred from the driven shaft.
 * Neither measurement uses contact labels or the shortened travel bounds. */
export function travelController(config: TravelControl, [low, high]: Joint["range"], sign: number) {
  let reading: TravelReading = {
    joint: config.joint,
    status: "idle",
    targetMm: null,
    positionMm: null,
  };
  const slide = { at: 0, tick: 0 };
  const shaft = { at: 0, tick: 0 };
  let direction = 0;
  const margin = config.endpoint_tolerance_mm;
  const end = (mm: number) => (mm <= low + margin ? -1 : mm >= high - margin ? 1 : 0);
  // A late encoder update must not give an already stopped shaft more time.
  function overdue(mark: typeof slide, mm: number, tick: number) {
    if (tick === mark.tick || direction * (mm - mark.at) >= config.min_progress_mm) {
      mark.at = mm;
      mark.tick = tick;
    }
    return tick - mark.tick >= config.window_ticks;
  }

  return {
    reading: () => reading,
    running: () => reading.status === "running",
    start(input: 1 | -1, tick: number) {
      if (reading.status !== "idle" && reading.status !== "running" && reading.status !== "arrived")
        return false;
      const travel = input * sign;
      if (direction === travel) return false;
      direction = travel;
      slide.tick = shaft.tick = tick;
      reading = {
        joint: config.joint,
        status: "running",
        targetMm: travel > 0 ? high : low,
        positionMm: null,
      };
      return true;
    },
    sample(tick: number, positionMm: number | null, shaftMm: number, powered: boolean) {
      if (reading.status !== "running" && reading.status !== "arrived") return;
      if (
        positionMm === null ||
        !Number.isFinite(positionMm) ||
        !Number.isFinite(shaftMm) ||
        positionMm < low - margin ||
        positionMm > high + margin ||
        Math.abs(positionMm - shaftMm) >= config.min_progress_mm
      ) {
        reading = { ...reading, status: "feedback_lost", positionMm: null };
      } else if (!powered && reading.status === "running") {
        reading = { ...reading, status: "drive_off", positionMm };
      } else if (reading.status === "arrived") {
        // Power off does not clamp the shaft. A backdriven load may leave the endpoint.
        if (end(positionMm) !== direction || end(shaftMm) !== direction)
          reading = { ...reading, status: "lost_hold", positionMm };
      } else {
        reading = { ...reading, positionMm };
        if (end(positionMm) === direction && end(shaftMm) === direction) {
          reading = { ...reading, status: "arrived" };
        } else if (overdue(slide, positionMm, tick) || overdue(shaft, shaftMm, tick)) {
          reading = { ...reading, status: "no_progress" };
        }
      }
    },
    stop(cutoff: NonNullable<TravelReading["cutoff"]>) {
      if (reading.cutoff) {
        if (reading.status === "arrived") reading = { ...reading, status: "stopped" };
        return;
      }
      reading = {
        ...reading,
        status:
          reading.status === "running" || reading.status === "idle" ? "stopped" : reading.status,
        cutoff,
      };
    },
  };
}

export function travelTrace(reading: TravelReading | undefined) {
  if (!reading) return undefined;
  const { joint, status, positionMm, targetMm, cutoff } = reading;
  return {
    joint,
    status,
    position_mm: positionMm,
    target_mm: targetMm,
    cutoff: cutoff && {
      tick: cutoff.tick,
      seconds: cutoff.tick / 60,
      input_torque_n_mm: cutoff.inputTorqueNmm,
      pieces: cutoff.pieces,
    },
  };
}
