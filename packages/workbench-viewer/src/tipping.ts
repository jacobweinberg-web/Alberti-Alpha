/// <reference types="node" />
import { BoxGeometry } from "three";
import { createSimulation, loadRapier, SOLVER_PARAMETERS, type PhysicsPiece } from "./physics.ts";

const nominal = {
  base: { width_mm: 60, depth_mm: 60, height_mm: 40, mass_g: 388.8 },
  load: { width_mm: 30, depth_mm: 30, height_mm: 20, mass_g: 48.6 },
};

function block(
  id: string,
  dimensions: typeof nominal.base,
  x: number,
  bottom: number,
): PhysicsPiece {
  const { width_mm: width, depth_mm: depth, height_mm: height, mass_g: massG } = dimensions;
  const z = bottom + height / 2;
  const geometry = new BoxGeometry(width, depth, height).translate(x, 0, z).toNonIndexed();
  return {
    id,
    massG,
    centerOfMassMm: [x, 0, z],
    triangles: Float32Array.from(geometry.getAttribute("position").array),
    contact: id === "load",
  };
}

// A positive offset puts the load centre beyond the right edge of the support.
export async function tippingTrial(offsetMm: number, stepHz: 240 | 480, fixture = nominal) {
  const { base, load } = fixture;
  if (!Number.isFinite(offsetMm) || Math.abs(offsetMm) >= load.width_mm / 2)
    throw new Error("Expected an offset within half the load width");
  const sim = createSimulation(
    await loadRapier(),
    {
      pieces: [
        block("base", base, 0, 0),
        block("load", load, base.width_mm / 2 + offsetMm, base.height_mm),
      ],
      joints: [],
      mounted: false,
      positions: new Map(),
    },
    { stepHz },
  );
  try {
    let peak = 0;
    for (let tick = 1; tick <= stepHz; tick++) {
      sim.advance(1 / stepHz);
      const z = sim.motions().get("load")?.elements[10];
      if (z === undefined || !Number.isFinite(z)) throw new Error("Invalid load motion");
      peak = Math.max(peak, (Math.acos(Math.max(-1, Math.min(1, z))) * 180) / Math.PI);
    }
    return { peak_deg: peak, tipped: peak >= 20 };
  } finally {
    sim.free();
  }
}

export async function compareTipping(rows: unknown, fixture = nominal) {
  if (!Array.isArray(rows) || !rows.length || rows.length > 100)
    throw new Error("Expected 1 to 100 trials");
  const trials = [];
  for (const row of rows) {
    if (
      !Array.isArray(row) ||
      row.length !== 2 ||
      typeof row[0] !== "number" ||
      !(row[1] === null || typeof row[1] === "boolean")
    )
      throw new Error("Expected [offset_mm, tipped or null]");
    const [offset, observed] = row;
    const coarse = await tippingTrial(offset, 240, fixture);
    const fine = await tippingTrial(offset, 480, fixture);
    const consistent = coarse.tipped === fine.tipped;
    trials.push({
      offset_mm: offset,
      observed,
      hz240: coarse,
      hz480: fine,
      consistent,
      matches: observed === null || !consistent ? null : observed === coarse.tipped,
    });
  }
  return { rapier: (await loadRapier()).version(), parameters: SOLVER_PARAMETERS, trials };
}

const targets = [-3, 3, 3, -3, -3, 3, 1, -1, -1, 1, 1, -1];

function record(value: unknown): Record<string, unknown> {
  if (!value || typeof value !== "object" || Array.isArray(value))
    throw new Error("Expected a bench record");
  return value as Record<string, unknown>;
}

function label(value: unknown, name: string) {
  if (typeof value !== "string" || !value.trim()) throw new Error("Missing " + name);
  return value.trim();
}

function dimensions(value: unknown) {
  const part = record(value);
  function positive(key: string) {
    const n = part[key];
    if (typeof n !== "number" || !Number.isFinite(n) || n <= 0 || (key === "mass_g" && n < 0.01))
      throw new Error("Invalid fixture " + key);
    return n;
  }
  return {
    width_mm: positive("width_mm"),
    depth_mm: positive("depth_mm"),
    height_mm: positive("height_mm"),
    mass_g: positive("mass_g"),
    material_finish: label(part.material_finish, "material and finish"),
  };
}

export async function compareSession(input: unknown) {
  const data = record(input);
  if (data.source !== "measured" && data.source !== "synthetic")
    throw new Error("Set source to measured or synthetic");
  const session = label(data.session, "session ID");
  const fixture = { base: dimensions(data.base), load: dimensions(data.load) };
  const table = label(data.table, "table");
  const instruments = label(data.instruments, "instruments");
  // Bounds must be supplied by the experimenter. Instrument resolution alone
  // does not capture alignment, edge location or tracking error.
  const bounds = data.uncertainty === undefined ? null : record(data.uncertainty);
  function bound(key: string) {
    const value = bounds?.[key];
    if (typeof value !== "number" || !Number.isFinite(value) || value <= 0)
      throw new Error("Invalid uncertainty " + key);
    return value;
  }
  const uncertainty = bounds && {
    offset_mm: bound("offset_mm"),
    peak_deg: bound("peak_deg"),
    basis: label(bounds.basis, "uncertainty basis"),
  };
  if (!Array.isArray(data.trials) || data.trials.length !== targets.length)
    throw new Error("Expected all 12 trials");
  const entries = data.trials.map((value: unknown, i: number) => {
    const row = record(value);
    const target = targets[i];
    if (target === undefined || row.id !== i + 1 || row.target_mm !== target)
      throw new Error("Unexpected trial order or target at row " + (i + 1));
    const { overhang_mm: overhang, peak_deg: peak } = row;
    if (
      typeof overhang !== "number" ||
      !Number.isFinite(overhang) ||
      overhang <= 0 ||
      overhang >= fixture.load.width_mm
    )
      throw new Error("Missing or invalid overhang at row " + (i + 1));
    if (
      peak !== null &&
      (typeof peak !== "number" || !Number.isFinite(peak) || peak < 0 || peak > 180)
    )
      throw new Error("Invalid peak tilt at row " + (i + 1));
    const offset = overhang - fixture.load.width_mm / 2;
    if (Math.abs(offset - target) > 0.25)
      throw new Error("Placement outside 0.25 mm tolerance at row " + (i + 1));
    return {
      id: i + 1,
      target_mm: target,
      overhang_mm: overhang,
      offset_mm: offset,
      peak_deg: peak,
      clip: peak === null ? null : label(row.clip, "clip at row " + (i + 1)),
    };
  });
  const report = await compareTipping(
    entries.map((e) => [e.offset_mm, e.peak_deg === null ? null : e.peak_deg >= 20]),
    fixture,
  );
  const trials = [];
  for (const [i, trial] of report.trials.entries()) {
    const entry = entries[i]!;
    const peak = entry.peak_deg;
    const observedRange =
      peak !== null && uncertainty
        ? ([
            Math.max(0, peak - uncertainty.peak_deg),
            Math.min(180, peak + uncertainty.peak_deg),
          ] as const)
        : null;
    const offsetBound = uncertainty?.offset_mm;
    const placementKnown =
      offsetBound !== undefined &&
      Math.abs(entry.offset_mm - entry.target_mm) + offsetBound <= 0.25 &&
      Math.abs(entry.offset_mm) + offsetBound < fixture.load.width_mm / 2;
    const endpoints = placementKnown
      ? (
          await compareTipping(
            [
              [entry.offset_mm - offsetBound, trial.observed],
              [entry.offset_mm + offsetBound, trial.observed],
            ],
            fixture,
          )
        ).trials
      : null;
    const classified = observedRange && (observedRange[0] >= 20 || observedRange[1] < 20);
    const robust =
      !!classified &&
      trial.matches === true &&
      endpoints?.every((t) => t.matches === true) === true;
    trials.push({
      ...entry,
      ...trial,
      peak_error_deg:
        peak === null
          ? null
          : {
              hz240: trial.hz240.peak_deg - peak,
              hz480: trial.hz480.peak_deg - peak,
            },
      observed_range_deg: observedRange,
      offset_endpoints: endpoints,
      classification_supported: robust,
    });
  }
  function summary(rows: typeof report.trials) {
    return {
      matched: rows.filter((t) => t.matches === true).length,
      mismatched: rows.filter((t) => t.matches === false).length,
      missing: rows.filter((t) => t.observed === null).length,
      disputed: rows.filter((t) => !t.consistent).length,
    };
  }
  const baseline = trials.slice(0, 6);
  const heldOut = trials.slice(6);
  const independentClips =
    new Set(entries.map((e) => e.clip)).size === entries.length &&
    entries.every((e) => e.clip !== null);
  const baselineSupported = baseline.every((t) => t.classification_supported);
  const heldOutSupported = heldOut.every((t) => t.classification_supported);
  return {
    ...report,
    session,
    source: data.source,
    fixture,
    table,
    instruments,
    baseline: summary(baseline),
    held_out: summary(heldOut),
    uncertainty,
    classification_evidence: {
      baseline_supported: baselineSupported,
      held_out_supported: heldOutSupported,
      distinct_clip_ids: independentClips,
      accepted:
        data.source === "measured" && independentClips && baselineSupported && heldOutSupported,
      engineering_verification: false,
    },
    trials,
  };
}

if (import.meta.main) {
  process.stdin.setEncoding("utf8");
  let input = "";
  for await (const chunk of process.stdin) {
    input += chunk;
    if (input.length > 16384) throw new Error("Trial input too large");
  }
  const data: unknown = JSON.parse(input);
  const session = Array.isArray(data) ? null : await compareSession(data);
  const report = session ?? (await compareTipping(data));
  process.stdout.write(JSON.stringify(report, null, 2) + "\n");
  if (report.trials.some((t) => !t.consistent || t.matches === false)) process.exitCode = 1;
  else if (
    process.argv.includes("--require-measured") &&
    !session?.classification_evidence.accepted
  )
    process.exitCode = 2;
  else if (session && session.trials.some((t) => t.observed === null)) process.exitCode = 2;
}
