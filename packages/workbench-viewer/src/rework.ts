/// <reference types="node" />
// @effect-diagnostics-next-line nodeBuiltinImport:off -- Offline experiment archives and local GLB files.
import * as NodeFS from "node:fs";
import { diagnose } from "./diagnostics.ts";
import { measureLift, readModel } from "./lift.ts";
import { Vector3 } from "three";
import { createSimulation, mechanismOf, loadRapier, SOLVER_PARAMETERS } from "./physics.ts";
import { rollingProbe } from "./rollingProbe.ts";

type Metrics = Parameters<typeof diagnose>[0];
type Factors = Record<string, boolean | number>;
type Trial = { stepHz: number; solverIterations: number; values: Record<string, number> };
type Criteria = Record<string, { reference: number | null; tolerance: number }>;
const rates = [120, 240, 480, 960] as const;
const iterations = [4, 8, 16] as const;

export function evaluate(factors: Factors, trials: Trial[], criteria: Criteria) {
  const metrics = Object.entries(criteria).map(([quantity, rule]) => ({
    id: "probe/" + quantity,
    samples: trials.map(({ stepHz, solverIterations, values }) => ({
      stepHz,
      solverIterations,
      name: "probe",
      quantity,
      ...rule,
      value: values[quantity]!,
    })),
  }));
  const { ranked, summary } = diagnose(metrics);
  return { factors, summary, metrics: ranked, trials };
}

export function evaluateArm(
  factors: { mounted: boolean; zeroElbowResistance: boolean },
  trials: Trial[],
) {
  const rule = { reference: null, tolerance: 0.001 };
  const candidate = evaluate(factors, trials, { peak_m: rule, min_hold_m: rule });
  // The GLB carries no requirements. These thresholds belong to the robot_arm example.
  const minimumMm = 40;
  function check(key: "peak_m" | "min_hold_m") {
    const heights = trials.map((t) => t.values[key]! * 1000);
    const below = heights.filter((h) => h < minimumMm).length;
    return {
      minimumMm,
      worstMm: Math.min(...heights),
      bestMm: Math.max(...heights),
      below,
      settings: heights.length,
      outcome: below === 0 ? "met" : below === heights.length ? "failed" : "mixed",
    };
  }
  return {
    ...candidate,
    armHeight: {
      benchmark: "robot_arm",
      engineering_verification: false,
      mounting: factors.mounted ? "fixed (changed from free-standing)" : "free-standing",
      peak: check("peak_m"),
      hold: check("min_hold_m"),
      unchecked: ["payload mass", "total mass", "cup tilt", "base tilt limit"],
    },
  };
}

type Candidate = ReturnType<typeof evaluate> & {
  armHeight?: ReturnType<typeof evaluateArm>["armHeight"];
};

export function contrast(base: Candidate, variant: Candidate) {
  const changed = Object.keys(base.factors).filter((k) => base.factors[k] !== variant.factors[k]);
  const regressions: string[] = [];
  const resolved: string[] = [];
  const changes = base.metrics.map((m) => {
    const other = variant.metrics.find((v) => v.id === m.id);
    if (!other || other.reference !== m.reference || other.tolerance !== m.tolerance)
      throw new Error("Incompatible criteria");
    if (m.status === "converged" && other.status !== "converged") regressions.push(m.id);
    if (m.status !== "converged" && other.status === "converged") resolved.push(m.id);
    // A less variable arm can still lift less. Guard each matched operating point.
    let maxDrop: number | null = null;
    if (m.reference === null) {
      const key = m.id.slice("probe/".length);
      maxDrop = Math.max(
        0,
        ...base.trials.map((t) => {
          const paired = variant.trials.find(
            (v) => v.stepHz === t.stepHz && v.solverIterations === t.solverIterations,
          )!;
          return t.values[key]! - paired.values[key]!;
        }),
      );
      if (maxDrop > m.tolerance && !regressions.includes(m.id)) regressions.push(m.id);
    }
    return { id: m.id, ratioBefore: m.ratio, ratioAfter: other.ratio, maxDrop };
  });
  const worstReduction = base.summary.maxToleranceRatio - variant.summary.maxToleranceRatio;
  return {
    from: base.factors,
    to: variant.factors,
    ...(variant.armHeight && { rankingBasis: "numerical stability", armHeight: variant.armHeight }),
    changed,
    resolved,
    regressions,
    changes,
    worstReduction,
    improved:
      !regressions.length && worstReduction > 0 && variant.summary.flagged <= base.summary.flagged,
    remaining: variant.summary.flagged,
  };
}

function compare(candidates: Candidate[]) {
  const ranking = candidates
    .slice(1)
    .map((c) => contrast(candidates[0]!, c))
    .sort(
      (a, b) =>
        Number(b.improved) - Number(a.improved) ||
        a.regressions.length - b.regressions.length ||
        a.remaining - b.remaining ||
        b.worstReduction - a.worstReduction ||
        a.changed.length - b.changed.length,
    );
  const isolated = candidates.flatMap((base, i) =>
    candidates
      .slice(i + 1)
      .map((c) => contrast(base, c))
      .filter((r) => r.changed.length === 1),
  );
  return { ranking, isolated, candidates };
}

function replay(metrics: Metrics, fixture: string, candidate: Candidate, quantities: string[]) {
  for (const quantity of quantities) {
    const id = fixture + "/" + quantity;
    const old = metrics.find((m) => m.id === id);
    const current = candidate.metrics.find((m) => m.id === "probe/" + quantity)!;
    if (
      !old ||
      old.samples.some(
        (r) =>
          r.reference !== current.reference ||
          r.tolerance !== current.tolerance ||
          !candidate.trials.some(
            (t) =>
              t.stepHz === r.stepHz &&
              t.solverIterations === r.solverIterations &&
              t.values[quantity] === r.value,
          ),
      )
    )
      throw new Error("Control did not reproduce " + id);
  }
}

async function rolling(metrics: Metrics) {
  const acceleration = 9.81 / 2 / 1.4;
  const criteria = {
    distance_m: { reference: 0.5 * acceleration * 0.5 * 0.5, tolerance: 0.005 },
    velocity_m_s: { reference: acceleration * 0.5, tolerance: 0.01 },
    angular_velocity_rad_s: { reference: (acceleration * 0.5) / 0.1, tolerance: 0.1 },
    slip_speed_m_s: { reference: 0, tolerance: 0.005 },
    peak_slip_speed_m_s: { reference: 0, tolerance: 0.005 },
  };
  const candidates = [];
  for (const allowanceM of [SOLVER_PARAMETERS.allowed_linear_error_m, 1e-5, 0]) {
    for (const refine of [false, true]) {
      const trials = [];
      for (const stepHz of rates)
        for (const solverIterations of iterations) {
          const values = await rollingProbe(stepHz, solverIterations, allowanceM, refine);
          trials.push({ stepHz, solverIterations, values });
        }
      const c = evaluate({ allowanceM, refine }, trials, criteria);
      const keys = Object.keys(criteria);
      if (!refine && allowanceM > 0)
        replay(
          metrics,
          allowanceM === 1e-5 ? "rapier_rolling_sphere_10um" : "rapier_rolling_sphere",
          c,
          keys.slice(0, 4),
        );
      if (refine && allowanceM === 0) replay(metrics, "rapier_rolling_resolved_100mm", c, keys);
      candidates.push(c);
    }
  }
  return compare(candidates);
}

// The production hold verifier requires a free base. Compare both boundary
// conditions here using the same drive schedule and check against its free-base minimum.
async function holdProbe(
  model: Awaited<ReturnType<typeof readModel>>,
  config: { stepHz: (typeof rates)[number]; solverIterations: (typeof iterations)[number] },
) {
  const center = model.pieces.find((p) => p.id === "cup")?.centerOfMassMm;
  if (!center) throw new Error("Missing cup centre");
  const base = mechanismOf(
    model.joints,
    model.pieces.filter((p) => !p.contact).map((p) => p.id),
  ).ground[0];
  if (!base) throw new Error("Missing arm base");
  const up = new Vector3(0, 0, 1);
  let maxBaseTiltDeg = 0;
  const start = new Vector3(...center);
  const sim = createSimulation(
    await loadRapier(),
    { ...model, benchSweep: true, positions: new Map(), holdAtEnd: true },
    config,
  );
  try {
    let minimum = Infinity;
    for (let step = 1; step <= 1.5 * config.stepHz; step++) {
      sim.advance(1 / config.stepHz);
      const motions = sim.motions();
      const motion = motions.get("cup");
      if (!model.mounted) {
        const ground = motions.get(base);
        if (!ground) throw new Error("Missing free-base motion");
        const tilt = (new Vector3().setFromMatrixColumn(ground, 2).angleTo(up) * 180) / Math.PI;
        if (!Number.isFinite(tilt)) throw new Error("Invalid base tilt");
        maxBaseTiltDeg = Math.max(maxBaseTiltDeg, tilt);
      }
      if (!motion || !Number.isFinite(sim.energy().totalJ)) throw new Error("Invalid hold probe");
      const rise = start.clone().applyMatrix4(motion).z - start.z;
      if (!Number.isFinite(rise)) throw new Error("Invalid cup rise");
      if (step >= config.stepHz / 2) minimum = Math.min(minimum, rise);
    }
    return { min_hold_m: minimum / 1000, maxBaseTiltDeg };
  } finally {
    sim.free();
  }
}

async function arm(metrics: Metrics, model: Awaited<ReturnType<typeof readModel>>) {
  const elbow = model.joints.find((j) => j.id === "elbow");
  if (
    model.mounted ||
    !elbow ||
    elbow.kind !== "hinge" ||
    elbow.drive !== null ||
    elbow.bearing ||
    elbow.damping !== null ||
    elbow.friction !== null
  )
    throw new Error("Expected free-standing arm with default passive elbow");
  const candidates = [];
  for (const mounted of [false, true])
    for (const zeroElbowResistance of [false, true]) {
      const variant = {
        ...model,
        mounted,
        joints: model.joints.map((j) =>
          j === elbow && zeroElbowResistance ? { ...j, damping: 0, friction: 0 } : j,
        ),
      };
      const trials = [];
      for (const stepHz of rates)
        for (const solverIterations of iterations) {
          const config = { stepHz, solverIterations };
          const cycle = await measureLift(variant, "cup", stepHz / 2, 0, config);
          const { min_hold_m, maxBaseTiltDeg } = await holdProbe(variant, config);
          trials.push({
            ...config,
            values: { peak_m: cycle.measurements.peak_mm / 1000, min_hold_m },
            maxBaseTiltDeg,
            peakStep: cycle.measurements.peak_step,
          });
        }
      const c = evaluateArm({ mounted, zeroElbowResistance }, trials);
      if (!mounted || !zeroElbowResistance)
        replay(
          metrics,
          mounted ? "arm_mounted" : zeroElbowResistance ? "arm_undamped" : "arm_cycle",
          c,
          ["peak_m"],
        );
      if (!mounted && !zeroElbowResistance) replay(metrics, "arm_hold", c, ["min_hold_m"]);
      candidates.push(c);
    }
  return compare(candidates);
}

async function hash(bytes: Uint8Array) {
  return Buffer.from(await crypto.subtle.digest("SHA-256", new Uint8Array(bytes))).toString("hex");
}

if (import.meta.main) {
  try {
    const [input, output, path] = process.argv.slice(2);
    if (!input || !output) throw new Error("Usage: rework.ts sweep.json new-report.json [arm.glb]");
    const bytes = NodeFS.readFileSync(input);
    const archive = JSON.parse(bytes.toString("utf8"));
    const rapier = (await loadRapier()).version();
    if (
      archive.schema !== "tcad.accuracy/1" ||
      archive.rapier !== rapier ||
      !Array.isArray(archive.errors) ||
      archive.errors.length
    )
      throw new Error("Expected error-free sweep with matching Rapier");
    const { investigations } = diagnose(archive.metrics);
    const model = path ? new Uint8Array(NodeFS.readFileSync(path)) : null;
    if ((model ? await hash(model) : null) !== archive.model_sha256)
      throw new Error("Supply the same arm GLB as the sweep");
    const targets = investigations.map((r) => r.id);
    const rollingIds = new Set(
      [
        "rapier_rolling_sphere",
        "rapier_rolling_sphere_10um",
        "rapier_rolling_resolved_100mm",
      ].flatMap((name) =>
        [
          "distance_m",
          "velocity_m_s",
          "angular_velocity_rad_s",
          "slip_speed_m_s",
          ...(name.endsWith("100mm") ? ["peak_slip_speed_m_s"] : []),
        ].map((q) => name + "/" + q),
      ),
    );
    const armIds = new Set([
      "arm_cycle/peak_m",
      "arm_hold/min_hold_m",
      "arm_undamped/peak_m",
      "arm_mounted/peak_m",
    ]);
    const sphere = targets.some((id) => rollingIds.has(id)) ? await rolling(archive.metrics) : null;
    const robot =
      model && targets.some((id) => armIds.has(id))
        ? await arm(archive.metrics, await readModel(model.buffer))
        : null;
    const sources: Record<string, string> = {};
    for (const name of [
      "rework",
      "rollingProbe",
      "diagnostics",
      "accuracy",
      "physics",
      "lift",
      "drive",
      "joints",
      "bearing",
      "jointResistance",
      "support",
      "effectiveMass",
      "backlash",
      "contactFilter",
      "inertia",
      "pose",
      "entity",
      "protocol.json",
    ]) {
      sources[name] = await hash(
        NodeFS.readFileSync(new URL(name.endsWith(".json") ? name : name + ".ts", import.meta.url)),
      );
    }
    const report = {
      schema: "tcad.rework/1",
      engineering_verification: false,
      archive_sha256: await hash(bytes),
      model_sha256: archive.model_sha256,
      rapier,
      node: process.version,
      sources,
      targets,
      untested: targets.filter(
        (id) => !(sphere && rollingIds.has(id)) && !(robot && armIds.has(id)),
      ),
      rolling: sphere,
      arm: robot,
    };
    NodeFS.writeFileSync(output, JSON.stringify(report, null, 2) + "\n", { flag: "wx" });
    process.stdout.write(
      JSON.stringify(
        { output, untested: report.untested, rolling: sphere?.ranking[0], arm: robot?.ranking[0] },
        null,
        2,
      ) + "\n",
    );
  } catch (error) {
    process.stderr.write(String(error) + "\n");
    process.exitCode = 2;
  }
}
