/// <reference types="node" />
// @effect-diagnostics-next-line nodeBuiltinImport:off -- Offline simulator archive and optional CAD input.
import * as NodeFS from "node:fs";
import { analytical } from "./analytical.ts";
import { conservation } from "./conservation.ts";
import { mechanisms } from "./mechanisms.ts";
import { measureLift, readModel } from "./lift.ts";
import { loadRapier, SOLVER_PARAMETERS } from "./physics.ts";

type Metric = {
  name: string;
  quantity: string;
  value: number;
  reference: number | null;
  tolerance: number;
};
type Sample = Metric & { stepHz: number; solverIterations: number };
const rates = [120, 240, 480, 960] as const;
const iterations = [4, 8, 16] as const;
const key = (r: Metric) => r.name + "/" + r.quantity;

export function classify(rows: Sample[]) {
  const first = rows[0];
  if (!first) throw new Error("Empty experiment");
  const { reference, tolerance } = first;
  const grid = new Set(rows.map((r) => r.stepHz + ":" + r.solverIterations));
  if (
    rows.length !== 12 ||
    !rates.every((h) => iterations.every((i) => grid.has(h + ":" + i))) ||
    !Number.isFinite(tolerance) ||
    tolerance <= 0 ||
    (reference !== null && !Number.isFinite(reference)) ||
    rows.some(
      (r) => r.reference !== reference || r.tolerance !== tolerance || key(r) !== key(first),
    )
  )
    throw new Error("Incomplete or incompatible experiment grid");
  if (rows.some((r) => !Number.isFinite(r.value))) return { status: "unstable" as const };
  const values = rows.map((r) => r.value);
  const spread = Math.max(...values) - Math.min(...values);
  const maxError =
    reference === null ? null : Math.max(...values.map((v) => Math.abs(v - reference)));
  const status =
    spread <= tolerance && (maxError === null || maxError <= tolerance) ? "converged" : "uncertain";
  return { status, spread, maxError };
}

async function digest(bytes: ArrayBuffer) {
  return Array.from(new Uint8Array(await crypto.subtle.digest("SHA-256", bytes)), (b) =>
    b.toString(16).padStart(2, "0"),
  ).join("");
}

async function sweep(path?: string) {
  const bytes = path ? new Uint8Array(NodeFS.readFileSync(path)).buffer : null;
  const model = bytes ? await readModel(bytes) : null;
  const samples: Sample[] = [];
  const errors: { experiment: string; stepHz: number; solverIterations: number; reason: string }[] =
    [];
  const armTraces = [];
  for (const stepHz of rates)
    for (const solverIterations of iterations) {
      const config = { stepHz, solverIterations };
      for (const [experiment, run] of Object.entries({ analytical, conservation, mechanisms })) {
        try {
          const readings = await run(stepHz, solverIterations);
          for (const r of readings) samples.push({ ...config, ...r });
        } catch (error) {
          errors.push({ experiment, ...config, reason: String(error) });
        }
      }
      if (model) {
        for (const [name, variant] of [
          ["arm_cycle", model],
          ["arm_hold", model],
          ["arm_mounted", { ...model, mounted: true }],
          [
            "arm_undamped",
            {
              ...model,
              joints: model.joints.map((j) =>
                j.id === "elbow" ? { ...j, damping: 0, friction: 0 } : j,
              ),
            },
          ],
        ] as const) {
          try {
            const trace: number[] = [];
            const holding = name === "arm_hold";
            const trial = await measureLift(
              variant,
              "cup",
              stepHz / 2,
              holding ? stepHz : 0,
              config,
              trace,
            );
            const height =
              "min_hold_mm" in trial.measurements
                ? trial.measurements.min_hold_mm
                : trial.measurements.peak_mm;
            samples.push({
              ...config,
              name,
              quantity: holding ? "min_hold_m" : "peak_m",
              value: height / 1000,
              reference: null,
              tolerance: 0.001,
            });
            armTraces.push({ ...config, name, rise_mm: trace });
          } catch (error) {
            errors.push({ experiment: name, ...config, reason: String(error) });
          }
        }
      }
    }
  const groups = Map.groupBy(samples, key);
  const metrics = Array.from(groups, ([id, rows]) => ({
    id,
    ...(rows.length === 12 ? classify(rows) : { status: "unstable" }),
    samples: rows,
  }));
  const sources: Record<string, string> = {};
  for (const file of [
    "accuracy",
    "analytical",
    "mechanisms",
    "conservation",
    "physics",
    "drive",
    "joints",
    "bearing",
    "jointResistance",
    "support",
    "effectiveMass",
    "backlash",
    "contactFilter",
    "lift",
    "inertia",
    "pose",
    "entity",
    "protocol.json",
  ]) {
    sources[file] = await digest(
      new Uint8Array(
        NodeFS.readFileSync(
          new URL(file === "protocol.json" ? file : file + ".ts", import.meta.url),
        ),
      ).buffer,
    );
  }
  return {
    schema: "tcad.accuracy/1",
    engineering_verification: false,
    rapier: (await loadRapier()).version(),
    node: process.version,
    settings: SOLVER_PARAMETERS,
    sources,
    model_sha256: bytes ? await digest(bytes) : null,
    metrics,
    errors,
    armTraces,
  };
}

if (import.meta.main) {
  const [output, path, previous] = process.argv.slice(2);
  if (!output) throw new Error("Usage: accuracy.ts output.json [arm.glb|-] [previous.json]");
  const report = await sweep(path === "-" ? undefined : path);
  const regressions: string[] = [];
  if (previous) {
    const baseline = JSON.parse(NodeFS.readFileSync(previous, "utf8")) as Awaited<
      ReturnType<typeof sweep>
    >;
    if (
      baseline.schema !== report.schema ||
      baseline.model_sha256 !== report.model_sha256 ||
      baseline.errors.length ||
      baseline.metrics.length !== report.metrics.length
    )
      throw new Error("Incompatible baseline");
    for (const fixture of ["accuracy", "conservation", "analytical", "mechanisms"]) {
      if (baseline.sources[fixture] !== report.sources[fixture])
        throw new Error("Changed benchmark source: " + fixture);
    }
    for (const metric of report.metrics) {
      const old = baseline.metrics.find((m) => m.id === metric.id);
      if (
        !old ||
        old.samples.some((row) => key(row) !== metric.id || !Number.isFinite(row.value)) ||
        old.samples[0]?.tolerance !== metric.samples[0]?.tolerance ||
        old.samples[0]?.reference !== metric.samples[0]?.reference
      )
        throw new Error("Changed reference or tolerance: " + metric.id);
      if (classify(old.samples).status === "converged" && metric.status !== "converged")
        regressions.push(metric.id);
    }
  }
  NodeFS.writeFileSync(output, JSON.stringify({ ...report, regressions }, null, 2) + "\n", {
    flag: "wx",
  });
  const flagged = report.metrics.filter((m) => m.status !== "converged").map((m) => m.id);
  process.stdout.write(
    JSON.stringify({
      output,
      metrics: report.metrics.length,
      flagged,
      errors: report.errors,
      regressions,
    }) + "\n",
  );
  if (report.errors.length || report.metrics.some((m) => m.status === "unstable"))
    process.exitCode = 2;
  else if (flagged.length) process.exitCode = 1;
}
