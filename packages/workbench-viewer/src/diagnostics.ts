/// <reference types="node" />
// @effect-diagnostics-next-line nodeBuiltinImport:off -- Offline diagnostics read immutable experiment archives.
import * as NodeFS from "node:fs";
import { classify } from "./accuracy.ts";

type Rows = Parameters<typeof classify>[0];
type Metric = { id: string; samples: Rows };

function sensitivity(rows: Rows, fixed: "stepHz" | "solverIterations") {
  return Math.max(
    ...Array.from(Map.groupBy(rows, (r) => r[fixed]).values(), (group) => {
      const values = group.map((r) => r.value);
      return Math.max(...values) - Math.min(...values);
    }),
  );
}

function analyze({ id, samples }: Metric) {
  const first = samples[0];
  if (
    !first ||
    typeof first.name !== "string" ||
    typeof first.quantity !== "string" ||
    id !== first.name + "/" + first.quantity ||
    samples.some(
      (r) =>
        r.name !== first.name ||
        r.quantity !== first.quantity ||
        !Number.isInteger(r.stepHz) ||
        !Number.isInteger(r.solverIterations),
    )
  )
    throw new Error("Invalid metric " + id);
  const check = classify(samples);
  if (check.status === "unstable" || check.spread === undefined)
    throw new Error("Invalid readings for " + id);
  const { reference, tolerance } = first;
  const rateSpan = sensitivity(samples, "solverIterations");
  const iterationSpan = sensitivity(samples, "stepHz");
  const ratio = Math.max(check.spread, check.maxError ?? 0) / tolerance;
  if (!Number.isFinite(ratio)) throw new Error("Non-finite discrepancy for " + id);
  const byValue = samples.toSorted((a, b) => a.value - b.value);
  const low = byValue[0]!;
  const high = byValue.at(-1)!;
  const worst =
    reference === null
      ? null
      : Math.abs(low.value - reference) > Math.abs(high.value - reference)
        ? low
        : high;
  const signals = [];
  if (rateSpan > tolerance) signals.push("rate_sensitive");
  if (iterationSpan > tolerance) signals.push("iteration_sensitive");
  if (!signals.length && check.spread > tolerance) signals.push("combined_grid_sensitive");
  if (check.maxError != null && check.maxError > tolerance) signals.push("reference_mismatch");
  const setting = ({ stepHz, solverIterations, value }: Rows[number]) => ({
    stepHz,
    solverIterations,
    value,
  });
  return {
    id,
    reference,
    tolerance,
    ...check,
    ratio,
    signals,
    rateSpan,
    iterationSpan,
    low: setting(low),
    high: setting(high),
    worstResidual:
      worst && reference !== null ? { ...setting(worst), residual: worst.value - reference } : null,
  };
}

const probes = [
  ["rapier_rolling_sphere", "rapier_rolling_sphere_10um", "contact allowance reduced to 10 um"],
  ["rapier_rolling_sphere", "rapier_rolling_resolved_100mm", "zero allowance plus substeps"],
  ["arm_cycle", "arm_mounted", "base mounted"],
  ["arm_cycle", "arm_undamped", "zero elbow friction and damping"],
] as const;

export function diagnose(metrics: Metric[]) {
  if (
    !Array.isArray(metrics) ||
    !metrics.length ||
    new Set(metrics.map((m) => m.id)).size !== metrics.length
  )
    throw new Error("Expected distinct experiment metrics");
  const ranked = metrics.map(analyze).sort((a, b) => b.ratio - a.ratio);
  const flagged = ranked.filter((r) => r.status !== "converged");
  const controls = [];
  for (const [base, variant, change] of probes) {
    for (const row of ranked) {
      if (!row.id.startsWith(base + "/")) continue;
      const other = ranked.find((r) => r.id === variant + row.id.slice(base.length));
      if (!other || other.reference !== row.reference || other.tolerance !== row.tolerance)
        continue;
      if (row.status === "converged" && other.status === "converged") continue;
      controls.push({
        base: row.id,
        variant: other.id,
        change,
        baseRatio: row.ratio,
        variantRatio: other.ratio,
        baseSpread: row.spread,
        variantSpread: other.spread,
        baseMaxError: row.maxError,
        variantMaxError: other.maxError,
      });
    }
  }
  const investigations = flagged.map(({ id, signals, ratio, reference }) => {
    const experiment = id.split("/")[0]!;
    let next = "Check reference assumptions, units and initial conditions against the fixture.";
    if (signals.some((s) => s.endsWith("_sensitive")))
      next = "Vary one solver setting at a time and compare synchronized traces.";
    if (experiment.startsWith("rapier_rolling_"))
      next =
        "Cross contact allowance with substeps independently. Compare peak and final slip before changing defaults.";
    if (experiment.startsWith("arm_"))
      next =
        "Cross base mounting with elbow resistance. Check base motion and peak timing against a measured trace.";
    return { id, ratio, signals, referenceAvailable: reference !== null, next };
  });
  return {
    schema: "tcad.diagnostics/1",
    engineering_verification: false,
    summary: {
      metrics: ranked.length,
      withReference: ranked.filter((r) => r.reference !== null).length,
      flagged: flagged.length,
      meanToleranceRatio: ranked.reduce((s, r) => s + r.ratio / ranked.length, 0),
      maxToleranceRatio: ranked[0]!.ratio,
    },
    investigations,
    controls,
    ranked,
  };
}

type Trace = { name: string; stepHz: number; solverIterations: number; rise_mm: number[] };

export function commonPeaks(metrics: Metric[], traces: Trace[]) {
  return metrics
    .filter((m) => m.id.startsWith("arm_") && m.id.endsWith("/peak_m"))
    .map(({ id, samples }) => {
      const common = samples.map((r) => {
        const matches = traces.filter(
          (t) =>
            t.name === r.name && t.stepHz === r.stepHz && t.solverIterations === r.solverIterations,
        );
        const trace = matches[0]?.rise_mm;
        if (
          matches.length !== 1 ||
          !Array.isArray(trace) ||
          trace.length !== r.stepHz / 2 ||
          !trace.every(Number.isFinite) ||
          Math.max(0, ...trace) / 1000 !== r.value
        )
          throw new Error("Missing or inconsistent peak trace for " + id);
        const stride = r.stepHz / 120;
        return Math.max(0, ...trace.filter((_, i) => (i + 1) % stride === 0)) / 1000;
      });
      return {
        id,
        samplingHz: 120,
        spread_m: Math.max(...common) - Math.min(...common),
        maxPeakChange_m: Math.max(...common.map((peak, i) => Math.abs(peak - samples[i]!.value))),
      };
    });
}

type Comparison = {
  schema: string;
  source: string;
  scenario: string;
  trial: string;
  archive_sha256: string;
  model_sha256: string;
  comparisons: {
    hz: number;
    iterations: number;
    samples: { residual_m: number; excess_m: number }[];
  }[];
};

export function hardwareEvidence(
  data: Comparison,
  archiveDigest: string,
  modelDigest: string | null,
) {
  if (
    data.schema !== "tcad.arm-comparison/1" ||
    data.archive_sha256 !== archiveDigest ||
    !modelDigest ||
    data.model_sha256 !== modelDigest ||
    !["measured", "synthetic"].includes(data.source) ||
    !["arm_cycle", "arm_hold"].includes(data.scenario) ||
    !data.trial ||
    !Array.isArray(data.comparisons) ||
    data.comparisons.length !== 2
  )
    throw new Error("Incompatible arm comparison");
  const rates = [240, 480].map((hz) => {
    const rows = data.comparisons.find((r) => r.hz === hz && r.iterations === 8)?.samples;
    if (
      !Array.isArray(rows) ||
      rows.length < 2 ||
      rows.length > 9999 ||
      rows.some(
        (r) => !Number.isFinite(r.residual_m) || !Number.isFinite(r.excess_m) || r.excess_m < 0,
      )
    )
      throw new Error("Invalid comparison samples");
    return {
      hz,
      count: rows.length,
      outsideBounds: rows.filter((r) => r.excess_m > 1e-12).length,
      maxAbsoluteResidual_m: Math.max(...rows.map((r) => Math.abs(r.residual_m))),
      maxExcess_m: Math.max(...rows.map((r) => r.excess_m)),
    };
  });
  if (rates[0]!.count !== rates[1]!.count) throw new Error("Different observation counts");
  return {
    source: data.source,
    trial: data.trial,
    scenario: data.scenario,
    rates,
    outsideBounds: rates.some((r) => r.outsideBounds > 0),
  };
}

if (import.meta.main) {
  try {
    const [input, output, comparison] = process.argv.slice(2);
    if (!input || !output)
      throw new Error("Usage: diagnostics.ts sweep.json new-report.json [arm-comparison.json]");
    const bytes = NodeFS.readFileSync(input);
    const archive = JSON.parse(bytes.toString("utf8"));
    if (
      archive.schema !== "tcad.accuracy/1" ||
      !Array.isArray(archive.errors) ||
      archive.errors.length
    )
      throw new Error("Expected an error-free tcad.accuracy/1 archive");
    const report = diagnose(archive.metrics);
    const synchronizedPeaks = commonPeaks(archive.metrics, archive.armTraces);
    const archive_sha256 = Buffer.from(
      await crypto.subtle.digest("SHA-256", new Uint8Array(bytes)),
    ).toString("hex");
    const armComparison = comparison
      ? hardwareEvidence(
          JSON.parse(NodeFS.readFileSync(comparison, "utf8").replace(/^\uFEFF/, "")),
          archive_sha256,
          archive.model_sha256,
        )
      : null;
    NodeFS.writeFileSync(
      output,
      JSON.stringify(
        {
          ...report,
          armComparison,
          synchronizedPeaks,
          archive_sha256,
          model_sha256: archive.model_sha256,
        },
        null,
        2,
      ) + "\n",
      { flag: "wx" },
    );
    process.stdout.write(
      JSON.stringify(
        { output, ...report.summary, armComparison, investigations: report.investigations },
        null,
        2,
      ) + "\n",
    );
    if (report.summary.flagged || armComparison?.outsideBounds) process.exitCode = 1;
  } catch (error) {
    process.stderr.write(String(error) + "\n");
    process.exitCode = 2;
  }
}
