// @effect-diagnostics nodeBuiltinImport:off - match the engine's SHA-256 over raw file bytes.
import * as NodeCrypto from "node:crypto";
import * as NodeFSP from "node:fs/promises";
import { ProjectExportDesignError, type ProjectExportDesignInput } from "@t3tools/contracts";
import { isNetworkPath } from "@t3tools/shared/path";
import * as Effect from "effect/Effect";
import * as FileSystem from "effect/FileSystem";
import * as Path from "effect/Path";
import * as Schema from "effect/Schema";
import * as ProcessRunner from "../processRunner.ts";
import { decodeIndex, isPlainName } from "./designHistory.ts";
import type { WorkspaceFileSystem } from "./WorkspaceFileSystem.ts";
import * as KnownWorkspaces from "./KnownWorkspaces.ts";
import type { DesignEngineCommand } from "../design/DesignChecklist.ts";

const hardware = Schema.Array(
  Schema.Struct({
    kind: Schema.NonEmptyString,
    size: Schema.NonEmptyString,
    count: Schema.Int,
    connections: Schema.Array(Schema.String),
  }),
);
const sameHardware = Schema.toEquivalence(hardware);
const decodeReport = Schema.decodeUnknownEffect(
  Schema.fromJsonString(
    Schema.Struct({
      design: Schema.NonEmptyString,
      pieces: Schema.Record(
        Schema.String,
        Schema.Struct({ made: Schema.optional(Schema.NonEmptyString) }),
      ),
      hardware,
      source_sha256: Schema.String,
      objective_stamp: Schema.NonEmptyString,
      model_sha256: Schema.NonEmptyString,
      objectives_sha256: Schema.NonEmptyString,
      physics_sha256: Schema.NonEmptyString,
      requirements_sha256: Schema.NonEmptyString,
      verdict: Schema.Literals(["passed", "incomplete"]),
    }),
  ),
);
const fail = (detail: string) => new ProjectExportDesignError({ detail });
const stale = () => fail("Rebuild the design and confirm the current revision before exporting.");
const invalidPackage = () =>
  fail(
    "The export is incomplete or its contents differ from the checked design. Check the host's tcad installation.",
  );
const sha256 = (bytes: Uint8Array) => NodeCrypto.createHash("sha256").update(bytes).digest("hex");
const decodeManifest = Schema.decodeUnknownEffect(
  Schema.fromJsonString(
    Schema.Struct({
      schema: Schema.Literal("tcad.export/1"),
      sha256: Schema.Record(Schema.String, Schema.String),
      bounds_mm: Schema.Record(Schema.String, Schema.Array(Schema.Finite)),
    }),
  ),
);
const decodeBom = Schema.decodeUnknownEffect(
  Schema.fromJsonString(
    Schema.Struct({
      design: Schema.NonEmptyString,
      units: Schema.Literal("mm"),
      hardware,
      parts: Schema.Array(
        Schema.Struct({
          id: Schema.String.check(Schema.isPattern(/^[a-z][a-z0-9_]*$/)),
          count: Schema.Literal(1),
          made: Schema.NonEmptyString,
          name: Schema.NonEmptyString,
          material: Schema.NonEmptyString,
          step: Schema.String,
          stl: Schema.String,
        }),
      ),
    }),
  ),
);

function matchesStlBounds(bytes: Buffer, bounds: readonly number[] | undefined) {
  if (
    bounds?.length !== 6 ||
    bytes.length < 284 ||
    bytes.length !== 84 + 50 * bytes.readUInt32LE(80)
  )
    return false;
  const actual = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
  for (let face = 84; face < bytes.length; face += 50) {
    for (let vertex = face + 12; vertex < face + 48; vertex += 12) {
      for (let axis = 0; axis < 3; axis++) {
        const value = bytes.readFloatLE(vertex + axis * 4);
        if (!Number.isFinite(value)) return false;
        actual[axis] = Math.min(actual[axis]!, value);
        actual[axis + 3] = Math.max(actual[axis + 3]!, value);
      }
    }
  }
  // Same millimetre tessellation tolerance as tcad.manufacturing._verify_stl.
  return (
    bounds.every((v, i) => Math.abs(v - actual[i]!) <= 0.05 + 1e-6 * Math.abs(v)) &&
    actual.slice(0, 3).every((lo, i) => lo < actual[i + 3]!)
  );
}

export const makeExportDesign = Effect.fn("WorkspaceFileSystem.makeExportDesign")(function* (
  history: WorkspaceFileSystem["Service"]["stepDesignHistory"],
  engine: DesignEngineCommand = { command: "tcad", args: [] },
) {
  const path = yield* Path.Path;
  const fs = yield* FileSystem.FileSystem;
  const runner = yield* ProcessRunner.make();
  const known = yield* KnownWorkspaces.KnownWorkspaces;
  return Effect.fn("WorkspaceFileSystem.exportDesign")(function* (input: ProjectExportDesignInput) {
    const { cwd, folder, digest, mode } = input;
    if (
      input.confirmRunDesignCode !== true ||
      !path.isAbsolute(cwd) ||
      isNetworkPath(cwd) ||
      (folder !== "." && !isPlainName(folder))
    )
      return yield* fail("Invalid export request.");
    yield* known.assertContains(cwd).pipe(Effect.mapError(() => fail("Unknown workspace.")));
    const root = yield* fs.realPath(cwd).pipe(Effect.mapError(stale));
    // No links in the path to a source or a reference file, including dangling links.
    const read = (base: string, name: string) =>
      Effect.tryPromise({
        try: async () => {
          let current = base;
          for (const segment of name.split("/")) {
            current = path.join(current, segment);
            const stat = await NodeFSP.lstat(current);
            if (stat.isSymbolicLink() || !(stat.isFile() || stat.isDirectory())) throw stale();
          }
          return NodeFSP.readFile(current);
        },
        catch: stale,
      });
    const prefix = folder === "." ? "" : folder + "/";
    const source = (name: string) => read(root, prefix + name);
    const index = yield* source(".history/history.json").pipe(
      Effect.flatMap((data) => decodeIndex(data.toString("utf8"))),
      Effect.mapError(stale),
    );
    const version = index.versions.find((v) => v.n === index.current);
    if (
      !version ||
      version.digest !== digest ||
      !version.files.includes("design.yaml") ||
      version.files.some((name) => !isPlainName(name)) ||
      (version.verdict !== "passed" && !(mode === "review" && version.verdict === "incomplete"))
    )
      return yield* stale();
    const reference = yield* source("build/report.json");
    if (sha256(reference) !== input.reportDigest) return yield* stale();
    const expected = yield* decodeReport(reference.toString("utf8")).pipe(Effect.mapError(stale));
    if (expected.source_sha256 !== digest || expected.verdict !== version.verdict)
      return yield* stale();

    // Executing only a private copy binds the Python being run to the confirmed source bytes
    // even if an agent edits the original during export. This is not a Python sandbox.
    const scratch = yield* fs
      .makeTempDirectoryScoped({ directory: root, prefix: ".tcad-export-" })
      .pipe(Effect.mapError(stale));
    const copy = path.join(scratch, "design");
    const out = path.join(scratch, "package");
    const hash = NodeCrypto.createHash("sha256");
    for (const name of [
      ...version.files.filter((name) => !name.startsWith("build/")),
      ".tcad/objectives.json",
      "build/state.json",
    ]) {
      const bytes = yield* source(name);
      if (name !== ".tcad/objectives.json" && name !== "build/state.json")
        hash.update(name).update("\0").update(bytes).update("\0");
      const target = path.join(copy, name);
      yield* fs
        .makeDirectory(path.dirname(target), { recursive: true })
        .pipe(Effect.mapError(stale));
      yield* fs.writeFile(target, bytes, { flag: "wx" }).pipe(Effect.mapError(stale));
    }
    if (hash.digest("hex") !== digest) return yield* stale();
    const checkRevision = Effect.gen(function* () {
      const latest = yield* history({ cwd, folder }).pipe(Effect.mapError(stale));
      if (
        latest.digest !== digest ||
        latest.reportDigest !== input.reportDigest ||
        latest.verdict !== expected.verdict
      )
        return yield* stale();
    });
    yield* checkRevision;
    const result = yield* runner
      .run({
        command: engine.command,
        args: [
          ...engine.args,
          "export",
          copy,
          "--out",
          out,
          ...(mode === "strict" ? ["--require-pass"] : []),
        ],
        timeout: "5 minutes",
        maxOutputBytes: 1024 * 1024,
      })
      .pipe(
        Effect.mapError((error) =>
          fail(
            error._tag === "ProcessSpawnError"
              ? "Could not start tcad on the host."
              : "The export process failed or timed out.",
          ),
        ),
      );
    if (result.code !== 0)
      return yield* fail(result.stderr.trim().slice(-500) || "The engine refused export.");
    const contents = (name: string) =>
      read(scratch, "package/" + name).pipe(Effect.mapError(invalidPackage));
    const manifest = yield* contents("manifest.json").pipe(
      Effect.flatMap((data) => decodeManifest(data.toString("utf8"))),
      Effect.mapError(invalidPackage),
    );
    // Only read names derived from the checked part IDs, never arbitrary manifest paths.
    const checked = (name: string) =>
      contents(name).pipe(
        Effect.filterOrFail((bytes) => sha256(bytes) === manifest.sha256[name], invalidPackage),
      );
    const report = yield* checked("report.json").pipe(
      Effect.flatMap((data) => decodeReport(data.toString("utf8"))),
      Effect.mapError(invalidPackage),
    );
    if (
      report.design !== expected.design ||
      report.source_sha256 !== digest ||
      report.objective_stamp !== expected.objective_stamp ||
      report.model_sha256 !== expected.model_sha256 ||
      report.objectives_sha256 !== expected.objectives_sha256 ||
      report.physics_sha256 !== expected.physics_sha256 ||
      report.requirements_sha256 !== expected.requirements_sha256 ||
      (mode === "strict" && report.verdict !== "passed")
    )
      return yield* stale();
    const bom = yield* checked("bom.json").pipe(
      Effect.flatMap((data) => decodeBom(data.toString("utf8"))),
      Effect.mapError(invalidPackage),
    );
    const notes = (yield* checked("ASSEMBLY.txt")).toString("utf8");
    const partIds = new Set(Object.keys(expected.pieces).filter((id) => expected.pieces[id]?.made));
    if (
      !partIds.size ||
      bom.design !== report.design ||
      bom.parts.length !== partIds.size ||
      !sameHardware(bom.hardware, report.hardware) ||
      !sameHardware(bom.hardware, expected.hardware) ||
      !notes.includes("Checks " + report.verdict + ".") ||
      !notes.includes("Unresolved checks and limits")
    )
      return yield* invalidPackage();
    const partNames = new Set<string>();
    for (const part of bom.parts) {
      const stem = "part_" + part.id;
      if (
        !partIds.delete(part.id) ||
        part.made !== expected.pieces[part.id]?.made ||
        part.made !== report.pieces[part.id]?.made ||
        part.step !== "parts/" + stem + ".step" ||
        part.stl !== "parts/" + stem + ".stl" ||
        !notes.includes("- " + part.id + " (" + part.name + "), " + part.material + ".")
      )
        return yield* invalidPackage();
      partNames.add(stem + ".step");
      partNames.add(stem + ".stl");
    }
    const inventory = new Set([
      "manifest.json",
      "report.json",
      "bom.json",
      "assembly.step",
      "ASSEMBLY.txt",
      "parts",
    ]);
    const entries = yield* fs.readDirectory(out).pipe(Effect.mapError(invalidPackage));
    if (
      entries.length !== inventory.size ||
      entries.some((name) => !inventory.has(name)) ||
      Object.keys(manifest.sha256).length !== 4 + partNames.size
    )
      return yield* invalidPackage();
    // The engine reopens STEP solids and checks STL tessellation before hashing. The host
    // independently checks framing and every digest before publishing those files.
    for (const name of ["assembly.step", ...Array.from(partNames, (n) => "parts/" + n)]) {
      const bytes = yield* checked(name);
      if (name.endsWith(".stl")) {
        if (!matchesStlBounds(bytes, manifest.bounds_mm[name])) return yield* invalidPackage();
      } else if (
        bytes.subarray(0, 13).toString() !== "ISO-10303-21;" ||
        !bytes.includes("CLOSED_SHELL(") ||
        !bytes.includes("ADVANCED_FACE(") ||
        !bytes.subarray(-128).toString().trimEnd().endsWith("END-ISO-10303-21;")
      )
        return yield* invalidPackage();
    }
    const parts = yield* fs
      .readDirectory(path.join(out, "parts"))
      .pipe(Effect.mapError(invalidPackage));
    if (parts.length !== partNames.size || parts.some((name) => !partNames.has(name)))
      return yield* invalidPackage();
    yield* checkRevision;
    const destination = path.join(root, "design-export-" + NodeCrypto.randomUUID());
    yield* fs
      .rename(out, destination)
      .pipe(Effect.mapError(() => fail("Could not publish the export.")));
    return { path: destination, verdict: report.verdict };
  }, Effect.scoped);
});
