// @effect-diagnostics nodeBuiltinImport:off - realpath and lstat check links before each write.
/**
 * Undo and redo for a design: `tcad build` keeps each version in the design's `.history` folder
 * (see workbench/engine/src/tcad/history.py), and a step copies one back over the design.
 */
import * as NodeCrypto from "node:crypto";
import * as NodeFS from "node:fs";
import * as NodeFSP from "node:fs/promises";

import {
  ProjectDesignHistoryError,
  type ProjectDesignHistoryInput,
  ProjectDesignVerdict,
} from "@t3tools/contracts";
import * as DateTime from "effect/DateTime";
import * as Effect from "effect/Effect";
import * as Option from "effect/Option";
import * as Path from "effect/Path";
import * as Schema from "effect/Schema";
import * as Semaphore from "effect/Semaphore";
import { parseDocument } from "yaml";

import * as KnownWorkspaces from "./KnownWorkspaces.ts";
import * as WorkspacePaths from "./WorkspacePaths.ts";

const HISTORY_DIR = ".history";
const INDEX_FILE = "history.json";
const BUILD_DIR = "build";
const KEEP = 20;
const skippedFolders = new Set([
  HISTORY_DIR,
  "__pycache__",
  ".pytest_cache",
  ".git",
  "node_modules",
]);

// The engine owns this file: fields this side does not use are written back as they were.
const Rest = [Schema.Record(Schema.String, Schema.Unknown)] as const;
const Version = Schema.StructWithRest(
  Schema.Struct({ n: Schema.Number, files: Schema.Array(Schema.String) }),
  Rest,
);
type Version = typeof Version.Type;
const HistoryIndex = Schema.fromJsonString(
  Schema.StructWithRest(
    Schema.Struct({ current: Schema.Number, versions: Schema.Array(Version) }),
    Rest,
  ),
);
export const decodeIndex = Schema.decodeUnknownEffect(HistoryIndex);
const isVerdict = Schema.is(ProjectDesignVerdict);
const decodeReport = Schema.decodeUnknownOption(
  Schema.fromJsonString(
    Schema.Struct({
      design: Schema.String,
      source_sha256: Schema.String,
      model_sha256: Schema.String,
      objectives_sha256: Schema.String,
      verdict: ProjectDesignVerdict,
    }),
  ),
);

const versionFolder = (n: number) => String(n).padStart(4, "0");
const isBuildFile = (name: string) => name.startsWith(`${BUILD_DIR}/`);

// The engine writes plain relative names; anything else would reach outside the design. Windows
// and macOS match names regardless of case, and NTFS ignores trailing dots and spaces.
export const isPlainName = (name: string) =>
  name.length > 0 &&
  !name.includes("\\") &&
  !name.includes("\0") &&
  name.split("/").every((segment) => {
    const bare = segment.replace(/[. ]+$/, "").toLowerCase();
    return (
      bare !== "" &&
      bare !== HISTORY_DIR &&
      bare !== ".git" &&
      bare !== "git~1" &&
      !segment.includes(":")
    );
  });

const readOrNull = (file: string) =>
  NodeFSP.readFile(file).catch((error: NodeJS.ErrnoException) =>
    error.code === "ENOENT" ? null : Promise.reject(error),
  );

export const makeStepDesignHistory = Effect.gen(function* () {
  const path = yield* Path.Path;
  const workspacePaths = yield* WorkspacePaths.WorkspacePaths;
  const knownWorkspaces = yield* KnownWorkspaces.KnownWorkspaces;
  // One step or read of a design at a time in this process; a `tcad build` is not covered.
  const locks = new Map<string, Semaphore.Semaphore>();
  const lockFor = (design: string) => {
    const existing = locks.get(design);
    if (existing !== undefined) return existing;
    const lock = Semaphore.makeUnsafe(1);
    locks.set(design, lock);
    return lock;
  };

  return Effect.fn("WorkspaceFileSystem.stepDesignHistory")(function* (
    input: ProjectDesignHistoryInput,
  ) {
    const fail = (
      detail: string,
      options?: { readonly cause?: unknown; readonly reason?: ProjectDesignHistoryError["reason"] },
    ) =>
      new ProjectDesignHistoryError({
        cwd: input.cwd,
        folder: input.folder,
        detail,
        ...options,
      });
    const io = <A>(detail: string, run: () => Promise<A>) =>
      Effect.tryPromise({ try: run, catch: (cause) => fail(detail, { cause }) });

    yield* knownWorkspaces
      .assertContains(input.cwd)
      .pipe(Effect.mapError((cause) => fail("not a known workspace", { cause })));
    const root = path.resolve(input.cwd);
    const named =
      path.resolve(root, input.folder) === root
        ? root
        : (yield* workspacePaths
            .resolveRelativePathWithinRoot({ workspaceRoot: input.cwd, relativePath: input.folder })
            .pipe(
              Effect.mapError((cause) => fail("the folder is outside the workspace", { cause })),
            )).absolutePath;
    const realRoot = yield* io("the workspace could not be found", () => NodeFSP.realpath(root));
    const design = yield* io("the design folder could not be found", () => NodeFSP.realpath(named));
    if (!KnownWorkspaces.isWithinRoot(path, design, realRoot)) {
      return yield* fail("the design folder leads outside the workspace");
    }

    const inDesign = (name: string) => path.join(design, ...name.split("/"));
    const snapshotOf = (n: number) => path.join(design, HISTORY_DIR, versionFolder(n));
    const inSnapshot = (n: number, name: string) => path.join(snapshotOf(n), ...name.split("/"));
    // A folder on the way may be a link; whatever it leads to must still be in the design.
    const assertInside = (folder: string) =>
      io("a folder could not be resolved", async () => {
        for (let candidate = folder; ; candidate = path.dirname(candidate)) {
          try {
            return await NodeFSP.realpath(candidate);
          } catch (error) {
            // Only a missing folder is skipped; one that exists but cannot resolve is a dangling link.
            const exists = await NodeFSP.lstat(candidate).then(
              () => true,
              () => false,
            );
            if ((error as NodeJS.ErrnoException).code !== "ENOENT" || exists) throw error;
            if (path.dirname(candidate) === candidate) throw error;
          }
        }
      }).pipe(
        Effect.flatMap((real) =>
          KnownWorkspaces.isWithinRoot(path, real, design)
            ? Effect.void
            : Effect.fail(fail("a folder in the design leads outside it")),
        ),
      );

    const indexPath = path.join(design, HISTORY_DIR, INDEX_FILE);
    const readIndex = io("the history file could not be read", () =>
      NodeFSP.readFile(indexPath, "utf8").catch((error: NodeJS.ErrnoException) =>
        error.code === "ENOENT" ? null : Promise.reject(error),
      ),
    );
    // Python parses this on every build, so it is never left half written.
    const writeIndex = (value: unknown) =>
      io("the history file could not be written", async () => {
        const temporary = `${indexPath}.${NodeCrypto.randomUUID()}.tmp`;
        try {
          await NodeFSP.writeFile(temporary, JSON.stringify(value, null, 2));
          await NodeFSP.rename(temporary, indexPath);
        } catch (error) {
          await NodeFSP.rm(temporary, { force: true });
          throw error;
        }
      });

    // Removes what `from` has and `to` does not, then copies `to` in. A rollback keeps going past
    // a file it cannot restore, to put back as much as it can.
    const apply = (from: Version, to: Version, keepGoing: boolean) => async () => {
      const attempt = async (run: () => Promise<unknown>) => {
        try {
          await run();
        } catch (error) {
          if (!keepGoing) throw error;
        }
      };
      const kept = new Set(to.files);
      for (const name of from.files) {
        if (kept.has(name)) continue;
        const target = inDesign(name);
        await attempt(() => NodeFSP.rm(target, { force: true }));
        // A piece that is gone leaves no empty folder behind.
        for (let folder = path.dirname(target); folder !== design; folder = path.dirname(folder)) {
          const left = await NodeFSP.readdir(folder).catch(() => null);
          if (left === null || left.length > 0) break;
          await attempt(() => NodeFSP.rmdir(folder));
        }
      }
      for (const name of to.files) {
        const target = inDesign(name);
        await attempt(async () => {
          await NodeFSP.mkdir(path.dirname(target), { recursive: true });
          // Replace a link rather than write through it.
          if ((await NodeFSP.lstat(target).catch(() => null))?.isSymbolicLink()) {
            await NodeFSP.rm(target);
          }
          await NodeFSP.copyFile(inSnapshot(to.n, name), target);
        });
      }
    };

    return yield* lockFor(design).withPermits(1)(
      Effect.gen(function* () {
        const raw = yield* readIndex;
        if (raw === null) return { canUndo: false, canRedo: false };
        const index = yield* decodeIndex(raw).pipe(
          Effect.mapError((cause) => fail("the history file could not be read", { cause })),
        );
        const position = index.versions.findIndex((version) => version.n === index.current);
        if (position === -1) return yield* fail("the history has no current version");
        if (!index.versions.every((version) => version.files.every(isPlainName))) {
          return yield* fail("the history names a file it should not");
        }
        const current = index.versions[position]!;
        const place = { position: position + 1, count: index.versions.length };

        // A build that raised records no version, so its edits are on disk and nowhere else.
        const differs = async (
          name: string,
          n: number,
          whenMissing: boolean,
          hash?: NodeCrypto.Hash,
        ) => {
          const now = await readOrNull(inDesign(name));
          if (now === null) return whenMissing;
          hash?.update(name).update("\0").update(now).update("\0");
          const kept = await readOrNull(inSnapshot(n, name));
          return kept === null || !now.equals(kept);
        };
        const edited = (version: Version) =>
          io("the design could not be compared with its history", async () => {
            // Equal live and snapshot files can still disagree with the checked source digest.
            const hash =
              typeof version.digest === "string" && /^[a-f0-9]{64}$/.test(version.digest)
                ? NodeCrypto.createHash("sha256")
                : undefined;
            for (const name of version.files) {
              if (!isBuildFile(name) && (await differs(name, version.n, true, hash))) return true;
            }
            return hash !== undefined && hash.digest("hex") !== version.digest;
          });
        const currentChanged = edited(current);
        // Mirror history.py design_files, including directories created after the snapshot.
        const added = (version: Version) =>
          io("the design could not be compared with its history", async () => {
            const listed = new Set(version.files);
            const folders = new Set(
              version.files
                .filter((name) => !isBuildFile(name) && name.includes("/"))
                .map((name) => name.slice(0, name.lastIndexOf("/"))),
            );
            for (const folder of folders) {
              if (!(await NodeFSP.lstat(inDesign(folder))).isDirectory()) return true;
              const entries = await NodeFSP.readdir(inDesign(folder), {
                withFileTypes: true,
              });
              for (const entry of entries) {
                if (skippedFolders.has(entry.name)) continue;
                const name = `${folder}/${entry.name}`;
                if (entry.isDirectory()) folders.add(name);
                else if (!entry.isFile() || !listed.has(name)) return true;
              }
            }
            const loose = await NodeFSP.readdir(design, { withFileTypes: true });
            let code: string | undefined;
            for (const entry of loose) {
              const name = entry.name;
              if (name.startsWith(".") || listed.has(name) || entry.isDirectory()) continue;
              if (name.endsWith(".py") || !entry.isFile()) return true;
              if (code === undefined) {
                const sources = [];
                for (const source of version.files) {
                  if (!isBuildFile(source) && source.endsWith(".py"))
                    sources.push(await NodeFSP.readFile(inDesign(source), "utf8"));
                }
                code = sources.join("\n");
              }
              if (!code.includes(name)) continue;
              const literal = name.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");
              if (
                new RegExp(
                  `(?<![\\p{L}\\p{N}_.-])${literal}(?![\\p{L}\\p{N}_-]|\\.[\\p{L}\\p{N}_])`,
                  "u",
                ).test(code)
              )
                return true;
            }
            return false;
          }).pipe(Effect.orElseSucceed(() => true));
        const checkedReport = (version: Version) =>
          io("the report could not be compared with its history", async () => {
            const name = "build/report.json";
            if (
              !["design.yaml", name, "build/model.glb"].every((file) =>
                version.files.includes(file),
              )
            )
              return undefined;
            const live = await readOrNull(inDesign(name));
            const saved = await readOrNull(inSnapshot(version.n, name));
            if (!live || !saved?.equals(live)) return undefined;
            const report = Option.getOrNull(decodeReport(live.toString("utf8")));
            if (
              !report ||
              report.source_sha256 !== version.digest ||
              report.verdict !== version.verdict
            )
              return undefined;
            const manifest = parseDocument(await NodeFSP.readFile(inDesign("design.yaml"), "utf8"));
            if (manifest.errors.length || manifest.get("id") !== report.design) return undefined;
            const objectivesPath = inDesign(".tcad/objectives.json");
            if (
              !(await NodeFSP.lstat(inDesign(".tcad"))).isDirectory() ||
              !(await NodeFSP.lstat(objectivesPath)).isFile()
            )
              return undefined;
            const objectives = await NodeFSP.readFile(objectivesPath);
            if (
              NodeCrypto.createHash("sha256").update(objectives).digest("hex") !==
              report.objectives_sha256
            )
              return undefined;
            const modelPath = inDesign("build/model.glb");
            if (!(await NodeFSP.lstat(modelPath)).isFile()) return undefined;
            const model = NodeCrypto.createHash("sha256");
            for await (const chunk of NodeFS.createReadStream(modelPath)) model.update(chunk);
            if (model.digest("hex") !== report.model_sha256) return undefined;
            return {
              modelDigest: report.model_sha256,
              reportDigest: NodeCrypto.createHash("sha256").update(live).digest("hex"),
            };
          }).pipe(Effect.orElseSucceed(() => undefined));
        // Only for the very files that were checked; a version from before verdicts has none.
        const verdictOf = (
          version: Version,
          changed: Effect.Effect<boolean, ProjectDesignHistoryError>,
        ): Effect.Effect<
          {
            readonly verdict?: ProjectDesignVerdict;
            readonly digest?: string;
            readonly reportDigest?: string;
            readonly modelDigest?: string;
          },
          ProjectDesignHistoryError
        > => {
          const verdict = version.verdict;
          if (!isVerdict(verdict)) return Effect.succeed({});
          return changed.pipe(
            Effect.flatMap((yes) => (yes ? Effect.succeed(true) : added(version))),
            Effect.flatMap((unchecked) => {
              if (unchecked) return Effect.succeed({});
              const digest = version.digest;
              if (typeof digest !== "string" || !/^[a-f0-9]{64}$/.test(digest))
                return Effect.succeed({});
              return checkedReport(version).pipe(
                Effect.map((artifacts) => (artifacts ? { verdict, digest, ...artifacts } : {})),
              );
            }),
          );
        };
        // Files the step would write over that hold something no version kept.
        const overwrites = (target: Version) =>
          io("the design could not be compared with its history", async () => {
            for (const name of target.files) {
              if (isBuildFile(name) || current.files.includes(name)) continue;
              if (await differs(name, target.n, false)) return true;
            }
            return false;
          });

        const before = index.versions[position - 1];
        const after = index.versions[position + 1];
        if (input.step === undefined) {
          if (before !== undefined && after === undefined) {
            return {
              canUndo: true,
              canRedo: false,
              ...place,
              ...(yield* verdictOf(current, currentChanged)),
            };
          }
          const changed = yield* currentChanged;
          return {
            canUndo: before !== undefined || changed,
            canRedo: after !== undefined && !changed && !(yield* overwrites(after)),
            ...place,
            ...(yield* verdictOf(current, Effect.succeed(changed))),
          };
        }

        const neighbour = input.step === "undo" ? before : after;
        const changed =
          (yield* currentChanged) || (neighbour !== undefined && (yield* overwrites(neighbour)));
        if (input.step === "redo" && after === undefined)
          return yield* fail("there is nothing to redo");
        // The next build would drop the versions to redo, so the changes come first.
        if (input.step === "redo" && changed) {
          return yield* fail("the design has changes that were never built", {
            reason: "unbuilt-changes",
          });
        }
        // Undo with unbuilt changes keeps them as a version, as a build would, and goes back to
        // the last one built; Redo then brings them back.
        const target = changed ? current : neighbour;
        if (target === undefined) return yield* fail("there is nothing to undo");

        // The neighbour's files too: unbuilt ones it would overwrite are kept, then cleared.
        const names = [
          ...new Set([...current.files, ...target.files, ...(neighbour?.files ?? [])]),
        ];
        for (const name of names) yield* assertInside(path.dirname(inDesign(name)));
        // Restoring needs the target's files, and a rollback the current ones unless kept below.
        yield* io("the history is missing a file", async () => {
          for (const version of changed ? [target] : [target, current]) {
            for (const name of version.files) {
              if (!(await NodeFSP.stat(inSnapshot(version.n, name))).isFile()) {
                throw new Error("not a file");
              }
            }
          }
        });

        let from = current;
        let versions = index.versions;
        let dropped: ReadonlyArray<Version> = [];
        if (changed) {
          yield* assertInside(path.join(design, HISTORY_DIR));
          const n = Math.max(...index.versions.map((version) => version.n)) + 1;
          const files: string[] = [];
          for (const name of names.toSorted()) {
            const exists = yield* io("the design could not be read", () =>
              NodeFSP.stat(inDesign(name)).then(
                (stat) => stat.isFile(),
                () => false,
              ),
            );
            if (exists) files.push(name);
          }
          // Hashed as the engine hashes a version, so building these same files refreshes it.
          const digest = yield* io("the unbuilt changes could not be kept", async () => {
            const hash = NodeCrypto.createHash("sha256");
            await NodeFSP.rm(snapshotOf(n), { recursive: true, force: true });
            for (const name of files) {
              const bytes = await NodeFSP.readFile(inDesign(name));
              const copy = inSnapshot(n, name);
              await NodeFSP.mkdir(path.dirname(copy), { recursive: true });
              await NodeFSP.writeFile(copy, bytes);
              if (!isBuildFile(name)) hash.update(name).update("\0").update(bytes).update("\0");
            }
            return hash.digest("hex");
          });
          const at = DateTime.formatIso(yield* DateTime.now).slice(0, 19);
          from = { n, at: `${at}+00:00`, ok: false, verdict: null, digest, files };
          const kept = [...index.versions.slice(0, position + 1), from];
          dropped = [...index.versions.slice(position + 1), ...kept.splice(0, kept.length - KEEP)];
          versions = kept;
        }

        yield* Effect.gen(function* () {
          yield* io("the design could not be restored", apply(from, target, false));
          if ((yield* readIndex) !== raw) {
            return yield* fail("the history changed while stepping", {
              reason: "history-changed",
            });
          }
          yield* writeIndex({ ...index, current: target.n, versions });
        }).pipe(
          Effect.tapError(() =>
            io("the design could not be put back", apply(target, from, true)).pipe(Effect.ignore),
          ),
        );
        yield* Effect.forEach(dropped, (version) =>
          io("an old version could not be removed", () =>
            NodeFSP.rm(snapshotOf(version.n), { recursive: true, force: true }),
          ).pipe(Effect.ignore),
        );
        const landed = versions.indexOf(target);
        return {
          canUndo: landed > 0,
          canRedo: landed < versions.length - 1,
          position: landed + 1,
          count: versions.length,
          // The step is done; a verdict that cannot be confirmed is left out, not an error.
          ...(yield* verdictOf(target, edited(target)).pipe(Effect.orElseSucceed(() => ({})))),
        };
      }),
    );
  });
});
