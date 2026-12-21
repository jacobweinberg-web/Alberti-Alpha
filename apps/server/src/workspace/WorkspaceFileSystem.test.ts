// @effect-diagnostics nodeBuiltinImport:off - FileSystem cannot create a FIFO, and reads spy on native realpath.
import * as NodeFSP from "node:fs/promises";
import * as NodeCrypto from "node:crypto";

import * as NodePath from "@effect/platform-node/NodePath";
import * as PlatformCrypto from "@effect/platform-node/NodeCrypto";
import * as NodeServices from "@effect/platform-node/NodeServices";
import { it, describe, expect } from "@effect/vitest";
import * as Effect from "effect/Effect";
import * as FileSystem from "effect/FileSystem";
import * as Layer from "effect/Layer";
import * as Path from "effect/Path";

import * as ServerConfig from "../config.ts";
import * as VcsDriverRegistry from "../vcs/VcsDriverRegistry.ts";
import * as VcsProcess from "../vcs/VcsProcess.ts";
import * as KnownWorkspaces from "./KnownWorkspaces.ts";
import * as WorkspaceEntries from "./WorkspaceEntries.ts";
import * as WorkspaceFileSystem from "./WorkspaceFileSystem.ts";
import * as WorkspacePaths from "./WorkspacePaths.ts";
import { makeExportDesign } from "./exportDesign.ts";
import * as HostProcess from "@t3tools/shared/HostProcess";
import { symlinksSupported } from "@t3tools/shared/testing/symlinks";
import { vi } from "vite-plus/test";

vi.mock("node:fs/promises", async (importOriginal) => {
  const actual = await importOriginal<typeof NodeFSP>();
  return { ...actual, realpath: vi.fn(actual.realpath), open: vi.fn(actual.open) };
});

const whitespaceFilePaths =
  HostProcess.Platform.defaultValue() === "win32"
    ? [" report.txt"]
    : [" report.txt", "report.txt ", "\treport.txt\t", " "];

const UNKNOWN_WORKSPACE_PREFIX = "t3code-unknown-workspace-";
const layerKnownWorkspacesTest = Layer.mock(KnownWorkspaces.KnownWorkspaces)({
  assertContains: (cwd) =>
    cwd.includes(UNKNOWN_WORKSPACE_PREFIX)
      ? Effect.fail(new KnownWorkspaces.UnknownWorkspaceError({ cwd }))
      : Effect.void,
});

const layerProject = WorkspaceFileSystem.layer.pipe(
  Layer.provide(layerKnownWorkspacesTest),
  Layer.provide(WorkspacePaths.layer),
  Layer.provide(WorkspaceEntries.layer.pipe(Layer.provide(WorkspacePaths.layer))),
);

const layerTest = Layer.empty.pipe(
  Layer.provideMerge(layerProject),
  Layer.provideMerge(WorkspaceEntries.layer.pipe(Layer.provide(WorkspacePaths.layer))),
  Layer.provideMerge(WorkspacePaths.layer),
  Layer.provideMerge(VcsDriverRegistry.layer.pipe(Layer.provide(VcsProcess.layer))),
  Layer.provideMerge(
    ServerConfig.ServerConfig.layerTest(process.cwd(), {
      prefix: "t3-workspace-files-test-",
    }),
  ),
  Layer.provideMerge(Layer.mergeAll(NodeServices.layer, PlatformCrypto.layer)),
);

const makeTempDir = Effect.gen(function* () {
  const fileSystem = yield* FileSystem.FileSystem;
  return yield* fileSystem.makeTempDirectoryScoped({
    prefix: "t3code-workspace-files-",
  });
});

const writeTextFile = Effect.fn("writeTextFile")(function* (
  cwd: string,
  relativePath: string,
  contents = "",
) {
  const fileSystem = yield* FileSystem.FileSystem;
  const path = yield* Path.Path;
  const absolutePath = path.join(cwd, relativePath);
  yield* fileSystem
    .makeDirectory(path.dirname(absolutePath), { recursive: true })
    .pipe(Effect.orDie);
  yield* fileSystem.writeFileString(absolutePath, contents).pipe(Effect.orDie);
});

it.layer(layerTest, { excludeTestServices: true })("WorkspaceFileSystemLive", (it) => {
  describe("stepDesignHistory", () => {
    const sha256 = (bytes: string) => NodeCrypto.createHash("sha256").update(bytes).digest("hex");
    const version = (n: number, files: ReadonlyArray<string>, verdict = `verdict ${n}`) => ({
      n,
      at: "2026-12-09T12:00:00+00:00",
      ok: true,
      verdict,
      digest: `d${n}`,
      files,
    });
    // Builds `versions` in `design` (a folder ending in `/`, or "" for the root), the last current.
    const writeHistory = Effect.fn("writeHistory")(function* (
      cwd: string,
      design: string,
      versions: ReadonlyArray<Record<string, string>>,
      verdicts: ReadonlyArray<string> = [],
    ) {
      for (const [index, files] of versions.entries()) {
        for (const [name, contents] of Object.entries(files)) {
          yield* writeTextFile(cwd, `${design}.history/000${index + 1}/${name}`, contents);
        }
      }
      for (const [name, contents] of Object.entries(versions.at(-1) ?? {})) {
        yield* writeTextFile(cwd, `${design}${name}`, contents);
      }
      yield* writeTextFile(
        cwd,
        `${design}.history/history.json`,
        JSON.stringify({
          current: versions.length,
          versions: versions.map((files, index) =>
            version(index + 1, Object.keys(files), verdicts[index]),
          ),
        }),
      );
    });

    it.effect(
      "exports only confirmed source bytes and never treats an incomplete build as strict",
      () =>
        Effect.gen(function* () {
          const service = yield* WorkspaceFileSystem.WorkspaceFileSystem;
          const fs = yield* FileSystem.FileSystem;
          const cwd = yield* makeTempDir;
          const digest = NodeCrypto.createHash("sha256")
            .update("design.yaml\0id: fixture\0")
            .digest("hex");
          const report = JSON.stringify({
            design: "fixture",
            pieces: { body: { made: "print" } },
            hardware: [],
            source_sha256: digest,
            objective_stamp: "targets",
            objectives_sha256: sha256("{}"),
            model_sha256: sha256("model"),
            physics_sha256: "physics",
            requirements_sha256: "requirements",
            verdict: "incomplete",
          });
          const files = {
            "design.yaml": "id: fixture",
            "build/model.glb": "model",
            "build/report.json": report,
            "build/state.json": "{}",
          };
          yield* writeHistory(cwd, "", [files], ["incomplete"]);
          yield* writeTextFile(cwd, ".tcad/objectives.json", "{}");
          yield* writeTextFile(
            cwd,
            ".history/history.json",
            JSON.stringify({
              current: 1,
              versions: [{ ...version(1, Object.keys(files), "incomplete"), digest }],
            }),
          );
          const script = `const fs = require("node:fs");
          const [command, design, flag, out] = process.argv.slice(1);
          fs.mkdirSync(out);
          fs.writeFileSync(out+"/report.json", ${JSON.stringify(report)});
          fs.writeFileSync(design+"/design.yaml","modified by the engine");`;
          const complete =
            script +
            `
            const crypto = require("node:crypto");
            fs.mkdirSync(out+"/parts");
            const step="ISO-10303-21;\\n#1 = CLOSED_SHELL('',(#2));\\n#2 = ADVANCED_FACE('',(#3),#4,.T.);\\nEND-ISO-10303-21;";
            const mesh=Buffer.alloc(284);
            mesh.writeUInt32LE(4,80);
            const points=[[0,0,0],[1,0,0],[0,1,0],[0,0,1]];
            [[0,2,1],[1,2,3],[2,0,3],[0,1,3]].forEach((face,i)=>face.flatMap(v=>points[v]).forEach((v,j)=>mesh.writeFloatLE(v,96+50*i+j*4)));
            const files={
              "assembly.step":step,"parts/part_body.step":step,"parts/part_body.stl":mesh,
              "ASSEMBLY.txt":"Checks incomplete.\\n- body (Body), PLA.\\nUnresolved checks and limits",
              "bom.json":JSON.stringify({design:"fixture",units:"mm",hardware:[],parts:[{
                id:"body",name:"Body",material:"PLA",count:1,made:"print",
                step:"parts/part_body.step",stl:"parts/part_body.stl"}]}),
            };
            for(const [name,data] of Object.entries(files)) fs.writeFileSync(out+"/"+name,data);
            const sha256={};
            for(const name of ["report.json",...Object.keys(files)]) sha256[name]=crypto.createHash("sha256").update(fs.readFileSync(out+"/"+name)).digest("hex");
            fs.writeFileSync(out+"/manifest.json",JSON.stringify({schema:"tcad.export/1",sha256,bounds_mm:{"parts/part_body.stl":[0,0,0,1,1,1]}}));`;
          const engine = (code: string) =>
            makeExportDesign(service.stepDesignHistory, {
              command: process.execPath,
              args: ["-e", code],
            }).pipe(Effect.provide(layerKnownWorkspacesTest));
          const run = yield* engine(complete);
          const input = {
            cwd,
            folder: ".",
            digest,
            reportDigest: NodeCrypto.createHash("sha256").update(report).digest("hex"),
            mode: "review",
            confirmRunDesignCode: true,
          } as const;
          const refused = (arg: Parameters<typeof run>[0]) => run(arg).pipe(Effect.flip);
          yield* refused({ ...input, mode: "strict" });
          yield* refused({ ...input, folder: "../outside" });
          yield* refused({ ...input, digest: "0".repeat(64) });
          yield* refused({ ...input, reportDigest: "0".repeat(64) });
          for (const broken of [
            script,
            complete.replace("[0,0,0,1,1,1]", "[0,0,0,1,1,2]"),
            complete + 'fs.appendFileSync(out+"/parts/part_body.step","extra");',
          ]) {
            const exportBroken = yield* engine(broken);
            expect((yield* exportBroken(input).pipe(Effect.flip)).detail).toContain("incomplete");
          }
          const differentModel = yield* engine(
            complete.replace(sha256("model"), sha256("different")),
          );
          expect((yield* differentModel(input).pipe(Effect.flip)).detail).toContain("Rebuild");
          const result = yield* run(input);
          expect(result.verdict).toBe("incomplete");
          expect(yield* fs.readFileString(result.path + "/report.json")).toBe(report);
          expect(yield* fs.readFileString(cwd + "/design.yaml")).toBe("id: fixture");
          yield* writeTextFile(cwd, "build/report.json", report + " ");
          expect(
            (yield* service.stepDesignHistory({ cwd, folder: "." })).reportDigest,
          ).toBeUndefined();
          yield* refused(input);
          yield* writeTextFile(cwd, "build/report.json", report);
          // Matching edits to both files fool a byte comparison against history alone.
          yield* writeTextFile(cwd, "design.yaml", "different");
          yield* writeTextFile(cwd, ".history/0001/design.yaml", "different");
          expect(
            (yield* service.stepDesignHistory({ cwd, folder: "." })).reportDigest,
          ).toBeUndefined();
          yield* refused(input);
          expect(
            (yield* fs.readDirectory(cwd)).filter((name) => name.startsWith("design-export-")),
          ).toHaveLength(1);
        }),
    );

    it.effect("undoes and redoes a design between its built versions", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const fileSystem = yield* FileSystem.FileSystem;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        yield* writeHistory(cwd, "robot/", [
          { "design.yaml": "first", "build/model.glb": "glb 1" },
          {
            "design.yaml": "design.yaml 2",
            "arm/model.py": "arm/model.py 2",
            "build/model.glb": "glb 2",
          },
        ]);
        const read = (name: string) => fileSystem.readFileString(path.join(cwd, "robot", name));

        expect(yield* workspaceFileSystem.stepDesignHistory({ cwd, folder: "robot" })).toEqual({
          canUndo: true,
          canRedo: false,
          position: 2,
          count: 2,
        });
        expect(
          yield* workspaceFileSystem.stepDesignHistory({ cwd, folder: "robot", step: "undo" }),
        ).toEqual({ canUndo: false, canRedo: true, position: 1, count: 2 });
        expect(yield* read("design.yaml")).toBe("first");
        expect(yield* read("build/model.glb")).toBe("glb 1");
        expect(yield* fileSystem.exists(path.join(cwd, "robot", "arm"))).toBe(false);

        yield* workspaceFileSystem.stepDesignHistory({ cwd, folder: "robot", step: "redo" });
        expect(yield* read("design.yaml")).toBe("design.yaml 2");
        expect(yield* read("arm/model.py")).toBe("arm/model.py 2");
        const index = JSON.parse(yield* read(".history/history.json"));
        expect(index.current).toBe(2);
        // The engine owns the file, so fields this side does not read survive the rewrite.
        expect(index.versions[1]).toEqual(
          version(2, ["design.yaml", "arm/model.py", "build/model.glb"]),
        );
      }),
    );

    it.effect("says how the checks came out only for the files that were checked", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const fileSystem = yield* FileSystem.FileSystem;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        const revisions = ["failed", "passed"].map((verdict, i) => {
          const source = {
            "arm/model.py": "arm " + i + " # 'settings.json'",
            "design.yaml": "id: case",
          };
          const digest = sha256(
            Object.entries(source)
              .map(([name, body]) => name + "\0" + body + "\0")
              .join(""),
          );
          const model = "glb " + i;
          const report = {
            design: "case",
            source_sha256: digest,
            verdict,
            model_sha256: sha256(model),
            objectives_sha256: sha256("targets"),
          };
          const files = {
            ...source,
            "build/model.glb": model,
            "build/report.json": JSON.stringify(report),
          };
          return {
            files,
            report,
            entry: { ...version(i + 1, Object.keys(files), verdict), digest },
          };
        });
        yield* writeHistory(
          cwd,
          "robot/",
          revisions.map((r) => r.files),
        );
        yield* writeTextFile(
          cwd,
          "robot/.history/history.json",
          JSON.stringify({ current: 2, versions: revisions.map((r) => r.entry) }),
        );
        const step = (step?: "undo" | "redo") =>
          workspaceFileSystem.stepDesignHistory({
            cwd,
            folder: "robot",
            ...(step === undefined ? {} : { step }),
          });

        yield* writeTextFile(cwd, "robot/.tcad/objectives.json", "targets");
        expect((yield* step()).modelDigest).toBe(sha256("glb 1"));
        expect((yield* step()).verdict).toBe("passed");
        expect(yield* step("undo")).toMatchObject({
          canUndo: false,
          canRedo: true,
          position: 1,
          count: 2,
          verdict: "failed",
        });
        expect((yield* step("redo")).verdict).toBe("passed");

        const current = revisions[1]!;
        for (const name of ["build/model.glb", "design.yaml"] as const) {
          yield* writeTextFile(cwd, "robot/" + name, "edited");
          expect(yield* step()).not.toHaveProperty("verdict");
          yield* writeTextFile(cwd, "robot/" + name, current.files[name]);
        }
        yield* writeTextFile(cwd, "robot/.tcad/objectives.json", "{}");
        expect(yield* step()).not.toHaveProperty("verdict");
        yield* fileSystem.remove(path.join(cwd, "robot/.tcad/objectives.json"));
        expect(yield* step()).not.toHaveProperty("verdict");
        yield* writeTextFile(cwd, "robot/.tcad/objectives.json", "targets");
        for (const report of [
          { ...current.report, design: "another_case" },
          { ...current.report, objectives_sha256: undefined },
          { ...current.report, objectives_sha256: sha256("{}") },
          { ...current.report, model_sha256: undefined },
          current.report,
        ]) {
          for (const prefix of ["robot/", "robot/.history/0002/"]) {
            yield* writeTextFile(cwd, prefix + "build/report.json", JSON.stringify(report));
          }
          expect((yield* step()).verdict).toBe(report === current.report ? "passed" : undefined);
        }

        yield* writeTextFile(cwd, "robot/arm/__pycache__/model.pyc", "cache");
        yield* writeTextFile(cwd, "robot/notes.md", "unrelated");
        for (const added of [
          "arm/extra.py",
          "arm/sizing/inner/spec.json",
          "helper.py",
          "settings.json",
        ]) {
          yield* writeTextFile(cwd, `robot/${added}`, "new");
          expect(yield* step()).not.toHaveProperty("verdict");
          yield* fileSystem.remove(path.join(cwd, "robot", added));
        }
        expect((yield* step()).verdict).toBe("passed");
      }),
    );

    it.effect("steps a design at the project root", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const fileSystem = yield* FileSystem.FileSystem;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        yield* writeHistory(cwd, "", [{ "design.yaml": "first" }, { "design.yaml": "second" }]);

        expect(yield* workspaceFileSystem.stepDesignHistory({ cwd, folder: "." })).toEqual({
          canUndo: true,
          canRedo: false,
          position: 2,
          count: 2,
        });
        yield* workspaceFileSystem.stepDesignHistory({ cwd, folder: ".", step: "undo" });
        expect(yield* fileSystem.readFileString(path.join(cwd, "design.yaml"))).toBe("first");
      }),
    );

    it.effect("leaves the design as it was when a version is missing a file", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const fileSystem = yield* FileSystem.FileSystem;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        yield* writeHistory(cwd, "robot/", [
          { "design.yaml": "first", "arm/model.py": "arm" },
          { "design.yaml": "second", "base/model.py": "base" },
        ]);
        yield* fileSystem.remove(path.join(cwd, "robot/.history/0001/arm/model.py"));
        const read = (name: string) => fileSystem.readFileString(path.join(cwd, "robot", name));

        const error = yield* workspaceFileSystem
          .stepDesignHistory({ cwd, folder: "robot", step: "undo" })
          .pipe(Effect.flip);

        expect(error.detail).toBe("the history is missing a file");
        expect(yield* read("design.yaml")).toBe("second");
        expect(yield* read("base/model.py")).toBe("base");
        expect(JSON.parse(yield* read(".history/history.json")).current).toBe(2);
      }),
    );

    it.effect("keeps changes that were never built as a version Redo brings back", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const fileSystem = yield* FileSystem.FileSystem;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        yield* writeHistory(cwd, "robot/", [
          { "design.yaml": "first" },
          { "design.yaml": "second", "build/model.glb": "glb 2" },
        ]);
        // An edit whose build raised, so the engine recorded nothing.
        yield* writeTextFile(cwd, "robot/design.yaml", "edited");
        const read = (name: string) => fileSystem.readFileString(path.join(cwd, "robot", name));
        const step = (step?: "undo" | "redo") =>
          workspaceFileSystem.stepDesignHistory({
            cwd,
            folder: "robot",
            ...(step === undefined ? {} : { step }),
          });

        expect(yield* step("undo")).toEqual({
          canUndo: true,
          canRedo: true,
          position: 2,
          count: 3,
        });
        expect(yield* read("design.yaml")).toBe("second");
        const kept = JSON.parse(yield* read(".history/history.json")).versions[2];
        expect(kept).toMatchObject({ n: 3, files: ["build/model.glb", "design.yaml"] });
        // sha256 of "design.yaml\0edited\0", as history.py hashes, so a build of these files
        // refreshes this version rather than adding another.
        expect(kept.digest).toBe(
          "605f65ef25cd7d2d4b1bb519d5715a77b0dc65ecab638daa9251bef52f1adec6",
        );

        yield* writeTextFile(cwd, "robot/design.yaml", "edited again");
        expect(yield* step()).toEqual({ canUndo: true, canRedo: false, position: 2, count: 3 });
        expect((yield* step("redo").pipe(Effect.flip)).reason).toBe("unbuilt-changes");
        expect(yield* read("design.yaml")).toBe("edited again");

        yield* writeTextFile(cwd, "robot/design.yaml", "second");
        // The kept changes were never checked, so they carry no verdict.
        expect(yield* step("redo")).not.toHaveProperty("verdict");
        expect(yield* read("design.yaml")).toBe("edited");
      }),
    );

    it.effect("refuses a history that names a file outside the design", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const fileSystem = yield* FileSystem.FileSystem;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        yield* writeTextFile(cwd, "outside.txt", "keep me");
        yield* writeTextFile(cwd, "robot/design.yaml", "now");
        yield* writeTextFile(
          cwd,
          "robot/.history/history.json",
          JSON.stringify({
            current: 2,
            versions: [version(1, ["design.yaml"]), version(2, ["design.yaml", "../outside.txt"])],
          }),
        );

        const error = yield* workspaceFileSystem
          .stepDesignHistory({ cwd, folder: "robot", step: "undo" })
          .pipe(Effect.flip);

        expect(error.detail).toBe("the history names a file it should not");
        expect(yield* fileSystem.readFileString(path.join(cwd, "outside.txt"))).toBe("keep me");
      }),
    );
  });

  describe("getMetadata", () => {
    it.effect(
      "reports actual kinds for extensionless files, dotfiles, and dotted directories",
      () =>
        Effect.gen(function* () {
          const service = yield* WorkspaceFileSystem.WorkspaceFileSystem;
          const fs = yield* FileSystem.FileSystem;
          const path = yield* Path.Path;
          const cwd = yield* makeTempDir;
          yield* writeTextFile(cwd, "custom-name", "hello");
          yield* writeTextFile(cwd, ".npmrc", "registry=test");
          yield* fs.makeDirectory(path.join(cwd, "folder.ts"));
          const file = path.join(cwd, "custom-name");
          const result = yield* service.getMetadata({
            paths: [
              file,
              path.join(cwd, ".npmrc"),
              path.join(cwd, "folder.ts"),
              file,
              path.join(cwd, "missing"),
              "relative-path",
            ],
          });
          expect(result.entries).toEqual([
            { kind: "file", byteLength: 5 },
            { kind: "file", byteLength: 13 },
            { kind: "directory" },
            { kind: "file", byteLength: 5 },
            null,
            null,
          ]);
        }),
    );

    // A file chip for `file://attacker.test/s/a.ts` in an agent's message sent
    // the Windows user's NTLM credentials to attacker.test as it rendered.
    it.effect("never stats a network path", () =>
      Effect.gen(function* () {
        const fs = yield* FileSystem.FileSystem;
        const statted: Array<string> = [];
        const service = yield* WorkspaceFileSystem.make.pipe(
          Effect.provideService(
            FileSystem.FileSystem,
            FileSystem.FileSystem.of({
              ...fs,
              stat: (requestedPath) => {
                statted.push(requestedPath);
                return fs.stat(requestedPath);
              },
            }),
          ),
          Effect.provide(layerKnownWorkspacesTest),
        );
        const paths = [
          "\\\\attacker.test\\s\\a.ts",
          "//attacker.test/s/a.ts",
          "/\\attacker.test\\s",
        ];
        expect((yield* service.getMetadata({ paths })).entries).toEqual([null, null, null]);
        expect(statted).toEqual([]);
      }),
    );
  });

  describe("readFile", () => {
    it.effect("reads UTF-8 files relative to the workspace root", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const cwd = yield* makeTempDir;
        yield* writeTextFile(cwd, "src/index.ts", "export const answer = 42;\n");

        const result = yield* workspaceFileSystem.readFile({
          cwd,
          relativePath: "src/index.ts",
        });

        expect(result).toEqual({
          relativePath: "src/index.ts",
          contents: "export const answer = 42;\n",
          byteLength: 26,
          truncated: false,
        });

        const bomContents = "\uFEFFexport const answer = 42;\n";
        yield* writeTextFile(cwd, "bom.ts", bomContents);
        const bomRead = yield* workspaceFileSystem.readFile({ cwd, relativePath: "bom.ts" });
        yield* workspaceFileSystem.writeFile({
          cwd,
          relativePath: "bom.ts",
          contents: bomRead.contents.replace("42", "43"),
        });
        const fs = yield* FileSystem.FileSystem;
        const saved = yield* fs.readFile(`${cwd}/bom.ts`);
        expect([...saved]).toEqual([...new TextEncoder().encode(bomContents.replace("42", "43"))]);

        yield* writeTextFile(cwd, "report.txt", "ordinary file");
        for (const relativePath of whitespaceFilePaths) {
          yield* writeTextFile(cwd, relativePath, "whitespace file");
          const read = yield* workspaceFileSystem.readFile({ cwd, relativePath });
          expect(read.contents).toBe("whitespace file");
          expect(read.relativePath).toBe(relativePath);
        }
      }),
    );

    it.effect("reads host files outside the workspace root by absolute path", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        const outsideDir = yield* makeTempDir;
        yield* writeTextFile(outsideDir, "cleanup-report.md", "# Report\n");
        const absolutePath = path.join(outsideDir, "cleanup-report.md");

        const result = yield* workspaceFileSystem.readFile({
          cwd,
          relativePath: absolutePath,
        });

        expect(result).toEqual({
          relativePath: absolutePath,
          contents: "# Report\n",
          byteLength: 9,
          truncated: false,
        });

        for (const relativePath of whitespaceFilePaths) {
          yield* writeTextFile(outsideDir, relativePath, "whitespace file");
          const requestedPath = path.join(outsideDir, relativePath);
          const read = yield* workspaceFileSystem.readFile({ cwd, relativePath: requestedPath });
          expect(read.contents).toBe("whitespace file");
          expect(read.relativePath).toBe(requestedPath);
        }
      }),
    );

    it.effect.each(["~/.claude/CLAUDE.md"])(
      "reads %s from the server home outside the workspace",
      (relativePath) =>
        Effect.gen(function* () {
          const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
          const cwd = yield* makeTempDir;
          const home = yield* makeTempDir;
          yield* writeTextFile(home, ".claude/CLAUDE.md", "# Notes\n");
          yield* writeTextFile(cwd, "~/.claude/CLAUDE.md", "Workspace decoy\n");

          const result = yield* workspaceFileSystem
            .readFile({ cwd, relativePath })
            .pipe(Effect.provideService(HostProcess.HomeDirectory, home));

          expect(result).toEqual({
            relativePath,
            contents: "# Notes\n",
            byteLength: 8,
            truncated: false,
          });
        }),
    );

    it.effect("does not read server state files", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const config = yield* ServerConfig.ServerConfig;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        yield* writeTextFile(config.secretsDir, "example.bin", "example\n");
        yield* writeTextFile(config.stateDir, "statev2.sqlite", "example\n");

        for (const input of [
          { cwd, relativePath: path.join(config.secretsDir, "example.bin") },
          { cwd: config.stateDir, relativePath: "statev2.sqlite" },
        ]) {
          const error = yield* workspaceFileSystem.readFile(input).pipe(Effect.flip);
          expect(error).toBeInstanceOf(WorkspacePaths.WorkspacePathOutsideRootError);
        }
        const metadata = yield* workspaceFileSystem.getMetadata({
          paths: [
            path.join(config.secretsDir, "example.bin"),
            path.join(config.stateDir, "statev2.sqlite"),
            config.stateDir,
          ],
        });
        expect(metadata.entries).toEqual([null, null, { kind: "directory" }]);
      }),
    );

    // Agents on Windows copy paths from Git Bash, which prints `C:\x` as `/c/x`.
    it.effect.runIf(HostProcess.Platform.defaultValue() === "win32")(
      "reads a Git Bash drive path on Windows",
      () =>
        Effect.gen(function* () {
          const service = yield* WorkspaceFileSystem.WorkspaceFileSystem;
          const fs = yield* FileSystem.FileSystem;
          const path = yield* Path.Path;
          const cwd = yield* makeTempDir;
          const filePath = path.join(yield* fs.realPath(yield* makeTempDir), "notes.md");
          yield* fs.writeFileString(filePath, "# Notes\n");
          const gitBashPath = `/${filePath[0]!.toLowerCase()}${filePath.slice(2).replaceAll("\\", "/")}`;

          expect((yield* service.getMetadata({ paths: [gitBashPath] })).entries).toEqual([
            { kind: "file", byteLength: 8 },
          ]);
          const result = yield* service.readFile({ cwd, relativePath: gitBashPath });
          expect(result).toMatchObject({ contents: "# Notes\n", truncated: false });
        }),
    );

    it.effect("refuses a network path outside the workspace", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;

        const error = yield* workspaceFileSystem
          .readFile({ cwd: "//nas.test/share/project", relativePath: "//attacker.test/s/a.md" })
          .pipe(Effect.flip);

        expect(error).toBeInstanceOf(WorkspacePaths.WorkspacePathOutsideRootError);
      }),
    );

    // This resolves inside the project, but Windows reads `\\?\` paths as
    // written, so realpath on the raw string signed in to attacker.test.
    it.effect("reads the network path it checked", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.make.pipe(
          Effect.provide(Layer.merge(layerKnownWorkspacesTest, NodePath.layerWin32)),
        );
        // Rejects without touching the filesystem, so a Windows runner never looks the share up.
        const realpath = vi
          .mocked(NodeFSP.realpath)
          .mockClear()
          .mockRejectedValueOnce(Object.assign(new Error("ENOENT"), { code: "ENOENT" }));

        yield* workspaceFileSystem
          .readFile({
            cwd: "\\\\?\\UNC\\nas.test\\share\\project",
            relativePath: "\\\\?\\UNC\\attacker.test\\s\\..\\..\\nas.test\\share\\project\\a.md",
          })
          .pipe(Effect.exit);

        expect(realpath.mock.calls.map(([target]) => target)).toEqual([
          "\\\\?\\UNC\\nas.test\\share\\project\\a.md",
        ]);
      }),
    );

    it.effect.skipIf(!symlinksSupported)(
      "reads through symlinks that resolve outside the workspace root as read-only",
      () =>
        Effect.gen(function* () {
          const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
          const fileSystem = yield* FileSystem.FileSystem;
          const path = yield* Path.Path;
          const cwd = yield* makeTempDir;
          const outsideDir = yield* makeTempDir;
          yield* writeTextFile(outsideDir, "specs/design.md", "outside\n");
          yield* writeTextFile(cwd, "inside.md", "inside\n");
          yield* fileSystem.symlink(outsideDir, path.join(cwd, "_files"));

          const result = yield* workspaceFileSystem.readFile({
            cwd,
            relativePath: "_files/specs/design.md",
          });
          expect(result).toMatchObject({
            relativePath: "_files/specs/design.md",
            contents: "outside\n",
            readOnly: true,
          });

          const inside = yield* workspaceFileSystem.readFile({ cwd, relativePath: "inside.md" });
          expect(inside.readOnly).toBeUndefined();

          const missing = yield* workspaceFileSystem.readFile({
            cwd,
            relativePath: "_files/missing/t3.json",
            allowMissing: true,
          });
          expect(missing.exists).toBe(false);
        }),
    );

    it.effect("drops a multibyte character split by the read limit", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const fileSystem = yield* FileSystem.FileSystem;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        const limit = 1024 * 1024;
        const euro = new TextEncoder().encode("€");
        const bytes = new Uint8Array(limit - 1 + euro.length).fill(0x61);
        bytes.set(euro, limit - 1);
        yield* fileSystem.writeFile(path.join(cwd, "large.txt"), bytes);

        const result = yield* workspaceFileSystem.readFile({ cwd, relativePath: "large.txt" });

        expect(result.truncated).toBe(true);
        expect(result.byteLength).toBe(bytes.length);
        expect(result.contents).toBe("a".repeat(limit - 1));
      }),
    );

    it.effect.each([
      { name: "a NUL byte", bytes: [0x61, 0, 0x62] },
      { name: "invalid UTF-8", bytes: [0x63, 0x61, 0x66, 0xe9] },
    ])("rejects files with $name without leaking their contents", ({ bytes }) =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const fileSystem = yield* FileSystem.FileSystem;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        const absolutePath = path.join(cwd, "asset.bin");
        yield* fileSystem.writeFile(absolutePath, Uint8Array.from(bytes));

        const error = yield* workspaceFileSystem
          .readFile({ cwd, relativePath: "asset.bin" })
          .pipe(Effect.flip);
        const resolvedPath = yield* fileSystem.realPath(absolutePath);

        expect(error).toBeInstanceOf(WorkspaceFileSystem.WorkspaceBinaryFileError);
        expect(error).toMatchObject({
          workspaceRoot: cwd,
          relativePath: "asset.bin",
          resolvedPath,
        });
        expect("cause" in error).toBe(false);
        expect("contents" in error).toBe(false);
      }),
    );
  });

  describe("writeFile", () => {
    it.effect("rejects writes outside a known workspace", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const fileSystem = yield* FileSystem.FileSystem;
        const cwd = yield* fileSystem.makeTempDirectoryScoped({
          prefix: UNKNOWN_WORKSPACE_PREFIX,
        });

        const error = yield* workspaceFileSystem
          .writeFile({ cwd, relativePath: "plan.md", contents: "# nope\n" })
          .pipe(Effect.flip);

        expect(error).toBeInstanceOf(KnownWorkspaces.UnknownWorkspaceError);
        expect(yield* fileSystem.readDirectory(cwd)).toEqual([]);
      }),
    );

    it.effect("rejects writes by absolute path", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        const outsideDir = yield* makeTempDir;
        const absolutePath = path.join(outsideDir, "cleanup-report.md");

        const error = yield* workspaceFileSystem
          .writeFile({ cwd, relativePath: absolutePath, contents: "# Edited\n" })
          .pipe(Effect.flip);

        expect(error).toBeInstanceOf(WorkspacePaths.WorkspacePathOutsideRootError);
      }),
    );

    it.effect("saves over an existing file without rescanning the workspace", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const fileSystem = yield* FileSystem.FileSystem;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        yield* writeTextFile(cwd, "src/main.ts", "export {};\n");

        yield* workspaceFileSystem.writeFile({
          cwd,
          relativePath: "src/main.ts",
          contents: "export const edited = true;\n",
        });

        expect(yield* fileSystem.readFileString(path.join(cwd, "src/main.ts"))).toBe(
          "export const edited = true;\n",
        );

        yield* writeTextFile(cwd, "report.txt", "ordinary file");
        for (const relativePath of whitespaceFilePaths) {
          yield* writeTextFile(cwd, relativePath, "whitespace file");
          const written = yield* workspaceFileSystem.writeFile({
            cwd,
            relativePath,
            contents: "edited",
          });
          expect(yield* fileSystem.readFileString(path.join(cwd, "report.txt"))).toBe(
            "ordinary file",
          );
          expect(yield* fileSystem.readFileString(path.join(cwd, relativePath))).toBe("edited");
          expect(written.relativePath).toBe(relativePath);
        }
      }).pipe(
        Effect.provide(
          Layer.fresh(WorkspaceFileSystem.layer).pipe(
            Layer.provide(layerKnownWorkspacesTest),
            Layer.provide(WorkspacePaths.layer),
            Layer.provide(
              Layer.mock(WorkspaceEntries.WorkspaceEntries)({
                refresh: () => Effect.die("An overwrite rescanned the workspace."),
              }),
            ),
          ),
        ),
      ),
    );

    it.effect("rejects writes outside the workspace root", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const cwd = yield* makeTempDir;
        const path = yield* Path.Path;
        const fileSystem = yield* FileSystem.FileSystem;

        for (const relativePath of ["../escape.md", "../escape.md ", " folder/../../escape.md"]) {
          const error = yield* workspaceFileSystem
            .writeFile({ cwd, relativePath, contents: "# nope\n" })
            .pipe(Effect.flip);

          expect(error).toBeInstanceOf(WorkspacePaths.WorkspacePathOutsideRootError);
        }

        const escapedPath = path.resolve(cwd, "..", "escape.md");
        const escapedStat = yield* fileSystem
          .stat(escapedPath)
          .pipe(Effect.orElseSucceed(() => null));
        expect(escapedStat).toBeNull();
      }),
    );

    it.effect.skipIf(!symlinksSupported)(
      "rejects writes through symlinks that resolve outside the workspace root",
      () =>
        Effect.gen(function* () {
          const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
          const fileSystem = yield* FileSystem.FileSystem;
          const path = yield* Path.Path;
          const cwd = yield* makeTempDir;
          const outsideDir = yield* makeTempDir;
          yield* writeTextFile(outsideDir, "existing.md", "outside\n");
          yield* fileSystem.symlink(outsideDir, path.join(cwd, "linked-dir"));
          yield* fileSystem.symlink(
            path.join(outsideDir, "existing.md"),
            path.join(cwd, "linked-file.md"),
          );
          yield* fileSystem.symlink(
            path.join(outsideDir, "missing.md"),
            path.join(cwd, "dangling.md"),
          );

          for (const relativePath of [
            "linked-dir/new.md",
            "linked-dir/nested/new.md",
            "linked-file.md",
          ]) {
            const error = yield* workspaceFileSystem
              .writeFile({ cwd, relativePath, contents: "# nope\n" })
              .pipe(Effect.flip);
            expect(error).toBeInstanceOf(WorkspaceFileSystem.WorkspaceFilePathEscapeError);
          }
          const danglingError = yield* workspaceFileSystem
            .writeFile({ cwd, relativePath: "dangling.md", contents: "# nope\n" })
            .pipe(Effect.flip);
          expect(danglingError).toBeInstanceOf(
            WorkspaceFileSystem.WorkspaceFileSystemOperationError,
          );
          expect(danglingError).toMatchObject({ operation: "realpath-target" });

          expect((yield* fileSystem.readDirectory(outsideDir)).toSorted()).toEqual(["existing.md"]);
          expect(yield* fileSystem.readFileString(path.join(outsideDir, "existing.md"))).toBe(
            "outside\n",
          );
        }),
    );

    it.effect.skipIf(!symlinksSupported)(
      "writes through symlinks that stay inside the workspace root",
      () =>
        Effect.gen(function* () {
          const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
          const fileSystem = yield* FileSystem.FileSystem;
          const path = yield* Path.Path;
          const parentDir = yield* makeTempDir;
          const cwd = path.join(parentDir, "workspace");
          const cwdAlias = path.join(parentDir, "workspace-alias");
          yield* writeTextFile(cwd, "docs/README.md", "old\n");
          yield* fileSystem.symlink(path.join(cwd, "docs"), path.join(cwd, "docs-alias"));
          yield* fileSystem.symlink("docs/README.md", path.join(cwd, "README.md"));
          yield* fileSystem.symlink(cwd, cwdAlias);

          yield* workspaceFileSystem.writeFile({
            cwd,
            relativePath: "docs-alias/plans/plan.md",
            contents: "# Plan\n",
          });
          yield* workspaceFileSystem.writeFile({
            cwd,
            relativePath: "README.md",
            contents: "new\n",
          });
          yield* workspaceFileSystem.writeFile({
            cwd: cwdAlias,
            relativePath: "notes.md",
            contents: "notes\n",
          });
          // `..` after a link in cwd is resolved by name, as for the relative path.
          yield* fileSystem.symlink(path.join(cwd, "docs/plans"), path.join(cwd, "plans-alias"));
          yield* workspaceFileSystem.writeFile({
            cwd: `${path.join(cwd, "plans-alias")}${path.sep}..`,
            relativePath: "dotdot.md",
            contents: "dotdot\n",
          });

          expect(yield* fileSystem.readFileString(path.join(cwd, "docs/plans/plan.md"))).toBe(
            "# Plan\n",
          );
          expect(yield* fileSystem.readFileString(path.join(cwd, "docs/README.md"))).toBe("new\n");
          expect(yield* fileSystem.readLink(path.join(cwd, "README.md"))).toBe("docs/README.md");
          expect(yield* fileSystem.readFileString(path.join(cwd, "notes.md"))).toBe("notes\n");
          expect(yield* fileSystem.readFileString(path.join(cwd, "dotdot.md"))).toBe("dotdot\n");
        }),
    );

    it.effect("refuses writes into git's own folders", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const fileSystem = yield* FileSystem.FileSystem;
        const path = yield* Path.Path;
        const cwd = yield* makeTempDir;
        yield* writeTextFile(cwd, ".git/config", "[core]\n");
        yield* writeTextFile(cwd, ".bare/HEAD", "ref: refs/heads/main\n");
        yield* writeTextFile(cwd, ".bare/objects/info/packs");
        yield* writeTextFile(cwd, ".bare/refs/heads/main");
        yield* writeTextFile(cwd, ".bare/hooks/pre-push.sample");
        // Only a linked worktree's `.git` file ends the upward check, not any `.git` folder.
        yield* fileSystem.makeDirectory(path.join(cwd, ".bare/hooks/.git"));
        yield* writeTextFile(cwd, ".bare/worktrees/main/HEAD", "ref: refs/heads/main\n");
        yield* writeTextFile(cwd, ".bare/worktrees/main/commondir", "../..\n");
        if (symlinksSupported) yield* fileSystem.symlink(".git", path.join(cwd, "docs"));

        for (const [folder, relativePath] of [
          [cwd, ".git/config"],
          [cwd, ".git/hooks/pre-commit"],
          [cwd, "sub/.git"],
          [cwd, ".GIT/config"],
          [cwd, ".gıt/config"],
          [cwd, ".git. /config"],
          [cwd, ".git::$INDEX_ALLOCATION/config"],
          [cwd, "GIT~1/config"],
          [path.join(cwd, ".git"), "config"],
          [cwd, ".bare/config"],
          [path.join(cwd, ".bare"), "hooks/post-checkout"],
          [path.join(cwd, ".bare/hooks"), "post-checkout"],
          [path.join(cwd, ".bare/worktrees/main"), "commondir"],
          ...(symlinksSupported ? [[cwd, "docs/config"] as const] : []),
        ] as const) {
          const error = yield* workspaceFileSystem
            .writeFile({ cwd: folder, relativePath, contents: "[core]\n\tfsmonitor = x\n" })
            .pipe(Effect.flip);
          expect(error).toBeInstanceOf(WorkspaceFileSystem.WorkspaceFilePathEscapeError);
        }

        expect(yield* fileSystem.readFileString(path.join(cwd, ".git/config"))).toBe("[core]\n");
        expect(yield* fileSystem.exists(path.join(cwd, ".bare/config"))).toBe(false);
        expect((yield* fileSystem.readDirectory(path.join(cwd, ".bare/hooks"))).toSorted()).toEqual(
          [".git", "pre-push.sample"],
        );
        expect(yield* fileSystem.exists(path.join(cwd, "sub"))).toBe(false);
        expect(
          yield* fileSystem.readFileString(path.join(cwd, ".bare/worktrees/main/commondir")),
        ).toBe("../..\n");
      }),
    );

    it.effect("writes files that sit beside git's folders", () =>
      Effect.gen(function* () {
        const workspaceFileSystem = yield* WorkspaceFileSystem.WorkspaceFileSystem;
        const fileSystem = yield* FileSystem.FileSystem;
        const path = yield* Path.Path;
        const parentDir = yield* makeTempDir;
        const bare = path.join(parentDir, "repo.git");
        yield* writeTextFile(bare, "HEAD", "ref: refs/heads/main\n");
        yield* writeTextFile(bare, "objects/info/packs");
        yield* writeTextFile(bare, "refs/heads/main");
        yield* writeTextFile(bare, "main/.git", `gitdir: ${path.join(bare, "worktrees/main")}\n`);

        for (const [cwd, relativePath] of [
          [path.join(bare, "main"), ".gitignore"],
          [path.join(bare, "main"), ".gitattributes"],
          [path.join(bare, "main"), ".github/workflows/ci.yml"],
          [path.join(bare, "main"), "vendor/lib.git/README.md"],
          [path.join(bare, "main/.github"), "CODEOWNERS"],
          [bare, "main/plan.md"],
        ] as const) {
          yield* workspaceFileSystem.writeFile({ cwd, relativePath, contents: "ok\n" });
          expect(yield* fileSystem.readFileString(path.join(cwd, relativePath))).toBe("ok\n");
        }
      }),
    );
  });
});
