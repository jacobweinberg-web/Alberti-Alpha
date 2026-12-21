import * as NodeServices from "@effect/platform-node/NodeServices";
import { assert, describe, it } from "@effect/vitest";
import type { ChecklistChangeInput } from "@t3tools/contracts";
import * as Effect from "effect/Effect";
import * as FileSystem from "effect/FileSystem";
import * as Layer from "effect/Layer";
import * as Path from "effect/Path";

import * as ProcessRunner from "../processRunner.ts";
import * as DesignChecklist from "./DesignChecklist.ts";

// Stands in for `tcad checklist`: answers like the engine, and adds a question with the exact
// text it received, so a test sees what reached the engine's argv.
const FAKE_ENGINE = `
const args = process.argv.slice(2);
const at = args.indexOf("--");
const value = at === -1 ? undefined : args[at + 1];
if (args[0] !== "checklist" || !args.includes("--json") || (at !== -1 && at !== args.length - 2)) {
  process.stderr.write("unexpected arguments " + JSON.stringify(args) + "\\n");
  process.exit(1);
}
if (value === "missing") {
  process.stderr.write("warning: a note first\\nerror: no question 'missing'; the ids are: purpose\\n");
  process.exit(2);
}
const items = [{ section: "plan", id: "purpose", on: true, own: false, title: "Purpose", text: "What is it for?" }];
if (args[1] === "add") {
  items.push({ section: args.includes("--review") ? "review" : "plan", id: "own", on: true, own: true, title: value, text: value });
}
process.stdout.write(JSON.stringify({ file: "/home/someone/.alberti/checklist.json", items }));
`;

const withEngine = <A, E>(
  use: (checklist: DesignChecklist.DesignChecklist["Service"]) => Effect.Effect<A, E>,
  engine?: DesignChecklist.DesignEngineCommand,
) =>
  Effect.gen(function* () {
    const fileSystem = yield* FileSystem.FileSystem;
    const path = yield* Path.Path;
    const directory = yield* fileSystem
      .makeTempDirectoryScoped({ prefix: "alberti-checklist-" })
      .pipe(Effect.orDie);
    const script = path.join(directory, "fake-tcad.mjs");
    yield* fileSystem.writeFileString(script, FAKE_ENGINE).pipe(Effect.orDie);
    return yield* Effect.service(DesignChecklist.DesignChecklist).pipe(
      Effect.flatMap(use),
      Effect.provide(
        DesignChecklist.layerWith(engine ?? { command: process.execPath, args: [script] }).pipe(
          Layer.provide(ProcessRunner.layer),
        ),
      ),
    );
  }).pipe(Effect.scoped, Effect.provide(NodeServices.layer));

const purpose = { section: "plan", id: "purpose", own: false, title: "Purpose" } as const;

describe("DesignChecklist", () => {
  it.live("lists the engine's questions and nothing else it printed", () =>
    withEngine((checklist) => checklist.list()).pipe(
      Effect.map((result) =>
        assert.deepStrictEqual(result, {
          items: [{ ...purpose, on: true, text: "What is it for?" }],
        }),
      ),
    ),
  );

  it.live("hands the engine a question as one argument, whatever it contains", () => {
    const question = `-it's "big" & $(rm -rf ~) | %PATH% ; ^ <x> --review`;
    const input: ChecklistChangeInput = { action: "add", section: "review", question };
    return withEngine((checklist) => checklist.change(input)).pipe(
      Effect.map((result) =>
        assert.deepStrictEqual(result.items[1], {
          section: "review",
          id: "own",
          on: true,
          own: true,
          title: question,
          text: question,
        }),
      ),
    );
  });

  it.live("passes on the engine's words when it refuses", () =>
    withEngine((checklist) => checklist.change({ action: "remove", id: "missing" })).pipe(
      Effect.flip,
      Effect.map((error) => {
        assert.strictEqual(error.reason, "refused");
        assert.strictEqual(error.detail, "no question 'missing'; the ids are: purpose");
      }),
    ),
  );

  it.live("says the engine was not found when it is not installed", () =>
    withEngine((checklist) => checklist.list(), {
      command: "alberti-design-engine-that-is-not-installed",
      args: [],
    }).pipe(
      Effect.flip,
      Effect.map((error) => assert.strictEqual(error.reason, "engine-not-found")),
    ),
  );
});
