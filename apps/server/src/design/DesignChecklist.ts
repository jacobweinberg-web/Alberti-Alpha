/**
 * The person's planning and review checklist, read and changed by running the design engine's
 * `tcad checklist` command. The engine owns the list and its file; this service never touches
 * the file, so the CLI an agent runs and the settings panel cannot disagree about its format.
 */
import { Checklist, type ChecklistChangeInput, ChecklistError } from "@t3tools/contracts";
import * as Context from "effect/Context";
import * as Effect from "effect/Effect";
import * as Layer from "effect/Layer";
import * as Schema from "effect/Schema";
import * as Semaphore from "effect/Semaphore";

import * as ProcessRunner from "../processRunner.ts";

// The engine imports its geometry kernel at start-up, so even a list takes seconds.
const TIMEOUT = "30 seconds";
const MAX_OUTPUT_BYTES = 1024 * 1024;
const MAX_DETAIL_LENGTH = 500;

/** How to start the engine: `tcad` from the server's PATH, or a stand-in in tests. */
export interface DesignEngineCommand {
  readonly command: string;
  readonly args: ReadonlyArray<string>;
}

const decodeChecklist = Schema.decodeUnknownEffect(Schema.fromJsonString(Checklist));

/** The engine's own words from stderr: its `error:` line, else its last line. */
function refusal(stderr: string): string {
  const lines = stderr
    .split(/\r?\n/)
    .map((line) => line.trim())
    .filter((line) => line.length > 0);
  const error = lines.findLast((line) => line.startsWith("error:"));
  const said = (error === undefined ? lines.at(-1) : error.slice("error:".length).trim()) ?? "";
  return said.length > MAX_DETAIL_LENGTH ? `${said.slice(0, MAX_DETAIL_LENGTH - 1)}…` : said;
}

/** The arguments after `tcad checklist`. Text the person typed always follows `--`. */
function changeArguments(input: ChecklistChangeInput): ReadonlyArray<string> {
  switch (input.action) {
    case "add":
      return [
        "add",
        ...(input.section === "review" ? ["--review"] : []),
        "--json",
        "--",
        input.question,
      ];
    case "on":
    case "off":
    case "remove":
      return [input.action, "--json", "--", input.id];
    case "reset":
      return ["reset", "--json"];
  }
}

export class DesignChecklist extends Context.Service<
  DesignChecklist,
  {
    readonly list: () => Effect.Effect<Checklist, ChecklistError>;
    /** Applies one change and returns the whole list as the engine has it afterwards. */
    readonly change: (input: ChecklistChangeInput) => Effect.Effect<Checklist, ChecklistError>;
  }
>()("t3/design/DesignChecklist") {}

const make = Effect.fn("DesignChecklist.make")(function* (engine: DesignEngineCommand) {
  const runner = yield* ProcessRunner.ProcessRunner;
  // The engine reads, changes and rewrites the file in one run; two at once would lose one.
  const changes = yield* Semaphore.make(1);

  // Each operation below has its own span; the run inside it needs no second one.
  const run = Effect.fnUntraced(function* (args: ReadonlyArray<string>) {
    const output = yield* runner
      .run({
        command: engine.command,
        args: [...engine.args, "checklist", ...args],
        timeout: TIMEOUT,
        maxOutputBytes: MAX_OUTPUT_BYTES,
      })
      .pipe(
        Effect.catchTags({
          ProcessSpawnError: (cause) =>
            Effect.fail(new ChecklistError({ reason: "engine-not-found", cause })),
          ProcessTimeoutError: (cause) =>
            Effect.fail(new ChecklistError({ reason: "timed-out", cause })),
          ProcessOutputLimitError: (cause) =>
            Effect.fail(new ChecklistError({ reason: "failed", cause })),
          ProcessReadError: (cause) => Effect.fail(new ChecklistError({ reason: "failed", cause })),
          ProcessStdinError: (cause) =>
            Effect.fail(new ChecklistError({ reason: "failed", cause })),
        }),
      );
    if (output.code === 2) {
      return yield* new ChecklistError({ reason: "refused", detail: refusal(output.stderr) });
    }
    if (output.code !== 0) {
      return yield* new ChecklistError({
        reason: "failed",
        cause: new Error(
          `tcad checklist exited with ${output.code ?? "no code"}: ${output.stderr.slice(-2000)}`,
        ),
      });
    }
    return yield* decodeChecklist(output.stdout).pipe(
      Effect.map(({ items }) => ({ items })),
      Effect.mapError((cause) => new ChecklistError({ reason: "failed", cause })),
    );
  });

  return DesignChecklist.of({
    list: Effect.fn("DesignChecklist.list")(function* () {
      return yield* run(["--json"]);
    }),
    change: Effect.fn("DesignChecklist.change")(function* (input: ChecklistChangeInput) {
      yield* Effect.annotateCurrentSpan("checklist.action", input.action);
      return yield* changes.withPermits(1)(run(changeArguments(input)));
    }),
  });
});

export const layerWith = (engine: DesignEngineCommand) =>
  Layer.effect(DesignChecklist, make(engine));

export const layer = layerWith({ command: "tcad", args: [] });
