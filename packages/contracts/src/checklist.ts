import * as Schema from "effect/Schema";

import { TrimmedNonEmptyString } from "./baseSchemas.ts";

/**
 * The questions an agent settles before modelling a design ("plan") and a reviewer asks of it
 * ("review"), as the design engine's `tcad checklist --json` lists them. The engine owns the list
 * and its file; the server only runs that command.
 */
export const ChecklistSection = Schema.Literals(["plan", "review"]);
export type ChecklistSection = typeof ChecklistSection.Type;

export const ChecklistItem = Schema.Struct({
  section: ChecklistSection,
  id: Schema.String,
  on: Schema.Boolean,
  /** The person added it; only these can be removed. A built-in one can only be switched off. */
  own: Schema.Boolean,
  title: Schema.String,
  text: Schema.String,
});
export type ChecklistItem = typeof ChecklistItem.Type;

export const Checklist = Schema.Struct({ items: Schema.Array(ChecklistItem) });
export type Checklist = typeof Checklist.Type;

export const CHECKLIST_QUESTION_MAX_LENGTH = 500;
const ChecklistItemId = TrimmedNonEmptyString.check(Schema.isMaxLength(100));

export const ChecklistChangeInput = Schema.Union([
  Schema.Struct({
    action: Schema.Literal("add"),
    section: ChecklistSection,
    question: TrimmedNonEmptyString.check(Schema.isMaxLength(CHECKLIST_QUESTION_MAX_LENGTH)),
  }),
  Schema.Struct({ action: Schema.Literals(["on", "off", "remove"]), id: ChecklistItemId }),
  // Back to the built-in questions; the engine keeps the person's old file aside.
  Schema.Struct({ action: Schema.Literal("reset") }),
]);
export type ChecklistChangeInput = typeof ChecklistChangeInput.Type;

export class ChecklistError extends Schema.TaggedError<ChecklistError>()("ChecklistError", {
  // `refused`: the engine turned the request down (exit 2) and `detail` holds its words for the
  // person. `failed`: it crashed or printed something other than the checklist.
  reason: Schema.Literals(["engine-not-found", "refused", "timed-out", "failed"]),
  detail: Schema.optional(Schema.String),
  cause: Schema.optional(Schema.Defect()),
}) {
  override get message(): string {
    switch (this.reason) {
      case "engine-not-found":
        return "The design engine (`tcad`) was not found on the server.";
      case "refused":
        return `The design engine refused the change: ${this.detail ?? "no reason given"}`;
      case "timed-out":
        return "The design engine took too long to answer.";
      case "failed":
        return "The design engine failed to read or change the checklist.";
    }
  }
}

export const isChecklistError = Schema.is(ChecklistError);
