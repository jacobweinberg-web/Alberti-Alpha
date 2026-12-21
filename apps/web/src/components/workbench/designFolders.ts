import type { ProjectDesignHistoryResult, ProjectEntry } from "@t3tools/contracts";
import * as Schema from "effect/Schema";

export const DESIGN_FILE = "design.yaml";
/** The project's own folder, for a design that is not in a subfolder. */
export const PROJECT_ROOT_DESIGN = ".";

const depth = (folder: string): number =>
  folder === PROJECT_ROOT_DESIGN ? 0 : folder.split("/").length;

/** The folders in a project that hold a design, nearest the top of the project first. */
export function designFolders(entries: readonly Pick<ProjectEntry, "path">[]): string[] {
  const folders = new Set<string>();
  for (const { path } of entries) {
    if (path === DESIGN_FILE) folders.add(PROJECT_ROOT_DESIGN);
    else if (path.endsWith(`/${DESIGN_FILE}`)) folders.add(path.slice(0, -DESIGN_FILE.length - 1));
  }
  return [...folders].sort((a, b) => depth(a) - depth(b) || a.localeCompare(b));
}

export const modelPathIn = (folder: string): string =>
  folder === PROJECT_ROOT_DESIGN ? "build/model.glb" : `${folder}/build/model.glb`;

export const briefPathIn = (folder: string): string =>
  folder === PROJECT_ROOT_DESIGN ? "build/brief.json" : `${folder}/build/brief.json`;

/** What the engine writes about a design before and after a build (`build/brief.json`). */
export const DesignBrief = Schema.Struct({
  name: Schema.String,
  purpose: Schema.NullOr(Schema.String),
  /** The one question still waiting on the person. */
  question: Schema.NullOr(Schema.String),
  built: Schema.Boolean,
  source_sha256: Schema.optional(Schema.NullOr(Schema.String)),
  report_sha256: Schema.optional(Schema.NullOr(Schema.String)),
  ok: Schema.NullOr(Schema.Boolean),
  verdict: Schema.optional(Schema.NullOr(Schema.Literals(["passed", "failed", "incomplete"]))),
  mass_g: Schema.optional(Schema.NullOr(Schema.Number)),
  simulations: Schema.optional(
    Schema.Array(
      Schema.Struct({
        id: Schema.String,
        statement: Schema.String,
        status: Schema.Literals(["pass", "fail", "not_checked"]),
        detail: Schema.String,
        assumptions: Schema.Array(Schema.String),
        trials: Schema.Array(
          Schema.Struct({
            hz: Schema.Number,
            timeline: Schema.optional(
              Schema.Struct({
                deadline_step: Schema.Number,
                rise_samples_mm: Schema.Array(Schema.Tuple([Schema.Number, Schema.Number])).check(
                  Schema.isMinLength(2),
                  Schema.isMaxLength(99),
                ),
              }),
            ),
            metrics: Schema.Array(
              Schema.Struct({
                key: Schema.String,
                value: Schema.Number,
                limit: Schema.Number,
                passed: Schema.Boolean,
              }),
            ),
          }),
        ),
      }),
    ),
  ),
  not_checked: Schema.optional(Schema.Array(Schema.String)),
  results: Schema.optional(
    Schema.Array(
      Schema.Struct({
        label: Schema.String,
        group: Schema.optional(Schema.String),
        status: Schema.Literals(["pass", "fail", "not_checked"]),
        detail: Schema.String,
      }),
    ),
  ),
  /** What the last build showed works, and what is still not known about how it works. */
  summary: Schema.Array(Schema.String),
  open: Schema.Array(Schema.String),
});
export type DesignBrief = typeof DesignBrief.Type;
export const decodeDesignBrief = Schema.decodeUnknownOption(DesignBrief);

export function checkedBrief(
  brief: DesignBrief | null,
  history: ProjectDesignHistoryResult | null,
  shownDigest: string | null,
) {
  return brief?.built &&
    history?.verdict &&
    history.digest &&
    history.reportDigest &&
    shownDigest &&
    history.modelDigest === shownDigest &&
    history.verdict === brief.verdict &&
    history.digest === brief.source_sha256 &&
    history.reportDigest === brief.report_sha256
    ? brief
    : null;
}

/** A thread's design: the one picked for it, and the designs that were there before it began. */
export const ThreadDesign = Schema.Struct({
  folder: Schema.NullOr(Schema.String),
  before: Schema.Array(Schema.String),
  // The project folder it was recorded in: an empty draft can move to another project, and the
  // folders above then name designs there. Records written before this have none.
  root: Schema.optional(Schema.String),
});
export type ThreadDesign = typeof ThreadDesign.Type;
export const ThreadDesigns = Schema.Record(Schema.String, ThreadDesign);
export const THREAD_DESIGNS_KEY = "alberti:thread-designs:v1";
const REMEMBERED_THREADS = 200;

/**
 * The design a thread shows, or null while it has none. A thread shows the design picked for it,
 * or else the first one made since it began, so a new thread in a project that already has
 * threads starts empty (`startsEmpty`). A thread with no record yet shows the project's first
 * design: a project's first thread, and threads from before this was recorded.
 */
export function shownDesign(
  record: ThreadDesign | undefined,
  folders: readonly string[],
  startsEmpty: boolean,
): string | null {
  if (record === undefined) return startsEmpty ? null : (folders[0] ?? null);
  if (record.folder !== null && folders.includes(record.folder)) return record.folder;
  return folders.find((folder) => !record.before.includes(folder)) ?? null;
}

/** Records a thread's design, dropping the longest-untouched threads past a fixed count. */
export function rememberThreadDesign(
  all: Readonly<Record<string, ThreadDesign>>,
  thread: string,
  record: ThreadDesign,
): Record<string, ThreadDesign> {
  const others = Object.entries(all).filter(([key]) => key !== thread);
  return Object.fromEntries([...others, [thread, record] as const].slice(-REMEMBERED_THREADS));
}
