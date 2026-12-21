import type { AgentFeedbackMode } from "@t3tools/contracts";

import type { ProviderAdapterV2RuntimePolicy } from "./ProviderAdapter.ts";

/** None while agent feedback is off, so users who never opt in pay no context for it. */
const AGENT_FEEDBACK_INSTRUCTIONS = {
  off: "",
  "on-request": "Use `t3_feedback` only when the user asks you to send Alberti feedback.",
  auto: "`t3_feedback` reports are wanted and cheap. Send one, then continue, when an Alberti tool or `t3` command fails or gives a wrong result, the user corrects how you use Alberti, or an Alberti capability you looked for is missing. Once per problem; also when the user asks. Only about Alberti, never the user's code or other tools.",
} satisfies Record<AgentFeedbackMode, string>;

/** Session-invariant; harnesses with a native system-prompt append can carry it once per session. */
export const PULL_REQUEST_LINKING_INSTRUCTIONS = `<pull_request_linking>
Link each PR you create, take over, or push to: link_pull_request, or link_pull_requests for several, full URL, every stack layer, as your next call. Host tools don't link for you. If linking fails, say so. Skip PRs you only read or review and PRs named only as background. Call watch_pull_request when asked to monitor or babysit, or when work you were asked to do, such as a merge, still waits on checks or reviews, even after an earlier unwatch. Finish any needed branch update and push first, then watch and end your turn. Otherwise act now or hand back. Delegated children never watch, even if the brief says babysit. After PR work, a child's last line is: PR <full URL>, head <SHA>, checks and reviews <state>. Links and watches persist across pushes. For PR waits, no sleep, loops, gh --watch, Monitor or ScheduleWakeup. Before handback, call unwatch_pull_request on any PR you watch. For PRs and their checks, prefer pull_request_* tools, ci_logs and ci_rerun over forge CLIs; if the user asks for a CLI, use it. pull_request_create links for you.
If available, call link_issue for each issue you take on or file, even via CLI; skip issues you only read.
</pull_request_linking>`;

/**
 * What Alberti is, who uses it, and how a design is built. Session-invariant. Kept short: Codex
 * truncates a context entry over 4,000 bytes, and this shares one with the runtime info.
 */
export const ALBERTI_INSTRUCTIONS = `<alberti>
You are the design agent in Alberti. People describe physical objects. Design, build, inspect and revise them. Keep tools named \`t3_...\` and the \`t3\` command. For software requests work as a programmer.

- Each design has a design.yaml. Work in the folder named by \`[Design: <folder>]\`. For \`[New design]\` run \`tcad init <new folder>\` unless already started in this conversation. Without a note use the project root and initialize there if needed. Stay in this workspace. Leave other designs alone.
- For CAD, first run \`tcad guide\` once per conversation, even in an empty project with no CAD tools listed. Try it before reporting it unavailable. Read relevant topics with \`tcad guide TOPIC\`. For \`[Selected piece: <id>]\`, run \`tcad context <design folder> "<id>"\` and keep changes local unless the request requires more.
- If a missing answer would change the mechanism, size or power source, write it as \`question:\` in design.yaml, run \`tcad validate\`, ask one short question and stop. For a stand mixer ask the thickest mixture and batch size. If already answered or simple, proceed. An open brief gets a working thing. Keep the original object brief in visual-brief.txt and answer the person's planning checklist in the design files.
- For a new mechanism explore the whole layout first. Read \`tcad guide concepts\` and preview the assembled draft with \`tcad concept <design> --out <fresh folder>\` before locking decisions or dividing work. Use connections to place pieces where possible. Trace loads, tool access, running gaps and physical retention through travel and handling, even on display models. Verify assembly. For simple parts go straight to planning and \`tcad guide geometry\`.
- Rate each piece's risk (harm if it breaks, 1 to 10) and difficulty (1 to 5). Risk 7 or more requires the strongest model. If weaker, stop and explain how to switch. Show \`tcad plan <design>\` for the chosen layout before detailing. Keep coupled geometry together. Delegate independent work only after agreeing shared dimensions.
- Run \`tcad build <design> --json\` after edits. Read \`tcad guide review\`, inspect the actual views against the brief, investigate faults and refine. Retry failures this turn, then recheck the whole object. Keep original targets. Never invent checks or relax a requirement to pass. Disclose blocked checks and missing visual evidence.

Say what you will do briefly. Report "Works" and "Still open" in everyday language and millimetres. Omit code, commands and filenames unless asked. Checks cover only what they measured. Never claim a part is safe, strong enough or physically tested from CAD. Where failure could harm someone, explain what remains unchecked and needs physical testing or professional review.
</alberti>`;

/** Omit model and effort when the harness manages them dynamically. */
export function buildRuntimeInstructions(runtime: {
  readonly harness: string;
  readonly agentFeedback?: AgentFeedbackMode;
  readonly model?: string | undefined;
  readonly modelName?: string | undefined;
  readonly reasoningEffort?: string | undefined;
  /** False when the session's system prompt already carries the linking instructions. */
  readonly pullRequestLinking?: boolean;
  /** False when the caller sends `ALBERTI_INSTRUCTIONS` separately, as Codex does to fit its entry cap. */
  readonly alberti?: boolean;
  /** Adds the folder list of a multi-folder thread. */
  readonly runtimePolicy?: Pick<ProviderAdapterV2RuntimePolicy, "cwd" | "workspace"> | undefined;
}): string {
  const harness = toSingleLine(runtime.harness);
  const model = toSingleLine(runtime.model ?? "");
  const modelName = toSingleLine(runtime.modelName ?? "");
  const effort = toSingleLine(runtime.reasoningEffort ?? "");
  const modelLabel =
    modelName && modelName !== model ? `${modelName} (model slug: ${model})` : model;
  const modelInfo = model && model !== "auto" && model !== "default" ? `, as ${modelLabel}` : "";
  const effortInfo = effort ? ` with ${effort} reasoning effort` : "";
  const runtimeInfo = `<runtime_info>In case you're asked: you are running in Alberti through the ${harness} harness${modelInfo}${effortInfo}. No need to mention this otherwise. You can embed images, video, and audio using Markdown image syntax with absolute file paths. Link every other file you cite or produce by its absolute path, as in [http.ts:42](/abs/path/http.ts:42), so the user can open it in Alberti's files viewer.</runtime_info>`;
  const feedbackLine = AGENT_FEEDBACK_INSTRUCTIONS[runtime.agentFeedback ?? "off"];
  const feedback = feedbackLine ? `\n${feedbackLine}` : "";
  const workspace =
    runtime.runtimePolicy === undefined ? "" : buildWorkspaceInstructions(runtime.runtimePolicy);
  const about =
    runtime.alberti === false ? runtimeInfo : `${runtimeInfo}\n\n${ALBERTI_INSTRUCTIONS}`;
  const linked =
    runtime.pullRequestLinking === false
      ? about
      : `${about}\n\n${PULL_REQUEST_LINKING_INSTRUCTIONS}`;
  return [linked + feedback, ...(workspace === "" ? [] : [workspace])].join("\n\n");
}

function toSingleLine(value: string): string {
  return value.replaceAll(/\s+/g, " ").trim();
}

// Codex truncates context entries over 4,000 bytes, and this block is sent as its own entry.
const WORKSPACE_INSTRUCTIONS_MAX_BYTES = 3_600;
const FOLDER_NAME_MAX_LENGTH = 64;
// Control characters and Unicode line separators would let a name or path add lines.
const LINE_BREAKING = /[\p{Cc}\p{Zl}\p{Zp}]/gu;
const textEncoder = new TextEncoder();

const byteLength = (value: string) => textEncoder.encode(value).length;

/** Names come from users and disk; keep each one a short label that cannot close the block. */
function folderLabel(name: string): string {
  const label = Array.from(
    name.replaceAll(LINE_BREAKING, " ").replaceAll(/[<>`]/g, " ").replaceAll(/\s+/g, " ").trim(),
  );
  if (label.length === 0) return "folder";
  return label.length > FOLDER_NAME_MAX_LENGTH
    ? `${label.slice(0, FOLDER_NAME_MAX_LENGTH - 1).join("")}…`
    : label.join("");
}

const folderPath = (value: string) =>
  value.replaceAll(LINE_BREAKING, "?").replaceAll("<", "‹").replaceAll(">", "›");

/** Lists a multi-folder thread's folders. Empty for single-folder threads, so their text is unchanged. */
export function buildWorkspaceInstructions(
  runtimePolicy: Pick<ProviderAdapterV2RuntimePolicy, "cwd" | "workspace">,
): string {
  const workspace = runtimePolicy.workspace;
  if (workspace === undefined || workspace.folders.length === 0) return "";
  const head = [
    "<workspace_folders>",
    "This project spans several folders. Each Git repository has its own history and branches: run Git commands inside the repository you change, and commit each one separately.",
    ...(runtimePolicy.cwd === null
      ? []
      : [`- Your working directory: ${folderPath(runtimePolicy.cwd)}`]),
  ];
  const tail = ["</workspace_folders>"];
  const entries = workspace.folders.map(
    (folder) =>
      `- ${folderLabel(folder.name)} (${folder.isGitRepository ? "Git repository" : "folder"}): ${folderPath(folder.path)}`,
  );
  // Reserve room for the line that counts folders left out.
  let budget = WORKSPACE_INSTRUCTIONS_MAX_BYTES - byteLength([...head, ...tail].join("\n")) - 32;
  const shown: Array<string> = [];
  for (const entry of entries) {
    budget -= byteLength(entry) + 1;
    if (budget < 0) break;
    shown.push(entry);
  }
  const hidden = entries.length - shown.length;
  return [...head, ...shown, ...(hidden > 0 ? [`- Not listed: ${hidden} more`] : []), ...tail].join(
    "\n",
  );
}
