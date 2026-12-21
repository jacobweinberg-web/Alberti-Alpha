import { type ComposerThreadTarget, composerTargetKey } from "~/composerDraftStore";
import { PROJECT_ROOT_DESIGN } from "./designFolders";

/** What the 3D view is showing when a message is sent. */
export interface DesignContext {
  readonly piece: string | null;
  readonly design: string | null;
  /** The thread has no design yet, and the project already holds others. */
  readonly startsNew: boolean;
}

// Per composer, and read once when a message is sent: nothing re-renders on a click, and the
// message carries what the person saw when they sent it.
const contextByTarget = new Map<string, DesignContext>();

export function setDesignContext(
  target: ComposerThreadTarget,
  context: DesignContext | null,
): void {
  const key = composerTargetKey(target);
  if (context === null) contextByTarget.delete(key);
  else contextByTarget.set(key, context);
}

/** Adds what the 3D view shows to an outgoing message. The agent's instructions explain the notes. */
export function withDesignContext(target: ComposerThreadTarget, prompt: string): string {
  const context = contextByTarget.get(composerTargetKey(target));
  const text = prompt.trim();
  // A slash command is matched against the whole message, so it stays as typed.
  if (context === undefined || text.length === 0 || text.startsWith("/")) return prompt;
  const notes: string[] = [];
  if (context.piece !== null && !text.includes(context.piece)) {
    notes.push(`[Selected piece: ${context.piece}]`);
  }
  // A drafted repair already names its design before the user presses Send.
  const design = context.startsNew
    ? "[New design]"
    : context.design !== null && context.design !== PROJECT_ROOT_DESIGN
      ? `[Design: ${context.design}]`
      : null;
  if (design && !text.includes(design)) notes.push(design);
  return notes.length === 0 ? prompt : `${prompt.trimEnd()}\n\n${notes.join(" ")}`;
}
