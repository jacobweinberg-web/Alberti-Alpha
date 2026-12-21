import { useAtomValue } from "@effect/atom-react";
import { squashAtomCommandFailure } from "@t3tools/client-runtime/state/runtime";
import {
  CHECKLIST_QUESTION_MAX_LENGTH,
  type Checklist,
  type ChecklistChangeInput,
  type ChecklistItem,
  type ChecklistSection,
  type EnvironmentId,
  isChecklistError,
} from "@t3tools/contracts";
import { T, useGT } from "gt-react";
import { PlusIcon, XIcon } from "lucide-react";
import { useState } from "react";

import { useEnvironmentQuery } from "../../state/query";
import { serverEnvironment } from "../../state/server";
import { useAtomCommand } from "../../state/use-atom-command";
import {
  AlertDialog,
  AlertDialogClose,
  AlertDialogDescription,
  AlertDialogFooter,
  AlertDialogHeader,
  AlertDialogPopup,
  AlertDialogTitle,
} from "../ui/alert-dialog";
import { Badge } from "../ui/badge";
import { Button } from "../ui/button";
import { Checkbox } from "../ui/checkbox";
import { Input } from "../ui/input";
import { Skeleton } from "../ui/skeleton";
import { Spinner } from "../ui/spinner";
import { toastManager } from "../ui/toast";
import { SettingsPageContainer, SettingsRow, SettingsSection } from "./settingsLayout";
import { useSettingsScope } from "./SettingsScopeContext";

type Gt = ReturnType<typeof useGT>;

/** Why reading or changing the checklist failed, in words for the person. */
function checklistFailureText(error: unknown, fallback: string, gt: Gt): string {
  if (!isChecklistError(error)) return fallback;
  switch (error.reason) {
    case "engine-not-found":
      return gt`The design engine (tcad) was not found where this app runs, so the checklist can't be shown or changed.`;
    case "refused":
      // The engine's own words, which it writes for the person.
      return error.detail ?? fallback;
    case "timed-out":
      return gt`The design engine took too long to answer. Try again.`;
    case "failed":
      return gt`The design engine could not read or change the checklist. Try again.`;
  }
}

/**
 * Settings → Planning checklist: the questions an agent settles before it designs something and
 * the ones a reviewer asks after. The design engine owns them; every change goes through it and
 * the list shown is the one it answers with.
 */
export function PlanningChecklistSettings() {
  const { environment } = useSettingsScope();
  if (environment === null) {
    return (
      <SettingsPageContainer>
        <ChecklistIntro />
      </SettingsPageContainer>
    );
  }
  return (
    <ChecklistSections key={environment.environmentId} environmentId={environment.environmentId} />
  );
}

function ChecklistIntro() {
  return (
    <p className="px-3 text-sm text-muted-foreground sm:px-4">
      <T>
        The questions the agent works through for each design: planning questions before it starts,
        review questions once it is built. Switching a question off changes what the agent plans and
        reviews, never what the build checks.
      </T>
    </p>
  );
}

function ChecklistSections({ environmentId }: { readonly environmentId: EnvironmentId }) {
  const gt = useGT();
  const query = useEnvironmentQuery(serverEnvironment.checklist({ environmentId, input: {} }));
  const canChange = useAtomValue(serverEnvironment.changeChecklist.permissionAtom(environmentId));
  const changeChecklist = useAtomCommand(serverEnvironment.changeChecklist, {
    reportFailure: false,
  });
  // The list the last change answered with; it is newer than what the panel opened with.
  const [answer, setAnswer] = useState<Checklist | null>(null);
  // Which change is running: a question's id, "add-plan", "add-review" or "reset".
  const [pending, setPending] = useState<string | null>(null);
  const [confirmingReset, setConfirmingReset] = useState(false);
  const checklist = answer ?? query.data;
  const disabled = !canChange || pending !== null;

  const change = async (key: string, input: ChecklistChangeInput) => {
    setPending(key);
    const result = await changeChecklist({ environmentId, input });
    setPending(null);
    if (result._tag === "Success") {
      setAnswer(result.value);
      return true;
    }
    toastManager.add({
      type: "error",
      title: gt`Could not change the checklist`,
      description: checklistFailureText(
        squashAtomCommandFailure(result),
        gt`The change did not reach the design engine. Try again.`,
        gt,
      ),
    });
    return false;
  };

  if (checklist === null) {
    return (
      <SettingsPageContainer>
        <ChecklistIntro />
        <SettingsSection id="planning-checklist" title={gt`Planning checklist`} hideTitle>
          {query.isPending || query.error === null ? (
            <div className="grid gap-3 px-4 py-3">
              <Skeleton className="h-4 w-48" />
              <Skeleton className="h-4 w-64" />
              <Skeleton className="h-4 w-56" />
            </div>
          ) : (
            <SettingsRow
              title={gt`The checklist could not be loaded`}
              description={checklistFailureText(query.failure, query.error ?? "", gt)}
              control={
                <Button size="xs" variant="outline" onClick={query.refresh}>
                  <T>Try again</T>
                </Button>
              }
            />
          )}
        </SettingsSection>
      </SettingsPageContainer>
    );
  }

  const groups: ReadonlyArray<{
    readonly section: ChecklistSection;
    readonly id: string;
    readonly title: string;
    readonly description: string;
  }> = [
    {
      section: "plan",
      id: "planning-checklist",
      title: gt`Planning`,
      description: gt`Answered before the agent designs something new or makes a big change.`,
    },
    {
      section: "review",
      id: "review-checklist",
      title: gt({ context: "heading of the checklist's review questions" })`Review`,
      description: gt`A second agent asks these of the design once it is built.`,
    },
  ];

  return (
    <SettingsPageContainer>
      <div className="space-y-1">
        <ChecklistIntro />
        {canChange ? null : (
          <p className="px-3 text-sm text-muted-foreground sm:px-4">
            <T>This connection can't change settings here, so the checklist is read-only.</T>
          </p>
        )}
      </div>
      {groups.map((group) => (
        <SettingsSection
          key={group.section}
          id={group.id}
          title={group.title}
          description={group.description}
        >
          {checklist.items
            .filter((item) => item.section === group.section)
            .map((item) => (
              <QuestionRow
                key={item.id}
                item={item}
                disabled={disabled}
                pending={pending === item.id}
                onSwitch={(on) => void change(item.id, { action: on ? "on" : "off", id: item.id })}
                onRemove={() => void change(item.id, { action: "remove", id: item.id })}
              />
            ))}
          <AddQuestionRow
            section={group.section}
            disabled={disabled}
            pending={pending === `add-${group.section}`}
            onAdd={(question) =>
              change(`add-${group.section}`, { action: "add", section: group.section, question })
            }
          />
        </SettingsSection>
      ))}
      <SettingsSection id="checklist-reset" title={gt`Start over`}>
        <SettingsRow
          title={gt`Go back to the built-in questions`}
          description={gt`Switches every built-in question back on and removes the ones you added.`}
          control={
            <Button
              size="xs"
              variant="outline"
              disabled={disabled}
              onClick={() => setConfirmingReset(true)}
            >
              {pending === "reset" ? <Spinner size="sm" /> : null}
              <T>Reset</T>
            </Button>
          }
        />
      </SettingsSection>
      <AlertDialog open={confirmingReset} onOpenChange={setConfirmingReset}>
        <AlertDialogPopup>
          <AlertDialogHeader>
            <AlertDialogTitle>{gt`Reset the checklist?`}</AlertDialogTitle>
            <AlertDialogDescription>
              {gt`Every built-in question is switched back on and the questions you added are removed. A copy of your old checklist is kept.`}
            </AlertDialogDescription>
          </AlertDialogHeader>
          <AlertDialogFooter>
            <AlertDialogClose render={<Button variant="outline" />}>
              <T>Cancel</T>
            </AlertDialogClose>
            <Button
              variant="destructive"
              onClick={() => {
                setConfirmingReset(false);
                void change("reset", { action: "reset" });
              }}
            >
              <T>Reset</T>
            </Button>
          </AlertDialogFooter>
        </AlertDialogPopup>
      </AlertDialog>
    </SettingsPageContainer>
  );
}

function QuestionRow({
  item,
  disabled,
  pending,
  onSwitch,
  onRemove,
}: {
  readonly item: ChecklistItem;
  readonly disabled: boolean;
  readonly pending: boolean;
  readonly onSwitch: (on: boolean) => void;
  readonly onRemove: () => void;
}) {
  const gt = useGT();
  return (
    <div className="flex items-center gap-3 px-3 py-2.5 sm:px-4">
      <label className="flex min-w-0 flex-1 cursor-pointer items-center gap-2.5 text-sm has-data-disabled:cursor-default">
        <Checkbox checked={item.on} disabled={disabled} onCheckedChange={onSwitch} />
        <span className="min-w-0 break-words text-foreground">{item.title}</span>
      </label>
      {pending ? <Spinner size="sm" /> : null}
      {item.own ? (
        <>
          <Badge variant="secondary" size="sm">
            <T context="marks a question the person added">Yours</T>
          </Badge>
          <Button
            size="icon-xs"
            variant="ghost-destructive"
            disabled={disabled}
            onClick={onRemove}
            aria-label={gt`Remove "${{ question: item.title }}"`}
          >
            <XIcon />
          </Button>
        </>
      ) : null}
    </div>
  );
}

function AddQuestionRow({
  section,
  disabled,
  pending,
  onAdd,
}: {
  readonly section: ChecklistSection;
  readonly disabled: boolean;
  readonly pending: boolean;
  readonly onAdd: (question: string) => Promise<boolean>;
}) {
  const gt = useGT();
  const [draft, setDraft] = useState("");
  const question = draft.trim();
  const label =
    section === "plan" ? gt`Add your own planning question` : gt`Add your own review question`;
  const submit = async () => {
    if (question === "") return;
    if (await onAdd(question)) setDraft("");
  };
  return (
    <form
      className="flex items-center gap-2 px-3 py-2.5 sm:px-4"
      onSubmit={(event) => {
        event.preventDefault();
        void submit();
      }}
    >
      <Input
        size="sm"
        className="min-w-0 flex-1"
        value={draft}
        onChange={(event) => setDraft(event.currentTarget.value)}
        maxLength={CHECKLIST_QUESTION_MAX_LENGTH}
        placeholder={label}
        aria-label={label}
        disabled={disabled}
      />
      <Button type="submit" size="sm" variant="outline" disabled={disabled || question === ""}>
        {pending ? <Spinner size="sm" /> : <PlusIcon aria-hidden />}
        <T>Add</T>
      </Button>
    </form>
  );
}
