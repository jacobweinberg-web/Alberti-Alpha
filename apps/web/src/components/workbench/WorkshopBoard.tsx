import { canCreateProjectInEnvironment } from "@t3tools/client-runtime/operations/projects";
import { T, useGT } from "gt-react";
import { ArrowRightIcon, BoxIcon, CogIcon, FolderOpenIcon, HistoryIcon } from "lucide-react";
import { useState } from "react";

import { openCommandPalette } from "~/commandPaletteBus";
import { useNewThreadHandler } from "~/hooks/useHandleNewThread";
import { useNewProject } from "~/hooks/useNewProject";
import { useFormattingLocale } from "~/i18n/I18nProvider";
import { useProjects } from "~/state/entities";
import { useEnvironments, usePrimaryEnvironmentId } from "~/state/environments";
import { Button } from "../ui/button";
import { Dialog, DialogDescription, DialogPopup, DialogTitle } from "../ui/dialog";
import { Select, SelectItem, SelectPopup, SelectTrigger, SelectValue } from "../ui/select";
import { Textarea } from "../ui/textarea";
import { AlbertiLogo } from "./AlbertiLogo";
import { WorkshopPlate } from "./WorkshopPlate";

interface WorkshopProps {
  open: boolean;
  onOpenChange: (open: boolean) => void;
}

export function WorkshopBoard({ open, onOpenChange }: WorkshopProps) {
  const [brief, setBrief] = useState("");
  const [starting, setStarting] = useState(false);
  return (
    <Dialog
      open={open}
      onOpenChange={(next) => {
        if (!starting) onOpenChange(next);
      }}
    >
      <DialogPopup className="max-w-4xl" bottomStickOnMobile={false} showCloseButton={!starting}>
        <div className="overflow-y-auto overscroll-contain rounded-[inherit]">
          <div className="relative isolate overflow-hidden bg-background">
            <div className="absolute inset-y-0 right-0 -z-10 hidden w-[48%] items-center sm:flex">
              <WorkshopPlate />
            </div>
            <div className="space-y-5 px-6 pt-7 pb-7 sm:w-[56%] sm:px-9 sm:pt-9 sm:pb-8">
              <AlbertiLogo aria-label="Alberti" className="h-5 w-auto text-foreground" />
              <div className="space-y-2">
                <DialogTitle>
                  <span className="font-serif text-3xl font-normal leading-tight tracking-tight sm:text-4xl">
                    <T>What shall we make?</T>
                  </span>
                </DialogTitle>
                <DialogDescription>
                  <T>
                    Describe a part or assembly. Your agent builds the model, runs the checks and
                    flags what still needs work.
                  </T>
                </DialogDescription>
              </div>
              <DesignStart
                brief={brief}
                setBrief={setBrief}
                starting={starting}
                setStarting={setStarting}
                close={() => onOpenChange(false)}
              />
            </div>
          </div>
          <WorkshopNews />
          <div className="flex justify-end border-t bg-background px-4 py-3 sm:px-7">
            <Button variant="ghost" disabled={starting} onClick={() => onOpenChange(false)}>
              <T>Continue to workbench</T>
              <ArrowRightIcon />
            </Button>
          </div>
        </div>
      </DialogPopup>
    </Dialog>
  );
}

function DesignStart({
  brief,
  setBrief,
  starting,
  setStarting,
  close,
}: {
  brief: string;
  setBrief: (value: string) => void;
  starting: boolean;
  setStarting: (value: boolean) => void;
  close: () => void;
}) {
  const gt = useGT();
  const { environments } = useEnvironments();
  const primaryId = usePrimaryEnvironmentId();
  const [selectedHost, setSelectedHost] = useState<string | null>(null);
  const hosts = environments.filter(
    ({ serverConfig, connection }) =>
      serverConfig?.newProjectsRoot && canCreateProjectInEnvironment(connection.phase),
  );
  const host = hosts.find(({ environmentId }) => environmentId === (selectedHost ?? primaryId));
  const newProject = useNewProject();
  const openThread = useNewThreadHandler();
  const projects = useProjects();
  const start = async () => {
    if (!host || starting || !brief.trim()) return;
    setStarting(true);
    try {
      // A managed project's name goes into its first Git commit. Keep the brief in the draft.
      const names = new Set(projects.map((project) => project.title));
      let number = 1;
      while (names.has(`Design ${number}`)) number++;
      await newProject(
        { environmentId: host.environmentId, name: `Design ${number}`, publishTo: null },
        async (projectRef) => {
          // Managed projects already contain a README. Ask for a fresh design folder within it.
          const draft = await openThread(projectRef, {
            envMode: "local",
            prompt: brief.trim().endsWith("[New design]")
              ? brief.trim()
              : `${brief.trim()}\n\n[New design]`,
          });
          if (draft) {
            setBrief("");
            close();
          }
        },
      );
    } finally {
      setStarting(false);
    }
  };
  return (
    <form
      className="space-y-3"
      onSubmit={(event) => {
        event.preventDefault();
        void start();
      }}
    >
      <Textarea
        aria-label={gt`Design brief`}
        placeholder={gt`A sliding case for a 50 × 30 mm circuit board…`}
        value={brief}
        onChange={(event) => setBrief(event.target.value)}
        disabled={starting}
        rows={3}
      />
      {hosts.length > 1 || (hosts.length === 1 && (!host || selectedHost)) ? (
        <Select
          value={host?.environmentId ?? ""}
          onValueChange={setSelectedHost}
          disabled={starting}
        >
          <SelectTrigger size="sm" aria-label={gt`Project machine`}>
            <SelectValue>{host?.label ?? gt`Choose a machine`}</SelectValue>
          </SelectTrigger>
          <SelectPopup>
            {hosts.map(({ environmentId, label }) => (
              <SelectItem key={environmentId} value={environmentId}>
                {label}
              </SelectItem>
            ))}
          </SelectPopup>
        </Select>
      ) : null}
      <div className="flex flex-wrap gap-2">
        <Button type="submit" size="lg" disabled={starting || !host || !brief.trim()}>
          {starting ? gt`Creating project…` : gt`New design`}
          <ArrowRightIcon />
        </Button>
        <Button
          type="button"
          size="lg"
          variant="outline"
          disabled={starting}
          onClick={() => {
            close();
            openCommandPalette({ open: "add-project" });
          }}
        >
          <FolderOpenIcon />
          <T>Open project</T>
        </Button>
      </div>
      <p className="text-xs text-muted-foreground">
        {hosts.length > 0
          ? gt`Review your brief and send it with your chosen agent.`
          : gt`Connect a project host or open an existing project.`}
      </p>
    </form>
  );
}

// This issue ships with the app. Opening the workshop makes no request to a news service.
function WorkshopNews() {
  const locale = useFormattingLocale();
  const gt = useGT();
  const stories = [
    {
      Icon: BoxIcon,
      title: gt`Targeted edits`,
      text: gt`Your agent now receives the exact face you select in 3D with your next message.`,
    },
    {
      Icon: CogIcon,
      title: gt`Motion under load`,
      text: gt`Simulate shows how a mechanism responds when its motor stalls. Physics is experimental.`,
    },
    {
      Icon: HistoryIcon,
      title: gt`Revision history`,
      text: gt`Undo and redo restore the model with its checks. Incomplete builds export for review only.`,
    },
  ];
  return (
    <section className="space-y-4 border-t bg-card px-6 py-6 sm:px-9">
      <div className="flex flex-wrap items-baseline justify-between gap-1">
        <h2 className="font-serif text-2xl tracking-tight">
          <T>Workshop news</T>
        </h2>
        <time className="text-xs text-muted-foreground" dateTime="2026-12-20">
          {new Intl.DateTimeFormat(locale, { dateStyle: "long", timeZone: "UTC" }).format(
            new Date("2026-12-20"),
          )}
        </time>
      </div>
      <div className="grid gap-4 sm:grid-cols-3 sm:gap-6">
        {stories.map(({ Icon, title, text }) => (
          <article key={title} className="space-y-1.5">
            <h3 className="flex items-center gap-2 text-sm font-medium">
              <Icon className="size-4 shrink-0 text-primary" aria-hidden />
              {title}
            </h3>
            <p className="text-sm leading-relaxed text-muted-foreground">{text}</p>
          </article>
        ))}
      </div>
    </section>
  );
}
