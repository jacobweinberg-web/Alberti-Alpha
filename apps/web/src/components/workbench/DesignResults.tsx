import { T, useGT, Var } from "gt-react";
import { ChevronDownIcon, CircleCheckIcon, CircleDashedIcon, CircleXIcon } from "lucide-react";
import { Badge } from "../ui/badge";
import type { DesignBrief } from "./designFolders";

const icons = { pass: CircleCheckIcon, fail: CircleXIcon, not_checked: CircleDashedIcon };
const colors = {
  pass: "text-success",
  fail: "text-destructive",
  not_checked: "text-warning-foreground",
};

export function DesignResults({
  brief: saved,
  currentVerdict,
}: {
  brief: DesignBrief;
  currentVerdict: DesignBrief["verdict"];
}) {
  const gt = useGT();
  const labels = {
    pass: gt({ context: "status of the automated checks on the design shown" })`Checks passed`,
    fail: gt({ context: "status of the automated checks on the design shown" })`Checks failed`,
    not_checked: gt({
      context: "status of the automated checks on the design shown",
    })`Checks incomplete`,
  };
  const brief =
    saved.built && saved.verdict !== null && (!currentVerdict || currentVerdict !== saved.verdict)
      ? {
          ...saved,
          verdict: null,
          ok: null,
          mass_g: null,
          summary: [],
          results: [],
          not_checked: [],
          open: [gt`Rebuild to check the current design.`],
        }
      : saved;
  const rows = brief.results ?? [];
  const ordered = (["fail", "not_checked", "pass"] as const).flatMap((status) =>
    rows.filter((row) => row.status === status),
  );
  const first = ordered[0];
  const state =
    brief.verdict === "failed" || brief.ok === false
      ? "fail"
      : brief.verdict === "passed"
        ? "pass"
        : "not_checked";
  const Icon = icons[state];
  const finding = first && [first.label, first.detail].filter(Boolean).join(" · ");
  const focus =
    first?.status === "fail"
      ? finding
      : (brief.open[0] ??
        (first?.status === "not_checked" ? finding : (brief.summary[0] ?? finding)));
  return (
    <div className="max-h-[42%] shrink-0 overflow-y-auto border-b bg-muted/20 text-xs [overflow-wrap:anywhere]">
      {brief.question ? (
        <p className="border-b px-3 py-2 font-medium">
          <T>
            Still to answer: <Var>{brief.question}</Var>
          </T>
        </p>
      ) : null}
      <details className="group/results">
        <summary className="cursor-pointer list-none px-3 py-2 hover:bg-muted/50 focus-visible:outline-2 focus-visible:-outline-offset-2 focus-visible:outline-ring [&::-webkit-details-marker]:hidden">
          <div className="flex flex-wrap items-center gap-x-2 gap-y-1">
            <span className="min-w-0 flex-1 basis-28 truncate font-semibold text-sm">
              {brief.name}
            </span>
            {brief.mass_g != null ? (
              <span className="text-muted-foreground tabular-nums">
                {Number(brief.mass_g.toPrecision(4))} g
              </span>
            ) : null}
            <Badge variant={state === "fail" ? "error" : state === "pass" ? "outline" : "warning"}>
              <Icon className={colors[state]} aria-hidden="true" />
              {labels[state]}
            </Badge>
            <ChevronDownIcon
              className="size-4 text-muted-foreground group-open/results:rotate-180"
              aria-hidden="true"
            />
          </div>
          {focus ? (
            <p className="mt-1 line-clamp-2 text-muted-foreground group-open/results:hidden">
              {focus}
            </p>
          ) : null}
        </summary>
        <div className="space-y-2 px-3 pb-3">
          {brief.purpose ? <p className="text-muted-foreground">{brief.purpose}</p> : null}
          {brief.open.map((item) => (
            <p key={item} className="text-warning-foreground">
              <T>
                Still open: <Var>{item}</Var>
              </T>
            </p>
          ))}
          {brief.summary.map((line) => (
            <p key={line}>{line}</p>
          ))}
          {ordered.length ? (
            <ul className="divide-y">
              {ordered.map((row) => {
                const Mark = icons[row.status];
                return (
                  <li key={row.label + row.detail} className="flex gap-2 py-2">
                    <Mark
                      aria-label={labels[row.status]}
                      role="img"
                      className={`mt-0.5 size-3.5 shrink-0 ${colors[row.status]}`}
                    />
                    <div className="min-w-0">
                      <p className="font-medium">{row.label}</p>
                      <p className="mt-0.5 text-muted-foreground">{row.detail}</p>
                    </div>
                  </li>
                );
              })}
            </ul>
          ) : null}
          {brief.not_checked?.length ? (
            <div className="border-t pt-2 text-muted-foreground">
              <p className="mb-1 font-medium text-foreground">
                <T>Outside these checks</T>
              </p>
              <ul className="list-disc space-y-1 pl-4">
                {brief.not_checked.map((line) => (
                  <li key={line}>{line}</li>
                ))}
              </ul>
            </div>
          ) : null}
        </div>
      </details>
    </div>
  );
}
