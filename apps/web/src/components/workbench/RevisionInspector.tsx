import type {
  AssetResource,
  EnvironmentId,
  ProjectDesignHistoryResult,
  ProjectExportDesignResult,
} from "@t3tools/contracts";
import { sha256 } from "@noble/hashes/sha2.js";
import { bytesToHex } from "@noble/hashes/utils.js";
import * as Option from "effect/Option";
import * as Schema from "effect/Schema";
import { T, useGT, Var } from "gt-react";
import { ArrowRightIcon, FileBoxIcon, GitCompareArrowsIcon } from "lucide-react";
import { useEffect, useState } from "react";
import { useAssetUrlState } from "~/assets/assetUrls";
import {
  AlertDialog,
  AlertDialogPopup,
  AlertDialogHeader,
  AlertDialogDescription,
  AlertDialogTitle,
  AlertDialogFooter,
  AlertDialogClose,
} from "../ui/alert-dialog";
import { Button } from "../ui/button";
import { Select, SelectItem, SelectPopup, SelectTrigger, SelectValue } from "../ui/select";
import { type DesignBrief, PROJECT_ROOT_DESIGN } from "./designFolders";

interface Props {
  mode: "compare" | "export";
  environmentId: EnvironmentId;
  resource: Extract<AssetResource, { _tag: "media-file" | "draft-workspace-file" }>;
  folder: string;
  brief: DesignBrief | null;
  history: (ProjectDesignHistoryResult & { readonly key?: string | null }) | null;
  onAsk: (text: string) => void;
  onExport?: ((kind: "strict" | "review") => void) | undefined;
  workspaceRoot: string;
  exporting: boolean;
  receipt: ProjectExportDesignResult | null;
}

const version = Schema.Struct({ n: Schema.Int, digest: Schema.String });
const indexDecoder = Schema.decodeUnknownOption(
  Schema.Struct({
    current: Schema.Int,
    versions: Schema.Array(version),
  }),
);
const reportDecoder = Schema.decodeUnknownOption(
  Schema.Struct({
    design: Schema.String,
    source_sha256: Schema.String,
    requirements_sha256: Schema.String,
    physics_sha256: Schema.String,
    objective_stamp: Schema.NullOr(Schema.String),
    verdict: Schema.Literals(["passed", "failed", "incomplete"]),
    mass_g: Schema.NullOr(Schema.Number),
    requirements: Schema.Array(
      Schema.Struct({
        id: Schema.String,
        statement: Schema.String,
        value: Schema.NullOr(Schema.Number),
        status: Schema.Literals(["pass", "fail", "not_checked"]),
        detail: Schema.optional(Schema.String),
      }),
    ),
  }),
);

function useSnapshot<A>(
  props: Props,
  path: string,
  decode: (value: unknown) => Option.Option<A>,
  expectedDigest?: string,
) {
  const asset = useAssetUrlState(
    props.environmentId,
    {
      ...props.resource,
      path: (props.folder === PROJECT_ROOT_DESIGN ? "" : props.folder + "/") + ".history/" + path,
    },
    JSON.stringify([
      props.history?.key,
      props.history?.position,
      props.history?.count,
      props.history?.verdict,
      props.history?.reportDigest,
    ]),
  );
  const url = asset._tag === "Success" ? asset.url : null;
  const [result, setResult] = useState<{
    url: string;
    digest: string | undefined;
    data: A | null;
  } | null>(null);
  // oxlint-disable-next-line t3code/no-unreasoned-state-sync -- read only the selected snapshots from host-scoped asset grants
  useEffect(() => {
    if (!url) return;
    const controller = new AbortController();
    void fetch(url, { signal: controller.signal })
      .then(async (response) => {
        if (!response.ok) return null;
        const bytes = new Uint8Array(await response.arrayBuffer());
        if (expectedDigest && bytesToHex(sha256(bytes)) !== expectedDigest) return null;
        return JSON.parse(new TextDecoder().decode(bytes)) as unknown;
      })
      .then((value: unknown) => Option.getOrNull(decode(value)))
      .catch(() => null)
      .then((data) => {
        if (!controller.signal.aborted) setResult({ url, digest: expectedDigest, data });
      });
    return () => controller.abort();
  }, [url, decode, expectedDigest]);
  if (asset._tag === "Failure") return null;
  return result?.url === url && result.digest === expectedDigest ? result.data : undefined;
}

function Versions({
  context,
  before,
  after,
}: {
  context: Props;
  before: typeof version.Type;
  after: typeof version.Type;
}) {
  const gt = useGT();
  const a = useSnapshot(
    context,
    String(before.n).padStart(4, "0") + "/build/report.json",
    reportDecoder,
  );
  const b = useSnapshot(
    context,
    String(after.n).padStart(4, "0") + "/build/report.json",
    reportDecoder,
    context.history?.reportDigest,
  );
  if (a === undefined || b === undefined) return <T>Loading reports…</T>;
  if (
    !a ||
    !b ||
    a.design !== b.design ||
    a.source_sha256 !== before.digest ||
    b.source_sha256 !== after.digest ||
    b.verdict !== context.history?.verdict
  )
    return <T>These saved reports are unavailable or out of date.</T>;
  if (
    a.requirements_sha256 !== b.requirements_sha256 ||
    !a.objective_stamp ||
    a.objective_stamp !== b.objective_stamp ||
    a.physics_sha256 !== b.physics_sha256
  )
    return (
      <T>
        Targets or engine versions differ. Rebuild both designs with the same settings to compare
        them.
      </T>
    );
  const labels = { passed: gt`Passed`, failed: gt`Failed`, incomplete: gt`Incomplete` };
  const statuses = { pass: labels.passed, fail: labels.failed, not_checked: gt`Not checked` };
  const previous = new Map(a.requirements.map((r) => [r.id, r]));
  const format = (v: number | null) => (v === null ? "–" : String(Number(v.toPrecision(6))));
  return (
    <div className="divide-y">
      <div className="flex items-center justify-between gap-2 py-2 font-medium">
        {labels[a.verdict]} <ArrowRightIcon className="size-3" /> {labels[b.verdict]}
      </div>
      <div className="flex justify-between gap-2 py-2">
        <T>Mass (g)</T>
        <span className="tabular-nums">
          {format(a.mass_g)} → {format(b.mass_g)}
        </span>
      </div>
      {b.requirements.map((r) => {
        const old = previous.get(r.id);
        if (!old || old.statement !== r.statement) return null;
        return (
          <details key={r.id} className="py-2">
            <summary className="cursor-pointer">
              <span className="font-medium">{r.id}</span>
              <span className="block text-muted-foreground">{r.statement}</span>
              <span className="block tabular-nums">
                {format(old.value)} · {statuses[old.status]} → {format(r.value)} ·{" "}
                {statuses[r.status]}
              </span>
            </summary>
            <p className="mt-2 text-muted-foreground">{old.detail}</p>
            <p className="mt-1">{r.detail}</p>
          </details>
        );
      })}
    </div>
  );
}

function Compare({ context }: { context: Props }) {
  const gt = useGT();
  const index = useSnapshot(context, "history.json", indexDecoder);
  const [choice, choose] = useState<number | null>(null);
  if (index === undefined) return <T>Loading history…</T>;
  const position = context.history?.position;
  const current = position ? index?.versions[position - 1] : null;
  if (
    !index ||
    !current ||
    !context.history?.reportDigest ||
    current.digest !== context.history.digest ||
    index.current !== current.n ||
    index.versions.length !== context.history?.count ||
    index.versions.some((v) => v.n <= 0)
  )
    return <T>History unavailable. Reload the design.</T>;
  const options = index.versions.flatMap((item, i) =>
    item.n === index.current ? [] : [{ item, position: i + 1 }],
  );
  const selected =
    options.find((o) => o.item.n === choice) ??
    options.find((o) => o.position === (position ?? 0) - 1) ??
    options[0];
  if (!selected) return <T>Save a second version to compare results.</T>;
  return (
    <>
      <div className="flex flex-wrap items-center gap-2">
        <Select value={selected.item.n} onValueChange={choose}>
          <SelectTrigger aria-label={gt`Version to compare`} size="xs">
            <SelectValue>
              <T>
                Version <Var>{selected.position}</Var>
              </T>
            </SelectValue>
          </SelectTrigger>
          <SelectPopup>
            {options.map((o) => (
              <SelectItem key={o.item.n} value={o.item.n}>
                <T>
                  Version <Var>{o.position}</Var>
                </T>
              </SelectItem>
            ))}
          </SelectPopup>
        </Select>
        <ArrowRightIcon className="size-3" />
        <T>
          Current <Var>{position}</Var>
        </T>
      </div>
      <Versions context={context} before={selected.item} after={current} />
    </>
  );
}

export function RevisionInspector(props: Props) {
  const gt = useGT();
  const { brief, history, mode, onAsk } = props;
  const [confirming, setConfirming] = useState(false);
  const verdict = brief?.built && brief.verdict === history?.verdict ? brief.verdict : null;
  const failed =
    verdict === "failed" ||
    brief?.ok === false ||
    brief?.results?.some((row) => row.status === "fail");
  const strict =
    !failed &&
    verdict === "passed" &&
    brief?.ok === true &&
    brief.open.length === 0 &&
    !brief.results?.some((row) => row.status === "not_checked");
  const issue = brief?.results?.find((row) => row.status === "fail")?.detail || brief?.open[0];
  return (
    <section className="flex flex-col gap-3 p-4 text-xs [overflow-wrap:anywhere]">
      <h3 className="flex items-center gap-2 text-sm font-semibold">
        {mode === "compare" ? (
          <>
            <GitCompareArrowsIcon className="size-4" />
            <T>Compare results</T>
          </>
        ) : (
          <>
            <FileBoxIcon className="size-4" />
            <T>Export package</T>
          </>
        )}
      </h3>
      {!verdict ? (
        <p>
          <T>Rebuild to check the current design.</T>
        </p>
      ) : mode === "compare" ? (
        <Compare context={props} />
      ) : (
        <>
          <div className="rounded-lg border p-3">
            <strong
              className={
                failed ? "text-destructive" : strict ? "text-success" : "text-warning-foreground"
              }
            >
              {failed ? (
                <T>Export blocked</T>
              ) : strict ? (
                <T>Checks passed</T>
              ) : (
                <T>Review package only</T>
              )}
            </strong>
            {issue ? <p className="mt-1">{issue}</p> : null}
          </div>
          <p>
            <T>
              Assembly STEP, individual STEP and STL files, parts list, assembly notes and check
              report.
            </T>
          </p>
          <p className="text-muted-foreground">
            <T>Checks do not certify safety or fitness for use.</T>
          </p>
          {!failed && (
            <>
              {props.receipt && (
                <div role="status" className="space-y-1 rounded-md border p-3">
                  <strong
                    className={
                      props.receipt.verdict === "passed"
                        ? "text-success"
                        : "text-warning-foreground"
                    }
                  >
                    {props.receipt.verdict === "passed" ? (
                      <T>Package saved</T>
                    ) : (
                      <T>Review package saved</T>
                    )}
                  </strong>
                  <p className="select-all break-all font-mono">{props.receipt.path}</p>
                </div>
              )}
              {props.onExport ? (
                <>
                  <Button
                    type="button"
                    disabled={props.exporting}
                    onClick={() => setConfirming(true)}
                  >
                    <FileBoxIcon />
                    {props.exporting
                      ? gt`Exporting…`
                      : strict
                        ? gt`Export files`
                        : gt`Export for review`}
                  </Button>
                  <AlertDialog open={confirming} onOpenChange={setConfirming}>
                    <AlertDialogPopup>
                      <AlertDialogHeader>
                        <AlertDialogTitle>
                          {strict ? gt`Export files` : gt`Export for review`}
                        </AlertDialogTitle>
                        <AlertDialogDescription>
                          <T>
                            This runs the design’s Python code on the connected machine and writes a
                            new folder. Continue only if you trust the code.
                          </T>
                        </AlertDialogDescription>
                        <div className="break-all rounded-md border p-3 font-mono text-xs">
                          {props.workspaceRoot}
                          <br />
                          {props.folder}
                        </div>
                      </AlertDialogHeader>
                      <AlertDialogFooter>
                        <AlertDialogClose render={<Button variant="outline" />}>
                          <T>Cancel</T>
                        </AlertDialogClose>
                        <Button
                          type="button"
                          disabled={props.exporting}
                          onClick={() => {
                            setConfirming(false);
                            props.onExport?.(strict ? "strict" : "review");
                          }}
                        >
                          <T>Run and export</T>
                        </Button>
                      </AlertDialogFooter>
                    </AlertDialogPopup>
                  </AlertDialog>
                </>
              ) : (
                <p className="text-muted-foreground">
                  <T>
                    Direct export requires a verified revision and permission to run code and write
                    files.
                  </T>
                </p>
              )}
            </>
          )}
          <Button
            variant={failed ? "default" : "outline"}
            type="button"
            size="sm"
            onClick={() =>
              onAsk(
                failed
                  ? gt`Fix the failed design checks and rerun them without changing the requirements.`
                  : strict
                    ? gt`Rebuild this design and export it to a new folder with tcad export --require-pass. Show me the output path.`
                    : gt`Use tcad export to create a review package in a new folder. Show me the path and unresolved checks.`,
              )
            }
          >
            {failed ? (
              <T>Draft fix request</T>
            ) : strict ? (
              <T>Draft export request</T>
            ) : (
              <T>Draft review request</T>
            )}
          </Button>
        </>
      )}
    </section>
  );
}
