import type { GearTrain, GearState } from "@t3tools/workbench-viewer";
import { T, useGT } from "gt-react";
import { ArrowUpRightIcon, CircleCheckIcon, CircleDashedIcon, CircleXIcon } from "lucide-react";
import { useState } from "react";
import { Button } from "../ui/button";
import type { DesignBrief } from "./designFolders";

type Simulation = NonNullable<DesignBrief["simulations"]>[number];

function display(value: number) {
  return Number(value.toPrecision(5)).toString();
}

function RiseTimeline({ run }: { run: Simulation }) {
  const gt = useGT();
  const [rate, setRate] = useState<number>();
  const [index, setIndex] = useState<number>();
  const trials = run.trials.filter((trial) => trial.timeline);
  const selected = trials.find((trial) => trial.hz === rate) ?? trials[0];
  if (!selected?.timeline || selected.hz <= 0) return null;
  const { rise_samples_mm: points, deadline_step: deadline } = selected.timeline;
  const end = points.at(-1)?.[0];
  if (!end || deadline <= 0 || deadline > end) return null;
  const hold = deadline < end;
  const target = selected.metrics.find((m) => m.key === (hold ? "min_hold_mm" : "peak_mm"));
  if (!target) return null;
  const heights = points.map(([, height]) => height);
  const low = Math.min(0, target.limit, ...heights);
  const high = Math.max(0, target.limit, ...heights);
  const x = (step: number) => 3 + (step / end) * 274;
  const y = (mm: number) => 93 - ((mm - low) / (high - low || 1)) * 86;
  const cursor =
    index ?? points.findIndex(([step, mm]) => (!hold || step >= deadline) && mm === target.value);
  const point = points[cursor] ?? points[0];
  if (!point) return null;
  const [step, mm] = point;
  const label = gt`Sampled rise`;
  const reading = `${display(mm)} mm · ${display(step / selected.hz)} s`;
  return (
    <div className="space-y-1 rounded-md bg-muted/50 p-2 tabular-nums">
      <div className="flex flex-wrap items-center justify-between gap-1">
        <span className="font-medium">{label}</span>
        <div className="flex gap-1">
          {trials.map((trial) => (
            <Button
              key={trial.hz}
              size="micro"
              variant={trial === selected ? "secondary" : "ghost"}
              aria-pressed={trial === selected}
              onClick={() => {
                setRate(trial.hz);
                setIndex(undefined);
              }}
            >
              {gt`${{ rate: trial.hz }} Hz`}
            </Button>
          ))}
        </div>
      </div>
      <svg aria-hidden="true" className="w-full text-primary" viewBox="0 0 280 100">
        {hold && (
          <rect
            x={x(deadline)}
            width={x(end) - x(deadline)}
            height="100"
            fill="currentColor"
            opacity=".08"
          />
        )}
        <path d={`M3 ${y(0)}H277`} className="stroke-muted-foreground/40" />
        <path
          d={`M${x(hold ? deadline : 0)} ${y(target.limit)}H277`}
          className="stroke-muted-foreground"
          strokeDasharray="4 3"
        />
        <polyline
          points={points.map(([tick, height]) => `${x(tick)},${y(height)}`).join(" ")}
          fill="none"
          stroke="currentColor"
          strokeWidth="2"
          strokeLinejoin="round"
        />
        <path d={`M${x(step)} 0V100`} stroke="currentColor" opacity=".5" />
        <circle cx={x(step)} cy={y(mm)} r="3" fill="currentColor" />
      </svg>
      <div className="flex flex-wrap items-center justify-between gap-1">
        <span className="text-muted-foreground">
          <T>Target</T> {display(target.limit)} mm
        </span>
        <output className="font-medium text-primary">{reading}</output>
      </div>
      <input
        className="block w-full cursor-pointer accent-primary"
        type="range"
        aria-label={label}
        aria-valuetext={reading}
        min={0}
        max={end}
        value={step}
        onChange={(event) => {
          const tick = event.currentTarget.valueAsNumber;
          const closest = points.reduce((best, sample) =>
            Math.abs(sample[0] - tick) < Math.abs(best[0] - tick) ? sample : best,
          );
          setIndex(points.indexOf(closest));
        }}
        onKeyDown={(event) => {
          const forward = event.key === "ArrowRight" || event.key === "ArrowUp";
          if (!forward && event.key !== "ArrowLeft" && event.key !== "ArrowDown") return;
          event.preventDefault();
          setIndex(
            Math.min(points.length - 1, Math.max(0, points.indexOf(point) + (forward ? 1 : -1))),
          );
        }}
      />
      <div className="flex justify-between text-muted-foreground">
        <span>0 s</span>
        {hold && (
          <span>
            <T>Hold starts</T> {display(deadline / selected.hz)} s
          </span>
        )}
        <span>{display(end / selected.hz)} s</span>
      </div>
    </div>
  );
}

function TrialResults({ run }: { run: Simulation }) {
  const gt = useGT();
  const fields = new Map([
    ["mass_g", [gt`Payload`, "g", "≥"]],
    ["peak_mm", [gt`Peak lift`, "mm", "≥"]],
    ["min_hold_mm", [gt`Minimum hold height`, "mm", "≥"]],
    ["max_tilt_deg", [gt`Payload tilt`, "°"]],
    ["max_base_tilt_deg", [gt`Base tilt`, "°"]],
    ["max_lateral_mm", [gt`Lateral travel`, "mm"]],
    ["max_base_slip_mm", [gt`Base slip`, "mm"]],
    ["max_rotation_deg", [gt`Payload rotation`, "°"]],
    ["max_base_rotation_deg", [gt`Base rotation`, "°"]],
    ["max_hold_speed_mm_s", [gt`Hold speed`, "mm/s"]],
    ["max_hold_spin_deg_s", [gt`Hold spin`, "°/s"]],
    ["max_support_slip_mm", [gt`Support slip`, "mm"]],
    ["require_contact", [gt`Unsupported steps`, ""]],
  ]);
  const status = {
    pass: { label: gt`Passed`, color: "text-success", icon: CircleCheckIcon },
    fail: { label: gt`Failed`, color: "text-destructive", icon: CircleXIcon },
    not_checked: {
      label: gt`Incomplete`,
      color: "text-warning-foreground",
      icon: CircleDashedIcon,
    },
  };
  const { icon: Icon, label, color } = status[run.status];
  const first = run.trials[0];
  return (
    <section className="space-y-2 rounded-lg border bg-background p-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <span className="text-muted-foreground font-mono">{run.id}</span>
        <span className={`inline-flex items-center gap-1 font-medium ${color}`}>
          <Icon className="size-3.5" />
          {label}
        </span>
      </div>
      <h4 className="font-medium leading-relaxed">{run.statement}</h4>
      <RiseTimeline run={run} />
      {first && (
        <div className="overflow-x-auto">
          <table className="w-full text-right tabular-nums">
            <thead className="text-muted-foreground">
              <tr>
                <th scope="col" className="py-1 text-left font-normal">
                  <T>Target</T>
                </th>
                {run.trials.map((trial) => (
                  <th key={trial.hz} scope="col" className="whitespace-nowrap pl-2 font-normal">
                    {gt`${{ rate: trial.hz }} Hz`}
                  </th>
                ))}
              </tr>
            </thead>
            <tbody className="divide-y">
              {first.metrics.map((metric) => {
                const [name, unit, operator = "≤"] = fields.get(metric.key) ?? [metric.key, ""];
                return (
                  <tr key={metric.key}>
                    <th scope="row" className="py-1.5 text-left font-normal">
                      {name}
                      <div className="text-muted-foreground">
                        {operator} {display(metric.limit)} {unit}
                      </div>
                    </th>
                    {run.trials.map((trial) => {
                      const reading = trial.metrics.find((m) => m.key === metric.key);
                      return (
                        <td key={trial.hz} className="whitespace-nowrap pl-2">
                          {reading ? (
                            <span
                              className={reading.passed ? "" : "font-semibold text-destructive"}
                            >
                              {!reading.passed && <CircleXIcon className="mr-1 inline size-3" />}
                              {display(reading.value)}
                              <span className="sr-only">
                                {reading.passed ? status.pass.label : status.fail.label}
                              </span>
                            </span>
                          ) : (
                            "…"
                          )}
                        </td>
                      );
                    })}
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>
      )}
      {run.status !== "pass" && <p className="text-muted-foreground">{run.detail}</p>}
      {(run.assumptions.length > 0 || run.status === "pass") && (
        <details>
          <summary className="cursor-pointer text-muted-foreground hover:text-foreground">
            <T>Evidence and assumptions</T>
          </summary>
          {run.status === "pass" && <p className="pt-2">{run.detail}</p>}
          {run.assumptions.map((line) => (
            <p key={line} className="pt-2 text-muted-foreground">
              {line}
            </p>
          ))}
        </details>
      )}
    </section>
  );
}

function gearRow([name, value, unit, upper]: readonly [
  string,
  number | string | undefined,
  string,
  number?,
]) {
  return (
    <div className="flex flex-wrap justify-between gap-2" key={name}>
      <dt className="text-muted-foreground">{name}</dt>
      <dd>
        {typeof value === "number" ? display(value) : (value ?? "–")}
        {upper !== undefined && value !== upper && ` … ${display(upper)}`} {unit}
      </dd>
    </div>
  );
}

function damagePercent(damage: number) {
  const percent = display(damage * 100);
  return damage < 1 && percent === "100" ? "<100" : percent;
}

function ShaftReadings({ shaft }: { shaft: NonNullable<GearState["shaft"]> }) {
  const gt = useGT();
  return (
    <>
      {gearRow([gt`Transmitted torque`, shaft.torqueNmm, "N mm"])}
      {gearRow([
        shaft.broken ? gt`Twist at break` : gt`Shaft twist`,
        (shaft.twistRad * 180) / Math.PI,
        "°",
      ])}
      {gearRow([
        shaft.broken ? gt`Shear stress at break` : gt`Shear stress`,
        shaft.stressMpa,
        "MPa",
      ])}
      {shaft.peakStressMpa !== undefined &&
        gearRow([gt`Peak shear stress`, shaft.peakStressMpa, "MPa"])}
      {gearRow([gt`Shear limit`, shaft.failureStressMpa, "MPa"])}
      {gearRow([
        shaft.broken ? gt`Energy at break` : gt`Stored energy`,
        shaft.broken ? shaft.fractureJ : shaft.storedJ,
        "J",
      ])}
      {shaft.dampingLossJ !== undefined && gearRow([gt`Damping loss`, shaft.dampingLossJ, "J"])}
      {shaft.cycles !== undefined && gearRow([gt`Load cycles`, String(shaft.cycles), ""])}
      {shaft.damage !== undefined &&
        gearRow([gt`Fatigue damage (Miner)`, damagePercent(shaft.damage), "%"])}
    </>
  );
}

export function travelNeedsReset(control: GearState["travelControl"]) {
  return (
    control?.status === "no_progress" ||
    control?.status === "feedback_lost" ||
    control?.status === "lost_hold" ||
    control?.status === "drive_off" ||
    control?.status === "stopped"
  );
}

function TravelReadings({ control }: { control: NonNullable<GearState["travelControl"]> }) {
  const gt = useGT();
  const { joint, positionMm, targetMm, cutoff } = control;
  const label = {
    idle: gt`Idle`,
    running: gt`Motor on`,
    arrived: gt`Target reached · motor off`,
    no_progress: gt`No progress · motor off`,
    feedback_lost: gt`Position feedback lost · motor off`,
    lost_hold: gt`Moved off target · motor off`,
    drive_off: gt`Drive unavailable`,
    stopped: gt`Motor off`,
  }[control.status];
  return (
    <div className="mb-2 space-y-1 border-b pb-2">
      <h4
        aria-live="polite"
        className={
          travelNeedsReset(control) ? "font-medium text-warning-foreground" : "font-medium"
        }
      >
        {label}
      </h4>
      <div className="flex flex-wrap justify-between gap-x-2">
        <span>{joint}</span>
        {targetMm !== null && (
          <span>
            <T>Target</T> {display(targetMm)} mm
          </span>
        )}
      </div>
      <dl className="space-y-1">
        {gearRow([gt`Last position reading`, positionMm ?? undefined, "mm"])}
        {cutoff && gearRow([gt`Input torque at cutoff`, cutoff.inputTorqueNmm, "N mm"])}
        {cutoff?.pieces && gearRow([gt`Contact at cutoff`, cutoff.pieces.join(" × "), ""])}
      </dl>
    </div>
  );
}

function GearReadings({ train, state }: { train: GearTrain; state: GearState | null }) {
  const gt = useGT();
  const shaft = state?.shaft;
  const control = state?.travelControl;
  const cutoffPair = control?.cutoff?.pieces;
  let status = null;
  if (state?.motor?.shutdown) status = gt`Thermal shutdown`;
  else if (state && !shaft?.broken && !control) {
    if (state.stalled) status = gt`Stalled`;
    else if (!state.spans) status = state.engaged ? gt`Engaged` : gt`Taking up backlash`;
  }
  const rows = [
    ...(shaft ? train.shafts.slice(1) : train.shafts).map(
      (s) => [train.edges ? s.id : s.pieces.join(" + "), state?.shaftRpm.get(s.id), "rpm"] as const,
    ),
    ...(shaft ? [] : [[gt`Input torque`, state?.inputTorqueNmm, "N mm"] as const]),
    ...(train.kind === "lead_screw" && train.coupling
      ? [
          [
            gt`Axial drive force`,
            state ? state.outputTorqueNmm / (1000 * train.coupling.travel_per_rad) : undefined,
            "N",
          ] as const,
        ]
      : train.branches
        ? []
        : [[gt`Output torque`, state?.outputTorqueNmm, "N mm"] as const]),
    ...(train.coupling
      ? [
          [
            train.coupling.joint,
            state?.jointPosition,
            state ? (state.jointKind === "slide" ? "mm" : "°") : "",
          ] as const,
          [
            gt`Speed`,
            state?.jointRate,
            state ? (state.jointKind === "slide" ? "mm/s" : "°/s") : "",
          ] as const,
        ]
      : train.branches
        ? []
        : [[gt`Output load`, train.load_n_mm, "N mm"] as const]),
    ...(train.edges ? [] : [[gt`Efficiency`, train.efficiency * 100, "%"] as const]),
    ...(train.kind === "lead_screw" && train.coupling
      ? [
          [
            gt`Backlash`,
            ((train.backlash_deg * Math.PI) / 180) * Math.abs(train.coupling.travel_per_rad) * 1000,
            "mm",
          ] as const,
        ]
      : [[gt`Backlash`, train.backlash_deg, "°"] as const]),
    [gt`Power loss`, state?.lossW, "W"],
  ] as const;
  return (
    <section className="rounded-lg border bg-background p-3 tabular-nums">
      {control && <TravelReadings control={control} />}
      {shaft?.broken && (
        <h4 className="mb-2 font-medium text-destructive">
          {shaft.failureMode === "fatigue"
            ? gt`Input shaft broke from fatigue`
            : gt`Input shaft broke under overload`}
          {shaft.brokenAtS !== undefined && ` · ${display(shaft.brokenAtS)} s`}
        </h4>
      )}
      {status && <h4 className="mb-2 font-medium">{status}</h4>}
      {state && shaft && (
        <dl className="mb-2 space-y-1 border-b pb-2">
          {gearRow([gt`Motor speed`, shaft.motorRpm, "rpm"])}
          {gearRow([gt`Driven shaft speed`, state.inputRpm, "rpm"])}
          {gearRow([gt`Motor torque`, state.inputTorqueNmm, "N mm"])}
          <ShaftReadings shaft={shaft} />
        </dl>
      )}
      <dl className="space-y-1">{rows.map(gearRow)}</dl>
      {state?.reaction && (
        <div className="mt-2 space-y-1 border-t pt-2">
          {state.reaction.pieces &&
            !state.reaction.pieces.every((id) => cutoffPair?.includes(id)) && (
              <p className="font-medium">{state.reaction.pieces.join(" × ")}</p>
            )}
          <dl>
            {gearRow([gt`Reaction at input`, state.reaction.minNmm, "N mm", state.reaction.maxNmm])}
          </dl>
        </div>
      )}
      {state?.motor && (
        <dl className="mt-2 space-y-1 border-t pt-2">
          {gearRow([gt`Motor temperature`, state.motor.temperatureC, "°C"])}
          {gearRow([gt`Motor current`, state.motor.currentA, "A"])}
          {gearRow([gt`Winding loss`, state.motor.lossW, "W"])}
        </dl>
      )}
      {train.edges?.map((edge) => {
        const flow = state?.flows?.get(edge.target);
        const span = state?.spans?.get(edge.target);
        const isolated = span ? !span.connected : state?.disconnected?.has(edge.target);
        return (
          <div key={edge.target} className="mt-2 space-y-1 border-t pt-2">
            <h5 className="flex flex-wrap justify-between gap-x-2 font-medium">
              <span>
                {edge.source} → {edge.target}
              </span>
              {span?.broken ? (
                <span className="text-destructive">
                  {span.failureMode === "fatigue"
                    ? gt`Shaft broke from fatigue`
                    : span.failureMode === "overload"
                      ? gt`Shaft broke under overload`
                      : gt`Broken shaft`}
                  {span.brokenAtS !== undefined && ` · ${display(span.brokenAtS)} s`}
                </span>
              ) : isolated ? (
                <span className="text-warning-foreground">{gt`Isolated from motor`}</span>
              ) : span ? (
                <span className="text-success">{gt`Connected to motor`}</span>
              ) : null}
            </h5>
            <dl className="space-y-1">
              {gearRow([edge.driver, flow?.inputW, "W"])}
              {gearRow([edge.driven, flow?.outputW, "W"])}
              {gearRow([gt`Efficiency`, train.efficiency * 100, "%"])}
              {span && (
                <>
                  {gearRow([gt`Driven wheel speed`, span.motorRpm, "rpm"])}
                  <ShaftReadings shaft={span} />
                </>
              )}
            </dl>
          </div>
        );
      })}
      {train.branches?.map((branch) => {
        const reading = state?.branches?.get(branch.shaft);
        const engaged = reading?.engaged ?? branch.engaged;
        const jammed = reading?.jammed ?? branch.jammed;
        return (
          <div key={branch.piece} className="mt-2 space-y-1 border-t pt-2">
            <h5 className="flex justify-between gap-2 font-medium">
              <span className="break-all">
                {train.edges ? `${branch.shaft} · ${branch.piece}` : branch.piece}
              </span>
              <span>
                {engaged ? gt`Engaged` : gt`Off`}
                {jammed && ` · ${gt`Locked`}`}
              </span>
            </h5>
            <dl className="space-y-1">
              {gearRow([gt`Speed`, reading?.rpm, "rpm"])}
              {gearRow([gt`Output torque`, reading?.torqueNmm, "N mm"])}
              {gearRow([gt`Output load`, reading?.loadNmm ?? branch.load_n_mm, "N mm"])}
            </dl>
          </div>
        );
      })}
    </section>
  );
}

export function SimulationInspector({
  train,
  state = null,
  brief,
  onAsk,
}: {
  train?: GearTrain | null;
  state?: GearState | null;
  brief: DesignBrief | null;
  onAsk: (text: string) => void;
}) {
  const gt = useGT();
  const runs = brief?.simulations ?? [];
  const ordered = (["fail", "not_checked", "pass"] as const).flatMap((status) =>
    runs.filter((run) => run.status === status),
  );
  const checks = (brief?.results ?? [])
    .filter((r) => r.group === "gears")
    .sort((a, b) => Number(b.status === "fail") - Number(a.status === "fail"));
  const failing = checks[0]?.status === "fail" || ordered[0]?.status === "fail";
  const ask = failing
    ? gt`Diagnose the failed simulation. Keep the targets unchanged, propose a fix and rerun the checks.`
    : gt`Review the simulation requirements and missing evidence for this design. Run the applicable checks without changing the targets.`;
  return (
    <div className="min-h-0 space-y-3 overflow-y-auto p-3 text-xs [overflow-wrap:anywhere]">
      <div>
        <h3 className="text-sm font-semibold">
          <T>Simulation results</T>
        </h3>
        <p className="mt-1 text-muted-foreground">
          <T>Results come from the last build. Playback is a preview.</T>
        </p>
      </div>
      {train && <GearReadings train={train} state={state} />}
      {checks.length > 0 && (
        <div className="space-y-2">
          {checks.map((check) => {
            const Icon =
              check.status === "pass"
                ? CircleCheckIcon
                : check.status === "fail"
                  ? CircleXIcon
                  : CircleDashedIcon;
            return (
              <details key={check.label} open={check.status === "fail"}>
                <summary className="cursor-pointer">
                  <Icon
                    className={`inline size-3.5 ${check.status === "fail" ? "text-destructive" : check.status === "pass" ? "text-success" : "text-warning-foreground"}`}
                    aria-label={
                      check.status === "pass"
                        ? gt`Passed`
                        : check.status === "fail"
                          ? gt`Failed`
                          : gt`Incomplete`
                    }
                  />{" "}
                  {check.label}
                </summary>
                <p className="mt-1 text-muted-foreground">{check.detail}</p>
              </details>
            );
          })}
        </div>
      )}
      {!brief ? (
        <p>
          <T>Rebuild to check the current design.</T>
        </p>
      ) : ordered.length ? (
        ordered.map((run) => <TrialResults key={run.id} run={run} />)
      ) : checks.length || train ? null : (
        <p className="rounded-lg border p-3">
          <T>No scored motion trials in this build.</T>
        </p>
      )}
      <Button size="sm" onClick={() => onAsk(ask)}>
        {failing ? gt`Ask for a fix` : gt`Ask about checks`}
        <ArrowUpRightIcon />
      </Button>
      {brief && brief.open.length > 0 && (
        <details>
          <summary className="cursor-pointer font-medium text-warning-foreground">
            <T>Open questions</T> ({brief.open.length})
          </summary>
          {Array.from(new Set(brief.open)).map((item) => (
            <p key={item} className="mt-2">
              {item}
            </p>
          ))}
        </details>
      )}
    </div>
  );
}
