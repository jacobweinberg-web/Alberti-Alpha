import type { Joint, Selection, ViewerPart } from "@t3tools/workbench-viewer";
import { T, useGT } from "gt-react";
import {
  BoxIcon,
  CheckIcon,
  EyeIcon,
  EyeOffIcon,
  FocusIcon,
  LayersIcon,
  MoveHorizontalIcon,
  RotateCwIcon,
} from "lucide-react";
import { useEffect, useEffectEvent, useState } from "react";
import { Button } from "../ui/button";

function formatMeasure(value: number) {
  return Number(value.toPrecision(5));
}

export function AssemblyInspector({
  parts,
  selection,
  joints,
  onSelect,
  onHiddenChange,
}: {
  readonly parts: readonly ViewerPart[];
  readonly selection: Selection | null;
  readonly joints: readonly Joint[];
  readonly onSelect: (id: string) => void;
  readonly onHiddenChange: (ids: readonly string[]) => void;
}) {
  const gt = useGT();
  // A rebuild produces fresh part objects even when the IDs are unchanged.
  const [hidden, setHidden] = useState<ReadonlySet<ViewerPart>>(() => new Set());
  const changeHidden = (next: readonly ViewerPart[]) => {
    setHidden(new Set(next));
    onHiddenChange(next.map((part) => part.id));
  };
  const restore = useEffectEvent(() => onHiddenChange([]));
  // oxlint-disable-next-line t3code/no-unreasoned-state-sync -- The WebGL viewer outlives the assembly inspector.
  useEffect(() => () => restore(), []);
  const face = selection?.kind === "face" ? selection.entity : null;
  const selectedId = selection?.kind === "subsystem" ? selection.subsystem : face?.subsystem;
  const selected = parts.find((part) => part.id === selectedId);
  const related = selected
    ? joints.filter(
        (joint) =>
          joint.moves.includes(selected.id) ||
          joint.drivenBy === selected.id ||
          joint.via === selected.id,
      )
    : joints;
  return (
    <section className="flex h-full min-h-0 flex-col gap-4 overflow-y-auto px-3 py-3 text-xs [&>*]:shrink-0">
      <div>
        <div className="mb-2 flex min-h-7 flex-wrap items-center gap-2">
          <h3 className="flex items-center gap-2 font-medium text-sm">
            <LayersIcon className="size-4 text-muted-foreground" />
            <T>Parts</T>
            <span className="font-mono text-muted-foreground text-xs">{parts.length}</span>
          </h3>
          {parts.some((part) => hidden.has(part)) && (
            <div className="ml-auto">
              <Button variant="ghost" size="compact" onClick={() => changeHidden([])}>
                <EyeIcon />
                <T>Show all</T>
              </Button>
            </div>
          )}
        </div>
        <div className="max-h-60 overflow-y-auto rounded-lg border">
          {parts.map((part) => {
            const name = part.id.replaceAll("_", " ");
            const isHidden = hidden.has(part);
            const label = isHidden ? gt`Show ${{ name }}` : gt`Hide ${{ name }}`;
            const toggle = () =>
              changeHidden(parts.filter((item) => (item === part ? !isHidden : hidden.has(item))));
            return (
              <div key={part.id} className="flex items-center gap-1 border-b pr-1 last:border-b-0">
                <button
                  type="button"
                  aria-pressed={selected === part}
                  data-hidden={isHidden || undefined}
                  onClick={() => {
                    if (isHidden) toggle();
                    onSelect(part.id);
                  }}
                  className="flex min-w-0 flex-1 items-center gap-2 px-2.5 py-2.5 text-left hover:bg-muted focus-visible:outline-2 focus-visible:-outline-offset-2 focus-visible:outline-ring aria-pressed:bg-primary/10 aria-pressed:text-primary data-hidden:text-muted-foreground"
                >
                  <BoxIcon className="size-3.5 shrink-0" />
                  <span className="min-w-0 flex-1 wrap-anywhere">
                    {name}
                    {part.materialName && (
                      <span className="block text-muted-foreground text-xs">
                        {part.materialName}
                      </span>
                    )}
                  </span>
                  {part.massG !== null && (
                    <span className="tabular-nums">{formatMeasure(part.massG)} g</span>
                  )}
                  {selected === part && <CheckIcon className="size-3.5 shrink-0" />}
                </button>
                <Button
                  size="icon-sm"
                  variant={isHidden ? "secondary" : "ghost-muted"}
                  aria-label={label}
                  title={label}
                  onClick={toggle}
                >
                  {isHidden ? <EyeOffIcon /> : <EyeIcon />}
                </Button>
              </div>
            );
          })}
        </div>
      </div>
      {selected && (
        <div className="flex flex-col gap-2">
          <h3 className="wrap-anywhere font-medium text-sm">{selected.id.replaceAll("_", " ")}</h3>
          {parts.length > 1 && (
            <div>
              <Button
                size="compact"
                variant="outline"
                disabled={parts.every((part) => part === selected || hidden.has(part))}
                onClick={() => changeHidden(parts.filter((part) => part !== selected))}
              >
                <FocusIcon />
                <T>Isolate part</T>
              </Button>
            </div>
          )}
          <dl className="flex flex-col gap-1.5 tabular-nums [&_dt]:text-muted-foreground">
            {selected.sizeMm && (
              <div>
                <dt className="mb-1.5">
                  <T>Approximate part size</T>
                </dt>
                {selected.sizeMm.map((size, index) => {
                  const axis = "XYZ".charAt(index);
                  return (
                    <dd key={axis} className="flex justify-between gap-2">
                      <span className="text-muted-foreground">{axis}</span>
                      <span>{formatMeasure(size)} mm</span>
                    </dd>
                  );
                })}
              </div>
            )}
            {selected.hardwareCount > 0 && (
              <div className="flex justify-between gap-2">
                <dt>
                  <T>Fasteners included in mass</T>
                </dt>
                <dd className="text-right">{selected.hardwareCount}</dd>
              </div>
            )}
            {face?.diameterMm != null && (
              <div className="flex justify-between gap-2">
                <dt>
                  <T>Face diameter</T>
                </dt>
                <dd className="text-right">{formatMeasure(face.diameterMm)} mm</dd>
              </div>
            )}
          </dl>
          {selected.making?.how && (
            <p className="wrap-anywhere text-muted-foreground">{selected.making.how}</p>
          )}
        </div>
      )}
      {related.length > 0 && (
        <div className="border-t pt-3">
          <h3 className="mb-1 font-medium text-sm">
            {selected ? <T>Related joints</T> : <T>Joints</T>}
          </h3>
          {related.map((joint) => {
            const hinge = joint.kind === "hinge";
            const Icon = hinge ? RotateCwIcon : MoveHorizontalIcon;
            return (
              <div key={joint.id} className="flex items-start gap-2 py-2">
                <Icon className="mt-0.5 size-3.5 shrink-0 text-muted-foreground" />
                <div className="min-w-0 wrap-anywhere">
                  <p>{joint.id.replaceAll("_", " ")}</p>
                  <p className="text-muted-foreground tabular-nums">
                    {joint.range.map(formatMeasure).join(" … ")}
                    {hinge ? "°" : " mm"}
                  </p>
                  <p className="text-muted-foreground">{joint.drive ?? joint.hold}</p>
                </div>
              </div>
            );
          })}
        </div>
      )}
    </section>
  );
}
