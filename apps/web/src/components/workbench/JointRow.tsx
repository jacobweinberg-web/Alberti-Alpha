import type { Joint } from "@t3tools/workbench-viewer";
import { T, Var } from "gt-react";
import { type CSSProperties, useState } from "react";

import { Button } from "../ui/button";

/** The filled part of a `settings-slider`, for a value given as a share of its range. */
export const sliderStyle = (share: number) =>
  ({
    "--settings-slider-progress": `${share * 100}%`,
    "--settings-slider-fill-offset": `${0.5 - share}rem`,
  }) as CSSProperties;

/** One moving part: a slider that poses it anywhere in its range. Play moves it by physics. */
export function JointRow(props: {
  readonly joint: Joint;
  readonly move: (id: string, position: number) => void;
  readonly disabled: boolean;
  readonly livePosition?: number | undefined;
}) {
  const { joint, move, disabled } = props;
  const [low, high] = joint.range;
  const span = high - low;
  const [position, setPosition] = useState(0);
  const current = props.livePosition ?? position;
  const at =
    props.livePosition !== undefined && joint.kind === "hinge" && span >= 360
      ? low + ((((current - low) % 360) + 360) % 360)
      : Math.min(high, Math.max(low, current));
  const show = (next: number) => {
    setPosition(next);
    move(joint.id, next);
  };

  return (
    <div className="flex items-center gap-1">
      <label className="flex min-w-0 flex-1 items-center gap-3 text-muted-foreground text-xs">
        <span className="w-24 shrink-0 truncate">
          <T>
            Move <Var>{joint.piece}</Var>
          </T>
        </span>
        <input
          type="range"
          className="settings-slider min-w-0 flex-1"
          min={low}
          max={high}
          step={span / 200}
          value={at}
          disabled={disabled || span <= 0}
          style={sliderStyle(span <= 0 ? 0 : (at - low) / span)}
          onChange={(event) => show(Number(event.currentTarget.value))}
        />
        <span className="w-12 shrink-0 text-right tabular-nums">
          {joint.kind === "hinge" ? `${Math.round(current)}°` : `${Math.round(at)} mm`}
        </span>
      </label>
      <Button
        type="button"
        size="xs"
        variant="ghost"
        disabled={disabled || at === 0}
        onClick={() => show(0)}
      >
        <T context="button: put a moving part of a 3D model back where it started">Reset</T>
      </Button>
    </div>
  );
}
