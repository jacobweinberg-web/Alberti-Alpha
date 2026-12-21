import plate from "../../../../../workbench/assets/alberti-workshop.svg";

// One tooth passes the mesh every half second on both wheels.
function GearPair({ running }: { running: boolean }) {
  const animationPlayState = running ? "running" : "paused";
  return (
    <>
      <g transform="translate(880 256)">
        <g
          className="origin-top-left motion-safe:animate-spin"
          style={{ animationDuration: "18s", animationPlayState }}
        >
          <use href={`${plate}#driver`} />
        </g>
      </g>
      <g transform="translate(1093 157)">
        <g
          className="origin-top-left motion-safe:animate-spin"
          style={{ animationDuration: "10s", animationDirection: "reverse", animationPlayState }}
        >
          <use href={`${plate}#pinion`} />
        </g>
      </g>
    </>
  );
}

export function WorkshopGears() {
  return (
    <svg aria-hidden viewBox="0 0 510 360" fill="none" className="h-5 w-7 shrink-0">
      <g transform="translate(-710 -68)">
        <GearPair running />
      </g>
    </svg>
  );
}

/** The right half of the repository frontispiece is the drafting plate. */
export function WorkshopPlate({ running }: { running?: boolean }) {
  return (
    <div
      aria-hidden
      className="pointer-events-none relative aspect-[5/4] w-full overflow-hidden select-none [mask-image:radial-gradient(ellipse,black_54%,transparent_73%)]"
    >
      {running === undefined ? (
        <img
          alt=""
          src={plate}
          className="absolute inset-y-0 right-0 h-full w-auto max-w-none invert hue-rotate-180 dark:filter-none"
        />
      ) : (
        <svg
          viewBox="0 0 600 480"
          fill="none"
          className="w-full invert hue-rotate-180 dark:filter-none"
        >
          <g transform="translate(-640 0)">
            <use href={`${plate}#drafting-sheet`} />
            <GearPair running={running} />
            <use href={`${plate}#instruments`} />
          </g>
        </svg>
      )}
    </div>
  );
}
