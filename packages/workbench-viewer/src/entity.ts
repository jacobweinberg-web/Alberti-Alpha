export type Point = readonly [number, number, number];

/** A face record as the engine writes it into each glTF node's `extras`. */
export interface FaceEntity {
  readonly id: string;
  readonly subsystem: string;
  readonly tag: string | null;
  /** False for an untagged face: its ID holds only until the face moves or changes. */
  readonly stable: boolean;
  readonly geomType: string;
  readonly areaMm2: number;
  readonly diameterMm: number | null;
  /** The face's centre in its piece's own frame, the spot a piece put on it rests on. */
  readonly centerMm: Point | null;
  readonly source: { readonly file: string; readonly line: number } | null;
}

export type Selection =
  | { readonly kind: "face"; readonly entity: FaceEntity }
  | { readonly kind: "subsystem"; readonly subsystem: string };

export type Granularity = Selection["kind"];

const isRecord = (value: unknown): value is Record<string, unknown> =>
  typeof value === "object" && value !== null;

const isPoint = (value: unknown): value is Point =>
  Array.isArray(value) && value.length === 3 && value.every((part) => typeof part === "number");

/** A click this near a face's centre, as a share of the face's size, means the centre. */
const CENTRE_SNAP = 0.15;

/**
 * How far a clicked point on a face is from the face's centre, in millimetres in the piece's own
 * frame, or null when the click means the centre itself. People aim for the middle and miss by a
 * little, so a near miss counts as the middle.
 */
export function offsetFromCentre(entity: FaceEntity, pointMm: Point): Point | null {
  const centre = entity.centerMm;
  if (centre === null) return null;
  const offset = pointMm.map((value, axis) => value - (centre[axis] ?? 0));
  if (Math.hypot(...offset) <= CENTRE_SNAP * Math.sqrt(entity.areaMm2)) return null;
  const [x = 0, y = 0, z = 0] = offset.map((value) => Math.round(value * 10) / 10 + 0);
  return [x, y, z];
}

export function readFaceEntity(extras: unknown): FaceEntity | null {
  if (!isRecord(extras)) return null;
  const { id, subsystem, tag, stable, geom_type, area_mm2, diameter_mm, center_mm, source } =
    extras;
  if (typeof id !== "string" || typeof subsystem !== "string") return null;
  return {
    id,
    subsystem,
    tag: typeof tag === "string" ? tag : null,
    stable: stable === true,
    geomType: typeof geom_type === "string" ? geom_type : "UNKNOWN",
    areaMm2: typeof area_mm2 === "number" ? area_mm2 : 0,
    diameterMm: typeof diameter_mm === "number" ? diameter_mm : null,
    centerMm: isPoint(center_mm) ? center_mm : null,
    source:
      isRecord(source) && typeof source.file === "string" && typeof source.line === "number"
        ? { file: source.file, line: source.line }
        : null,
  };
}

export const selectionId = (selection: Selection): string =>
  selection.kind === "face" ? selection.entity.id : selection.subsystem;
