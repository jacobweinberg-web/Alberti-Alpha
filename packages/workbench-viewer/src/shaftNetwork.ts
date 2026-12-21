import type { GearTrain } from "./gearTrain.ts";

type Endpoints = {
  readonly source: string;
  readonly target: string;
  readonly driver: string;
  readonly driven: string;
};
type Teeth = { readonly driver_teeth: number; readonly driven_teeth: number };
export type ShaftEdge = Endpoints &
  (
    | (Teeth & { readonly kind: "gear"; readonly module_mm: number })
    | (Teeth & { readonly kind: "chain"; readonly pitch_mm: number; readonly path_piece?: string })
    | {
        readonly kind: "belt";
        readonly path_piece?: string;
        readonly driver_diameter_mm: number;
        readonly driven_diameter_mm: number;
      }
  );
export interface EdgeReading {
  /** Positive power travels from source to target. */
  readonly inputW: number;
  readonly outputW: number;
  readonly lossW: number;
}

const positive = (x: unknown): x is number => typeof x === "number" && x > 0 && Number.isFinite(x);
const id = (x: unknown): x is string => typeof x === "string" && /^[a-z][a-z0-9_]*$/.test(x);
function edge(x: unknown): x is ShaftEdge {
  if (!x || typeof x !== "object" || Array.isArray(x)) return false;
  const e = x as Record<string, unknown>;
  if (![e.source, e.target, e.driver, e.driven].every(id)) return false;
  const path = Object.hasOwn(e, "path_piece");
  if (path && (!id(e.path_piece) || e.kind === "gear")) return false;
  const size = Object.keys(e).length - Number(path);
  if (e.kind === "belt")
    return (
      size === 7 &&
      [e.driver_diameter_mm, e.driven_diameter_mm].every((v) => positive(v) && v <= 2000)
    );
  if (
    size !== 8 ||
    ![e.driver_teeth, e.driven_teeth].every(
      (v) => positive(v) && Number.isInteger(v) && v >= (e.kind === "gear" ? 18 : 8) && v <= 120,
    )
  )
    return false;
  return e.kind === "gear"
    ? positive(e.module_mm) && e.module_mm >= 0.5 && e.module_mm <= 5
    : e.kind === "chain" && positive(e.pitch_mm) && e.pitch_mm >= 1 && e.pitch_mm <= 50;
}

export interface PowerNode {
  readonly shaft: GearTrain["shafts"][number];
  readonly parent: number;
  readonly inertia: number;
  readonly gain: number;
}

export function isNetworkEdges(edges: unknown): edges is readonly ShaftEdge[] {
  return Array.isArray(edges) && edges.length >= 1 && edges.length <= 63 && edges.every(edge);
}

/** Validate the exported graph independently of CAD. Parent indices always
 * precede their children, regardless of the order of the input records. */
export function networkLayout(train: GearTrain): PowerNode[] | null {
  const { shafts, efficiency, edges } = train;
  if (
    shafts.length < 2 ||
    shafts.length > 64 ||
    !isNetworkEdges(edges) ||
    edges.length !== shafts.length - 1
  )
    return null;
  const byId = new Map(shafts.map((s) => [s.id, s]));
  const pieces = shafts.flatMap((s) => s.pieces);
  for (const e of edges) if (e.kind !== "gear" && e.path_piece) pieces.push(e.path_piece);
  if (
    byId.size !== shafts.length ||
    new Set(pieces).size !== pieces.length ||
    !pieces.every(id) ||
    shafts.some(
      (s) =>
        !id(s.id) ||
        !s.pieces.length ||
        s.carrier_ratio !== undefined ||
        !positive(s.inertia_kg_m2) ||
        !positive(s.inertia_kg_m2 * s.ratio ** 2),
    )
  )
    return null;
  const root = shafts[0]!;
  const nodes: PowerNode[] = [{ shaft: root, parent: -1, inertia: root.inertia_kg_m2, gain: 1 }];
  const seen = new Set([root.id]);
  for (let parent = 0; parent < nodes.length; parent++) {
    const { shaft: from, gain } = nodes[parent]!;
    const children = edges
      .filter((e) => e.source === from.id)
      .sort((a, b) => (a.target < b.target ? -1 : 1));
    for (const e of children) {
      const to = byId.get(e.target);
      if (
        !to ||
        seen.has(e.target) ||
        !from.pieces.includes(e.driver) ||
        !to.pieces.includes(e.driven)
      )
        return null;
      const d = Math.hypot(
        from.center_mm[0] - to.center_mm[0],
        from.center_mm[1] - to.center_mm[1],
      );
      const factor =
        e.kind === "belt"
          ? e.driver_diameter_mm / e.driven_diameter_mm
          : ((e.kind === "gear" ? -1 : 1) * e.driver_teeth) / e.driven_teeth;
      const spacing =
        e.kind === "gear"
          ? (e.module_mm * (e.driver_teeth + e.driven_teeth)) / 2
          : e.kind === "belt"
            ? (e.driver_diameter_mm + e.driven_diameter_mm) / 2
            : (e.pitch_mm / 2) *
              (1 / Math.sin(Math.PI / e.driver_teeth) + 1 / Math.sin(Math.PI / e.driven_teeth));
      const ratio = from.ratio * factor;
      if (
        !positive(d) ||
        !positive(Math.abs(ratio)) ||
        Math.abs(to.ratio / ratio - 1) > 1e-12 ||
        (e.kind === "gear" ? Math.abs(d - spacing) > 1e-4 : d <= spacing) ||
        !positive(gain * efficiency) ||
        !positive(ratio ** 2 / (gain * efficiency))
      )
        return null;
      nodes.push({
        shaft: to,
        parent,
        inertia: to.inertia_kg_m2 * to.ratio ** 2,
        gain: gain * efficiency,
      });
      seen.add(to.id);
    }
  }
  return nodes.length === shafts.length ? nodes : null;
}

/** Subtree demand in input coordinates is M*a + L. Only its net power
 * crosses the incoming edge, so a returning sibling can supply a local load. */
export function solveFlow(
  nodes: readonly PowerNode[],
  loads: ReadonlyMap<string, { m: number; L: number }>,
  eta: number,
  torque: number,
  stall: number,
  atRest: boolean,
  jammed: boolean,
  stallMargin: number,
) {
  const flow = nodes.map(({ shaft, parent, inertia }) => {
    const load = loads.get(shaft.id);
    const m = inertia + (load?.m ?? 0);
    const l = load?.L ?? 0;
    return { id: shaft.id, parent, m, l, M: m, L: l, h: parent < 0 ? 1 : 1 / eta };
  });
  for (;;) {
    for (let i = flow.length - 1; i > 0; i--) {
      const p = flow[i]!;
      const up = flow[p.parent]!;
      up.M += p.h * p.M;
      up.L += p.h * p.L;
    }
    const { M: A, L: B } = flow[0]!;
    const blocked = jammed || (atRest && B >= stall * (1 - stallMargin));
    const a = blocked ? 0 : (torque - B) / A;
    // Start forward. Correct the deepest negative demand first. The return
    // factor lowers acceleration, but it can change the sign of its ancestors.
    const error = (16 * Number.EPSILON * (stall + B)) / A;
    const back = flow.findLast((p) => p.h > 1 && -p.M * (a + error) > p.L);
    if (!back) return { flow, A, B, a, blocked };
    back.h = eta;
    for (const p of flow) {
      p.M = p.m;
      p.L = p.l;
    }
  }
}
