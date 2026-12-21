/** How a piece gets made and what is at stake if it breaks, as the engine writes it on the piece. */
export interface PieceMaking {
  /** Printed, bought ready-made, or made in a workshop. Null when the design does not say. */
  readonly made: "print" | "buy" | "workshop" | null;
  /** 1 prints as is, 2 needs some support, 3 a lot, 4 needs a workshop, 5 too big to print. Null when bought or unknown. */
  readonly printing: number | null;
  /** In plain words, such as "prints on its side with no supports". */
  readonly how: string | null;
  /** How badly someone could be hurt if it breaks, 1 to 10. Never a safety approval. */
  readonly risk: number | null;
  readonly riskWhy: string | null;
}

const isRecord = (value: unknown): value is Record<string, unknown> =>
  typeof value === "object" && value !== null;
const whole = (value: unknown, low: number, high: number): number | null =>
  typeof value === "number" && Number.isInteger(value) && value >= low && value <= high
    ? value
    : null;
const text = (value: unknown): string | null =>
  typeof value === "string" && value.trim() !== "" ? value : null;

export function readMaking(extras: unknown): PieceMaking | null {
  if (!isRecord(extras) || !isRecord(extras.making)) return null;
  const { made, printing, how, risk, risk_why: riskWhy } = extras.making;
  return {
    made: made === "print" || made === "buy" || made === "workshop" ? made : null,
    printing: whole(printing, 1, 5),
    how: text(how),
    risk: whole(risk, 1, 10),
    riskWhy: text(riskWhy),
  };
}
