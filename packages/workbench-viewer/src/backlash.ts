export const BACKLASH_VERSION = 2;

/** Motor position minus output position in output radians or metres. Start centred. */
export interface Backlash {
  readonly offset: number;
  /** Free shaft motion since the last tick. A loaded flank follows the output instead. */
  readonly free: { readonly from: number; readonly travel: number } | null;
}

export const centered: Backlash = { offset: 0, free: null };

/** Sample flank contact at the start of each tick, without modelling tooth impact or shaft inertia. */
export function takeUp(
  previous: Backlash,
  gap: number,
  at: number,
  request: number,
  unloadedTravel: number,
  hinge: boolean,
): Backlash {
  const half = gap / 2;
  let offset = previous.offset;
  if (previous.free) {
    const change = at - previous.free.from;
    const output = hinge ? Math.atan2(Math.sin(change), Math.cos(change)) : change;
    offset = Math.max(-half, Math.min(half, offset + previous.free.travel - output));
  }
  // A descending load can still be supported by positive torque.
  const direction = Math.sign(request);
  const engaged = direction * offset >= half;
  return { offset, free: engaged ? null : { from: at, travel: direction * unloadedTravel } };
}
