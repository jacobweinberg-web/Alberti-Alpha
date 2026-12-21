import { expect, it } from "vite-plus/test";

import { mechanisms } from "./mechanisms.ts";

it("resolves linkage motion and retains the unsecured load at the nominal and refined timesteps", async () => {
  const coarse = await mechanisms(120, 8);
  const nominal = await mechanisms(240, 8);
  const refined = await mechanisms(960, 16);
  for (const run of [nominal, refined]) {
    for (const row of run) {
      if (row.reference !== null)
        expect(Math.abs(row.value - row.reference), row.quantity).toBeLessThanOrEqual(
          row.tolerance,
        );
    }
    const elbow = run.find((r) => r.quantity === "elbow_at_1s_rad")!;
    expect(elbow.reference).toBeNull();
    expect(Math.abs(elbow.value)).toBeGreaterThan(0.05);
    expect(run.find((r) => r.quantity === "first_engagement_s")!.value).toBeGreaterThanOrEqual(
      0.05,
    );
    expect(run.find((r) => r.quantity === "steady_speed_m_s")!.value).toBeCloseTo(0.1, 3);
  }
  // The stiff two-axis controller previously missed its endpoint at 120 Hz.
  const tip = coarse.find((r) => r.quantity === "tip_y_m")!;
  expect(Math.abs(tip.value - tip.reference!)).toBeLessThanOrEqual(tip.tolerance);
  const drift = (rows: typeof nominal) =>
    rows.find((r) => r.quantity === "peak_energy_drift_J")!.value;
  expect(drift(refined)).toBeLessThan(drift(nominal));
});
