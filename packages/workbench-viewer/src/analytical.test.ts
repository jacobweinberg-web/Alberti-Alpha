import { expect, it } from "vite-plus/test";
import { analytical } from "./analytical.ts";

it("bounds translational error and finite-amplitude periods across solver resolutions", async () => {
  for (const hz of [120, 240, 480, 960] as const) {
    for (const iterations of [4, 8, 16] as const) {
      const results = await analytical(hz, iterations);
      expect(results).toHaveLength(8);
      for (const row of results) {
        if (row.quantity === "period_s") expect(row.tolerance).toBeLessThanOrEqual(0.003);
        // At 960 Hz the semi-implicit constant-acceleration bias is bounded
        // by half an internal step of gravity, plus float32 position error.
        if (hz === 960 && row.quantity === "velocity_m_s") {
          const a = row.name === "free_fall" ? 9.81 : 9.81 / 2;
          expect(Math.abs(row.value - a / 4)).toBeLessThan(a / (2 * hz * iterations) + 0.001);
        }
        expect(
          Math.abs(row.value - row.reference),
          [hz, iterations, row.name, row.quantity].join(" "),
        ).toBeLessThanOrEqual(row.tolerance);
      }
    }
  }
});
