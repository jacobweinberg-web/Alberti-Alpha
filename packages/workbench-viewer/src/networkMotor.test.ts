import { describe, expect, it } from "vite-plus/test";

import { networkMotor, type NetworkMotor } from "./networkMotor.ts";

const ratings: NetworkMotor = {
  idle_current_a: 0.2,
  stall_current_a: 2,
  thermal: {
    ambient_c: 20,
    initial_c: 20,
    winding_resistance_ohm: 2,
    thermal_capacity_j_per_c: 2,
    thermal_resistance_c_per_w: 5,
    shutdown_c: 40,
  },
};

describe("shaft network motor", () => {
  it("heats equally under either torque sign and distinguishes idle current from power off", () => {
    for (const sign of [-1, 1]) {
      const motor = networkMotor(ratings, 80)!;
      for (let i = 0; i < 2400; i++) motor.advance(1 / 240, sign * 40, true);
      // Half torque draws 1.1 A, dissipating 2.42 W. After one 10 s
      // time constant, 1/e of the 12.1 K steady rise is still missing.
      const hot = 20 + 12.1 * (1 - 1 / Math.E);
      expect(motor.reading().temperatureC).toBeCloseTo(hot, 10);
      motor.advance(10, 0, true);
      const idle = 20.4 + (hot - 20.4) / Math.E;
      expect(motor.reading().temperatureC).toBeCloseTo(idle, 10);
      motor.advance(10, sign * 80, false);
      expect(motor.reading().temperatureC).toBeCloseTo(20 + (idle - 20) / Math.E, 10);
    }
  });

  it("trips at the first step past 10 ln 2 seconds of stall and stays off after cooling", () => {
    const motor = networkMotor(ratings, 80)!;
    const dt = 1 / 240;
    // At stall, the 40 °C threshold is halfway to the 60 °C equilibrium.
    const steps = Math.floor((10 * Math.LN2) / dt);
    for (let i = 0; i < steps; i++) motor.advance(dt, 80, true);
    expect(motor.reading()).toMatchObject({ currentA: 2, lossW: 8, shutdown: false });
    motor.advance(dt, 80, true);
    expect(motor.reading()).toMatchObject({ currentA: 0, lossW: 0, shutdown: true });
    expect(motor.settled()).toBe(false);
    motor.advance(200, -80, true);
    expect(motor.reading().temperatureC).toBeCloseTo(20, 6);
    expect(motor.shutdown()).toBe(true);
    expect(motor.settled()).toBe(true);
  });

  it("keeps the clock active when a trip is pending within the settling tolerance", () => {
    const motor = networkMotor(
      { ...ratings, thermal: { ...ratings.thermal, initial_c: 59.999994, shutdown_c: 59.999997 } },
      80,
    )!;
    motor.advance(0.001, 80, true);
    expect(motor.settled()).toBe(false);
    motor.advance(10, 80, true);
    expect(motor.shutdown()).toBe(true);
  });
});
