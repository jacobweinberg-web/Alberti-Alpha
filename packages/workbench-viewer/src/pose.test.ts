import { Matrix4, Vector3 } from "three";
import { expect, it } from "vite-plus/test";

import { createPoseTracker } from "./pose.ts";

it("separates lateral travel, base motion and payload slip on a turning carrier", () => {
  const tracker = createPoseTracker(new Vector3(10, 0, 5), new Vector3(0, 2, 0), 0.1);
  const carrier = new Matrix4().makeRotationZ(Math.PI / 2).setPosition(13, -6, 50);
  const base = new Matrix4().makeRotationZ(Math.PI).setPosition(3, 0, 25);
  tracker.sample(carrier, base, carrier, false);
  const pose = tracker.result();
  expect(pose.max_lateral_mm).toBeCloseTo(5);
  expect(pose.max_rotation_deg).toBeCloseTo(90);
  expect(pose.max_base_rotation_deg).toBeCloseTo(180);
  expect(pose.max_base_slip_mm).toBeCloseTo(5);
  expect(pose.max_support_slip_mm).toBe(0);
  const lifted = carrier.clone().multiply(new Matrix4().makeTranslation(0, 3, 4));
  tracker.sample(lifted, base, carrier, true);
  tracker.sample(carrier, base, carrier, true);
  expect(tracker.result().max_support_slip_mm).toBeCloseTo(5);
  expect(tracker.result().max_hold_speed_mm_s).toBeCloseTo(50);
});

it("excludes the approach and measures hold spin across the angle wrap even with zero tilt", () => {
  const tracker = createPoseTracker(new Vector3(), new Vector3(), 0.01);
  const base = new Matrix4();
  const yaw = (degrees: number) => new Matrix4().makeRotationZ((degrees * Math.PI) / 180);
  tracker.sample(base, base, null, false);
  tracker.sample(yaw(179).setPosition(0, 0, 70), base, null, true);
  expect(tracker.result().max_hold_spin_deg_s).toBe(0);
  tracker.sample(yaw(-179).setPosition(0, 0, 70), base, null, true);
  const pose = tracker.result();
  expect(pose.max_rotation_deg).toBeCloseTo(179);
  expect(pose.max_hold_spin_deg_s).toBeCloseTo(200);
  expect(pose.max_hold_speed_mm_s).toBe(0);
  expect(pose.max_support_slip_mm).toBeNull();
  const fine = createPoseTracker(new Vector3(), new Vector3(), 1 / 480);
  fine.sample(base, base, null, true);
  fine.sample(yaw(1e-7), base, null, true);
  expect(fine.result().max_hold_spin_deg_s).toBeCloseTo(480e-7, 10);
});

it("retains peak motion after settling and skips gaps between hold intervals", () => {
  const tracker = createPoseTracker(new Vector3(), new Vector3(), 0.25);
  const base = new Matrix4();
  const motion = new Matrix4();
  tracker.sample(motion, base, null, true);
  motion.makeRotationX(Math.PI / 6).setPosition(3, 4, 12);
  tracker.sample(motion, base, null, true);
  tracker.sample(motion, base, null, true);
  tracker.sample(base, base, null, false);
  motion.makeRotationY(Math.PI).setPosition(0, 0, 100);
  tracker.sample(motion, base, null, true);
  tracker.sample(motion, base, null, true);
  expect(tracker.result().max_hold_speed_mm_s).toBeCloseTo(52);
  expect(tracker.result().max_hold_spin_deg_s).toBeCloseTo(120);
});
