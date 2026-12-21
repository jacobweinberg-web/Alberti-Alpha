import { type Matrix4, Quaternion, Vector3 } from "three";

// The shortest rotation between samples, including yaw. atan2 preserves tiny
// increments that can round to zero in acos before division by the timestep.
function degrees(q: Quaternion) {
  return (360 / Math.PI) * Math.atan2(Math.hypot(q.x, q.y, q.z), Math.abs(q.w));
}

/** Motions map the assembled pose to the current pose in world millimetres. */
export function createPoseTracker(start: Vector3, baseStart: Vector3, dt: number) {
  if (!(dt > 0 && Number.isFinite(dt))) throw new Error("Invalid pose sample period");
  const center = new Vector3();
  const lastCenter = new Vector3();
  const point = new Vector3();
  const orientation = new Quaternion();
  const lastOrientation = new Quaternion();
  const rotation = new Quaternion();
  let holding = false;
  let lateral = 0;
  let baseSlip = 0;
  let angle = 0;
  let baseAngle = 0;
  let speed = 0;
  let spin = 0;
  let slip: number | null = null;

  return {
    sample(motion: Matrix4, baseMotion: Matrix4, supportMotion: Matrix4 | null, inHold: boolean) {
      center.copy(start).applyMatrix4(motion);
      orientation.setFromRotationMatrix(motion).normalize();
      lateral = Math.max(lateral, Math.hypot(center.x - start.x, center.y - start.y));
      angle = Math.max(angle, degrees(orientation));
      point.copy(baseStart).applyMatrix4(baseMotion);
      baseSlip = Math.max(baseSlip, Math.hypot(point.x - baseStart.x, point.y - baseStart.y));
      baseAngle = Math.max(baseAngle, degrees(rotation.setFromRotationMatrix(baseMotion)));
      if (supportMotion) {
        // A rigidly retained payload follows this material point on the support.
        point.copy(start).applyMatrix4(supportMotion);
        slip = Math.max(slip ?? 0, center.distanceTo(point));
      }
      if (inHold && holding) {
        speed = Math.max(speed, center.distanceTo(lastCenter) / dt);
        rotation.copy(lastOrientation).invert().multiply(orientation);
        spin = Math.max(spin, degrees(rotation) / dt);
      }
      holding = inHold;
      if (inHold) {
        lastCenter.copy(center);
        lastOrientation.copy(orientation);
      }
    },
    result() {
      if (![lateral, baseSlip, angle, baseAngle, speed, spin, slip ?? 0].every(Number.isFinite))
        throw new Error("Invalid simulated pose");
      return {
        max_lateral_mm: lateral,
        max_base_slip_mm: baseSlip,
        max_rotation_deg: angle,
        max_base_rotation_deg: baseAngle,
        max_hold_speed_mm_s: speed,
        max_hold_spin_deg_s: spin,
        max_support_slip_mm: slip,
      };
    },
  };
}
