import { Vector3 } from "three";
import { describe, expect, it } from "vite-plus/test";

import { jointMotions, readJoints, turnsFreely } from "./joints.ts";

describe("jointMotions", () => {
  const joints = readJoints({
    joints: [
      {
        id: "hand_on_arm",
        kind: "slide",
        piece: "hand",
        moves: ["hand"],
        origin_mm: [0, 0, 0],
        axis: [1, 0, 0],
        range: [0, 20],
      },
      {
        id: "arm_on_body",
        kind: "hinge",
        piece: "arm",
        moves: ["arm", "hand"],
        origin_mm: [0, 0, 0],
        axis: [0, 0, 1],
        range: [-90, 90],
      },
      { id: "broken", kind: "spin", piece: "arm", moves: ["arm"] },
    ],
  });
  const moved = (piece: string, positions: Record<string, number>) => {
    const motion = jointMotions(joints, new Map(Object.entries(positions))).get(piece);
    return motion ? new Vector3(1, 0, 0).applyMatrix4(motion).toArray() : null;
  };

  it("carries a joint further down the chain with the one above it, inside each range", () => {
    expect(joints.map((joint) => joint.id)).toEqual(["hand_on_arm", "arm_on_body"]);
    expect(moved("hand", {})).toBeNull();
    expect(joints.map(turnsFreely)).toEqual([false, false]);
    expect(joints.map((joint) => turnsFreely({ ...joint, range: [-180, 180] }))).toEqual([
      false,
      true,
    ]);
    const hand = moved("hand", { hand_on_arm: 10, arm_on_body: 90 });
    expect(hand?.map((value) => Math.round(value * 1e6) / 1e6 + 0)).toEqual([0, 11, 0]);
    const arm = moved("arm", { hand_on_arm: 10, arm_on_body: 500 });
    expect(arm?.map((value) => Math.round(value * 1e6) / 1e6 + 0)).toEqual([0, 1, 0]);
  });
});
