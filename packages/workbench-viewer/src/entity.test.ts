import { describe, expect, it } from "vite-plus/test";

import { offsetFromCentre, readFaceEntity } from "./entity.ts";

describe("offsetFromCentre", () => {
  const face = readFaceEntity({
    id: "plate/face:top",
    subsystem: "plate",
    area_mm2: 400,
    center_mm: [0, 0, 6],
  });

  it("measures a click from the face's centre, and takes a near miss as the centre", () => {
    if (face === null) throw new Error("the face record did not parse");
    expect(offsetFromCentre(face, [8.04, -5, 6])).toEqual([8, -5, 0]);
    expect(offsetFromCentre(face, [2, 1, 6])).toBeNull();
    expect(offsetFromCentre({ ...face, centerMm: null }, [8, -5, 6])).toBeNull();
  });
});
