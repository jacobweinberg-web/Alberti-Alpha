import { describe, expect, it } from "vite-plus/test";

import { checkedBrief, designFolders, rememberThreadDesign, shownDesign } from "./designFolders";

it("withholds a passing brief from another revision or an earlier run of the same source", () => {
  const history = {
    canUndo: false,
    canRedo: false,
    digest: "a".repeat(64),
    reportDigest: "b".repeat(64),
    modelDigest: "e".repeat(64),
    verdict: "passed",
  } as const;
  const brief = {
    name: "Arm",
    purpose: null,
    question: null,
    built: true,
    ok: true,
    open: [],
    summary: [],
    verdict: "passed",
    source_sha256: history.digest,
    report_sha256: history.reportDigest,
  } as const;
  expect(checkedBrief(brief, history, null)).toBeNull();
  expect(checkedBrief(brief, history, "f".repeat(64))).toBeNull();
  expect(checkedBrief(brief, history, history.modelDigest)).toBe(brief);
  expect(
    checkedBrief(brief, { ...history, digest: "c".repeat(64) }, history.modelDigest),
  ).toBeNull();
  expect(
    checkedBrief(brief, { ...history, reportDigest: "d".repeat(64) }, history.modelDigest),
  ).toBeNull();
  expect(checkedBrief({ ...brief, report_sha256: null }, history, history.modelDigest)).toBeNull();
  expect(checkedBrief(brief, { ...history, verdict: "failed" }, history.modelDigest)).toBeNull();
});

describe("shownDesign", () => {
  const folders = designFolders([
    { path: "robot/design.yaml" },
    { path: "design.yaml" },
    { path: "robot/arm/notes/design.yaml.bak" },
  ]);

  it("starts a new thread empty, then shows the design made since it began", () => {
    expect(folders).toEqual([".", "robot"]);
    expect(shownDesign(undefined, folders, true)).toBeNull();
    const before = { folder: null, before: ["."] };
    expect(shownDesign(before, ["."], false)).toBeNull();
    expect(shownDesign(before, folders, false)).toBe("robot");
  });

  it("keeps a picked design, and a thread from before designs were recorded on the first one", () => {
    expect(shownDesign({ folder: ".", before: [".", "robot"] }, folders, false)).toBe(".");
    expect(shownDesign({ folder: "gone", before: ["."] }, folders, false)).toBe("robot");
    expect(shownDesign(undefined, folders, false)).toBe(".");
  });

  it("replaces a thread's record without growing", () => {
    const all = rememberThreadDesign({ a: { folder: null, before: [] } }, "a", {
      folder: "robot",
      before: [],
    });
    expect(all).toEqual({ a: { folder: "robot", before: [] } });
  });
});
