import "~/index.css";
import { page, userEvent } from "vite-plus/test/browser";
import { EnvironmentId } from "@t3tools/contracts";
import { RevisionInspector } from "./RevisionInspector";
import { SimulationInspector } from "./SimulationInspector";
import { expect, it } from "vite-plus/test";
import { render } from "../../../test/render";
import { DesignResults } from "./DesignResults";
import { decodeDesignBrief, type DesignBrief } from "./designFolders";

const brief: DesignBrief = {
  name: "Plate",
  purpose: null,
  question: "Keep the mounting holes?",
  built: true,
  ok: null,
  summary: [],
  open: [],
};

it("keeps the decision and failed target visible before opening the engineering details", async () => {
  await using screen = await render(
    <DesignResults
      currentVerdict="failed"
      brief={{
        ...brief,
        verdict: "failed",
        ok: false,
        mass_g: 160,
        results: [
          { label: "Balance", status: "pass", detail: "Stable" },
          { label: "Mass under 150 g", status: "fail", detail: "160 g measured in CAD" },
        ],
        not_checked: ["Wear"],
      }}
    />,
  );
  await expect.element(screen.getByText("Mass under 150 g · 160 g measured in CAD")).toBeVisible();
  await expect.element(screen.getByText(/Keep the mounting holes/)).toBeVisible();
  await expect.element(screen.getByText("Wear")).not.toBeVisible();
  await screen.getByText("Checks failed").click();
  await expect.element(screen.getByText("Wear")).toBeVisible();
  await expect.element(screen.getByText("Stable")).toBeVisible();
  await screen.getByText("Checks failed").click();
  await expect.element(screen.getByText("Stable")).not.toBeVisible();
});

it("never infers a pass from an old successful build without a verification verdict", async () => {
  await using screen = await render(
    <DesignResults currentVerdict={undefined} brief={{ ...brief, ok: true }} />,
  );
  await expect.element(screen.getByText("Checks incomplete")).toBeVisible();
});

it("hides a saved pass and its weight when the workspace no longer confirms it", async () => {
  await using screen = await render(
    <DesignResults
      currentVerdict={undefined}
      brief={{ ...brief, ok: true, verdict: "passed", mass_g: 48, summary: ["Old success"] }}
    />,
  );
  await expect.element(screen.getByText("Checks incomplete")).toBeVisible();
  await expect
    .element(screen.getByText("Rebuild to check the current design.", { exact: true }))
    .toBeVisible();
  await screen.getByText("Checks incomplete").click();
  await expect.element(screen.getByText("48 g")).not.toBeInTheDocument();
  await expect.element(screen.getByText("Old success")).not.toBeInTheDocument();
});

it("shows the reason a build lost its verdict after the criteria changed", async () => {
  const decoded = decodeDesignBrief({
    ...brief,
    verdict: null,
    results: [],
    mass_g: null,
    open: ["Rebuild after changing the limits."],
  });
  if (decoded._tag === "None") throw new Error("Rejected a stale build brief");
  await using screen = await render(
    <DesignResults currentVerdict={undefined} brief={decoded.value} />,
  );
  await expect.element(screen.getByText("Checks incomplete")).toBeVisible();
  await expect
    .element(screen.getByText("Rebuild after changing the limits.", { exact: true }))
    .toBeVisible();
});

it("retains the blocked pair and broken shaft readings through thermal shutdown", async () => {
  const snapshot = (broken: boolean, shutdown: boolean) => (
    <div className="w-80">
      <SimulationInspector
        brief={brief}
        onAsk={() => {}}
        train={{
          kind: "network",
          shafts: [],
          branches: [],
          input_rpm: 120,
          torque_n_mm: 4,
          load_n_mm: 0,
          efficiency: 0.9,
          backlash_deg: 0,
        }}
        state={{
          inputRpm: 0,
          outputRpm: 0,
          inputTorqueNmm: shutdown ? 0 : 1,
          outputTorqueNmm: 0,
          lossW: 0,
          engaged: !broken,
          stalled: false,
          shaftRpm: new Map(),
          motor: {
            temperatureC: 29.99,
            currentA: shutdown ? 0 : 1,
            lossW: shutdown ? 0 : 1,
            shutdown,
          },
          ...(broken && {
            shaft: {
              broken,
              motorRpm: 90,
              twistRad: Math.PI / 36,
              torqueNmm: 0,
              stressMpa: 40,
              failureStressMpa: 40,
              storedJ: 0,
              fractureJ: 0.00012,
            },
          }),
          reaction: {
            cause: "obstruction",
            pieces: ["connecting_rod", "probe"],
            minNmm: -0.762,
            maxNmm: 0,
          },
        }}
      />
    </div>
  );
  await using screen = await render(snapshot(false, true));
  for (const text of [
    "Thermal shutdown",
    "connecting_rod × probe",
    "29.99 °C",
    "0 A",
    "-0.762 … 0 N mm",
  ]) {
    await expect.element(screen.getByText(text, { exact: true })).toBeVisible();
  }
  await screen.rerender(snapshot(true, false));
  await expect.element(screen.getByText("Taking up backlash")).not.toBeInTheDocument();
  for (const text of [
    "Input shaft broke under overload",
    "90 rpm",
    "0 rpm",
    "1 N mm",
    "0 N mm",
    "Twist at break",
    "5 °",
    "Shear stress at break",
    "0.00012 J",
  ]) {
    await expect.element(screen.getByText(text, { exact: true })).toBeVisible();
  }
  await screen.rerender(snapshot(true, true));
  await expect.element(screen.getByText("Thermal shutdown")).toBeVisible();
  await expect.element(screen.getByText("Input shaft broke under overload")).toBeVisible();
});

it("keeps conflicting simulation rates separate and drafts a diagnosis only on request", async () => {
  const drafts: string[] = [];
  await using screen = await render(
    <SimulationInspector
      brief={{
        ...brief,
        verdict: "failed",
        simulations: [
          {
            id: "hold",
            status: "fail",
            statement: "Hold level",
            detail: "Tilt exceeded",
            assumptions: [],
            trials: [240, 480].map((hz, i) => ({
              hz,
              metrics: [
                { key: "max_base_tilt_deg", limit: 2, value: i ? 2.1 : 1.9, passed: i === 0 },
              ],
            })),
          },
        ],
      }}
      onAsk={(text) => drafts.push(text)}
    />,
  );
  for (const text of ["240 Hz", "480 Hz", /1\.9\s*Passed/, /2\.1\s*Failed/, "Tilt exceeded"]) {
    await expect.element(screen.getByText(text, { exact: true })).toBeVisible();
  }
  expect(drafts).toEqual([]);
  await screen.getByText("Ask for a fix").click();
  expect(drafts[0]).toContain("Keep the targets unchanged");
});

it("scrubs the recorded rise at each rate without inventing intermediate readings", async () => {
  await using screen = await render(
    <SimulationInspector
      brief={{
        ...brief,
        simulations: [
          {
            id: "lift",
            statement: "Lift cup",
            detail: "Recorded",
            status: "pass",
            assumptions: [],
            trials: [240, 480].map((hz, i) => ({
              hz,
              metrics: [{ key: "peak_mm", limit: 40, value: 45 + i, passed: true }],
              timeline: {
                deadline_step: hz,
                rise_samples_mm: [
                  [0, 0],
                  [hz / 4, 45 + i],
                  [hz, 41],
                ],
              },
            })),
          },
        ],
      }}
      onAsk={() => {}}
    />,
  );
  const slider = screen.getByRole("slider", { name: "Sampled rise" });
  await expect.element(slider).toHaveAttribute("aria-valuetext", "45 mm · 0.25 s");
  await screen.getByRole("button", { name: "480 Hz" }).click();
  await expect.element(slider).toHaveAttribute("aria-valuetext", "46 mm · 0.25 s");
  await userEvent.tab();
  await userEvent.keyboard("{ArrowRight}");
  await expect.element(slider).toHaveAttribute("aria-valuetext", "41 mm · 1 s");
});

it.each([
  ["failed", [], "Draft fix request"],
  ["incomplete", [], "Draft review request"],
  ["passed", ["Missing data"], "Draft review request"],
  ["passed", [], "Draft export request"],
  [undefined, [], "Rebuild to check the current design."],
] as const)("restricts export with verdict %s and issues %j", async (verdict, open, label) => {
  const drafts: string[] = [];
  const exports: string[] = [];
  await using screen = await render(
    <RevisionInspector
      onExport={(kind) => exports.push(kind)}
      mode="export"
      exporting={false}
      receipt={verdict === "incomplete" ? { path: "/review", verdict } : null}
      workspaceRoot="/project"
      environmentId={EnvironmentId.make("local")}
      folder="arm"
      resource={{
        _tag: "draft-workspace-file",
        cwd: "/project",
        path: "arm/build/model.glb",
        disposition: "attachment",
      }}
      history={{ canUndo: false, canRedo: false, verdict }}
      brief={{ ...brief, ok: verdict !== "failed", verdict: verdict ?? "passed", open }}
      onAsk={(text) => drafts.push(text)}
    />,
  );
  await expect.element(screen.getByText(label)).toBeVisible();
  if (verdict === "incomplete") {
    await expect.element(screen.getByText("Review package saved")).toBeVisible();
  }
  if (verdict) await screen.getByText(label).click();
  const strict = label === "Draft export request";
  if (strict || label === "Draft review request") {
    const start = screen.getByRole("button", {
      name: strict ? "Export files" : "Export for review",
      exact: true,
    });
    await start.click();
    expect(exports).toEqual([]);
    await page.getByText("Cancel", { exact: true }).click();
    expect(exports).toEqual([]);
    await start.click();
    await page.getByText("Run and export").click();
    expect(exports).toEqual([strict ? "strict" : "review"]);
  } else {
    await expect
      .element(screen.getByText(/Export files|Export for review/))
      .not.toBeInTheDocument();
  }
  expect(drafts.some((draft) => draft.includes("--require-pass"))).toBe(
    label === "Draft export request",
  );
});

it("surfaces a failed tooth screen even when there is no playable model", async () => {
  const drafts: string[] = [];
  await using screen = await render(
    <SimulationInspector
      brief={{
        ...brief,
        simulations: [],
        results: [
          {
            group: "gears",
            label: "Tooth bending",
            status: "fail",
            detail: "Over allowable stress",
          },
        ],
      }}
      onAsk={(text) => drafts.push(text)}
    />,
  );
  await expect.element(screen.getByText("Over allowable stress")).toBeVisible();
  await screen.getByRole("button", { name: "Ask for a fix" }).click();
  expect(drafts[0]).toContain("failed simulation");
});
