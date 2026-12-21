import { createMemoryHistory } from "@tanstack/react-router";
import { scopeProjectRef } from "@t3tools/client-runtime/environment";
import { ProjectId, WS_METHODS } from "@t3tools/contracts";
import { DEFAULT_CLIENT_SETTINGS } from "@t3tools/contracts/settings";
import type * as Context from "effect/Context";
import * as Effect from "effect/Effect";
import { expect, it, vi } from "vite-plus/test";
import { page, userEvent } from "vite-plus/test/browser";

import { AppRoot } from "~/AppRoot";
// The draft route loads ChatView lazily; importing it here keeps its first transform out of the test's timeout.
import "~/components/ChatView";
import { WorkshopProvider } from "~/components/workbench/workshop";
import { DraftId, useComposerDraftStore } from "~/composerDraftStore";
import { __setClientSettingsForTests } from "~/hooks/useSettings";
import "~/index.css";
import { getRouter } from "~/router";
import {
  ENVIRONMENT_ID,
  PROJECT_ID,
  answerRpc,
  installFakeEnvironment,
  type FakeDriver,
} from "../../../test/fakeEnvironment";
import { render } from "../../../test/render";

// The socket is the only fake layer.
vi.mock(
  "../../../../../packages/client-runtime/src/connection/driver.ts",
  async (importOriginal) => {
    const [actual, { fakeDriver }, Layer] = await Promise.all([
      importOriginal<{ readonly ConnectionDriver: Context.Key<unknown, FakeDriver> }>(),
      import("../../../test/fakeEnvironment"),
      import("effect/Layer"),
    ]);
    return { ...actual, layer: Layer.succeed(actual.ConnectionDriver, fakeDriver) };
  },
);

vi.mock(import("~/rpc/requestLatencyState"), async (original) => ({
  ...(await original()),
  trackRpcRequestSent: () => {},
}));

it("starting without a project moves focus to the newly mounted No project trigger", async () => {
  const scratchProjectId = ProjectId.make("project-scratch");
  using _environment = installFakeEnvironment([], {
    extraProjects: [{ id: scratchProjectId, title: "scratch" }],
    scratchWorkspaceRoot: "/workspace/scratch",
  });
  using _scratchRpc = answerRpc(WS_METHODS.projectsEnsureScratch, () =>
    Effect.succeed({ projectId: scratchProjectId }),
  );
  __setClientSettingsForTests({
    ...DEFAULT_CLIENT_SETTINGS,
    onboardingCompletedAt: "2026-01-01T00:00:00.000Z",
  });

  const emptyDraft = DraftId.make("draft-scratch-focus-empty");
  useComposerDraftStore
    .getState()
    .setProjectDraftThreadId(scopeProjectRef(ENVIRONMENT_ID, PROJECT_ID), emptyDraft);

  const router = getRouter(createMemoryHistory({ initialEntries: [`/draft/${emptyDraft}`] }));
  await router.load();
  await using _app = await render(<AppRoot router={router} />, {
    // AppRoot brings its own router.
    router: false,
  });

  const startScratchButton = page.getByRole("button", { name: "or start without a project" });
  await expect.element(startScratchButton).toBeVisible();
  startScratchButton.element().focus();
  await userEvent.keyboard("{Enter}");

  await expect
    .element(page.getByRole("heading", { name: "What should we work on?" }))
    .toBeVisible();
  await vi.waitFor(() => {
    const trigger = document.querySelector<HTMLElement>("[data-draft-project-trigger]");
    expect(trigger?.textContent).toBe("No project");
    expect(document.activeElement).toBe(trigger);
  });
});

it("opens a workshop brief in its own project without replacing the current draft", async () => {
  const newProjectId = ProjectId.make("project-spacer");
  using _environment = installFakeEnvironment([], {
    newProjectsRoot: "/workspace",
    extraProjects: [{ id: newProjectId, title: "spacer" }],
  });
  using _createProject = answerRpc(WS_METHODS.projectsCreateNew, () =>
    Effect.succeed({ projectId: newProjectId, workspaceRoot: "/workspace/spacer" }),
  );
  __setClientSettingsForTests({
    ...DEFAULT_CLIENT_SETTINGS,
    onboardingCompletedAt: "2026-01-01T00:00:00.000Z",
  });
  const prior = DraftId.make("draft-existing-design");
  const existingRef = scopeProjectRef(ENVIRONMENT_ID, PROJECT_ID);
  const previousText = "Keep the hinge on the left.";
  const drafts = useComposerDraftStore.getState();
  drafts.setProjectDraftThreadId(existingRef, prior);
  drafts.setPrompt(prior, previousText);
  const router = getRouter(createMemoryHistory({ initialEntries: [`/draft/${prior}`] }));
  await router.load();
  await using _app = await render(
    <WorkshopProvider>
      <AppRoot router={router} />
    </WorkshopProvider>,
    {
      // AppRoot brings its own router.
      router: false,
    },
  );

  const brief = "Make a brass spacer with an 8 mm bore.";
  await userEvent.fill(page.getByRole("textbox", { name: "Design brief" }), brief);
  await userEvent.click(page.getByRole("button", { name: "New design", exact: true }));
  await vi.waitFor(() => {
    expect(page.getByTestId("composer-editor").element().textContent).toContain(brief);
  });

  const current = useComposerDraftStore.getState();
  const created = current.getDraftSessionByProjectRef(
    scopeProjectRef(ENVIRONMENT_ID, newProjectId),
  );
  expect(created).not.toBeNull();
  expect(router.state.location.pathname).toBe(`/draft/${created?.draftId}`);
  expect(current.getDraftSession(prior)).toMatchObject(existingRef);
  expect(current.getComposerDraft(prior)?.prompt).toBe(previousText);
});
