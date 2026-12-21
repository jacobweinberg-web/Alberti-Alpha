import { sha256 } from "@noble/hashes/sha2.js";
import { bytesToHex } from "@noble/hashes/utils.js";
import { useAtomValue } from "@effect/atom-react";
import * as Cause from "effect/Cause";
import { scopeProjectRef } from "@t3tools/client-runtime/environment";
import { threadRuntimeIsActive } from "@t3tools/client-runtime/state/shell";
import type {
  AssetResource,
  EnvironmentId,
  ProjectDesignHistoryResult,
  ProjectExportDesignResult,
  ProjectId,
  ScopedThreadRef,
} from "@t3tools/contracts";
import {
  createModelViewer,
  type FaceEntity,
  type Granularity,
  type GearTrain,
  type GearState,
  type Joint,
  type ModelViewer,
  offsetFromCentre,
  type PhysicsFailure,
  type PhysicsState,
  type PieceMaking,
  type Point,
  type ViewerPart,
  type Selection,
  selectionId,
} from "@t3tools/workbench-viewer";
import { T, useGT, Var } from "gt-react";
import { Link } from "@tanstack/react-router";
import { useTheme } from "~/hooks/useTheme";
import { AssemblyInspector } from "./AssemblyInspector";
import { WorkshopGears, WorkshopPlate } from "./WorkshopPlate";
import { SimulationInspector, travelNeedsReset } from "./SimulationInspector";
import { RevisionInspector } from "./RevisionInspector";
import { Input } from "../ui/input";
import {
  FolderIcon,
  LayersIcon,
  GitCompareArrowsIcon,
  FileBoxIcon,
  CheckIcon,
  ArrowUpRightIcon,
  BoxIcon,
  SunIcon,
  MoonIcon,
  PaintBucketIcon,
  SettingsIcon,
  ActivityIcon,
  BoltIcon,
  PlayIcon,
  Redo2Icon,
  RefreshCwIcon,
  SquareIcon,
  Undo2Icon,
} from "lucide-react";
import { useEffect, useEffectEvent, useRef, useState } from "react";
import * as Option from "effect/Option";

import { useAssetUrlState } from "~/assets/assetUrls";
import { type DraftId, readComposerDraftPrompt, useComposerDraftStore } from "~/composerDraftStore";
import { useComposerHandleContext } from "~/composerHandleContext";
import { useLocalStorage } from "~/hooks/useLocalStorage";
import { useStableCallback } from "~/hooks/useStableCallback";
import { useWorkspaceMutationRefresh } from "~/hooks/useWorkspaceMutationRefresh";
import { observeResize } from "~/lib/observeResize";
import {
  useAllEnvironmentShellsBootstrapped,
  useQuietThreadShell,
  useThreadShellsForProjectRefs,
} from "~/state/entities";
import { projectEnvironment } from "~/state/projects";
import { useProjectPathSearch } from "~/state/queries";
import { useAtomCommand } from "~/state/use-atom-command";
import { DesignResults } from "./DesignResults";
import { Button } from "../ui/button";
import { Empty, EmptyDescription, EmptyHeader, EmptyTitle } from "../ui/empty";
import { Menu, MenuItem, MenuPopup, MenuTrigger } from "../ui/menu";
import { Select, SelectItem, SelectPopup, SelectTrigger, SelectValue } from "../ui/select";
import { toastManager } from "../ui/toast";
import { Toggle, ToggleGroup } from "../ui/toggle-group";
import { setDesignContext } from "./designContext";
import { JointRow, sliderStyle } from "./JointRow";
import {
  briefPathIn,
  checkedBrief,
  decodeDesignBrief,
  DESIGN_FILE,
  type DesignBrief,
  designFolders,
  modelPathIn,
  PROJECT_ROOT_DESIGN,
  rememberThreadDesign,
  shownDesign,
  THREAD_DESIGNS_KEY,
  ThreadDesigns,
} from "./designFolders";

type Mode = "design" | "assembly" | "simulate" | "compare" | "export" | "library";
const NO_THREAD_DESIGNS: typeof ThreadDesigns.Type = {};
const NO_MAKING: ReadonlyMap<string, PieceMaking> = new Map();
// From this rating up, a break could injure someone: the panel says so and that nothing checked it.
const HARMFUL_RISK = 7;
const TIME_SCALES = [0.25, 0.5, 1, 2];

function faceSummary(entity: FaceEntity): string {
  const size =
    entity.diameterMm === null ? `${entity.areaMm2.toFixed(1)} mm²` : `⌀ ${entity.diameterMm} mm`;
  const source = entity.source ? ` · ${entity.source.file}:${entity.source.line}` : "";
  return `${entity.geomType.toLowerCase()} · ${size}${source}`;
}

export function ModelPanel(props: {
  readonly environmentId: EnvironmentId;
  readonly projectId: ProjectId | undefined;
  readonly threadRef: ScopedThreadRef;
  readonly workspaceRoot: string;
  readonly composerDraftTarget: ScopedThreadRef | DraftId;
  readonly workspaceMutationId: string | null;
}) {
  const gt = useGT();
  const { resolvedTheme, setAppearanceMode } = useTheme();
  const [mode, setMode] = useState<Mode>("design");
  const [query, setQuery] = useState("");
  const [parts, setParts] = useState<readonly ViewerPart[]>([]);
  const viewerRef = useRef<ModelViewer | null>(null);
  const glbRef = useRef<{ glb: ArrayBuffer; key: string; digest: string } | null>(null);
  const [granularity, setGranularity] = useState<Granularity>("subsystem");
  const [selection, setSelection] = useState<Selection | null>(null);
  const [pieceCount, setPieceCount] = useState(0);
  const [spread, setSpread] = useState(0);
  const [joints, setJoints] = useState<readonly Joint[]>([]);
  const [hasFreeMotion, setHasFreeMotion] = useState(false);
  const [gearTrain, setGearTrain] = useState<GearTrain | null>(null);
  const [gearState, setGearState] = useState<GearState | null>(null);
  const [reverse, setReverse] = useState(false);
  const [physics, setPhysics] = useState<PhysicsState>("stopped");
  const [physicsFailure, setPhysicsFailure] = useState<PhysicsFailure>();
  const [timeScale, setTimeScale] = useState(1);
  const [hardwareCount, setHardwareCount] = useState(0);
  const [hardwareShown, setHardwareShown] = useState(true);
  const [hasMaterials, setHasMaterials] = useState(false);
  const [materialsShown, setMaterialsShown] = useState(false);
  const [making, setMaking] = useState(NO_MAKING);
  const [playbackInfo, setPlaybackInfo] = useState<string | null>(null);
  // The piece being put somewhere: the next click in the 3D view says where.
  const [moving, setMoving] = useState<string | null>(null);
  const composerHandle = useComposerHandleContext();
  const [unavailable, setUnavailable] = useState(false);
  const [reloads, setReloads] = useState(0);
  const [shown, setShown] = useState<{ key: string; digest: string } | null>(null);
  const shownKey = shown?.key ?? null;
  const [unreadableKey, setUnreadableKey] = useState<string | null>(null);

  // A design can sit anywhere in the project, so the pane looks for it and never needs pointing.
  const designSearch = useProjectPathSearch(
    {
      environmentId: props.environmentId,
      cwd: props.workspaceRoot,
      query: DESIGN_FILE,
      kind: "file",
    },
    50,
  );
  const folders = designFolders(designSearch.entries);
  // Each thread has its own design, so a new thread starts empty and not on the last thing made.
  const [threadDesigns, setThreadDesigns] = useLocalStorage(
    THREAD_DESIGNS_KEY,
    NO_THREAD_DESIGNS,
    ThreadDesigns,
  );
  const threadKey = `${props.environmentId}:${props.threadRef.threadId}`;
  const isDraft = typeof props.composerDraftTarget === "string";
  const recorded = threadDesigns[threadKey];
  // A draft's record counts only in the project it was made in: an empty draft moves between
  // projects. Records from before `root` was kept are trusted for threads already sent.
  const threadDesign =
    recorded !== undefined &&
    (recorded.root === props.workspaceRoot || (recorded.root === undefined && !isDraft))
      ? recorded
      : undefined;
  const projectThreads = useThreadShellsForProjectRefs(
    props.projectId === undefined ? [] : [scopeProjectRef(props.environmentId, props.projectId)],
  );
  const threadsKnown = useAllEnvironmentShellsBootstrapped() && props.projectId !== undefined;
  // A project's first thread is about the design the folder already holds; a later one starts a
  // new design unless the person picks one.
  const firstThread =
    threadsKnown && projectThreads.every((shell) => shell.id === props.threadRef.threadId);
  const designsKnown =
    !designSearch.isPending && designSearch.error === null && (threadsKnown || !isDraft);
  const designFolder = shownDesign(threadDesign, folders, isDraft && !firstThread);
  const modelPath = modelPathIn(designFolder ?? PROJECT_ROOT_DESIGN);
  const briefPath = briefPathIn(designFolder ?? PROJECT_ROOT_DESIGN);
  const designName = (folder: string): string =>
    (folder === PROJECT_ROOT_DESIGN ? props.workspaceRoot : folder).split(/[/\\]/).at(-1) ?? folder;
  const needsBefore = isDraft && threadDesign === undefined && designsKnown;
  const recordBefore = useEffectEvent(() =>
    setThreadDesigns((all) =>
      rememberThreadDesign(all, threadKey, {
        folder: firstThread ? (folders[0] ?? null) : null,
        before: folders,
        root: props.workspaceRoot,
      }),
    ),
  );
  // oxlint-disable-next-line t3code/no-unreasoned-state-sync -- a new thread records in storage which designs were there before it, so the one it makes can be told from them after a reload
  useEffect(() => {
    if (needsBefore) recordBefore();
  }, [needsBefore]);
  const refreshDesigns = designSearch.refresh;
  useWorkspaceMutationRefresh({
    mutationId: props.workspaceMutationId,
    refresh: refreshDesigns,
    resourceKey: `designs:${props.environmentId}:${props.workspaceRoot}`,
  });

  // A download grant: the preview grant only covers types a browser can show by itself.
  const resource: AssetResource =
    typeof props.composerDraftTarget === "string"
      ? {
          _tag: "draft-workspace-file",
          cwd: props.workspaceRoot,
          path: modelPath,
          disposition: "attachment",
        }
      : {
          _tag: "media-file",
          threadId: props.threadRef.threadId,
          path: modelPath,
          disposition: "attachment",
        };
  const assetUrl = useAssetUrlState(
    props.environmentId,
    resource,
    `${props.workspaceMutationId ?? ""}:${reloads}`,
  );
  const briefUrl = useAssetUrlState(
    props.environmentId,
    { ...resource, path: briefPath },
    `${props.workspaceMutationId ?? ""}:${reloads}`,
  );
  const briefKey =
    designFolder !== null && briefUrl._tag === "Success"
      ? `${designFolder}:${briefUrl.fileRevision ?? briefUrl.url}`
      : null;
  const [briefState, setBriefState] = useState<{
    readonly key: string;
    readonly brief: DesignBrief;
  } | null>(null);
  const brief = briefState !== null && briefState.key === briefKey ? briefState.brief : null;
  const loadBrief = useEffectEvent((key: string, signal: AbortSignal) => {
    if (briefUrl._tag !== "Success") return;
    void fetch(briefUrl.url, { signal })
      .then((response) => (response.ok ? response.json() : null))
      .then(
        (json: unknown) => {
          if (signal.aborted) return;
          const decoded = Option.getOrNull(decodeDesignBrief(json));
          setBriefState(decoded === null ? null : { key, brief: decoded });
        },
        () => undefined,
      );
  });
  // oxlint-disable-next-line t3code/no-unreasoned-state-sync -- fetches the engine's brief of the design each time a build or check rewrites it
  useEffect(() => {
    if (briefKey === null) return;
    const controller = new AbortController();
    loadBrief(briefKey, controller.signal);
    return () => controller.abort();
  }, [briefKey]);
  // The URL is signed again on every mint; the file revision moves only when a build rewrote it.
  const modelKey =
    designFolder !== null && assetUrl._tag === "Success"
      ? `${designFolder}:${assetUrl.fileRevision ?? assetUrl.url}`
      : null;

  const loadModel = useEffectEvent((key: string, signal: AbortSignal) => {
    if (assetUrl._tag !== "Success") return;
    void fetch(assetUrl.url, { signal })
      .then((response) =>
        response.ok ? response.arrayBuffer() : Promise.reject(new Error(response.statusText)),
      )
      .then((glb) => {
        if (signal.aborted) return;
        const digest = bytesToHex(sha256(new Uint8Array(glb)));
        const entry = { glb, key, digest };
        glbRef.current = entry;
        const viewer = viewerRef.current;
        if (!viewer) return;
        return viewer.load(glb).then(() => {
          if (signal.aborted || viewer !== viewerRef.current) return;
          setShown({ key, digest });
          setUnreadableKey(null);
        });
      })
      .catch(() => {
        if (!signal.aborted) setUnreadableKey(key);
      });
  });
  // oxlint-disable-next-line t3code/no-unreasoned-state-sync -- fetches each new build of the model and hands it to the imperative 3D viewer
  useEffect(() => {
    if (modelKey === null) return;
    const controller = new AbortController();
    loadModel(modelKey, controller.signal);
    return () => controller.abort();
  }, [modelKey]);

  // Each build is a version of the design; Undo and Redo step between them on the server.
  const exportDesign = useAtomCommand(projectEnvironment.exportDesign, { reportFailure: false });
  const canExecute = useAtomValue(
    projectEnvironment.exportDesign.permissionAtom(props.environmentId),
  );
  const canWrite = useAtomValue(projectEnvironment.writeFile.permissionAtom(props.environmentId));
  const [exporting, setExporting] = useState(false);
  const [receipt, setReceipt] = useState<(ProjectExportDesignResult & { key: string }) | null>(
    null,
  );
  const stepHistory = useAtomCommand(projectEnvironment.designHistory, { reportFailure: false });
  const [history, setHistory] = useState<
    (ProjectDesignHistoryResult & { readonly folder: string; readonly key: string | null }) | null
  >(null);
  const [stepping, setStepping] = useState(false);
  // A step under a running turn would race the agent's edits and builds.
  const thread = useQuietThreadShell(props.threadRef);
  const turnRunning = threadRuntimeIsActive(thread?.runtime);
  const agentWorking =
    thread?.runtime?.status === "running" &&
    !thread.hasPendingApprovals &&
    !thread.hasPendingUserInput;
  // Not tied to a loadable model: stepping back is how a broken build is left behind.
  const historyKey =
    designFolder === null
      ? null
      : `${props.environmentId}:${props.workspaceRoot}:${designFolder}:${props.workspaceMutationId ?? ""}:${reloads}:${modelKey ?? ""}:${briefKey ?? ""}:${turnRunning}`;
  // The last answer for this design stays up while the next is asked, so the buttons hold still.
  const shownHistory = history !== null && history.folder === designFolder ? history : null;
  const historyPlace =
    shownHistory?.position !== undefined &&
    shownHistory.count !== undefined &&
    shownHistory.count > 1
      ? { position: shownHistory.position, count: shownHistory.count }
      : null;
  const readHistory = useEffectEvent((folder: string, signal: AbortSignal) => {
    void stepHistory(
      { environmentId: props.environmentId, input: { cwd: props.workspaceRoot, folder } },
      { signal },
    ).then((result) => {
      if (!signal.aborted && result._tag === "Success")
        setHistory({ folder, key: historyKey, ...result.value });
    });
  });
  // oxlint-disable-next-line t3code/no-unreasoned-state-sync -- asks the server, for each change to the design, whether it has a version before or after it
  useEffect(() => {
    if (historyKey === null || designFolder === null) return;
    const controller = new AbortController();
    readHistory(designFolder, controller.signal);
    return () => controller.abort();
  }, [historyKey, designFolder]);
  const step = (direction: "undo" | "redo") => {
    if (designFolder === null) return;
    const folder = designFolder;
    setStepping(true);
    void stepHistory({
      environmentId: props.environmentId,
      input: { cwd: props.workspaceRoot, folder, step: direction },
    }).then((result) => {
      setStepping(false);
      if (result._tag === "Success") {
        setHistory({ folder, key: null, ...result.value });
      } else {
        toastManager.add({
          type: "error",
          title: direction === "undo" ? gt`Could not undo` : gt`Could not redo`,
        });
      }
      setReloads((count) => count + 1);
    });
  };

  const selectedId = selection === null ? null : selectionId(selection);
  const selectedPiece =
    selection === null
      ? null
      : selection.kind === "face"
        ? selection.entity.subsystem
        : selection.subsystem;
  const selectedJoint = joints.find((joint) => joint.piece === selectedPiece);
  const looseAttachment =
    selectedPiece === null
      ? undefined
      : joints.find(
          (joint) =>
            joint.attachment !== null &&
            (joint.drivenBy === selectedPiece || joint.moves.includes(selectedPiece)),
        )?.attachment;
  const selectedMaking = selectedPiece === null ? undefined : making.get(selectedPiece);
  // The drive seen from either end: the motor that turns it, or what the motor turns.
  const drivesFrom =
    selectedPiece === null ? undefined : joints.find((joint) => joint.drivenBy === selectedPiece);
  const drivenThrough =
    selectedPiece === null || drivesFrom !== undefined
      ? undefined
      : joints.find((joint) => joint.drivenBy !== null && joint.moves.includes(selectedPiece));
  const driveJoint = drivesFrom ?? drivenThrough;
  const harmful = [...making.values()].some((piece) => (piece.risk ?? 0) >= HARMFUL_RISK);
  // A thread with nothing yet, in a project that already has designs, must make its own.
  const startsNew = designFolder === null && designsKnown && folders.length > 0;
  const composerDraftTarget = props.composerDraftTarget;
  // oxlint-disable-next-line t3code/no-unreasoned-state-sync -- the send handler reads what the 3D view shows from outside React, and a closed panel must stop contributing it
  useEffect(() => {
    setDesignContext(composerDraftTarget, { piece: selectedId, design: designFolder, startsNew });
    return () => setDesignContext(composerDraftTarget, null);
  }, [composerDraftTarget, selectedId, designFolder, startsNew]);

  const stopMoving = () => {
    setMoving(null);
    viewerRef.current?.setTargeting(false);
  };
  // A request goes in the message box, so the person sees it and sends it like any other. The
  // note after the sentence gives the agent the exact pieces, in the words a connection uses.
  const ask = (sentence: string, note: string) => {
    const before = readComposerDraftPrompt(composerDraftTarget)?.trimEnd() ?? "";
    useComposerDraftStore
      .getState()
      .setPrompt(composerDraftTarget, `${before === "" ? "" : `${before}\n`}${sentence} [${note}]`);
    composerHandle?.current?.focusAtEnd();
  };
  const putOn = useStableCallback((face: FaceEntity, pointMm: Point) => {
    if (moving === null || face.subsystem === moving) return;
    // Only a flat surface can be rested on; any other click means the top of that piece.
    const flat = face.geomType === "PLANE";
    const offset = flat ? offsetFromCentre(face, pointMm) : null;
    ask(
      gt`Put ${{ piece: moving }} on ${{ target: face.subsystem }}.`,
      `Put: ${moving} onto ${flat ? face.id : face.subsystem}${offset === null ? "" : `, offset_mm: [${offset.join(", ")}]`}`,
    );
    viewerRef.current?.clearSelection();
    setSelection(null);
    stopMoving();
  });
  const otherDesigns =
    designFolder === null ? [] : folders.filter((folder) => folder !== designFolder);

  const viewerLabel = gt`3D model. Drag to turn it, scroll to zoom, click a piece to talk about it.`;
  // A remounted viewer starts empty, so it takes the last model and the panel's state follows it.
  const mountViewer = useStableCallback((host: HTMLDivElement | null) => {
    if (!host) return;
    let viewer: ModelViewer;
    try {
      viewer = createModelViewer({
        host,
        label: viewerLabel,
        onSelect: setSelection,
        onLoad: (model) => {
          setPhysics("stopped");
          setPhysicsFailure(undefined);
          setParts(model.parts);
          setPieceCount(model.pieces);
          setJoints(model.joints);
          setHasFreeMotion(model.hasFreeMotion === true);
          setGearTrain(model.gearTrain);
          setReverse(false);
          setHardwareCount(model.hardware);
          setHasMaterials(model.hasMaterials);
          setMaking(model.making);
          setPlaybackInfo([model.mounting, model.controlLink].filter(Boolean).join(" · ") || null);
        },
        onTarget: putOn,
        onPhysics: (state, problem) => {
          setPhysics(state);
          setPhysicsFailure(problem);
        },
        onGearState: setGearState,
        onUnavailable: () => {
          setUnavailable(true);
          setSelection(null);
        },
      });
    } catch {
      setUnavailable(true);
      return;
    }
    viewerRef.current = viewer;
    setSelection(null);
    setGranularity("subsystem");
    setPieceCount(0);
    setSpread(0);
    setJoints([]);
    setGearTrain(null);
    setGearState(null);
    setPhysics("stopped");
    setTimeScale(1);
    setHardwareCount(0);
    setHardwareShown(true);
    setHasMaterials(false);
    setMaterialsShown(false);
    setParts([]);
    setMaking(NO_MAKING);
    setMoving(null);
    setShown(null);
    const cached = glbRef.current;
    if (cached)
      void viewer
        .load(cached.glb)
        .then(() => {
          if (viewer === viewerRef.current && cached === glbRef.current)
            setShown({ key: cached.key, digest: cached.digest });
        })
        .catch(() => {
          if (viewer === viewerRef.current && cached === glbRef.current)
            setUnreadableKey(cached.key);
        });
    const resize = () => {
      const { width, height } = host.getBoundingClientRect();
      viewer.resize(width, height, host.ownerDocument.defaultView?.devicePixelRatio ?? 1);
    };
    resize();
    const stopObserving = observeResize(host, resize);
    return () => {
      stopObserving();
      viewer.dispose();
      if (viewerRef.current === viewer) viewerRef.current = null;
    };
  });

  // While the project is still being searched, the answer may be a design further down.
  const searching = designSearch.isPending && folders.length === 0;
  const missing = (designFolder === null || assetUrl._tag === "Failure") && !searching;
  const unreadable = unreadableKey !== null && unreadableKey === modelKey;
  const covered = unavailable || missing || unreadable;
  const showSpread = (amount: number) => {
    setSpread(amount);
    viewerRef.current?.setSpread(amount);
  };
  const moveJoint = (id: string, position: number) => viewerRef.current?.setJoint(id, position);
  const running = physics === "loading" || physics === "playing";
  const needsReset = travelNeedsReset(gearState?.travelControl);
  const togglePhysics = () => {
    const viewer = viewerRef.current;
    if (!viewer) return;
    if (running) {
      viewer.stopPhysics();
      return;
    }
    showSpread(0);
    if (gearTrain?.branches) viewer.setGearDirection(reverse ? -1 : 1);
    void viewer.playPhysics().catch((error: unknown) => {
      if (viewer !== viewerRef.current) return;
      viewer.stopPhysics();
      setPhysicsFailure({ phase: "setup", detail: String(error) });
      setPhysics("failed");
    });
  };
  const changeTimeScale = () => {
    const next = TIME_SCALES[(TIME_SCALES.indexOf(timeScale) + 1) % TIME_SCALES.length] ?? 1;
    setTimeScale(next);
    viewerRef.current?.setTimeScale(next);
  };

  const switchMode = (next: Mode) => {
    if (next === mode) return;
    stopMoving();
    if (running) viewerRef.current?.stopPhysics();
    if (spread && next !== "assembly" && next !== "design") showSpread(0);
    setMode(next);
  };
  const chooseDesign = (value: string | null) => {
    if (!value) return;
    switchMode("design");
    if (value === designFolder) return;
    viewerRef.current?.stopPhysics();
    stopMoving();
    // The next viewer must frame the new design, not the one it replaces.
    glbRef.current = null;
    setThreadDesigns((all) =>
      rememberThreadDesign(all, threadKey, {
        folder: value,
        before: threadDesign?.before ?? folders,
        root: props.workspaceRoot,
      }),
    );
  };
  const drawingBoard =
    mode === "design" &&
    !unavailable &&
    designsKnown &&
    missing &&
    (!brief || (!brief.built && !brief.question && !brief.purpose)) &&
    (folders.length === 0 || designFolder !== null);
  const library =
    mode === "library" ||
    (mode === "design" && designFolder === null && !drawingBoard && !unavailable);
  const matches = folders.filter((folder) =>
    folder.toLowerCase().includes(query.trim().toLowerCase()),
  );
  const currentHistory =
    !turnRunning && !stepping && shownHistory?.key === historyKey ? shownHistory : null;
  const currentBrief = checkedBrief(
    brief,
    currentHistory,
    !covered && shown?.key === modelKey ? shown.digest : null,
  );
  const request = (text: string) => ask(text, `Design: ${designFolder}`);
  const exportKey = JSON.stringify([
    props.environmentId,
    props.workspaceRoot,
    designFolder,
    currentHistory?.digest,
    currentHistory?.reportDigest,
  ]);
  const createPackage = async (kind: "strict" | "review") => {
    if (
      !designFolder ||
      !currentHistory?.digest ||
      !currentHistory.reportDigest ||
      !canWrite ||
      !canExecute ||
      exporting ||
      !currentBrief ||
      (currentBrief.verdict !== "passed" &&
        !(kind === "review" && currentBrief.verdict === "incomplete"))
    )
      return;
    setExporting(true);
    setReceipt(null);
    try {
      const result = await exportDesign({
        environmentId: props.environmentId,
        input: {
          cwd: props.workspaceRoot,
          folder: designFolder,
          digest: currentHistory.digest,
          reportDigest: currentHistory.reportDigest,
          mode: kind,
          confirmRunDesignCode: true,
        },
      });
      if (result._tag === "Success") {
        setReceipt({ key: exportKey, ...result.value });
        toastManager.add({
          type: "success",
          title: result.value.verdict === "passed" ? gt`Package saved` : gt`Review package saved`,
          description: result.value.path,
        });
      } else {
        const error = Cause.squash(result.cause);
        toastManager.add({
          type: "error",
          title: gt`Export failed`,
          description:
            error instanceof Error && "detail" in error && typeof error.detail === "string"
              ? error.detail
              : String(error),
        });
      }
    } finally {
      setExporting(false);
    }
  };
  const tabs = [
    ["design", gt`Design`, BoxIcon],
    ["assembly", gt`Assembly`, LayersIcon],
    ["simulate", gt`Simulate`, ActivityIcon],
    ["compare", gt`Compare`, GitCompareArrowsIcon],
    ["export", gt`Export`, FileBoxIcon],
  ] as const;
  return (
    <div className="@container flex min-h-0 min-w-0 flex-1 flex-col bg-background">
      <div className="flex shrink-0 items-center gap-1 border-b px-2">
        <button
          type="button"
          onClick={() => switchMode("library")}
          aria-pressed={library}
          aria-label={gt`Design library`}
          className="flex shrink-0 items-center gap-1.5 p-2 font-semibold text-sm text-primary"
        >
          <FolderIcon className="size-4" />
          <span className="hidden @4xl:inline">Alberti</span>
        </button>
        <div className="flex min-w-0 flex-1 items-center overflow-x-auto">
          {tabs.map(([id, label, Icon]) => (
            <button
              type="button"
              key={id}
              disabled={designFolder === null && id !== "design"}
              aria-pressed={!library && mode === id}
              onClick={() => switchMode(id)}
              className="flex shrink-0 items-center gap-1.5 border-b-2 border-transparent px-2 py-3 @3xl:px-3 text-xs font-medium text-muted-foreground hover:text-foreground disabled:opacity-50 aria-pressed:border-primary aria-pressed:text-primary"
            >
              <Icon className={id === "simulate" ? "size-4" : "hidden size-3.5 @2xl:inline"} />
              {label}
            </button>
          ))}
        </div>
        <Button
          type="button"
          variant="ghost"
          size="icon-xs"
          aria-label={resolvedTheme === "dark" ? gt`Switch to light mode` : gt`Switch to dark mode`}
          onClick={() => setAppearanceMode(resolvedTheme === "dark" ? "light" : "dark")}
        >
          {resolvedTheme === "dark" ? <SunIcon /> : <MoonIcon />}
        </Button>
        <Link
          to="/settings/providers"
          aria-label={gt`Providers`}
          className="p-1 text-muted-foreground hover:text-foreground"
        >
          <SettingsIcon className="size-4" />
        </Link>
      </div>
      {turnRunning || stepping ? (
        <div
          role="status"
          className="flex shrink-0 items-center gap-2 border-b px-3 py-2 text-xs text-primary"
        >
          {agentWorking && !stepping && !drawingBoard ? <WorkshopGears /> : null}
          {stepping ? gt`Loading revision…` : gt`Assistant working…`}
        </div>
      ) : null}
      {!library && brief && (brief.built || !covered) ? (
        <DesignResults key={briefKey} brief={brief} currentVerdict={currentBrief?.verdict} />
      ) : null}
      <div
        className={
          library || drawingBoard
            ? "hidden"
            : "flex shrink-0 flex-wrap items-center justify-between gap-2 overflow-x-auto border-b px-2 py-1.5"
        }
      >
        <ToggleGroup
          aria-label={gt`What a click selects`}
          value={[granularity]}
          onValueChange={(next) => {
            const value = next[0];
            if (value !== "subsystem" && value !== "face") return;
            stopMoving();
            setGranularity(value);
            viewerRef.current?.setGranularity(value);
          }}
        >
          <Toggle value="subsystem">
            <T context="one whole part of a 3D model">Piece</T>
          </Toggle>
          <Toggle value="face">
            <T context="one flat or curved face of a 3D part">Surface</T>
          </Toggle>
        </ToggleGroup>
        <div className="flex min-w-0 items-center gap-1">
          {mode === "design" && otherDesigns.length > 0 ? (
            <Menu>
              <MenuTrigger render={<Button type="button" size="xs" variant="ghost" />}>
                <T context="button: bring another design into this one as a new part">Add part</T>
              </MenuTrigger>
              <MenuPopup align="end">
                {otherDesigns.map((folder) => (
                  <MenuItem
                    key={folder}
                    onClick={() =>
                      ask(
                        gt`Add ${{ name: designName(folder) }} to this design as a new part.`,
                        `Add: ${folder}`,
                      )
                    }
                  >
                    {designName(folder)}
                  </MenuItem>
                ))}
              </MenuPopup>
            </Menu>
          ) : null}
          {folders.length > (designFolder === null ? 0 : 1) ? (
            <Select value={designFolder ?? ""} onValueChange={chooseDesign}>
              <SelectTrigger aria-label={gt`Design to show`} className="max-w-40" size="xs">
                <SelectValue>
                  {designFolder === null ? <T>New design</T> : designName(designFolder)}
                </SelectValue>
              </SelectTrigger>
              <SelectPopup>
                {folders.map((folder) => (
                  <SelectItem key={folder} value={folder}>
                    {designName(folder)}
                  </SelectItem>
                ))}
              </SelectPopup>
            </Select>
          ) : null}
          {hasMaterials && !covered ? (
            <Button
              type="button"
              size="xs"
              variant={materialsShown ? "secondary" : "ghost"}
              aria-pressed={materialsShown}
              title={gt`Preview approximate material finishes`}
              onClick={() => {
                viewerRef.current?.setMaterialsShown(!materialsShown);
                setMaterialsShown(!materialsShown);
              }}
            >
              <PaintBucketIcon />
              <T>Materials</T>
            </Button>
          ) : null}
          {(mode === "assembly" || mode === "design") && hardwareCount > 0 && !covered ? (
            <Button
              type="button"
              size="xs"
              variant="ghost"
              aria-pressed={!hardwareShown}
              onClick={() => {
                setHardwareShown(!hardwareShown);
                viewerRef.current?.setHardwareShown(!hardwareShown);
              }}
            >
              <BoltIcon />
              {hardwareShown ? <T>Hide screws</T> : <T>Show screws</T>}
            </Button>
          ) : null}
          {shownHistory !== null ? (
            <>
              <Button
                type="button"
                size="icon-xs"
                variant="ghost"
                aria-label={gt`Undo the last change to the design`}
                title={gt`Undo`}
                disabled={stepping || turnRunning || !shownHistory.canUndo}
                onClick={() => step("undo")}
              >
                <Undo2Icon />
              </Button>
              {historyPlace !== null ? (
                <span
                  className={`text-center text-muted-foreground text-xs tabular-nums ${historyPlace.count < 10 ? "min-w-[5ch]" : "min-w-[7ch]"}`}
                >
                  <span className="sr-only">
                    {gt`Version ${{ position: historyPlace.position }} of ${{ count: historyPlace.count }}`}
                  </span>
                  <span aria-hidden="true">
                    {historyPlace.position} / {historyPlace.count}
                  </span>
                </span>
              ) : null}
              <Button
                type="button"
                size="icon-xs"
                variant="ghost"
                aria-label={gt`Redo the change you undid`}
                title={gt`Redo`}
                disabled={stepping || turnRunning || !shownHistory.canRedo}
                onClick={() => step("redo")}
              >
                <Redo2Icon />
              </Button>
            </>
          ) : null}
          <Button
            type="button"
            size="icon-xs"
            variant="ghost"
            aria-label={gt`Reload model`}
            onClick={() => {
              refreshDesigns();
              setReloads((count) => count + 1);
            }}
          >
            <RefreshCwIcon />
          </Button>
        </div>
      </div>
      {!library && harmful && !covered ? (
        <p className="shrink-0 border-b px-3 py-1 text-warning-foreground text-xs">
          <T>
            A piece here could hurt someone if it breaks, and nothing has checked its strength. Test
            it for real, or ask a professional, before anyone relies on it.
          </T>
        </p>
      ) : null}
      {!library && (mode === "assembly" || mode === "design") && pieceCount > 1 && !covered ? (
        <div className="flex shrink-0 items-center gap-2 border-b px-3 py-1">
          <label className="flex min-w-0 flex-1 items-center gap-3 text-muted-foreground text-xs">
            <span className="w-24 shrink-0 truncate">
              <T>Spread parts</T>
            </span>
            <input
              type="range"
              className="settings-slider min-w-0 flex-1"
              min={0}
              max={1}
              step={0.01}
              value={spread}
              disabled={running}
              style={sliderStyle(spread)}
              onChange={(event) => showSpread(Number(event.currentTarget.value))}
            />
          </label>
          <Button
            type="button"
            size="xs"
            variant="ghost"
            disabled={running || spread === 0}
            onClick={() => showSpread(0)}
          >
            <T context="verb: put the spread-out pieces of a 3D model back together">Assemble</T>
          </Button>
        </div>
      ) : null}
      {mode === "simulate" &&
      (joints.length > 0 || gearTrain || hasFreeMotion) &&
      shownKey === modelKey &&
      !covered ? (
        <div className="shrink-0 border-b bg-muted/20 px-3 py-2">
          <div className="flex items-center gap-1">
            <Button
              type="button"
              size="xs"
              variant={running ? "secondary" : "default"}
              aria-pressed={running}
              onClick={togglePhysics}
            >
              {running ? <SquareIcon /> : <PlayIcon />}
              {running ? (
                <T context="button: stop the physics playback of a 3D model">Stop</T>
              ) : (
                <T context="button: run the 3D model under gravity, with its motors on">Play</T>
              )}
            </Button>
            <Button
              type="button"
              size="xs"
              variant="ghost"
              className="w-11"
              aria-label={gt`Speed: ${{ speed: timeScale }} times. Press to change.`}
              onClick={changeTimeScale}
            >
              {`${timeScale}×`}
            </Button>
            {gearTrain && (
              <Button
                size="xs"
                variant={reverse ? "secondary" : "ghost"}
                aria-pressed={reverse}
                disabled={needsReset}
                onClick={() => {
                  viewerRef.current?.setGearDirection(reverse ? 1 : -1);
                  setReverse(!reverse);
                }}
              >
                <T>Reverse</T>
              </Button>
            )}
            <p className="min-w-0 flex-1 text-muted-foreground text-xs">
              {physics === "loading"
                ? gt`Starting physics…`
                : physics === "failed"
                  ? physicsFailure?.phase === "runtime"
                    ? gt`Physics engine unavailable. Reload and try again.`
                    : physicsFailure?.phase === "step"
                      ? gt`Simulation stopped. Check the model before replaying.`
                      : gt`Check the starting pose and model settings, then press Play.`
                  : needsReset
                    ? gt`Press Stop, then Play to start a new run.`
                    : gearTrain
                      ? gt`Transmission preview`
                      : (playbackInfo ?? gt`Stands free: it can swing, slide and tip over.`)}
            </p>
          </div>
          {physics === "failed" && physicsFailure ? (
            <p
              role="alert"
              className="max-h-20 overflow-auto py-1 text-xs text-destructive [overflow-wrap:anywhere]"
            >
              {physicsFailure.detail}
            </p>
          ) : null}
          {joints.some((joint) => joint.kind === "hinge") ? (
            <div className="flex flex-wrap items-center justify-between gap-x-2 text-xs text-muted-foreground">
              <T>Simulation assumes hinges stay attached.</T>
              <Button
                size="xs"
                variant="ghost"
                onClick={() =>
                  request(
                    gt`Check both directions of axial pull at each hinge through its range. Show what keeps it attached, how it assembles and what remains unverified. Repair unintended pull-off and rebuild.`,
                  )
                }
              >
                <T>Draft retention check</T>
              </Button>
            </div>
          ) : null}
          <div className="max-h-28 overflow-y-auto">
            {joints.map((joint) => (
              <JointRow
                key={joint.id}
                joint={joint}
                move={moveJoint}
                disabled={running || !!gearTrain?.couplings}
                livePosition={
                  running && gearTrain?.coupling?.joint === joint.id
                    ? gearState?.jointPosition
                    : running
                      ? gearState?.jointPositions?.get(joint.id)
                      : undefined
                }
              />
            ))}
          </div>
        </div>
      ) : null}
      <div className="flex min-h-0 flex-1 flex-col @xl:flex-row">
        <div className="relative min-h-0 min-w-0 flex-1">
          {library && (
            <div className="absolute inset-0 z-10 overflow-y-auto bg-background p-5 scrollbar-gutter-both">
              <div className="mx-auto max-w-3xl space-y-4 py-4">
                <h2 className="flex items-center gap-3 text-2xl font-semibold tracking-tight">
                  <FolderIcon className="size-6 text-primary" />
                  <T>Design library</T>
                </h2>
                <p className="text-sm text-muted-foreground">
                  <T>
                    Open a design from this workspace. To start a new one, describe it in a new
                    chat.
                  </T>
                </p>
                <div className="flex items-center gap-2">
                  <Input
                    value={query}
                    onChange={(event) => setQuery(event.currentTarget.value)}
                    placeholder={gt`Filter designs`}
                    aria-label={gt`Filter designs`}
                  />
                  <Button
                    type="button"
                    variant="outline"
                    size="sm"
                    aria-label={gt`Reload model`}
                    onClick={() => {
                      refreshDesigns();
                      setReloads((count) => count + 1);
                    }}
                  >
                    <RefreshCwIcon />
                  </Button>
                </div>
                <div className="grid grid-cols-[repeat(auto-fill,minmax(min(100%,14rem),1fr))] gap-3">
                  {matches.map((folder) => (
                    <button
                      type="button"
                      key={folder}
                      onClick={() => chooseDesign(folder)}
                      aria-pressed={folder === designFolder}
                      className="group flex items-center gap-3 rounded-xl border bg-card p-4 text-left hover:border-primary aria-pressed:border-primary/60 aria-pressed:bg-primary/5"
                    >
                      <span className="rounded-lg bg-primary/10 p-2">
                        <BoxIcon className="size-5 shrink-0 text-primary" />
                      </span>
                      <span className="min-w-0">
                        <span className="block truncate text-sm font-medium">
                          {designName(folder).replaceAll(/[-_]/g, " ")}
                        </span>
                        <span className="block truncate font-mono text-muted-foreground text-xs">
                          {folder === PROJECT_ROOT_DESIGN
                            ? DESIGN_FILE
                            : folder + "/" + DESIGN_FILE}
                        </span>
                      </span>
                      {folder === designFolder ? (
                        <CheckIcon className="ml-auto size-4 shrink-0 text-primary" />
                      ) : (
                        <ArrowUpRightIcon className="ml-auto size-4 shrink-0 text-muted-foreground group-hover:text-primary" />
                      )}
                    </button>
                  ))}
                </div>
                {matches.length === 0 && (
                  <p className="text-sm text-muted-foreground">
                    {searching
                      ? gt`Looking for designs…`
                      : designSearch.error
                        ? gt`Could not load designs.`
                        : gt`No designs found.`}
                  </p>
                )}
                <Link
                  to="/settings/providers"
                  className="inline-flex items-center gap-2 text-sm text-primary"
                >
                  <SettingsIcon className="size-4" />
                  <T>Manage providers</T>
                </Link>
              </div>
            </div>
          )}
          {unavailable ? null : (
            <div key={designFolder ?? ""} ref={mountViewer} className="absolute inset-0" />
          )}
          {drawingBoard ? (
            <div className="absolute inset-0 flex flex-col overflow-auto bg-background p-6 scrollbar-gutter-both">
              <div className="m-auto flex w-full max-w-sm flex-col items-center gap-3 text-center">
                <div className="w-3/4 max-w-64">
                  <WorkshopPlate running={agentWorking} />
                </div>
                <h2 className="font-serif text-3xl tracking-tight">
                  {turnRunning
                    ? gt`Waiting for the first build`
                    : isDraft
                      ? gt`Your drawing board`
                      : gt`No model to review yet`}
                </h2>
                <p className="max-w-xs text-sm leading-relaxed text-muted-foreground">
                  {turnRunning
                    ? gt`The model and its checks will appear here as your agent works.`
                    : isDraft
                      ? gt`Send your brief in chat. When the model appears, select a part or face to ask for changes.`
                      : gt`Check the last agent message for a question or a build error. You can continue in this chat.`}
                </p>
                {!turnRunning && !isDraft && designFolder ? (
                  <Button
                    variant="outline"
                    onClick={() =>
                      request(
                        gt`Fix the failed design checks and rerun them without changing the requirements.`,
                      )
                    }
                  >
                    <T>Draft fix request</T>
                  </Button>
                ) : null}
              </div>
            </div>
          ) : library ? null : covered && !unavailable && brief !== null && !brief.built ? (
            <div className="absolute inset-0 flex flex-col gap-3 overflow-y-auto bg-background p-4">
              <p className="font-medium text-sm">{brief.name}</p>
              {brief.purpose ? (
                <p className="text-muted-foreground text-sm">{brief.purpose}</p>
              ) : null}
              {brief.question ? (
                <div className="rounded-md border p-3">
                  <p className="text-muted-foreground text-xs">
                    <T>One question before it is designed:</T>
                  </p>
                  <p className="text-sm">{brief.question}</p>
                </div>
              ) : (
                <p className="text-muted-foreground text-xs">
                  <T>The pieces appear here once they are built.</T>
                </p>
              )}
            </div>
          ) : covered ? (
            <div className="absolute inset-0 flex bg-background">
              <Empty size="compact">
                <EmptyHeader>
                  <EmptyTitle>
                    {unavailable ? (
                      <T>3D view unavailable</T>
                    ) : missing && !brief?.built ? (
                      <T>Nothing to show yet</T>
                    ) : (
                      <T>Model could not be read</T>
                    )}
                  </EmptyTitle>
                  {unavailable || !brief?.built ? (
                    <EmptyDescription>
                      {unavailable ? (
                        <T>This browser could not start WebGL.</T>
                      ) : (
                        <T>Say what you want to make and it will appear here.</T>
                      )}
                    </EmptyDescription>
                  ) : null}
                </EmptyHeader>
              </Empty>
            </div>
          ) : null}
        </div>
        {!library && mode !== "design" && designFolder !== null && moving === null ? (
          <div className="flex max-h-[46%] min-h-0 shrink-0 flex-col overflow-y-auto border-t bg-card @xl:max-h-none @xl:w-72 @4xl:w-88 @xl:border-t-0 @xl:border-l">
            {mode === "assembly" ? (
              <AssemblyInspector
                parts={covered ? [] : parts}
                joints={covered ? [] : joints}
                selection={selection}
                onHiddenChange={(ids) => viewerRef.current?.setHiddenParts(ids)}
                onSelect={(id) => viewerRef.current?.selectPart(id)}
              />
            ) : mode === "simulate" ? (
              <SimulationInspector
                train={shownKey === modelKey && !covered ? gearTrain : null}
                state={gearState}
                brief={currentBrief}
                onAsk={request}
              />
            ) : mode === "compare" || mode === "export" ? (
              <RevisionInspector
                key={historyKey}
                mode={mode}
                environmentId={props.environmentId}
                resource={resource}
                folder={designFolder}
                brief={currentBrief}
                history={currentHistory}
                onExport={canWrite && canExecute && currentBrief ? createPackage : undefined}
                exporting={exporting}
                receipt={receipt?.key === exportKey ? receipt : null}
                workspaceRoot={props.workspaceRoot}
                onAsk={request}
              />
            ) : null}
          </div>
        ) : null}
      </div>
      <div
        className={
          library || drawingBoard
            ? "hidden"
            : "flex min-h-12 shrink-0 items-center gap-2 border-t px-3 py-2"
        }
      >
        {moving !== null ? (
          <>
            <p className="min-w-0 flex-1 text-xs">
              <T>
                Click where{" "}
                <span className="font-mono">
                  <Var>{moving}</Var>
                </span>{" "}
                should go.
              </T>
            </p>
            <Button type="button" size="xs" variant="ghost" onClick={stopMoving}>
              <T>Cancel</T>
            </Button>
          </>
        ) : selection === null ? (
          <p className="text-muted-foreground text-xs">
            {shownKey === null ? null : <T>Click a piece to talk about just that piece.</T>}
          </p>
        ) : (
          <>
            <div className="min-w-0 flex-1">
              <p className="truncate font-mono text-xs">{selectionId(selection)}</p>
              {selection.kind === "face" ? (
                <p className="truncate text-muted-foreground text-xs">
                  {faceSummary(selection.entity)}
                </p>
              ) : null}
              {looseAttachment ? (
                <p className="text-warning-foreground text-xs">
                  <T>
                    Not attached yet: <Var>{looseAttachment}</Var>
                  </T>
                </p>
              ) : null}
              {drivesFrom ? (
                <p className="truncate text-muted-foreground text-xs">
                  {drivesFrom.gearboxRatio !== null
                    ? gt`Built-in ${{ ratio: Math.round(drivesFrom.gearboxRatio) }}:1 gearbox drives the ${{ piece: drivesFrom.piece.replaceAll("_", " ") }} directly.`
                    : drivesFrom.via !== null
                      ? gt`Drives the ${{ piece: drivesFrom.piece.replaceAll("_", " ") }} through ${{ via: drivesFrom.via }}.`
                      : gt`Drives the ${{ piece: drivesFrom.piece.replaceAll("_", " ") }} directly.`}
                </p>
              ) : drivenThrough ? (
                <p className="truncate text-muted-foreground text-xs">
                  {drivenThrough.gearboxRatio !== null
                    ? gt`Turned by ${{ motor: drivenThrough.drive ?? drivenThrough.drivenBy ?? "" }}, through its built-in ${{ ratio: Math.round(drivenThrough.gearboxRatio) }}:1 gearbox.`
                    : gt`Turned by ${{ motor: drivenThrough.drive ?? drivenThrough.drivenBy ?? "" }}.`}
                </p>
              ) : null}
              {driveJoint ? (
                <p className="text-muted-foreground text-xs">
                  {driveJoint.motion === "pass"
                    ? driveJoint.fullTurn
                      ? gt`Full rotation checked.`
                      : gt`Its whole range checked.`
                    : driveJoint.motion === "fail"
                      ? gt`It hits something in its range.`
                      : null}{" "}
                  {driveJoint.work === null ? null : driveJoint.work.status === "pass" ? (
                    gt`Torque in ${{ load: driveJoint.work.against ?? "" }} checked.`
                  ) : driveJoint.work.status === "fail" ? (
                    <span className="text-warning-foreground">
                      {gt`Too much for this motor in ${{ load: driveJoint.work.against ?? "" }}.`}
                    </span>
                  ) : driveJoint.work.against !== null ? (
                    <span className="text-warning-foreground">
                      {gt`Torque in ${{ load: driveJoint.work.against }} still needs verification.`}
                    </span>
                  ) : (
                    <span className="text-warning-foreground">
                      {gt`What it works against is not known yet.`}
                    </span>
                  )}
                </p>
              ) : null}
              {selectedJoint?.drive && selectedJoint.drivenBy === null ? (
                <p className="truncate text-muted-foreground text-xs">
                  <T>
                    Moved by <Var>{selectedJoint.drive}</Var>.
                  </T>
                </p>
              ) : null}
              {selectedMaking?.made === "buy" ? (
                <p className="truncate text-muted-foreground text-xs">
                  <T>Bought ready-made.</T>
                </p>
              ) : selectedMaking?.printing ? (
                <p className="truncate text-muted-foreground text-xs">
                  {selectedMaking.printing === 1
                    ? gt`Easy to make: prints with no supports.`
                    : selectedMaking.printing === 2
                      ? gt`Prints with some supports.`
                      : selectedMaking.printing === 3
                        ? gt`Hard to print: needs a lot of support. Splitting it would help.`
                        : selectedMaking.printing === 4
                          ? gt`Needs a workshop: it can't be printed.`
                          : gt`Too big for the printer: it needs splitting.`}
                </p>
              ) : null}
              {selectedMaking?.risk ? (
                <p
                  className={
                    selectedMaking.risk >= HARMFUL_RISK
                      ? "text-warning-foreground text-xs"
                      : "truncate text-muted-foreground text-xs"
                  }
                >
                  {gt`Harm if it breaks: ${{ rating: selectedMaking.risk }} of 10.`}
                  {selectedMaking.risk >= HARMFUL_RISK
                    ? ` ${selectedMaking.riskWhy ?? ""} ${gt`Its strength is not checked.`}`
                    : null}
                </p>
              ) : null}
              {selectedJoint?.drive === null && selectedJoint.hold !== null ? (
                <p className="truncate text-muted-foreground text-xs">
                  {selectedJoint.hold.trim().toLowerCase() === "free" ? (
                    <T>Moves freely.</T>
                  ) : (
                    <T>
                      Held by <Var>{selectedJoint.hold}</Var>.
                    </T>
                  )}
                </p>
              ) : null}
              {selectedJoint?.needs ? (
                <p className="truncate text-muted-foreground text-xs">
                  {selectedJoint.kind === "hinge"
                    ? gt`Takes ${{ amount: Number(selectedJoint.needs.toPrecision(2)) }} N mm of turning force to hold up.`
                    : gt`Takes ${{ amount: Number(selectedJoint.needs.toPrecision(2)) }} N of force to hold up.`}
                </p>
              ) : null}
              <p className="text-muted-foreground text-xs">
                <T>What you type next is about this piece.</T>
              </p>
              {selection.kind === "face" && !selection.entity.stable ? (
                <p className="text-warning-foreground text-xs">
                  <T>Untagged face: its ID changes when the geometry does.</T>
                </p>
              ) : null}
            </div>
            {pieceCount > 1 ? (
              <Button
                type="button"
                size="xs"
                variant="outline"
                onClick={() => {
                  setMoving(
                    selection.kind === "face" ? selection.entity.subsystem : selection.subsystem,
                  );
                  viewerRef.current?.setTargeting(true);
                }}
              >
                <T context="button: choose another piece of the 3D model to put this piece on">
                  Put on…
                </T>
              </Button>
            ) : null}
            <Button
              type="button"
              size="xs"
              variant="ghost"
              onClick={() => {
                viewerRef.current?.clearSelection();
                setSelection(null);
              }}
            >
              <T>Whole design</T>
            </Button>
          </>
        )}
      </div>
    </div>
  );
}
