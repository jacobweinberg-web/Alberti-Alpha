import {
  AmbientLight,
  Box3,
  Color,
  DirectionalLight,
  EdgesGeometry,
  Group,
  LineBasicMaterial,
  LineSegments,
  Matrix4,
  Mesh,
  MeshStandardMaterial,
  Object3D,
  PerspectiveCamera,
  Raycaster,
  Scene,
  SRGBColorSpace,
  Vector2,
  Vector3,
  WebGLRenderer,
} from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";

import {
  readFaceEntity,
  selectionId,
  type FaceEntity,
  type Granularity,
  type Point,
  type Selection,
} from "./entity.ts";
import { clampToRange, type Joint, jointMotions, readJoints } from "./joints.ts";
import { type PieceMaking, readMaking } from "./making.ts";
import { createStudio, readFinish } from "./materials.ts";
import { createFloorGrid } from "./grid.ts";
import { createLoopPlayback } from "./chainPlayback.ts";
import { coupledMotions, readGearTrain, type GearTrain, type GearState } from "./gearTrain.ts";
import { readSurfaceFriction } from "./joints.ts";
import { hardwarePoints, readCollisionHulls } from "./contactFilter.ts";
import { readInertia } from "./inertia.ts";
import { createPreview } from "./preview.ts";
import { type createSimulation, loadRapier, type PhysicsPiece } from "./physics.ts";
import { spreadOffsets } from "./spread.ts";

export type PhysicsState = "loading" | "playing" | "stopped" | "failed";
export type PhysicsFailure = { phase: "runtime" | "setup" | "step"; detail: string };

function failure(phase: PhysicsFailure["phase"], error: unknown): PhysicsFailure {
  return { phase, detail: error instanceof Error ? error.message : String(error) };
}

export interface ViewerPart {
  readonly id: string;
  readonly materialName: string | null;
  /** Local mesh extents in XYZ order. Fasteners contribute to mass but not these dimensions. */
  readonly sizeMm: Point | null;
  readonly massG: number | null;
  readonly hardwareCount: number;
  readonly making: PieceMaking | null;
}

export interface ModelViewer {
  /** Replaces the model. The camera, the selection and the spread carry over when they still apply. */
  readonly load: (glb: ArrayBuffer) => Promise<void>;
  readonly setGranularity: (granularity: Granularity) => void;
  /** Moves the drawn pieces apart, from 0 (assembled) to 1 (fully spread). The model is untouched. */
  readonly setSpread: (amount: number) => void;
  /** Moves a joint to a position inside its range. Drawn only: the design stays as built. */
  readonly setJoint: (id: string, position: number) => void;
  readonly clearSelection: () => void;
  readonly selectPart: (id: string) => void;
  /** Visibility is local to this model and does not change simulation geometry. */
  readonly setHiddenParts: (ids: readonly string[]) => void;
  /** While on, a click reports the face under it through `onTarget` and leaves the selection alone. */
  readonly setTargeting: (on: boolean) => void;
  readonly resize: (width: number, height: number, pixelRatio: number) => void;
  /**
   * Runs the design under gravity from the pose shown. Motion comes from gravity, applied loads
   * and explicit commands. Spread and joint moves wait until it stops.
   */
  readonly playPhysics: () => Promise<void>;
  /** Stops physics and puts every piece back where it was before play. */
  readonly stopPhysics: () => void;
  /** How fast physics runs against the clock, from 0.25 to 4. */
  readonly setTimeScale: (scale: number) => void;
  readonly setGearDirection: (direction: 1 | -1) => void;
  /** Shows or hides screws, nuts and washers. They still count in the build's checks. */
  readonly setHardwareShown: (shown: boolean) => void;
  /** Show illustrative material finishes in place of the default part colors where available. */
  readonly setMaterialsShown: (shown: boolean) => void;
  readonly dispose: () => void;
}

interface PhysicsRun {
  sim: ReturnType<typeof createPreview> | null;
  lastReading: number;
  frame: number | null;
  last: number;
}

interface PartMaterials {
  readonly base: MeshStandardMaterial;
  readonly hover: MeshStandardMaterial;
  readonly selected: MeshStandardMaterial;
  readonly finish: MeshStandardMaterial | null;
}

interface Pickable {
  readonly mesh: Mesh;
  readonly entity: FaceEntity;
  readonly materials: PartMaterials;
  readonly edges: LineSegments;
  /** Where the face is drawn assembled, in its parent's frame. */
  readonly assembled: Vector3;
  /** How far the face moves fully spread, in its parent's frame. */
  readonly spread: Vector3;
}

const CLICK_SLOP_PX = 4;
const EDGE_ANGLE_DEG = 25;
const SELECTED_COLOR = new Color(0xd72d58);
// Physics redraws for as long as anything moves, so like joint playback it is held to a rate
// that looks smooth and no more.
const FRAME_MS = 1000 / 30;

/**
 * Mounts a viewer in `host` on a canvas of its own. A canvas whose WebGL context was released
 * cannot start another, so a remount must never reuse one.
 */
export function createModelViewer(options: {
  /** A positioned element; the canvas fills it. */
  readonly host: HTMLElement;
  readonly label: string;
  readonly onSelect: (selection: Selection | null) => void;
  readonly onHover?: (selection: Selection | null) => void;
  /** The face clicked while targeting, and the clicked point in its piece's own frame. */
  readonly onTarget?: (entity: FaceEntity, pointMm: Point) => void;
  /** Called with the number of pieces each time a model is shown. */
  readonly onLoad?: (model: {
    readonly pieces: number;
    readonly parts: readonly ViewerPart[];
    readonly hasMaterials: boolean;
    readonly joints: readonly Joint[];
    readonly gearTrain: GearTrain | null;
    /** How many screws, nuts and washers the design has. */
    readonly hardware: number;
    /** Each piece's making and harm rating, by piece ID, where the build gives them. */
    readonly making: ReadonlyMap<string, PieceMaking>;
    /** The design says it is held down; otherwise it stands free on the floor and can tip. */
    readonly mounted: boolean;
    readonly mounting: string | null;
    readonly controlLink: string | null;
    readonly hasFreeMotion?: boolean;
  }) => void;
  readonly onPhysics?: (state: PhysicsState, problem?: PhysicsFailure) => void;
  readonly onGearState?: (state: GearState | null) => void;
  readonly onUnavailable: () => void;
}): ModelViewer {
  const canvas = options.host.ownerDocument.createElement("canvas");
  canvas.setAttribute("aria-label", options.label);
  canvas.style.cssText =
    "position:absolute;inset:0;width:100%;height:100%;display:block;touch-action:none";
  const renderer = new WebGLRenderer({ canvas, alpha: true, antialias: true });
  options.host.append(canvas);
  renderer.outputColorSpace = SRGBColorSpace;
  const scene = new Scene();
  const camera = new PerspectiveCamera(35, 1, 0.1, 10_000);
  // The key light rides on the camera so the side being looked at is always lit.
  const key = new DirectionalLight(0xffffff, 2.2);
  key.position.set(0.4, 0.8, 1);
  camera.add(key);
  scene.add(camera, new AmbientLight(0xffffff, 1.1));
  const edgeMaterial = new LineBasicMaterial({ color: 0x1b1f24, transparent: true, opacity: 0.55 });
  const finishEdges = new LineBasicMaterial({ color: 0x19232d, transparent: true, opacity: 0.12 });
  const grid = createFloorGrid();
  grid.mesh.visible = false;
  scene.add(grid.mesh);
  /** The design's lowest point at rest, in the scene's frame: the floor it stands on. */
  let floorY = 0;

  let disposed = false;
  let frame: number | null = null;
  const invalidate = () => {
    if (disposed || frame !== null) return;
    frame = requestAnimationFrame(() => {
      frame = null;
      if (disposed) return;
      try {
        grid.update(floorY, camera.position, controls.target);
        renderer.render(scene, camera);
      } catch {
        options.onUnavailable();
      }
    });
  };

  // Damping would need a frame every tick; without it the scene repaints only on input.
  const controls = new OrbitControls(camera, canvas);
  controls.enableDamping = false;
  controls.addEventListener("change", invalidate);

  let root: Group | null = null;
  let pickables: Pickable[] = [];
  /** Screws, nuts and washers: shown with their piece, never picked. */
  let fittings: Pick<Pickable, "mesh" | "assembled" | "spread">[] = [];
  let hardwareShown = true;
  let materialsShown = false;
  let studio: ReturnType<typeof createStudio> | undefined;
  /** Each piece's node, and where the build put it, in the design's frame. */
  let parts = new Map<string, { node: Object3D; rest: Matrix4 }>();
  let joints: readonly Joint[] = [];
  let inputs: NonNullable<Parameters<typeof createSimulation>[1]["inputs"]> = {};
  let gearTrain: GearTrain | null = null;
  let loops: ReturnType<typeof createLoopPlayback> = [];
  let gearDirection: 1 | -1 | null = null;
  let invalidGears = false;
  /** The design says it is held down, so physics keeps what no joint moves where it is. */
  let mounted = false;
  const jointPositions = new Map<string, number>();
  let granularity: Granularity = "subsystem";
  let hovered: Selection | null = null;
  let selected: Selection | null = null;
  let spread = 0;
  let targeting = false;
  let loadToken = 0;
  let physics: PhysicsRun | null = null;
  let timeScale = 1;

  const covers = (selection: Selection | null, pickable: Pickable) =>
    selection !== null &&
    (selection.kind === "face"
      ? selection.entity.id === pickable.entity.id
      : selection.subsystem === pickable.entity.subsystem);

  const paint = () => {
    for (const pickable of pickables) {
      const { base, selected: highlight, hover, finish } = pickable.materials;
      const material = covers(selected, pickable)
        ? highlight
        : covers(hovered, pickable)
          ? hover
          : materialsShown && finish
            ? finish
            : base;
      if (material === finish && !finish.envMap) {
        if (studio === undefined) studio = createStudio(renderer);
        if (studio) finish.envMap = studio.texture;
        // Without an HDR render target, metals need diffuse light to remain visible.
        else finish.metalness = Math.min(finish.metalness, 0.35);
      }
      pickable.mesh.material = material;
      pickable.edges.material = material === finish ? finishEdges : edgeMaterial;
    }
    invalidate();
  };

  const placePieces = () => {
    const shown = physics?.sim ? 0 : spread;
    for (const pickable of pickables) {
      pickable.mesh.position.copy(pickable.assembled);
      if (shown > 0) pickable.mesh.position.addScaledVector(pickable.spread, shown);
    }
    for (const fitting of fittings) {
      fitting.mesh.position.copy(fitting.assembled);
      if (shown > 0) fitting.mesh.position.addScaledVector(fitting.spread, shown);
    }
    // Picking reads world matrices, and the pointer can move before the next frame updates them.
    root?.updateMatrixWorld();
    invalidate();
  };

  /** Puts each piece where `motions` moves it from rest; a piece with none goes back to rest. */
  const placeParts = (motions: ReadonlyMap<string, Matrix4>) => {
    for (const [piece, { node, rest }] of parts) {
      const motion = motions.get(piece);
      (motion ? motion.clone().multiply(rest) : rest).decompose(
        node.position,
        node.quaternion,
        node.scale,
      );
    }
    root?.updateMatrixWorld();
    invalidate();
  };
  const moveJoints = () => {
    const motions = jointMotions(joints, jointPositions);
    const coupling = gearTrain?.coupling;
    if (gearTrain && coupling) {
      const joint = joints.find((j) => j.id === coupling.joint)!;
      const position =
        (jointPositions.get(joint.id) ?? 0) * (joint.kind === "hinge" ? Math.PI / 180 : 0.001);
      coupledMotions({ ...gearTrain, coupling }, motions, position, 0);
    }
    placeParts(motions);
  };

  /** Each piece's faces as triangles in the design's frame at rest, with its mass if the build has it. */
  const physicsPieces = (): PhysicsPiece[] =>
    [...parts].map(([id, { node, rest }]) => {
      const corners: number[] = [];
      const local = new Matrix4();
      const corner = new Vector3();
      for (const { mesh, entity, assembled } of pickables) {
        if (entity.subsystem !== id) continue;
        local.compose(assembled, mesh.quaternion, mesh.scale).premultiply(rest);
        const position = mesh.geometry.getAttribute("position");
        const index = mesh.geometry.getIndex();
        for (let i = 0; i < (index ?? position).count; i++) {
          corner.fromBufferAttribute(position, index ? index.getX(i) : i).applyMatrix4(local);
          corners.push(corner.x, corner.y, corner.z);
        }
      }
      const extras: Record<string, unknown> = node.userData;
      const { mass_g: massG, center_of_mass_mm: center } = extras;
      if (massG != null && (typeof massG !== "number" || !Number.isFinite(massG) || massG <= 0))
        throw new Error(`Invalid mass on ${id}`);
      const centerOfMass =
        Array.isArray(center) && center.length === 3 && center.every(Number.isFinite)
          ? new Vector3(...center).applyMatrix4(rest)
          : null;
      return {
        id,
        contact: extras.contact === true,
        surfaceFriction: readSurfaceFriction(extras.surface_friction),
        hardware: fittings
          .filter(({ mesh }) => mesh.parent === node)
          .map(({ mesh, assembled }) => hardwarePoints(mesh, rest, assembled)),
        collisionHulls: readCollisionHulls(extras.collision_hulls_mm, rest),
        inertia: readInertia(extras.inertia_g_mm2, rest),
        triangles: Float32Array.from(corners),
        massG: massG ?? null,
        centerOfMassMm: centerOfMass ? [centerOfMass.x, centerOfMass.y, centerOfMass.z] : null,
      };
    });

  const tick = (now: number) => {
    const run = physics;
    if (!run?.sim) return;
    const elapsed = now - run.last;
    if (elapsed < FRAME_MS) {
      run.frame = requestAnimationFrame(tick);
      return;
    }
    run.last = now;
    // A tab that was hidden resumes where it stopped, not where the clock says it would be.
    try {
      run.sim.advance((Math.min(elapsed, 100) / 1000) * timeScale);
      if ("drivenAngle" in run.sim)
        for (const loop of loops) loop.update(run.sim.drivenAngle(loop.source));
      placeParts(run.sim.motions());
      if ("state" in run.sim && (now - run.lastReading >= 100 || run.sim.settled())) {
        run.lastReading = now;
        options.onGearState?.(run.sim.state());
      }
      run.frame = run.sim.settled() ? null : requestAnimationFrame(tick);
    } catch (error) {
      endPhysics();
      placePieces();
      moveJoints();
      options.onPhysics?.("failed", failure("step", error));
    }
  };
  const endPhysics = () => {
    const run = physics;
    if (!run) return;
    physics = null;
    for (const loop of loops) loop.stop();
    if (run.frame !== null) cancelAnimationFrame(run.frame);
    if (run.sim && "free" in run.sim) run.sim.free();
    if (!disposed && run.sim && "state" in run.sim) options.onGearState?.(null);
    if (!disposed) options.onPhysics?.("stopped");
  };

  const toSelection = (entity: FaceEntity): Selection =>
    granularity === "face" || targeting
      ? { kind: "face", entity }
      : { kind: "subsystem", subsystem: entity.subsystem };

  const raycaster = new Raycaster();
  const hitAt = (event: PointerEvent) => {
    const rect = canvas.getBoundingClientRect();
    if (!rect.width || !rect.height) return null;
    const point = new Vector2(
      ((event.clientX - rect.left) / rect.width) * 2 - 1,
      1 - ((event.clientY - rect.top) / rect.height) * 2,
    );
    raycaster.setFromCamera(point, camera);
    // Three's raycaster does not check ancestor visibility.
    const meshes = [];
    for (const { mesh } of pickables) {
      if (mesh.parent?.visible !== false) meshes.push(mesh);
    }
    const hit = raycaster.intersectObjects(meshes, false)[0];
    const pickable = hit && pickables.find((candidate) => candidate.mesh === hit.object);
    return pickable ? { pickable, point: hit.point } : null;
  };
  const pick = (event: PointerEvent): Selection | null => {
    const hit = hitAt(event);
    return hit ? toSelection(hit.pickable.entity) : null;
  };

  const sameSelection = (a: Selection | null, b: Selection | null) =>
    a === b || (a !== null && b !== null && a.kind === b.kind && selectionId(a) === selectionId(b));

  let pressed: { x: number; y: number } | null = null;
  const pointerMove = (event: PointerEvent) => {
    if (event.buttons !== 0) return;
    const next = pick(event);
    if (sameSelection(next, hovered)) return;
    hovered = next;
    options.onHover?.(hovered);
    paint();
  };
  const pointerLeave = () => {
    if (hovered === null) return;
    hovered = null;
    options.onHover?.(null);
    paint();
  };
  const pointerDown = (event: PointerEvent) => {
    pressed = event.button === 0 ? { x: event.clientX, y: event.clientY } : null;
  };
  const toggleSelection = (next: Selection | null) => {
    selected = sameSelection(next, selected) ? null : next;
    options.onSelect(selected);
    paint();
  };
  const pointerUp = (event: PointerEvent) => {
    const start = pressed;
    pressed = null;
    // A press that travelled was an orbit, not a click.
    if (!start || Math.hypot(event.clientX - start.x, event.clientY - start.y) > CLICK_SLOP_PX)
      return;
    if (targeting) {
      const hit = hitAt(event);
      if (!hit) return;
      // A face's vertices are in its piece's frame, so the mesh's own frame is that frame too.
      const { x, y, z } = hit.pickable.mesh.worldToLocal(hit.point.clone());
      options.onTarget?.(hit.pickable.entity, [x, y, z]);
      return;
    }
    toggleSelection(pick(event));
  };
  const contextLost = (event: Event) => {
    event.preventDefault();
    options.onUnavailable();
  };
  canvas.addEventListener("pointermove", pointerMove);
  canvas.addEventListener("pointerleave", pointerLeave);
  canvas.addEventListener("pointerdown", pointerDown);
  canvas.addEventListener("pointerup", pointerUp);
  canvas.addEventListener("webglcontextlost", contextLost);

  const disposeModel = () => {
    if (!root) return;
    for (const loop of loops) loop.dispose();
    loops = [];
    scene.remove(root);
    root.traverse((object) => {
      if (object instanceof Mesh || object instanceof LineSegments) object.geometry.dispose();
    });
    for (const materials of new Set(pickables.map((face) => face.materials))) {
      materials.base.dispose();
      materials.hover.dispose();
      materials.selected.dispose();
      materials.finish?.dispose();
    }
    root = null;
    pickables = [];
    fittings = [];
    parts = new Map();
  };

  const framingScale = (aspect: number) => {
    const halfVertical = (camera.fov * Math.PI) / 360;
    return 1 / Math.sin(Math.atan(Math.tan(halfVertical) * Math.min(1, aspect)));
  };

  const frameModel = (model: Group) => {
    const bounds = new Box3().setFromObject(model);
    if (bounds.isEmpty()) return;
    const center = bounds.getCenter(new Vector3());
    const radius = bounds.getSize(new Vector3()).length() / 2;
    // A pane taller than it is wide is limited by its horizontal field of view.
    const distance = radius * framingScale(camera.aspect);
    camera.position
      .copy(center)
      .add(new Vector3(1, 0.8, 1).normalize().multiplyScalar(distance * 1.15));
    camera.near = distance / 100;
    camera.far = distance * 100;
    camera.updateProjectionMatrix();
    controls.target.copy(center);
    controls.update();
  };

  return {
    async load(glb) {
      const token = ++loadToken;
      const gltf = await new GLTFLoader().parseAsync(glb, "");
      if (disposed || token !== loadToken) return;

      const first = root === null;
      endPhysics();
      disposeModel();
      const pieces = new Map<
        string,
        {
          materials: PartMaterials;
          faces: Pick<Pickable, "mesh" | "entity">[];
        }
      >();
      const hardware: Mesh[] = [];
      gltf.scene.traverse((object) => {
        if (!(object instanceof Mesh)) return;
        if (object.userData.hardware) {
          object.geometry.computeVertexNormals();
          object.visible = hardwareShown;
          hardware.push(object);
          return;
        }
        const entity = readFaceEntity(object.userData);
        if (!entity) return;
        let piece = pieces.get(entity.subsystem);
        if (!piece) {
          const source = Array.isArray(object.material) ? object.material[0] : object.material;
          const color = source instanceof MeshStandardMaterial ? source.color : new Color(0x8c9eb2);
          const make = (tint: Color) =>
            new MeshStandardMaterial({ color: tint, metalness: 0.1, roughness: 0.6 });
          piece = {
            materials: {
              base: make(color.clone()),
              hover: make(color.clone().lerp(SELECTED_COLOR, 0.35)),
              selected: make(SELECTED_COLOR.clone()),
              finish: readFinish(object.userData.gltfExtensions, gltf.parser.json.materials),
            },
            faces: [],
          };
          pieces.set(entity.subsystem, piece);
        }
        // The engine exports positions only; smooth normals keep curved faces from looking faceted.
        object.geometry.computeVertexNormals();
        piece.faces.push({ mesh: object, entity });
      });
      // Box3 reads world matrices, which a freshly parsed scene has not worked out yet.
      gltf.scene.updateMatrixWorld();
      const groups = [...pieces.values()];
      const offsets = spreadOffsets(
        groups.map(({ faces }) => {
          const box = new Box3();
          for (const face of faces) box.expandByObject(face.mesh);
          const { min, max } = box;
          return { min: [min.x, min.y, min.z], max: [max.x, max.y, max.z] };
        }),
      );
      const spreadOf = (mesh: Mesh, offset: Vector3) => {
        const to = mesh.getWorldPosition(new Vector3()).add(offset);
        return (mesh.parent?.worldToLocal(to) ?? to).sub(mesh.position);
      };
      const pieceOffsets = new Map(
        [...pieces.keys()].map((piece, index) => [
          piece,
          new Vector3(...(offsets[index] ?? [0, 0, 0])),
        ]),
      );
      // A fastener hangs under one piece's node and spreads with that piece.
      fittings = hardware.map((mesh) => {
        const piece: unknown = mesh.parent?.userData.subsystem;
        const offset = typeof piece === "string" ? pieceOffsets.get(piece) : undefined;
        return {
          mesh,
          assembled: mesh.position.clone(),
          spread: offset ? spreadOf(mesh, offset) : new Vector3(),
        };
      });
      // Offsets are in world space; each face moves in its parent's frame.
      const next = groups.flatMap(({ faces, materials }, index) => {
        const offset = new Vector3(...(offsets[index] ?? [0, 0, 0]));
        return faces.map(({ mesh, entity }): Pickable => {
          const spreadTo = mesh.getWorldPosition(new Vector3()).add(offset);
          const edges = new LineSegments(
            new EdgesGeometry(mesh.geometry, EDGE_ANGLE_DEG),
            edgeMaterial,
          );
          edges.raycast = () => {};
          mesh.add(edges);
          return {
            mesh,
            entity,
            materials,
            edges,
            assembled: mesh.position.clone(),
            spread: (mesh.parent?.worldToLocal(spreadTo) ?? spreadTo).sub(mesh.position),
          };
        });
      });
      root = gltf.scene;
      pickables = next;
      // A piece's faces share one parent node, placed where the build put the piece.
      for (const { mesh, entity } of next) {
        const node = mesh.parent;
        if (node && !parts.has(entity.subsystem)) {
          parts.set(entity.subsystem, { node, rest: node.matrix.clone() });
        }
      }
      inputs = gltf.asset.extras ?? {};
      joints = readJoints(gltf.asset.extras);
      const extras: unknown = gltf.asset.extras;
      gearTrain = readGearTrain(extras, new Set(parts.keys()), joints);
      if (gearTrain?.couplings) jointPositions.clear();
      gearDirection = null;
      invalidGears =
        (!gearTrain && joints.some((j) => j.gearInertia !== undefined)) ||
        (typeof extras === "object" &&
          extras !== null &&
          "gear_train" in extras &&
          extras.gear_train != null &&
          !gearTrain);
      mounted =
        typeof extras === "object" &&
        extras !== null &&
        "mounted" in extras &&
        typeof extras.mounted === "string" &&
        extras.mounted.trim() !== "";
      for (const id of jointPositions.keys()) {
        const joint = joints.find((candidate) => candidate.id === id);
        if (joint) jointPositions.set(id, clampToRange(joint, jointPositions.get(id) ?? 0));
        else jointPositions.delete(id);
      }
      scene.add(root);
      root.updateMatrixWorld();
      const rest = new Box3().setFromObject(root);
      floorY = rest.isEmpty() ? 0 : rest.min.y;
      grid.mesh.visible = !rest.isEmpty();
      if (first) frameModel(root);
      if (gearTrain) loops = createLoopPlayback(gearTrain, parts, SELECTED_COLOR);
      placePieces();
      moveJoints();

      hovered = null;
      const kept = selected;
      const survivor = kept && pickables.find((pickable) => covers(kept, pickable));
      if (kept && !survivor) {
        // The selected entity did not survive the rebuild, so the prompt must not point at it.
        selected = null;
        options.onSelect(null);
      } else if (kept?.kind === "face" && survivor) {
        // Same ID, rebuilt face: its area or diameter may have changed.
        selected = { kind: "face", entity: survivor.entity };
        options.onSelect(selected);
      }
      paint();
      const making = new Map<string, PieceMaking>();
      const inventory: ViewerPart[] = [];
      for (const [id, { node }] of parts) {
        const read = readMaking(node.userData);
        if (read) making.set(id, read);
        const mass: unknown = node.userData.mass_g;
        const materialName: unknown = node.userData.material_name;
        const box = new Box3();
        // The engine emits each face's vertices in the piece frame, before spread or joint poses.
        for (const { mesh } of pieces.get(id)?.faces ?? []) {
          if (!mesh.geometry.boundingBox) mesh.geometry.computeBoundingBox();
          if (mesh.geometry.boundingBox) box.union(mesh.geometry.boundingBox);
        }
        const size = box.getSize(new Vector3()).toArray();
        inventory.push({
          id,
          materialName: typeof materialName === "string" ? materialName.trim() || null : null,
          sizeMm: !box.isEmpty() && size.every(Number.isFinite) ? size : null,
          massG: typeof mass === "number" && mass >= 0 && Number.isFinite(mass) ? mass : null,
          hardwareCount: node.children.filter((child) => child.userData.hardware).length,
          making: read,
        });
      }
      const programs: unknown[] = Array.isArray(inputs.simulation_controllers)
        ? inputs.simulation_controllers.slice(0, 64)
        : [inputs.simulation_controller];
      const controlLink =
        programs
          .flatMap((program) =>
            program &&
            typeof program === "object" &&
            "box" in program &&
            "joint" in program &&
            typeof program.box === "string" &&
            typeof program.joint === "string"
              ? [program.box + " → " + program.joint]
              : [],
          )
          .join(", ") || null;
      options.onLoad?.({
        mounting: mounted ? String(gltf.asset.extras.mounted) : null,
        controlLink,
        hasFreeMotion: Boolean(
          inputs.simulation_forces ||
          inputs.simulation_torques ||
          [...parts.values()].some(({ node }) => node.userData.contact === true),
        ),
        pieces: groups.length,
        parts: inventory,
        hasMaterials: groups.some(({ materials }) => materials.finish !== null),
        joints,
        gearTrain,
        hardware: hardware.length,
        making,
        mounted,
      });
    },
    setGranularity(next) {
      if (disposed || next === granularity) return;
      granularity = next;
      hovered = null;
      if (selected !== null) {
        selected = null;
        options.onSelect(null);
      }
      paint();
    },
    setHardwareShown(shown) {
      if (disposed || shown === hardwareShown) return;
      hardwareShown = shown;
      for (const fitting of fittings) fitting.mesh.visible = shown;
      invalidate();
    },
    setMaterialsShown(shown) {
      if (disposed || shown === materialsShown) return;
      materialsShown = shown;
      paint();
    },
    setSpread(amount) {
      const next = Number.isFinite(amount) ? Math.min(1, Math.max(0, amount)) : 0;
      if (disposed || physics?.sim || next === spread) return;
      spread = next;
      placePieces();
    },
    setJoint(id, position) {
      const joint = joints.find((candidate) => candidate.id === id);
      if (disposed || physics?.sim || gearTrain?.couplings || !joint) return;
      const next = clampToRange(joint, position);
      if (next === (jointPositions.get(id) ?? 0)) return;
      jointPositions.set(id, next);
      moveJoints();
    },
    selectPart(id) {
      if (disposed || targeting || !parts.get(id)?.node.visible) return;
      toggleSelection({ kind: "subsystem", subsystem: id });
    },
    setHiddenParts(ids) {
      if (disposed) return;
      const hidden = new Set(ids);
      for (const [id, { node }] of parts) node.visible = !hidden.has(id);
      for (const loop of loops) loop.hide(hidden.has(loop.piece));
      const isHidden = (item: Selection) =>
        hidden.has(item.kind === "face" ? item.entity.subsystem : item.subsystem);
      if (hovered && isHidden(hovered)) {
        hovered = null;
        options.onHover?.(null);
      }
      if (selected && isHidden(selected)) {
        selected = null;
        options.onSelect(null);
      }
      paint();
    },
    clearSelection() {
      if (disposed || selected === null) return;
      selected = null;
      paint();
    },
    setTargeting(on) {
      if (disposed || on === targeting) return;
      targeting = on;
      hovered = null;
      paint();
    },
    resize(width, height, pixelRatio) {
      if (disposed || width <= 0 || height <= 0) return;
      renderer.setPixelRatio(Math.min(2, Math.max(1, pixelRatio)));
      renderer.setSize(width, height, false);
      const aspect = width / height;
      if (root && aspect !== camera.aspect) {
        const ratio = framingScale(aspect) / framingScale(camera.aspect);
        camera.position.sub(controls.target).multiplyScalar(ratio).add(controls.target);
        camera.near *= ratio;
        camera.far *= ratio;
      }
      camera.aspect = aspect;
      camera.updateProjectionMatrix();
      invalidate();
    },
    async playPhysics() {
      if (disposed || physics || !root) return;
      const run: PhysicsRun = { sim: null, frame: null, last: 0, lastReading: -Infinity };
      physics = run;
      options.onPhysics?.("loading");
      let phase: PhysicsFailure["phase"] = "setup";
      try {
        if (invalidGears) throw new Error("Invalid gear train");
        const standalone = gearTrain && !gearTrain.coupling && !gearTrain.couplings;
        phase = "runtime";
        const rapier = standalone ? null : await loadRapier();
        if (physics !== run) return;
        phase = "setup";
        run.sim = createPreview(rapier, {
          gearTrain,
          joints,
          pieces: standalone ? [] : physicsPieces(),
          inputs,
          positions: jointPositions,
          mounted,
        });
        if (gearDirection && "setDirection" in run.sim) run.sim.setDirection(gearDirection);
      } catch (error) {
        if (physics !== run) return;
        if (run.sim && "free" in run.sim) run.sim.free();
        physics = null;
        options.onPhysics?.("failed", failure(phase, error));
        return;
      }
      placePieces();
      options.onPhysics?.("playing");
      run.last = performance.now();
      run.frame = requestAnimationFrame(tick);
    },
    stopPhysics() {
      if (disposed || !physics) return;
      const moved = physics.sim !== null;
      endPhysics();
      if (!moved) return;
      placePieces();
      moveJoints();
    },
    setTimeScale(scale) {
      timeScale = Number.isFinite(scale) ? Math.min(4, Math.max(0.25, scale)) : 1;
    },
    setGearDirection(direction) {
      if (disposed || !gearTrain || direction === gearDirection) return;
      gearDirection = direction;
      if (!physics?.sim || !("setDirection" in physics.sim)) return;
      physics.sim.setDirection(direction);
      if (physics.frame === null) {
        physics.last = performance.now();
        physics.frame = requestAnimationFrame(tick);
      }
    },
    dispose() {
      if (disposed) return;
      disposed = true;
      endPhysics();
      if (frame !== null) cancelAnimationFrame(frame);
      canvas.removeEventListener("pointermove", pointerMove);
      canvas.removeEventListener("pointerleave", pointerLeave);
      canvas.removeEventListener("pointerdown", pointerDown);
      canvas.removeEventListener("pointerup", pointerUp);
      canvas.removeEventListener("webglcontextlost", contextLost);
      controls.dispose();
      disposeModel();
      grid.dispose();
      edgeMaterial.dispose();
      finishEdges.dispose();
      studio?.dispose();
      renderer.dispose();
      renderer.forceContextLoss();
      canvas.remove();
    },
  };
}
