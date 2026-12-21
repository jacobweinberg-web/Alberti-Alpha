import {
  Box3,
  Mesh,
  MeshBasicMaterial,
  SphereGeometry,
  Color,
  CylinderGeometry,
  DynamicDrawUsage,
  ExtrudeGeometry,
  Group,
  InstancedMesh,
  Matrix4,
  MeshStandardMaterial,
  type Object3D,
  Shape,
} from "three";

import { type GearTrain, type PitchPath, loopLength, loopMarker } from "./gearTrain.ts";

/** Visual pitch path only. Link endpoints follow the smooth wraps, not a contact solver. */
export function createChainPlayback(train: PitchPath, proxy: Object3D, master: Color) {
  const path = loopMarker(train);
  const loop = train.loop;
  if (!loop?.links || !loop.pitch_mm || !path || !proxy.parent) return null;
  const count = loop.links;
  const step = loopLength(train) / (count * loop.advance_mm_per_rad);
  const pitch = loop.pitch_mm;
  const depth = Math.min(loop.face_mm * 0.09, pitch * 0.1);
  // Leave room for the lower pin heads above the layout plate.
  const width = loop.face_mm - 3 * depth;
  const z = train.shafts[0]!.center_mm[2] + 1.5 * depth;
  const group = new Group();
  group.visible = false;
  proxy.parent.add(group);

  const shape = new Shape();
  shape.moveTo(0, -0.31);
  shape.quadraticCurveTo(0.5, -0.08, 1, -0.31);
  shape.absarc(1, 0, 0.31, -Math.PI / 2, Math.PI / 2, false);
  shape.quadraticCurveTo(0.5, 0.08, 0, 0.31);
  shape.absarc(0, 0, 0.31, Math.PI / 2, 1.5 * Math.PI, false);
  const plates = new InstancedMesh(
    new ExtrudeGeometry(shape, { depth, bevelEnabled: false, curveSegments: 6 }),
    new MeshStandardMaterial({ roughness: 0.5, metalness: 0.25 }),
    count * 2,
  );
  const rollers = new InstancedMesh(
    new CylinderGeometry(pitch * 0.23, pitch * 0.23, width, 12).rotateX(Math.PI / 2),
    new MeshStandardMaterial({ color: 0x617589, roughness: 0.45, metalness: 0.3 }),
    count,
  );
  const pins = new InstancedMesh(
    new CylinderGeometry(pitch * 0.13, pitch * 0.13, width + 5 * depth, 12).rotateX(Math.PI / 2),
    new MeshStandardMaterial({ color: 0x293749 }),
    count,
  );
  const meshes = [plates, rollers, pins];
  for (const mesh of meshes) {
    mesh.instanceMatrix.setUsage(DynamicDrawUsage);
    mesh.frustumCulled = false;
    group.add(mesh);
  }
  const outer = new Color(0xc3cdd8);
  const inner = new Color(0x8397ad);
  for (let i = 0; i < count; i++) {
    const color = i === 0 ? master : i % 2 ? inner : outer;
    plates.setColorAt(i, color);
    plates.setColorAt(i + count, color);
  }

  const matrix = new Matrix4();
  let hidden = !proxy.visible;
  let playing = false;
  function visibility() {
    proxy.visible = !playing && !hidden;
    group.visible = playing && !hidden;
  }
  return {
    hide(value: boolean) {
      hidden = value;
      visibility();
    },
    stop() {
      playing = false;
      visibility();
    },
    update(angle: number) {
      playing = true;
      visibility();
      if (hidden) return;
      const first = path(angle);
      let here = first;
      for (let i = 0; i < count; i++) {
        const next = i + 1 === count ? first : path(angle + (i + 1) * step);
        const [x, y] = here;
        const dx = next[0] - x;
        const dy = next[1] - y;
        const scale = pitch / Math.hypot(dx, dy);
        const offset = (i % 2 ? 0 : depth) + width / 2;
        // The two plates of each link share its endpoints, even across a tangent.
        matrix.set(dx, -dy * scale, 0, x, dy, dx * scale, 0, y, 0, 0, 1, z + offset, 0, 0, 0, 1);
        plates.setMatrixAt(i, matrix);
        plates.setMatrixAt(i + count, matrix.setPosition(x, y, z - offset - depth));
        rollers.setMatrixAt(i, matrix.makeTranslation(x, y, z));
        pins.setMatrixAt(i, matrix);
        here = next;
      }
      for (const mesh of meshes) mesh.instanceMatrix.needsUpdate = true;
    },
    dispose() {
      group.removeFromParent();
      for (const mesh of meshes) {
        mesh.dispose();
        mesh.geometry.dispose();
        mesh.material.dispose();
      }
    },
  };
}

function markerPlayback(path: PitchPath, proxy: Object3D, color: Color) {
  const at = loopMarker(path);
  if (!at || !path.loop || !proxy.parent) return null;
  const marker = new Mesh(
    new SphereGeometry(path.loop.face_mm * 0.24, 12, 8),
    new MeshBasicMaterial({ color }),
  );
  marker.visible = false;
  proxy.parent.add(marker);
  let hidden = !proxy.visible;
  return {
    hide(value: boolean) {
      hidden = value;
      if (hidden) marker.visible = false;
    },
    stop() {
      marker.visible = false;
    },
    update(angle: number) {
      marker.position.set(...at(angle));
      marker.visible = !hidden;
    },
    dispose() {
      marker.removeFromParent();
      marker.geometry.dispose();
      marker.material.dispose();
    },
  };
}

export function createLoopPlayback(
  train: GearTrain,
  parts: ReadonlyMap<string, { node: Object3D }>,
  color: Color,
) {
  const loops = [];
  function make(piece: string, path: PitchPath, ratio: number) {
    const proxy = parts.get(piece)?.node;
    if (!proxy) return null;
    const item = createChainPlayback(path, proxy, color) ?? markerPlayback(path, proxy, color);
    return item && { ...item, piece, update: (angle: number) => item.update(angle * ratio) };
  }
  if (train.loop) {
    const item = make(train.kind === "chain" ? "chain" : "belt", train, 1);
    return item ? [{ ...item, source: undefined }] : [];
  }
  for (const e of train.edges ?? []) {
    if (e.kind === "gear" || !e.path_piece) continue;
    const proxy = parts.get(e.path_piece)?.node;
    if (!proxy) continue;
    // Design Z is world Y. The static chain proxy sits above the teeth,
    // so center the moving links on the sprocket instead.
    const plane = e.kind === "chain" ? parts.get(e.driver)?.node : proxy;
    if (!plane) continue;
    const box = new Box3().setFromObject(plane);
    const face_mm = box.max.y - box.min.y;
    if (!(face_mm > 0)) continue;
    const from = train.shafts.find((s) => s.id === e.source)!;
    const to = train.shafts.find((s) => s.id === e.target)!;
    const [x, y] = from.center_mm;
    const shafts = [{ ...from, center_mm: [x, y, box.min.y + face_mm / 2] as const }, to];
    let loop: PitchPath["loop"];
    if (e.kind === "belt") {
      loop = {
        face_mm,
        radii_mm: [e.driver_diameter_mm / 2, e.driven_diameter_mm / 2],
        advance_mm_per_rad: e.driver_diameter_mm / 2,
      };
    } else {
      const c = Math.hypot(to.center_mm[0] - x, to.center_mm[1] - y) / e.pitch_mm;
      const count =
        2 * c +
        (e.driver_teeth + e.driven_teeth) / 2 +
        ((e.driver_teeth - e.driven_teeth) / (2 * Math.PI)) ** 2 / c;
      const links = 2 * Math.ceil(count / 2 - 1e-10);
      const radius = (teeth: number) => e.pitch_mm / (2 * Math.sin(Math.PI / teeth));
      loop = {
        face_mm,
        radii_mm: [radius(e.driver_teeth), radius(e.driven_teeth)],
        advance_mm_per_rad: (e.driver_teeth * e.pitch_mm) / (2 * Math.PI),
        ...(links <= 512 ? { links, pitch_mm: e.pitch_mm } : {}),
      };
    }
    const item = make(e.path_piece, { kind: e.kind, shafts, loop }, from.ratio);
    if (item) loops.push({ ...item, source: e.source });
  }
  return loops;
}
