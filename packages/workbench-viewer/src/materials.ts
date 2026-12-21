import { Color, MeshStandardMaterial, PMREMGenerator, type WebGLRenderer } from "three";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";

const isRecord = (value: unknown): value is Record<string, unknown> =>
  typeof value === "object" && value !== null;
const factor = (value: unknown): value is number =>
  typeof value === "number" && value >= 0 && value <= 1;

/** Only read the numeric PBR factors in the engine's optional first glTF variant. */
export function readFinish(extensions: unknown, materials: unknown) {
  if (!isRecord(extensions) || !Array.isArray(materials)) return null;
  const variants = extensions.KHR_materials_variants;
  if (!isRecord(variants) || !Array.isArray(variants.mappings)) return null;
  const mapping: unknown = variants.mappings[0];
  if (
    !isRecord(mapping) ||
    !Array.isArray(mapping.variants) ||
    mapping.variants[0] !== 0 ||
    typeof mapping.material !== "number"
  )
    return null;
  const material: unknown = materials[mapping.material];
  if (!isRecord(material) || !isRecord(material.pbrMetallicRoughness)) return null;
  const {
    baseColorFactor: rgb,
    metallicFactor: metalness,
    roughnessFactor: roughness,
  } = material.pbrMetallicRoughness;
  if (
    !Array.isArray(rgb) ||
    rgb.length !== 4 ||
    !rgb.every(factor) ||
    !factor(metalness) ||
    !factor(roughness)
  )
    return null;
  const color = new Color().fromArray(rgb);
  const dark = Math.max(color.r, color.g, color.b) < 0.04;
  const finish = new MeshStandardMaterial({
    color,
    metalness,
    roughness,
    // The camera key and ambient light already illuminate the diffuse surface.
    envMapIntensity: dark ? 0.65 : 0.08 + 0.5 * metalness,
  });
  if (isRecord(material.extras) && material.extras.surface === "wood") {
    finish.onBeforeCompile = woodGrain;
  }
  return finish;
}

// All faces share piece-local millimetres. Sample a solid grain so it wraps across
// face boundaries, shows end grain on cuts and stays attached during motion.
function woodGrain(shader: Parameters<MeshStandardMaterial["onBeforeCompile"]>[0]) {
  shader.vertexShader =
    "varying vec3 woodPoint;\n" +
    shader.vertexShader.replace(
      "#include <begin_vertex>",
      "#include <begin_vertex>\nwoodPoint = position;",
    );
  shader.fragmentShader =
    "varying vec3 woodPoint;\n" +
    shader.fragmentShader.replace(
      "#include <color_fragment>",
      `#include <color_fragment>
    vec3 p = woodPoint;
    vec2 crossSection = p.yz + vec2(2.0 * sin(0.037 * p.x), 17.0 + 0.7 * sin(0.051 * p.x));
    float radius = length(crossSection) + 0.17 * sin(0.64 * p.y + 0.08 * p.x);
    float rings = radius * 2.7 + 0.8 * sin(0.9 * radius);
    float fiber = 18.0 * radius + 0.45 * sin(p.x * 0.23);
    float latewood = smoothstep(0.3, 1.0, sin(rings)) * (1.0 - smoothstep(1.2, 3.1, fwidth(rings)));
    float streaks = sin(fiber) * (1.0 - smoothstep(1.2, 3.1, fwidth(fiber)));
    diffuseColor.rgb *= 1.03 - 0.23 * latewood + 0.045 * streaks;`,
    );
}

export function createStudio(renderer: WebGLRenderer) {
  if (
    !renderer.extensions.has("EXT_color_buffer_float") &&
    !renderer.extensions.has("EXT_color_buffer_half_float")
  )
    return null;
  const generator = new PMREMGenerator(renderer);
  const room = new RoomEnvironment();
  try {
    return generator.fromScene(room, 0.04, 0.1, 100, { size: 128 });
  } finally {
    room.dispose();
    generator.dispose();
  }
}
