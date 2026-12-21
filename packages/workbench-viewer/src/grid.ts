import { DoubleSide, Mesh, PlaneGeometry, ShaderMaterial, Vector3 } from "three";

/**
 * The floor the design stands on, drawn the way people know from Blender: a grid that fades into
 * the distance, with the design's X axis in red and its Y axis in green. Finer lines appear as the
 * camera comes closer, ten times finer at each step (1 mm, 10 mm, 100 mm), so it reads at any zoom.
 * It is static and redrawn only with the scene.
 */
export interface FloorGrid {
  readonly mesh: Mesh;
  /** Puts it at the floor's height and fits its spacing and fade to the camera. */
  readonly update: (floorY: number, camera: Vector3, target: Vector3) => void;
  readonly dispose: () => void;
}

const VERTEX = /* glsl */ `
  varying vec3 vWorld;
  void main() {
    vec4 world = modelMatrix * vec4(position, 1.0);
    vWorld = world.xyz;
    gl_Position = projectionMatrix * viewMatrix * world;
  }
`;

// Lines are anti-aliased by screen-space derivatives, so they stay one pixel wide at any distance.
const FRAGMENT = /* glsl */ `
  uniform float uSpacing;
  uniform float uBlend;
  uniform float uFade;
  uniform vec3 uCenter;
  varying vec3 vWorld;

  float lineAt(vec2 p, float size) {
    vec2 q = p / size;
    vec2 g = abs(fract(q - 0.5) - 0.5) / fwidth(q);
    return 1.0 - min(min(g.x, g.y), 1.0);
  }

  float axisAt(float v) {
    return 1.0 - min(abs(v) / (1.5 * fwidth(v)), 1.0);
  }

  void main() {
    vec2 p = vWorld.xz;
    float fine = lineAt(p, uSpacing) * (1.0 - uBlend) * 0.16;
    float coarse = lineAt(p, uSpacing * 10.0) * (0.16 + 0.18 * (1.0 - uBlend));
    float grid = max(fine, coarse);
    // Three's Z runs along the design's -Y: the red line is the design's X axis, the green its Y.
    float xAxis = axisAt(p.y);
    float yAxis = axisAt(p.x);
    float fade = 1.0 - smoothstep(uFade * 0.25, uFade, length(p - uCenter.xz));
    vec3 color = vec3(0.55);
    float alpha = grid;
    if (xAxis > 0.0) { color = mix(color, vec3(0.86, 0.24, 0.30), xAxis); alpha = max(alpha, 0.75 * xAxis); }
    if (yAxis > 0.0) { color = mix(color, vec3(0.45, 0.74, 0.16), yAxis); alpha = max(alpha, 0.75 * yAxis); }
    alpha *= fade;
    if (alpha < 0.004) discard;
    gl_FragColor = vec4(color, alpha);
  }
`;

export function createFloorGrid(): FloorGrid {
  const uniforms = {
    uSpacing: { value: 1 },
    uBlend: { value: 0 },
    uFade: { value: 1000 },
    uCenter: { value: new Vector3() },
  };
  const material = new ShaderMaterial({
    vertexShader: VERTEX,
    fragmentShader: FRAGMENT,
    uniforms,
    transparent: true,
    depthWrite: false,
    side: DoubleSide,
    // It lies in the plane of the design's underside; pushed back, it never shows through it.
    polygonOffset: true,
    polygonOffsetFactor: 1,
    polygonOffsetUnits: 1,
  });
  const geometry = new PlaneGeometry(2, 2);
  geometry.rotateX(-Math.PI / 2);
  const mesh = new Mesh(geometry, material);
  mesh.raycast = () => {};
  mesh.frustumCulled = false;

  return {
    mesh,
    update(floorY, camera, target) {
      const distance = Math.max(camera.distanceTo(target), 1e-3);
      // About fifty fine lines across the view, stepping by ten as the camera moves.
      const level = Math.log10(distance / 50);
      // Gone well before the horizon, where lines would crowd into a blur.
      const fade = distance * 2.5;
      uniforms.uSpacing.value = 10 ** Math.floor(level);
      uniforms.uBlend.value = level - Math.floor(level);
      uniforms.uFade.value = fade;
      uniforms.uCenter.value.set(target.x, floorY, target.z);
      mesh.position.set(target.x, floorY, target.z);
      mesh.scale.set(fade, 1, fade);
    },
    dispose() {
      geometry.dispose();
      material.dispose();
    },
  };
}
