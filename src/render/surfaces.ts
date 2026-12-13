import * as THREE from "three";

/**
 * Coloured, textured materials for the static scene: asphalt, the red-brown
 * run-off, grass, silver barriers and the soil on the platform's sides.
 *
 * Nothing is downloaded. One small tileable noise texture (256², RGBA, 256 KB)
 * is made at startup (makeNoise) and every surface samples it a few times, at
 * different scales, in world coordinates: the scales are unrelated, so the
 * tiling doesn't show. Each surface turns those samples into
 *
 * - a tint, multiplying its colour (grain, flecks, patches),
 * - a change of roughness,
 * - a height, which tilts its normal (bump mapping from screen-space derivatives).
 *
 * The texture is mipmapped and the surfaces only use the samples linearly, so
 * far away they average out to the plain colour instead of shimmering.
 *
 * Patches the material with onBeforeCompile; BakedLighting.apply goes on top.
 */

/** sRGB colours */
export const SURFACE_COLORS = {
  asphalt: 0x434140,
  runoff: 0x8c4636,
  grass: 0x6d9651,
  barrier: 0x9ea3aa,
  soil: 0x6b4a33,
};

/**
 * How much of the grass is light spots, on average (smoothstep(-0.15, 0.3, g)
 * over the noise texture's g channel): what a spot fades to when too small to see.
 */
const GRASS_SPOT_MEAN = 0.35;

type Kind = "asphalt" | "runoff" | "grass" | "barrier" | "soil";

/**
 * GLSL for each surface. In scope: `p` (world position [m]) and `wn` (world
 * normal); sets `tint` (times the colour), `rough` (added to the roughness)
 * and `bump` (height [m]). `noiseAt(uv)` gives the noise texture's four
 * channels at uv (one tile per unit), each -0.5 to 0.5 with mean about 0:
 *   r  fine grain, g  medium blotches, b  large soft patches,
 *   a  flecks: light specks up, dark pits down, mostly 0.
 */
const BODIES: Record<Kind, string> = {
  // aggregate stones and pits in a fine grain; worn and fresh patches of a few metres
  asphalt: /* glsl */ `
    vec4 f = noiseAt(p.xz / 2.1);
    vec4 m = noiseAt(p.xz / 13.7 + vec2(0.31, 0.57));
    vec4 l = noiseAt(p.xz / 89.0 + vec2(0.73, 0.19));
    tint = vec3((1.0 + 0.9 * f.a + 0.6 * f.r) * (1.0 + 0.5 * m.g + 0.5 * l.b));
    rough = -0.3 * f.a + 0.1 * m.g;
    bump = 0.003 * (f.a + 0.5 * f.r);`,
  // a coarse, gritty surface, its colour drifting between redder and browner
  runoff: /* glsl */ `
    vec4 f = noiseAt(p.xz / 1.6 + vec2(0.5));
    vec4 m = noiseAt(p.xz / 9.3 + vec2(0.11, 0.83));
    vec4 l = noiseAt(p.xz / 61.0 + vec2(0.42, 0.66));
    tint = (1.0 + 0.8 * f.r + 0.6 * f.a) * (1.0 + 0.7 * m.g) * (vec3(1.0) + l.b * vec3(0.5, -0.1, -0.35));
    bump = 0.002 * (f.r + f.a);`,
  // blades in a faint grain, soft light spots several metres across, then
  // drier yellow patches and lusher dark ones, which carry most of the contrast
  grass: /* glsl */ `
    // the large patches are two samples, at unrelated scales and one turned
    // 37°, so their tiles don't line up into a grid seen from high up
    vec2 q = mat2(0.8, -0.6, 0.6, 0.8) * p.xz;
    // the spots' tile (40 m, turned 23°) is pushed about by a slow warp of a
    // few metres, so the same shapes don't come back in rows (a faster or
    // stronger warp streaks them like marble)
    vec2 warp = vec2(noiseAt(p.xz / 191.0 + vec2(0.59, 0.07)).b, noiseAt(q / 157.0 + vec2(0.21, 0.44)).b);
    vec2 mUv = mat2(0.92, -0.39, 0.39, 0.92) * p.xz / 40.0 + 0.4 * warp + vec2(0.29, 0.61);
    vec4 f = noiseAt(p.xz / 1.1);
    vec4 m = noiseAt(mUv);
    vec4 l = noiseAt(p.xz / 53.0 + vec2(0.83, 0.37));
    vec4 l2 = noiseAt(q / 149.0 + vec2(0.47, 0.13));
    vec4 xl = noiseAt(q / 557.0 + vec2(0.17, 0.91));
    // the spots: the upper part of the medium blotches, with wide soft edges.
    // Not linear in the noise, so where they shrink below a few pixels they
    // fade to their average (GRASS_SPOT_MEAN) instead of to nothing.
    float spot = smoothstep(-0.15, 0.3, m.g);
    float texels = 256.0 * max(fwidth(mUv.x), fwidth(mUv.y));
    spot = mix(spot, ${GRASS_SPOT_MEAN.toFixed(3)}, smoothstep(2.0, 8.0, texels));
    float shade = 1.0 + 0.5 * f.r + 0.25 * f.a + 0.15 * m.g;
    tint = shade * (vec3(1.0) + spot * vec3(0.2, 0.18, 0.08))
      * (vec3(1.0) + (0.9 * l.b + 1.0 * l2.b + 1.0 * xl.b) * vec3(0.6, 0.3, -0.3));
    bump = 0.003 * (f.r + 0.5 * m.g);`,
  // brushed metal: streaks along the wall, faint smudges
  barrier: /* glsl */ `
    vec4 s = wallNoise(p, wn, vec2(7.0, 0.3));
    vec4 m = wallNoise(p, wn, vec2(19.0, 3.0));
    tint = vec3(1.0 + 0.5 * s.r + 0.5 * m.g);
    rough = 0.25 * m.g + 0.15 * s.r;
    bump = 0.0005 * s.r;`,
  // layers of earth, stretched along the cut
  soil: /* glsl */ `
    vec4 s = wallNoise(p, wn, vec2(40.0, 3.0));
    vec4 f = wallNoise(p, wn, vec2(2.0, 1.0));
    tint = (1.0 + 0.9 * s.g + 0.6 * f.r + 0.6 * f.a) * (vec3(1.0) + s.b * vec3(0.4, 0.1, -0.2));`,
};

const FRAGMENT_HEADER = /* glsl */ `
uniform sampler2D surfaceNoise;
varying vec3 vSurfPos;
varying vec3 vSurfNormal;

vec4 noiseAt(vec2 uv) { return texture2D(surfaceNoise, uv) - 0.5; }

// On a wall: noise along it (horizontally) and up it, one tile per "tile"
// metres each way; blended between the two horizontal axes by which way the
// wall faces, so curving walls carry the pattern round.
vec4 wallNoise(vec3 p, vec3 wn, vec2 tile) {
  vec2 w = abs(wn.xz);
  w /= max(w.x + w.y, 1e-3);
  return w.x * noiseAt(vec2(p.z, p.y) / tile) + w.y * noiseAt(vec2(p.x, p.y) / tile + 0.5);
}

// tilt the (view-space) normal by the slope of "height" across the screen
vec3 surfacePerturb(vec3 pos, vec3 n, float height) {
  vec3 sx = dFdx(pos), sy = dFdy(pos);
  vec3 r1 = cross(sy, n), r2 = cross(n, sx);
  float det = dot(sx, r1);
  vec3 grad = sign(det) * (dFdx(height) * r1 + dFdy(height) * r2);
  return normalize(abs(det) * n - grad);
}
`;

/**
 * A MeshStandardMaterial for surface `kind`, with its colour and roughness;
 * `params` adds to them (polygon offsets, say).
 */
export function surfaceMaterial(kind: Kind, params: THREE.MeshStandardMaterialParameters = {}): THREE.MeshStandardMaterial {
  const roughness = { asphalt: 0.85, runoff: 0.95, grass: 1, barrier: 0.4, soil: 1 }[kind];
  const material = new THREE.MeshStandardMaterial({ color: SURFACE_COLORS[kind], roughness, ...params });
  material.onBeforeCompile = (shader) => {
    shader.uniforms.surfaceNoise = { value: noiseTexture() };
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nvarying vec3 vSurfPos;\nvarying vec3 vSurfNormal;")
      .replace(
        "#include <begin_vertex>",
        "#include <begin_vertex>\nvSurfPos = (modelMatrix * vec4(transformed, 1.0)).xyz;\nvSurfNormal = mat3(modelMatrix) * objectNormal;",
      );
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", `#include <common>\n${FRAGMENT_HEADER}`)
      .replace(
        "#include <color_fragment>",
        /* glsl */ `#include <color_fragment>
        vec3 surfTint = vec3(1.0);
        float surfRough = 0.0, surfBump = 0.0;
        {
          vec3 p = vSurfPos, wn = normalize(vSurfNormal), tint = vec3(1.0);
          float rough = 0.0, bump = 0.0;
          ${BODIES[kind]}
          surfTint = max(tint, 0.0); surfRough = rough; surfBump = bump;
        }
        diffuseColor.rgb *= surfTint;`,
      )
      .replace("#include <roughnessmap_fragment>", "#include <roughnessmap_fragment>\nroughnessFactor = clamp(roughnessFactor + surfRough, 0.05, 1.0);")
      .replace("#include <normal_fragment_maps>", "#include <normal_fragment_maps>\nnormal = surfacePerturb(-vViewPosition, normal, surfBump);");
  };
  material.customProgramCacheKey = () => `surface-${kind}`;
  return material;
}

let noise: THREE.DataTexture | null = null;

/** The shared noise texture (see BODIES for its channels), made the first time it is asked for. The sky's clouds use it too. */
export function noiseTexture(): THREE.DataTexture {
  if (!noise) {
    noise = new THREE.DataTexture(makeNoise(NOISE_SIZE), NOISE_SIZE, NOISE_SIZE, THREE.RGBAFormat);
    noise.colorSpace = THREE.NoColorSpace; // amounts, not colours
    noise.wrapS = noise.wrapT = THREE.RepeatWrapping;
    noise.magFilter = THREE.LinearFilter;
    noise.minFilter = THREE.LinearMipmapLinearFilter;
    noise.generateMipmaps = true;
    noise.anisotropy = 8; // the ground is mostly seen at a grazing angle
    noise.needsUpdate = true;
  }
  return noise;
}

const NOISE_SIZE = 256;

/**
 * Tileable noise, `size` × `size` RGBA (see BODIES for the channels): sums of
 * value noise on lattices that divide the tile, so opposite edges match. Each
 * channel is centred on 0.5 with the same spread. About 10 ms.
 */
export function makeNoise(size: number): Uint8Array<ArrayBuffer> {
  const n = size * size;
  const random = mulberry32(0x5eed);
  /** adds `amp` × value noise with `period` lattice cells across the tile into `out` */
  const addOctave = (out: Float32Array, period: number, amp: number) => {
    const lattice = new Float32Array(period * period);
    for (let k = 0; k < lattice.length; k++) lattice[k] = random();
    const scale = period / size;
    for (let y = 0; y < size; y++) {
      const fy = y * scale, j = Math.floor(fy), v = fade(fy - j);
      const r0 = j * period, r1 = ((j + 1) % period) * period;
      for (let x = 0; x < size; x++) {
        const fx = x * scale, i = Math.floor(fx), u = fade(fx - i), i1 = (i + 1) % period;
        const top = lattice[r0 + i] * (1 - u) + lattice[r0 + i1] * u;
        const bottom = lattice[r1 + i] * (1 - u) + lattice[r1 + i1] * u;
        out[y * size + x] += amp * (top * (1 - v) + bottom * v);
      }
    }
  };
  const fbm = (periods: number[]) => {
    const out = new Float32Array(n);
    periods.forEach((period, k) => addOctave(out, period, 0.55 ** k));
    return out;
  };
  const grain = fbm([size / 2, size]);
  const blotches = fbm([8, 16, 32, 64, 128]);
  const patches = fbm([2, 4, 8, 16]);
  // flecks: the tops of two independent fine noises, one light, one dark
  const light = fbm([size / 2]), dark = fbm([size / 2]);
  const flecks = new Float32Array(n);
  for (let k = 0; k < n; k++) flecks[k] = smoothstep(0.74, 0.86, light[k]) - 0.8 * smoothstep(0.76, 0.88, dark[k]);

  const out = new Uint8Array(n * 4);
  [grain, blotches, patches, flecks].forEach((c, ch) => {
    let mean = 0, sq = 0;
    for (const v of c) { mean += v; sq += v * v; }
    mean /= n;
    const gain = SPREAD / Math.sqrt(sq / n - mean * mean);
    for (let k = 0; k < n; k++) out[k * 4 + ch] = Math.round(255 * Math.min(1, Math.max(0, 0.5 + (c[k] - mean) * gain)));
  });
  return out;
}

/** standard deviation of every channel, on a 0 to 1 scale */
const SPREAD = 0.17;

/** A small seeded random number generator, 0 to 1. */
function mulberry32(seed: number): () => number {
  return () => {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const fade = (t: number) => t * t * (3 - 2 * t);

function smoothstep(a: number, b: number, x: number): number {
  const t = Math.min(1, Math.max(0, (x - a) / (b - a)));
  return t * t * (3 - 2 * t);
}
