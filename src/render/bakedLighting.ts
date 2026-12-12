import * as THREE from "three";
import { assetUrl } from "../assetUrl";
import { hashPositions, ribbonSurfaceToTexel, type BakedLightingInfo } from "./bakedLightingLayout";
import { SUN_FROM } from "./lighting";

/** Where a mesh finds its baked lighting. */
export type BakedSource =
  /** in the ribbon texture, at its vertices' `ribbon` attribute (s, lat) */
  | "ribbon"
  /**
   * in the ribbon texture where its vertices' `ribbon` attribute is near the
   * track, otherwise in the terrain texture at its world x and z
   */
  | "terrain"
  /** in its vertices' `baked` attribute (sun, sky) */
  | "vertex";

/**
 * The static scene's lighting, baked offline by scripts/bake-lighting.ts: how
 * much sun and how much sky every surface sees (see bakedLightingLayout).
 *
 * Materials given to `apply` take their sunlight times the baked sun (their
 * shadows), and their sky light times the baked sky (their ambient occlusion).
 * Nothing about it is computed per frame.
 */
export class BakedLighting {
  readonly info: BakedLightingInfo;
  private readonly ribbon: THREE.Texture;
  private readonly terrain: THREE.Texture;
  private readonly barriers: Uint8Array;
  /** the ribbon's pixels, for looking up the sun under moving things (sunAt) */
  private readonly ribbonPixels: Uint8ClampedArray;
  private readonly uniforms: Record<string, THREE.IUniform>;

  /** Load the bake for track `id`, or null (with a warning) if there is none. */
  static async load(id: string): Promise<BakedLighting | null> {
    const url = (suffix: string) => assetUrl(`tracks/${id}.lighting.${suffix}`);
    try {
      const res = await fetch(url("json"));
      if (!res.ok || !res.headers.get("content-type")?.includes("json")) throw new Error(`${url("json")}: ${res.status}`);
      const info = (await res.json()) as BakedLightingInfo;
      const [ribbon, terrain, barriers] = await Promise.all([
        loadBitmap(url("ribbon.png")),
        loadBitmap(url("terrain.png")),
        fetch(url("barriers.bin")).then((r) => r.arrayBuffer()),
      ]);
      return new BakedLighting(info, ribbon, terrain, new Uint8Array(barriers));
    } catch (e) {
      console.warn(`no baked lighting for ${id} (run npm run bake); drawing without shadows`, e);
      return null;
    }
  }

  private constructor(info: BakedLightingInfo, ribbon: ImageBitmap, terrain: ImageBitmap, barriers: Uint8Array) {
    this.info = info;
    this.barriers = barriers;
    const canvas = new OffscreenCanvas(ribbon.width, ribbon.height);
    const ctx = canvas.getContext("2d")!;
    ctx.drawImage(ribbon, 0, 0);
    this.ribbonPixels = ctx.getImageData(0, 0, ribbon.width, ribbon.height).data;

    const texture = (image: ImageBitmap) => {
      const t = new THREE.Texture(image);
      t.colorSpace = THREE.NoColorSpace; // amounts of light, not colours
      t.flipY = false;
      t.minFilter = THREE.LinearMipmapLinearFilter;
      t.anisotropy = 8; // the road is mostly seen at a grazing angle
      t.needsUpdate = true;
      return t;
    };
    this.ribbon = texture(ribbon);
    this.terrain = texture(terrain);
    const r = info.ribbon, t = info.terrain;
    this.uniforms = {
      bakedRibbon: { value: this.ribbon },
      bakedRibbonA: { value: new THREE.Vector4(r.texel, r.latMin, r.chunkTexels, r.pad) },
      bakedRibbonB: { value: new THREE.Vector4(r.chunkRows, r.width, r.height, r.chunks) },
      bakedRibbonC: { value: new THREE.Vector2(r.length, r.latMax) },
      bakedTerrain: { value: this.terrain },
      bakedTerrainBox: { value: new THREE.Vector4(t.xMin, t.zMin, t.xMax - t.xMin, t.zMax - t.zMin) },
    };

    const sun = new THREE.Vector3(...info.sun);
    if (sun.angleTo(SUN_FROM) > 1e-3) console.warn("baked lighting is for another sun direction: run npm run bake");
  }

  /** Warn if the meshes have changed since the bake. */
  check(meshes: THREE.BufferGeometry[], extra: ArrayLike<number>[] = []): void {
    const hash = hashPositions([...meshes.map((g) => g.getAttribute("position").array), ...extra]);
    if (hash !== this.info.geometryHash) console.warn("the track meshes have changed since lighting was baked: run npm run bake");
  }

  /** Give the barrier mesh its per-vertex lighting (the `vertex` source); false if it doesn't fit. */
  attachToBarriers(geometry: THREE.BufferGeometry): boolean {
    if (geometry.getAttribute("position").count !== this.info.barrierVertices) {
      console.warn("barrier mesh doesn't match the baked lighting: run npm run bake");
      return false;
    }
    geometry.setAttribute("baked", new THREE.BufferAttribute(this.barriers, 2, true));
    return true;
  }

  /** Make `material` use the baked lighting found at `source` (on top of any patch it already has). */
  apply(material: THREE.MeshStandardMaterial, source: BakedSource): void {
    const previous = material.onBeforeCompile;
    const key = material.customProgramCacheKey.bind(material);
    material.onBeforeCompile = (shader, renderer) => {
      previous.call(material, shader, renderer);
      Object.assign(shader.uniforms, this.uniforms);
      // a ribbon attribute may already be declared by the earlier patch
      shader.vertexShader = shader.vertexShader.replace(/^attribute vec2 ribbon;$/m, "");
      const attribute = source === "vertex" ? "attribute vec2 baked;" : "attribute vec2 ribbon;";
      const coord = { ribbon: "ribbon", terrain: "ribbon", vertex: "baked" }[source];
      shader.vertexShader = shader.vertexShader
        .replace("#include <common>", `#include <common>\n${attribute}\nvarying vec2 vBaked;\nvarying vec2 vBakedWorld;`)
        .replace("#include <begin_vertex>", `#include <begin_vertex>\nvBaked = ${coord};\nvBakedWorld = (modelMatrix * vec4(position, 1.0)).xz;`);
      shader.fragmentShader = shader.fragmentShader
        .replace("#include <common>", `#include <common>\n${BAKED_FRAGMENT_HEADER}`)
        .replace("#include <lights_fragment_begin>", `vec2 bakedLight = ${LOOKUP[source]};\n${sunTimes("bakedLight.x")}`)
        .replace("#include <aomap_fragment>", "#include <aomap_fragment>\nreflectedLight.indirectDiffuse *= bakedLight.y;");
    };
    material.customProgramCacheKey = () => `${key()}-baked-${source}`;
  }

  /** How much sun reaches the road or run-off at (s, lat), 0 to 1. */
  sunAt(s: number, lat: number): number {
    const r = this.info.ribbon;
    const { x, y } = ribbonSurfaceToTexel(r, ((s % r.length) + r.length) % r.length, lat);
    // bilinear, between the four nearest texel centres
    const fx = x - 0.5, fy = y - 0.5;
    const i = Math.floor(fx), j = Math.floor(fy), u = fx - i, v = fy - j;
    const at = (a: number, b: number) =>
      this.ribbonPixels[(Math.min(r.height - 1, Math.max(0, b)) * r.width + Math.min(r.width - 1, Math.max(0, a))) * 4] / 255;
    return (at(i, j) * (1 - u) + at(i + 1, j) * u) * (1 - v) + (at(i, j + 1) * (1 - u) + at(i + 1, j + 1) * u) * v;
  }
}

/**
 * Make `material` take its sunlight times `sun.value` (0 to 1): for moving
 * things, which have no baked lighting but can drive into a baked shadow.
 */
export function shadeSunBy(material: THREE.Material, sun: THREE.IUniform<number>): void {
  const previous = material.onBeforeCompile;
  material.onBeforeCompile = (shader, renderer) => {
    previous.call(material, shader, renderer);
    shader.uniforms.sunVisibility = sun;
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nuniform float sunVisibility;")
      .replace("#include <lights_fragment_begin>", sunTimes("sunVisibility"));
  };
  const key = material.customProgramCacheKey.bind(material);
  material.customProgramCacheKey = () => `${key()}-sun`;
}

/** three.js's light loop, with the directional light (the sun) scaled by `factor`. */
function sunTimes(factor: string): string {
  const line = "getDirectionalLightInfo( directionalLight, directLight );";
  const chunk = THREE.ShaderChunk.lights_fragment_begin;
  if (chunk.split(line).length !== 2) throw new Error("three.js's light loop has changed: see bakedLighting.ts");
  return chunk.replace(line, `${line}\n\t\tdirectLight.color *= ${factor};`);
}

const BAKED_FRAGMENT_HEADER = /* glsl */ `
varying vec2 vBaked;
varying vec2 vBakedWorld;
uniform sampler2D bakedRibbon;
uniform vec4 bakedRibbonA; // texel size, latMin, chunkTexels, pad
uniform vec4 bakedRibbonB; // chunkRows, width, height, chunks
uniform vec2 bakedRibbonC; // lap length, latMax
uniform sampler2D bakedTerrain;
uniform vec4 bakedTerrainBox; // xMin, zMin, width, depth

// (s, lat) to a place in the ribbon texture: see bakedLightingLayout. The
// gradients are those of the continuous (s, lat), worked out by the caller, so
// a jump between chunks doesn't make the GPU pick a blurry mipmap along the seam.
vec2 bakedRibbonAt(vec2 sl, vec2 dx, vec2 dy) {
  float texel = bakedRibbonA.x, latMin = bakedRibbonA.y, chunkTexels = bakedRibbonA.z, pad = bakedRibbonA.w;
  float chunkRows = bakedRibbonB.x, chunks = bakedRibbonB.w;
  vec2 size = bakedRibbonB.yz;
  if (sl.x < 0.0) sl.x += bakedRibbonC.x; // the ground just before the start line
  float t = sl.x / texel;
  float chunk = clamp(floor(t / chunkTexels), 0.0, chunks - 1.0);
  vec2 p = vec2(t - chunk * chunkTexels + pad, chunk * chunkRows + pad + (sl.y - latMin) / texel);
  return textureGrad(bakedRibbon, p / size, dx / texel / size, dy / texel / size).rg;
}

// The ground: from the ribbon near the track, else from the terrain texture.
// Near means within the ribbon's reach, and in a triangle whose vertices all
// lie beside the same stretch of track: one spanning two stretches, or reaching
// past RIBBON_REACH, has (s, lat) changing far faster than its position.
vec2 bakedGroundAt() {
  vec2 dx = dFdx(vBaked), dy = dFdy(vBaked);
  vec2 far = texture2D(bakedTerrain, (vBakedWorld - bakedTerrainBox.xy) / bakedTerrainBox.zw).rg;
  float moved = fwidth(vBakedWorld.x) + fwidth(vBakedWorld.y);
  bool near = abs(vBaked.y) < bakedRibbonC.y - 0.3 && abs(dx.x) + abs(dy.x) < 4.0 * moved;
  vec2 close = bakedRibbonAt(vBaked, dx, dy);
  return near ? close : far;
}
`;

const LOOKUP: Record<BakedSource, string> = {
  ribbon: "bakedRibbonAt(vBaked, dFdx(vBaked), dFdy(vBaked))",
  terrain: "bakedGroundAt()",
  vertex: "vBaked",
};

async function loadBitmap(url: string): Promise<ImageBitmap> {
  const res = await fetch(url);
  if (!res.ok) throw new Error(`${url}: ${res.status}`);
  // the numbers as stored: no colour management, no premultiplying
  return createImageBitmap(await res.blob(), { colorSpaceConversion: "none", premultiplyAlpha: "none" });
}
