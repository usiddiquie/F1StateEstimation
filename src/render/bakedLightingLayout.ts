/**
 * Where baked lighting is stored, shared by the bake script (scripts/bake-lighting.ts)
 * and the renderer (bakedLighting.ts). No three.js, no DOM.
 *
 * Two textures hold, per texel, how much sun reaches the surface (red) and how
 * much of the sky it sees (green: ambient occlusion):
 *
 * - the ribbon: road, run-off and a few metres of ground beyond the barriers,
 *   addressed by distance along the lap `s` and offset from the centreline
 *   `lat`. Seen close up, so its texels are small.
 *   The 7 km strip is cut into chunks laid one above the other; each chunk has
 *   a margin of `pad` texels all round that repeats its neighbours' surface, so
 *   filtering across a chunk's edge reads the right values.
 * - the terrain: the platform's top, seen from above, in coarser texels. Used
 *   where the ribbon doesn't reach.
 *
 * The barriers are baked per vertex instead (see BakedLightingInfo.barrierVertices).
 */

/** What the bake wrote next to the track: dimensions of everything it stored. */
export interface BakedLightingInfo {
  version: 1;
  track: string;
  /** direction the sunlight comes from, in three.js axes, when baked */
  sun: [number, number, number];
  /** hash of the static meshes' vertices when baked; a mismatch means re-bake */
  geometryHash: string;
  ribbon: RibbonLayoutParams;
  terrain: TerrainLayoutParams;
  /** number of barrier vertices, each with a (sun, sky) byte pair in the .bin file */
  barrierVertices: number;
}

export interface RibbonLayoutParams {
  /** lap length [m] */
  length: number;
  /** texel size [m] */
  texel: number;
  /** offsets from the centreline covered, right (negative) to left [m] */
  latMin: number;
  latMax: number;
  /** margin around each chunk [texels] */
  pad: number;
  /** texels along the lap in one chunk, margins not included */
  chunkTexels: number;
  /** rows of one chunk, margins included */
  chunkRows: number;
  chunks: number;
  /** texture size [texels] */
  width: number;
  height: number;
}

export interface TerrainLayoutParams {
  /** area covered, in three.js x and z [m] */
  xMin: number;
  xMax: number;
  zMin: number;
  zMax: number;
  width: number;
  height: number;
}

/** Lay out the ribbon texture for a lap of `length` metres, `latMax` metres either side. */
export function ribbonLayout(length: number, latMax: number, texel: number, width = 4096, pad = 8): RibbonLayoutParams {
  const chunkTexels = width - 2 * pad;
  const chunks = Math.ceil(length / texel / chunkTexels);
  const chunkRows = Math.ceil((2 * latMax) / texel) + 2 * pad;
  return { length, texel, latMin: -latMax, latMax, pad, chunkTexels, chunkRows, chunks, width, height: chunks * chunkRows };
}

/**
 * The surface point a ribbon texel stands for: its distance along the lap (may
 * run past either end of the lap, in a margin) and its offset from the centreline.
 */
export function ribbonTexelToSurface(r: RibbonLayoutParams, i: number, j: number): { s: number; lat: number } {
  const chunk = Math.floor(j / r.chunkRows);
  const row = j - chunk * r.chunkRows;
  return {
    s: (chunk * r.chunkTexels + i - r.pad + 0.5) * r.texel,
    lat: r.latMin + (row - r.pad + 0.5) * r.texel,
  };
}

/** Texel coordinates (continuous; texel centres at k + 0.5) of a point on the ribbon. */
export function ribbonSurfaceToTexel(r: RibbonLayoutParams, s: number, lat: number): { x: number; y: number } {
  const t = s / r.texel;
  const chunk = Math.min(r.chunks - 1, Math.max(0, Math.floor(t / r.chunkTexels)));
  return {
    x: t - chunk * r.chunkTexels + r.pad,
    y: chunk * r.chunkRows + r.pad + (lat - r.latMin) / r.texel,
  };
}

/** The three.js (x, z) a terrain texel stands for. */
export function terrainTexelToPoint(t: TerrainLayoutParams, i: number, j: number): { x: number; z: number } {
  return {
    x: t.xMin + ((i + 0.5) * (t.xMax - t.xMin)) / t.width,
    z: t.zMin + ((j + 0.5) * (t.zMax - t.zMin)) / t.height,
  };
}

/** A short hash of vertex positions, to tell whether a bake still matches the meshes. */
export function hashPositions(arrays: ArrayLike<number>[]): string {
  // FNV-1a over positions rounded to millimetres
  let h = 0x811c9dc5;
  for (const a of arrays) {
    for (let i = 0; i < a.length; i++) {
      h ^= Math.round(a[i] * 1000) | 0;
      h = Math.imul(h, 0x01000193) >>> 0;
    }
  }
  return h.toString(16).padStart(8, "0");
}
