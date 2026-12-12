/**
 * Bake the static scene's lighting: for every texel of road, run-off and terrain,
 * and every barrier vertex, how much of the sun it sees (its shadow) and how much
 * of the sky (its ambient occlusion). Writes, next to the track:
 *
 *   <track>.lighting.json         sizes and layout (BakedLightingInfo)
 *   <track>.lighting.ribbon.png   road and run-off: red = sun, green = sky
 *   <track>.lighting.terrain.png  the platform's top, the same channels
 *   <track>.lighting.barriers.bin a (sun, sky) byte pair per barrier vertex
 *
 *   npm run bake                 (takes a minute or two, on every core)
 *
 * Re-run whenever the track, the meshes or the sun's direction change: the page
 * warns in the console when the bake no longer matches.
 */
import { writeFileSync } from "node:fs";
import { availableParallelism } from "node:os";
import { fileURLToPath } from "node:url";
import { Worker } from "node:worker_threads";
import * as THREE from "three";
import { buildBarrierGeometry } from "../src/render/barrierMesh";
import {
  hashPositions,
  ribbonLayout,
  ribbonTexelToSurface,
  terrainTexelToPoint,
  type BakedLightingInfo,
  type TerrainLayoutParams,
} from "../src/render/bakedLightingLayout";
import { SceneFrame } from "../src/render/frame";
import { SUN_FROM } from "../src/render/lighting";
import { buildPlatformGeometry, platformGrid } from "../src/render/platformMesh";
import { buildRoadGeometry } from "../src/render/roadMesh";
import { buildRunoffGeometry } from "../src/render/runoffMesh";
import { placeTrees, treeFingerprint, treeTriangles } from "../src/render/trees";
import { RUNOFF_WIDTH } from "../src/sim/ground";
import { loadTrackFromDisk } from "../src/sim/loadTrackFromDisk";
import { leftNormal, roadHeightAt } from "../src/sim/track";
import { createWorld } from "../src/sim/world";
import { buildBvh } from "./bake/bvh";
import type { BakeSettings, Job } from "./bake/protocol";
import { encodePng } from "./bake/png";

const TRACK = "spa";
/** ribbon texel [m]: fine enough for crisp barrier shadows on the road */
const RIBBON_TEXEL = 0.15;
/** how far the ribbon reaches beyond the run-off: past the barriers' shadows [m] */
const APRON = 4;
/** terrain texel [m]: the terrain is mostly seen from afar */
const TERRAIN_TEXEL = 1;

const SETTINGS: BakeSettings = {
  sun: [SUN_FROM.x, SUN_FROM.y, SUN_FROM.z],
  sunGrid: 4,
  sunSpread: (1 * Math.PI) / 180,
  skyRings: 4,
  skySectors: 8,
  skyRange: 8,
  bias: 0.02,
};

const started = performance.now();
const log = (msg: string) => console.log(`${((performance.now() - started) / 1000).toFixed(1).padStart(6)} s  ${msg}`);

// ---- the scene, exactly as the page builds it
const world = createWorld(loadTrackFromDisk(TRACK).json);
const { track } = world;
const frame = new SceneFrame(Math.min(...track.json.centerline.z));
const road = buildRoadGeometry(track, frame);
const runoff = buildRunoffGeometry(track, world.ground.runoff, frame);
const barriers = buildBarrierGeometry(world.barriers, frame);
const platform = buildPlatformGeometry(world, frame);
const grid = platformGrid(world);
const trees = placeTrees(world);
// the trees only block light: nothing is baked onto them
const meshes = [road, runoff, barriers, platform.top, platform.sides, treeTriangles(trees, frame)];

let triCount = 0;
for (const g of meshes) triCount += (g.index ? g.index.count : g.getAttribute("position").count) / 3;
const triangles = new Float32Array(triCount * 9);
{
  let o = 0;
  for (const g of meshes) {
    const pos = g.getAttribute("position");
    const idx = g.index;
    const count = idx ? idx.count : pos.count;
    for (let k = 0; k < count; k++) {
      const v = idx ? idx.getX(k) : k;
      triangles[o++] = pos.getX(v);
      triangles[o++] = pos.getY(v);
      triangles[o++] = pos.getZ(v);
    }
  }
}
log(`${triCount} triangles`);
const bvh = buildBvh(triangles);
log(`BVH built: ${bvh.meta.length / 3} nodes`);

// ---- where to sample
let latMax = 0;
for (let i = 0; i < track.n; i++) {
  const p = track.sample(i);
  latMax = Math.max(latMax, p.widthLeft, p.widthRight);
}
const ribbon = ribbonLayout(track.length, latMax + RUNOFF_WIDTH + APRON, RIBBON_TEXEL);
const terrain: TerrainLayoutParams = {
  xMin: grid.xMin,
  xMax: grid.xMax,
  zMin: -grid.yMax,
  zMax: -grid.yMin,
  width: Math.ceil((grid.xMax - grid.xMin) / TERRAIN_TEXEL),
  height: Math.ceil((grid.yMax - grid.yMin) / TERRAIN_TEXEL),
};
const barrierCount = barriers.getAttribute("position").count;

const ribbonSamples = ribbon.width * ribbon.height;
const terrainSamples = terrain.width * terrain.height;
const total = ribbonSamples + terrainSamples + barrierCount;
log(`ribbon ${ribbon.width}×${ribbon.height}, terrain ${terrain.width}×${terrain.height}, ${barrierCount} barrier vertices`);

/** Write sample `k` of a job: three.js position (from simulation x, y, z), normal, footprint. */
function putSim(out: Float32Array, k: number, x: number, y: number, z: number, n: [number, number, number], footprint: number) {
  frame.write(out, k * 7, x, y, z);
  out[k * 7 + 3] = n[0];
  out[k * 7 + 4] = n[2];
  out[k * 7 + 5] = -n[1];
  out[k * 7 + 6] = footprint;
}

/**
 * Write sample `k`: the platform mesh's surface at simulation (x, y), or level
 * `floor` if that is higher. (Beside the run-off, the mesh dips a few
 * centimetres where it tucks under it, see Ground.meshHeight: lit as if level,
 * that dip doesn't show as a dark rim where the run-off narrows.)
 */
function putGround(out: Float32Array, k: number, x: number, y: number, footprint: number, floor = -Infinity) {
  const h = grid.heightAt(x, y);
  if (floor >= h) {
    putSim(out, k, x, y, floor, [0, 0, 1], footprint);
    return;
  }
  // normal of the mesh triangle there, from its heights a small step either way
  const e = 0.05;
  const n = normalOf([2 * e, 0, grid.heightAt(x + e, y) - grid.heightAt(x - e, y)], [0, 2 * e, grid.heightAt(x, y + e) - grid.heightAt(x, y - e)]);
  putSim(out, k, x, y, h, n, footprint);
}

/** Unit normal of the surface spanned by simulation-frame tangents a (forward) and b (left). */
function normalOf(a: number[], b: number[]): [number, number, number] {
  const n: [number, number, number] = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const l = Math.hypot(...n);
  return [n[0] / l, n[1] / l, n[2] / l];
}

/** Fill samples first..first+count of the whole bake (ribbon texels, then terrain, then barriers). */
function makeSamples(first: number, count: number): Float32Array {
  const out = new Float32Array(count * 7);
  const pos = barriers.getAttribute("position"), nor = barriers.getAttribute("normal");
  for (let k = 0; k < count; k++) {
    const id = first + k;
    if (id < ribbonSamples) {
      const { s, lat } = ribbonTexelToSurface(ribbon, id % ribbon.width, Math.floor(id / ribbon.width));
      const p = track.at(s);
      const [nx, ny] = leftNormal(p.heading);
      const x = p.x + lat * nx, y = p.y + lat * ny;
      if (lat > p.widthLeft + world.ground.runoff.at(s, 1) || lat < -p.widthRight - world.ground.runoff.at(s, -1)) {
        // beyond the run-off: the ground, level with the road edge or above it
        putGround(out, k, x, y, ribbon.texel, roadHeightAt(p, lat > 0 ? p.widthLeft : -p.widthRight));
        continue;
      }
      const forward = [Math.cos(p.heading), Math.sin(p.heading), p.grade];
      // on the road the surface leans with the camber; the run-off is level across
      const onRoad = lat <= p.widthLeft && lat >= -p.widthRight;
      const edge = Math.max(-p.widthRight, Math.min(p.widthLeft, lat));
      const z = roadHeightAt(p, edge);
      const across = onRoad ? [nx, ny, Math.tan(p.bank)] : [nx, ny, 0];
      putSim(out, k, x, y, onRoad ? roadHeightAt(p, lat) : z, normalOf(forward, across), ribbon.texel);
    } else if (id < ribbonSamples + terrainSamples) {
      const t = id - ribbonSamples;
      const { x, z } = terrainTexelToPoint(terrain, t % terrain.width, Math.floor(t / terrain.width));
      putGround(out, k, x, -z, TERRAIN_TEXEL);
    } else {
      const v = id - ribbonSamples - terrainSamples;
      const o = k * 7;
      out[o] = pos.getX(v);
      out[o + 1] = pos.getY(v);
      out[o + 2] = pos.getZ(v);
      // the footing is buried: sample where the wall meets the ground instead
      const [sx, sy] = frame.fromVector(new THREE.Vector3(pos.getX(v), 0, pos.getZ(v)));
      const ground = world.ground.height(sx, sy) - frame.zRef;
      out[o + 1] = Math.max(out[o + 1], ground + 0.03);
      out[o + 3] = nor.getX(v);
      out[o + 4] = nor.getY(v);
      out[o + 5] = nor.getZ(v);
      out[o + 6] = 0;
    }
  }
  return out;
}

// ---- trace, on every core
const result = new Float32Array(total * 2);
const JOB_SIZE = 16384;
const jobs: { first: number; count: number }[] = [];
for (let first = 0; first < total; first += JOB_SIZE) jobs.push({ first, count: Math.min(JOB_SIZE, total - first) });
const threads = Math.max(1, availableParallelism() - 1);
log(`tracing ${total} samples on ${threads} threads`);
await new Promise<void>((resolve, reject) => {
  let next = 0, done = 0, lastReport = 0;
  const workers: Worker[] = [];
  const feed = (w: Worker) => {
    if (next >= jobs.length) return;
    const id = next++;
    const { first, count } = jobs[id];
    const job: Job = { id, firstId: first, samples: makeSamples(first, count) };
    w.postMessage(job, [job.samples.buffer as ArrayBuffer]);
  };
  for (let t = 0; t < threads; t++) {
    const w = new Worker(fileURLToPath(new URL("./bake/worker.mjs", import.meta.url)), { workerData: { bvh, settings: SETTINGS } });
    w.on("error", reject);
    w.on("message", ({ id, result: r }: { id: number; result: Float32Array }) => {
      result.set(r, jobs[id].first * 2);
      done++;
      const pct = Math.floor((done / jobs.length) * 100);
      if (pct >= lastReport + 10) {
        lastReport = pct - (pct % 10);
        log(`${lastReport}%`);
      }
      if (done === jobs.length) {
        for (const x of workers) x.terminate();
        resolve();
      } else feed(w);
    });
    workers.push(w);
    feed(w);
  }
});

// ---- write the files
/** One channel of a block of samples, as an image, smoothed a little if asked. */
function channel(first: number, width: number, height: number, c: number, smooth: boolean): Float32Array {
  const img = new Float32Array(width * height);
  for (let k = 0; k < img.length; k++) img[k] = result[(first + k) * 2 + c];
  if (!smooth) return img;
  // [1 2 1] / 4 across, then down: takes the grain out of the rays
  const tmp = new Float32Array(img.length);
  for (let j = 0; j < height; j++)
    for (let i = 0; i < width; i++) {
      const a = img[j * width + Math.max(0, i - 1)], b = img[j * width + i], d = img[j * width + Math.min(width - 1, i + 1)];
      tmp[j * width + i] = (a + 2 * b + d) / 4;
    }
  for (let j = 0; j < height; j++)
    for (let i = 0; i < width; i++) {
      const a = tmp[Math.max(0, j - 1) * width + i], b = tmp[j * width + i], d = tmp[Math.min(height - 1, j + 1) * width + i];
      img[j * width + i] = (a + 2 * b + d) / 4;
    }
  return img;
}

function writeImage(name: string, first: number, width: number, height: number) {
  const sun = channel(first, width, height, 0, true);
  const sky = channel(first, width, height, 1, true);
  const rgb = new Uint8Array(width * height * 3);
  for (let k = 0; k < width * height; k++) {
    rgb[k * 3] = Math.round(sun[k] * 255);
    rgb[k * 3 + 1] = Math.round(sky[k] * 255);
  }
  writeFileSync(out(name), encodePng(width, height, rgb));
}

const out = (suffix: string) => fileURLToPath(new URL(`../public/tracks/${TRACK}.lighting.${suffix}`, import.meta.url));
writeImage("ribbon.png", 0, ribbon.width, ribbon.height);
writeImage("terrain.png", ribbonSamples, terrain.width, terrain.height);
const barrierBytes = new Uint8Array(barrierCount * 2);
for (let v = 0; v < barrierCount * 2; v++) barrierBytes[v] = Math.round(result[(ribbonSamples + terrainSamples) * 2 + v] * 255);
writeFileSync(out("barriers.bin"), barrierBytes);

const info: BakedLightingInfo = {
  version: 1,
  track: TRACK,
  sun: SETTINGS.sun,
  geometryHash: hashPositions([...[road, runoff, barriers, platform.top].map((g) => g.getAttribute("position").array), treeFingerprint(trees)]),
  ribbon,
  terrain,
  barrierVertices: barrierCount,
};
writeFileSync(out("json"), JSON.stringify(info, null, 2) + "\n");
log("written");
