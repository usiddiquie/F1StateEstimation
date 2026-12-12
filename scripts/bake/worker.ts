/**
 * Bake worker: for each sample point, how much of the sun and of the sky it sees.
 * See bake-lighting.ts for the settings and what the numbers mean.
 */
import { parentPort, workerData } from "node:worker_threads";
import { BvhQuery, type BvhData } from "./bvh";
import type { BakeSettings, Job } from "./protocol";

const { bvh, settings } = workerData as { bvh: BvhData; settings: BakeSettings };
const query = new BvhQuery(bvh);
const [sx, sy, sz] = settings.sun;

/** A tiny deterministic generator, seeded per sample so results don't depend on scheduling. */
function rng(seed: number): () => number {
  let a = seed | 0;
  return () => {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Two unit vectors at right angles to unit vector (x, y, z) and to each other. */
function tangents(x: number, y: number, z: number): [number, number, number, number, number, number] {
  // any vector not parallel to n, crossed with n
  const [ax, ay, az] = Math.abs(y) < 0.9 ? [0, 1, 0] : [1, 0, 0];
  let ux = ay * z - az * y, uy = az * x - ax * z, uz = ax * y - ay * x;
  const l = Math.hypot(ux, uy, uz);
  ux /= l; uy /= l; uz /= l;
  return [ux, uy, uz, y * uz - z * uy, z * ux - x * uz, x * uy - y * ux];
}

const [sunUx, sunUy, sunUz, sunVx, sunVy, sunVz] = tangents(sx, sy, sz);

function bake(job: Job): Float32Array {
  const { samples, firstId } = job;
  const n = samples.length / 7;
  const out = new Float32Array(n * 2);
  const { sunGrid, sunSpread, skyRings, skySectors, skyRange, bias } = settings;
  for (let k = 0; k < n; k++) {
    const o = k * 7;
    const px = samples[o], py = samples[o + 1], pz = samples[o + 2];
    const nx = samples[o + 3], ny = samples[o + 4], nz = samples[o + 5];
    const footprint = samples[o + 6];
    const rand = rng(firstId + k);
    const [ux, uy, uz, vx, vy, vz] = tangents(nx, ny, nz);
    const ox = px + nx * bias, oy = py + ny * bias, oz = pz + nz * bias;

    // sun: rays from a grid of points over the texel (so it records how much of
    // the texel is lit, giving smooth edges), each towards a random point of a
    // small disc around the sun (penumbrae widening with distance)
    let lit = 0;
    for (let gi = 0; gi < sunGrid; gi++) {
      for (let gj = 0; gj < sunGrid; gj++) {
        const a = ((gi + rand()) / sunGrid - 0.5) * footprint, b = ((gj + rand()) / sunGrid - 0.5) * footprint;
        const rad = sunSpread * Math.sqrt(rand()), phi = 2 * Math.PI * rand();
        const c = rad * Math.cos(phi), d = rad * Math.sin(phi);
        let dx = sx + c * sunUx + d * sunVx, dy = sy + c * sunUy + d * sunVy, dz = sz + c * sunUz + d * sunVz;
        const l = Math.hypot(dx, dy, dz);
        dx /= l; dy /= l; dz /= l;
        if (!query.occluded(ox + a * ux + b * vx, oy + a * uy + b * vy, oz + a * uz + b * vz, dx, dy, dz, 1e5)) lit++;
      }
    }

    // sky: cosine-weighted directions over the hemisphere, one per stratum
    let open = 0;
    for (let i = 0; i < skyRings; i++) {
      for (let j = 0; j < skySectors; j++) {
        const r = Math.sqrt((i + rand()) / skyRings), phi = (2 * Math.PI * (j + rand())) / skySectors;
        const a = r * Math.cos(phi), b = r * Math.sin(phi), h = Math.sqrt(Math.max(0, 1 - r * r));
        const dx = a * ux + b * vx + h * nx, dy = a * uy + b * vy + h * ny, dz = a * uz + b * vz + h * nz;
        if (!query.occluded(ox, oy, oz, dx, dy, dz, skyRange)) open++;
      }
    }
    out[k * 2] = lit / (sunGrid * sunGrid);
    out[k * 2 + 1] = open / (skyRings * skySectors);
  }
  return out;
}

parentPort!.on("message", (job: Job) => {
  const result = bake(job);
  parentPort!.postMessage({ id: job.id, result }, [result.buffer as ArrayBuffer]);
});
