/**
 * A bounding volume hierarchy over triangles, for "does this ray hit anything
 * before distance t?" queries: all the lighting bake needs.
 *
 * Built with binned surface-area splits, stored in flat typed arrays in shared
 * memory, so worker threads can query it without copying (see BvhData).
 */

const BINS = 16;
const LEAF_SIZE = 4;

/** The BVH's arrays, all in shared memory. */
export interface BvhData {
  /** triangle corners, 9 floats per triangle, in leaf order */
  tris: Float32Array;
  /** per node: min x, y, z, max x, y, z */
  bounds: Float32Array;
  /**
   * per node: [first triangle, count, 0] for a leaf (count > 0), or
   * [second child, 0, split axis] for an inner node, whose first child follows it
   */
  meta: Int32Array;
}

const EMPTY = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];

/** Half the surface area of box b[o..o+6) (min xyz, max xyz). */
function halfArea(b: ArrayLike<number>, o = 0): number {
  const dx = b[o + 3] - b[o], dy = b[o + 4] - b[o + 1], dz = b[o + 5] - b[o + 2];
  return dx < 0 ? 0 : dx * dy + dy * dz + dz * dx;
}

/** Build a BVH over triangles given as 9 floats each. */
export function buildBvh(triangles: Float32Array): BvhData {
  const n = triangles.length / 9;
  const centroid = new Float32Array(n * 3);
  const box = new Float32Array(n * 6);
  for (let t = 0; t < n; t++) {
    for (let a = 0; a < 3; a++) {
      const p = triangles[t * 9 + a], q = triangles[t * 9 + 3 + a], r = triangles[t * 9 + 6 + a];
      box[t * 6 + a] = Math.min(p, q, r);
      box[t * 6 + 3 + a] = Math.max(p, q, r);
      centroid[t * 3 + a] = (p + q + r) / 3;
    }
  }
  const order = new Int32Array(n);
  for (let i = 0; i < n; i++) order[i] = i;

  const bounds: number[] = [];
  const meta: number[] = [];
  const binCount = new Int32Array(BINS);
  const binBox = new Float64Array(BINS * 6);
  const leftArea = new Float64Array(BINS);
  const leftCount = new Int32Array(BINS);
  const binOf = (t: number, axis: number, lo: number, extent: number) =>
    Math.min(BINS - 1, Math.floor(((centroid[t * 3 + axis] - lo) / extent) * BINS));

  /** Fill a node for triangles order[start..end), and its subtree after it; returns its index. */
  const build = (start: number, end: number): number => {
    const node = meta.length / 3;
    bounds.push(...EMPTY);
    meta.push(0, 0, 0);
    const cb = [...EMPTY];
    for (let i = start; i < end; i++) {
      const t = order[i];
      for (let a = 0; a < 3; a++) {
        bounds[node * 6 + a] = Math.min(bounds[node * 6 + a], box[t * 6 + a]);
        bounds[node * 6 + 3 + a] = Math.max(bounds[node * 6 + 3 + a], box[t * 6 + 3 + a]);
        cb[a] = Math.min(cb[a], centroid[t * 3 + a]);
        cb[a + 3] = Math.max(cb[a + 3], centroid[t * 3 + a]);
      }
    }
    const count = end - start;
    const makeLeaf = () => {
      meta[node * 3] = start;
      meta[node * 3 + 1] = count;
      return node;
    };
    if (count <= LEAF_SIZE) return makeLeaf();

    // the cheapest split over the three axes, by binned surface area
    let bestCost = Infinity, bestAxis = -1, bestBin = 0;
    for (let axis = 0; axis < 3; axis++) {
      const lo = cb[axis], extent = cb[axis + 3] - lo;
      if (!(extent > 0)) continue;
      binCount.fill(0);
      for (let b = 0; b < BINS; b++) binBox.set(EMPTY, b * 6);
      for (let i = start; i < end; i++) {
        const t = order[i], b = binOf(t, axis, lo, extent);
        binCount[b]++;
        for (let a = 0; a < 3; a++) {
          binBox[b * 6 + a] = Math.min(binBox[b * 6 + a], box[t * 6 + a]);
          binBox[b * 6 + 3 + a] = Math.max(binBox[b * 6 + 3 + a], box[t * 6 + 3 + a]);
        }
      }
      // sweep from the left, then from the right; a split lies between bins b-1 and b
      const acc = [...EMPTY];
      let c = 0;
      for (let b = 0; b < BINS - 1; b++) {
        c += binCount[b];
        for (let a = 0; a < 3; a++) {
          acc[a] = Math.min(acc[a], binBox[b * 6 + a]);
          acc[a + 3] = Math.max(acc[a + 3], binBox[b * 6 + 3 + a]);
        }
        leftArea[b] = halfArea(acc);
        leftCount[b] = c;
      }
      acc.splice(0, 6, ...EMPTY);
      c = 0;
      for (let b = BINS - 1; b > 0; b--) {
        c += binCount[b];
        for (let a = 0; a < 3; a++) {
          acc[a] = Math.min(acc[a], binBox[b * 6 + a]);
          acc[a + 3] = Math.max(acc[a + 3], binBox[b * 6 + 3 + a]);
        }
        if (leftCount[b - 1] === 0 || c === 0) continue;
        const cost = leftArea[b - 1] * leftCount[b - 1] + halfArea(acc) * c;
        if (cost < bestCost) {
          bestCost = cost;
          bestAxis = axis;
          bestBin = b;
        }
      }
    }
    // no split at all (every centroid in one place), or none worth it for a small node
    if (bestAxis < 0 || (count <= 16 && bestCost >= halfArea(bounds, node * 6) * count)) return makeLeaf();

    // partition by the chosen bin
    const lo = cb[bestAxis], extent = cb[bestAxis + 3] - lo;
    let i = start, j = end - 1;
    while (i <= j) {
      const t = order[i];
      if (binOf(t, bestAxis, lo, extent) < bestBin) i++;
      else {
        order[i] = order[j];
        order[j--] = t;
      }
    }
    build(start, i); // the first child directly follows its parent
    meta[node * 3] = build(i, end);
    meta[node * 3 + 2] = bestAxis;
    return node;
  };
  build(0, n);

  const out: BvhData = {
    tris: new Float32Array(new SharedArrayBuffer(n * 9 * 4)),
    bounds: new Float32Array(new SharedArrayBuffer(bounds.length * 4)),
    meta: new Int32Array(new SharedArrayBuffer(meta.length * 4)),
  };
  for (let k = 0; k < n; k++) out.tris.set(triangles.subarray(order[k] * 9, order[k] * 9 + 9), k * 9);
  out.bounds.set(bounds);
  out.meta.set(meta);
  return out;
}

/** Ray queries against a BvhData. Not thread-safe: one per thread. */
export class BvhQuery {
  private readonly stack = new Int32Array(128);
  private readonly d: BvhData;

  constructor(data: BvhData) {
    this.d = data;
  }

  /** Whether the ray from o along unit direction d hits a triangle at a distance in (0, tMax). */
  occluded(ox: number, oy: number, oz: number, dx: number, dy: number, dz: number, tMax: number): boolean {
    const { tris, bounds, meta } = this.d;
    // a zero component would give 0 * Infinity = NaN in the slab test
    if (dx === 0) dx = 1e-12;
    if (dy === 0) dy = 1e-12;
    if (dz === 0) dz = 1e-12;
    const ix = 1 / dx, iy = 1 / dy, iz = 1 / dz;
    const neg = [dx < 0, dy < 0, dz < 0];
    const stack = this.stack;
    let sp = 0;
    let node = 0;
    for (;;) {
      // slab test
      const b = node * 6;
      let t0 = ((ix < 0 ? bounds[b + 3] : bounds[b]) - ox) * ix;
      let t1 = ((ix < 0 ? bounds[b] : bounds[b + 3]) - ox) * ix;
      const ty0 = ((iy < 0 ? bounds[b + 4] : bounds[b + 1]) - oy) * iy;
      const ty1 = ((iy < 0 ? bounds[b + 1] : bounds[b + 4]) - oy) * iy;
      if (ty0 > t0) t0 = ty0;
      if (ty1 < t1) t1 = ty1;
      const tz0 = ((iz < 0 ? bounds[b + 5] : bounds[b + 2]) - oz) * iz;
      const tz1 = ((iz < 0 ? bounds[b + 2] : bounds[b + 5]) - oz) * iz;
      if (tz0 > t0) t0 = tz0;
      if (tz1 < t1) t1 = tz1;
      if (t0 <= t1 && t1 > 0 && t0 < tMax) {
        const m = node * 3;
        const count = meta[m + 1];
        if (count > 0) {
          for (let k = meta[m], last = meta[m] + count; k < last; k++) {
            if (this.hits(tris, k * 9, ox, oy, oz, dx, dy, dz, tMax)) return true;
          }
        } else {
          // visit the near child first: an early hit ends the search
          const first = node + 1, second = meta[m];
          if (neg[meta[m + 2]]) {
            stack[sp++] = first;
            node = second;
          } else {
            stack[sp++] = second;
            node = first;
          }
          continue;
        }
      }
      if (sp === 0) return false;
      node = stack[--sp];
    }
  }

  /** Möller–Trumbore, both faces. */
  private hits(t: Float32Array, o: number, ox: number, oy: number, oz: number, dx: number, dy: number, dz: number, tMax: number): boolean {
    const ax = t[o], ay = t[o + 1], az = t[o + 2];
    const e1x = t[o + 3] - ax, e1y = t[o + 4] - ay, e1z = t[o + 5] - az;
    const e2x = t[o + 6] - ax, e2y = t[o + 7] - ay, e2z = t[o + 8] - az;
    const px = dy * e2z - dz * e2y, py = dz * e2x - dx * e2z, pz = dx * e2y - dy * e2x;
    const det = e1x * px + e1y * py + e1z * pz;
    if (det > -1e-12 && det < 1e-12) return false;
    const inv = 1 / det;
    const sx = ox - ax, sy = oy - ay, sz = oz - az;
    const u = (sx * px + sy * py + sz * pz) * inv;
    if (u < 0 || u > 1) return false;
    const qx = sy * e1z - sz * e1y, qy = sz * e1x - sx * e1z, qz = sx * e1y - sy * e1x;
    const v = (dx * qx + dy * qy + dz * qz) * inv;
    if (v < 0 || u + v > 1) return false;
    const dist = (e2x * qx + e2y * qy + e2z * qz) * inv;
    return dist > 1e-4 && dist < tMax;
  }
}
