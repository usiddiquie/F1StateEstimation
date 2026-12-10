import { LAYOUT } from "./layout";
import { roadHeightAt, type Track } from "./track";
import type { TrackIndex } from "./trackIndex";
import type { Terrain } from "./terrain";

/**
 * Height of the ground (not the road) anywhere around the track.
 *
 * Near the road the ground is level with the road edge, so the run-off is flush
 * with the tarmac (a car leaving the road stays level) and the barriers stand on
 * flat ground.
 *
 * `height` is that surface. `meshHeight` is what the platform mesh is built
 * from: the same, except tucked `LAYOUT.groundSink` lower under the road and the
 * run-off up to the barriers. There the surface is drawn by the road and
 * run-off meshes, which follow the road exactly; the platform's coarse grid
 * would poke through them if it were at the same height. Further out it blends
 * smoothly into the natural terrain, which is how cuttings and embankments
 * appear where the road was built into the hillside.
 *
 *   |<- road ->|<- gap + barrier + flat margin ->|<- blend ->|  natural terrain
 */
export class Ground {
  private readonly track: Track;
  private readonly index: TrackIndex;
  private readonly terrain: Terrain;
  /** beyond this distance from the centreline the ground is the natural terrain */
  private readonly reach: number;
  /** width of the run-off strip drawn beside the road (see runoffMesh.ts) */
  readonly runoff: RunoffWidths;

  constructor(track: Track, index: TrackIndex, terrain: Terrain) {
    this.track = track;
    this.index = index;
    this.terrain = terrain;
    this.runoff = new RunoffWidths(track);
    const c = track.json.centerline;
    const widest = Math.max(...c.widthLeft, ...c.widthRight);
    this.reach = widest + LAYOUT.barrierGap + LAYOUT.barrierThickness + LAYOUT.flatMargin + LAYOUT.blendWidth;
  }

  /** Height of the surface: the road on the road, the ground elsewhere. */
  height(x: number, y: number): number {
    return this.compute(x, y, false);
  }

  /** Height for the platform mesh: lower under the road and run-off, where it is hidden. */
  meshHeight(x: number, y: number): number {
    return this.compute(x, y, true);
  }

  private compute(x: number, y: number, tuck: boolean): number {
    const near = this.index.projectWithin(x, y, this.reach);
    if (!near) return this.terrain.height(x, y);
    const { s, lateral, distance } = near;
    const p = this.track.at(s);
    const halfWidth = lateral >= 0 ? p.widthLeft : p.widthRight;
    // outside the road the ground continues at the height of the nearest road edge
    const edge = Math.max(-p.widthRight, Math.min(p.widthLeft, lateral));
    const hidden = tuck && Math.abs(lateral) < halfWidth + this.runoff.at(s, lateral);
    const roadLevel = roadHeightAt(p, edge) - (hidden ? LAYOUT.groundSink : 0);
    const flat = halfWidth + LAYOUT.barrierGap + LAYOUT.barrierThickness + LAYOUT.flatMargin;
    if (distance <= flat) return roadLevel;
    const t = smoothstep((distance - flat) / LAYOUT.blendWidth);
    return roadLevel + (this.terrain.height(x, y) - roadLevel) * t;
  }
}

/**
 * Width of the run-off strip drawn beside each road edge: up to the middle of the
 * barrier, so its outer edge is hidden inside the wall.
 */
export const RUNOFF_WIDTH = LAYOUT.barrierGap + LAYOUT.barrierThickness / 2;

/** On the inside of a corner, the run-off is at most this share of the road edge's radius. */
const INSIDE_SHARE = 0.6;
/** Narrowing for a tight corner starts this far before it and ends this far after [m]. */
const NARROW_SPREAD = 10;

/**
 * Run-off width along the lap, on each side. Usually RUNOFF_WIDTH. On the inside
 * of a corner tighter than that, a strip of full width would fold over itself
 * (at La Source the inside road edge is only about 3 m in radius), so it is
 * narrowed there, easing in and out over NARROW_SPREAD metres.
 */
export class RunoffWidths {
  private readonly left: Float64Array;
  private readonly right: Float64Array;
  private readonly length: number;

  constructor(track: Track) {
    this.length = track.length;
    const n = Math.ceil(track.length);
    let left: Float64Array = new Float64Array(n), right: Float64Array = new Float64Array(n);
    for (let i = 0; i < n; i++) {
      const p = track.at((i * track.length) / n);
      // the road edge on the inside of the corner and its radius
      const k = p.kappa;
      left[i] = k > 0 ? Math.min(RUNOFF_WIDTH, INSIDE_SHARE * Math.max(0, 1 / k - p.widthLeft)) : RUNOFF_WIDTH;
      right[i] = k < 0 ? Math.min(RUNOFF_WIDTH, INSIDE_SHARE * Math.max(0, -1 / k - p.widthRight)) : RUNOFF_WIDTH;
    }
    // narrowest within the spread, then a moving average, so widths change gently
    const spread = Math.round((NARROW_SPREAD * n) / track.length);
    left = boxAverage(windowMin(left, spread), spread);
    right = boxAverage(windowMin(right, spread), spread);
    this.left = left;
    this.right = right;
  }

  /** Run-off width at `s` on the left (side > 0) or right (side < 0) [m]. */
  at(s: number, side: number): number {
    const a = side > 0 ? this.left : this.right;
    const n = a.length;
    const u = ((((s / this.length) * n) % n) + n) % n;
    const i = Math.floor(u), f = u - i;
    return a[i] * (1 - f) + a[(i + 1) % n] * f;
  }
}

function windowMin(a: Float64Array, half: number): Float64Array {
  const n = a.length, out = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    let m = Infinity;
    for (let k = -half; k <= half; k++) m = Math.min(m, a[(i + k + n) % n]);
    out[i] = m;
  }
  return out;
}

function boxAverage(a: Float64Array, half: number): Float64Array {
  const n = a.length, out = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    let sum = 0;
    for (let k = -half; k <= half; k++) sum += a[(i + k + n) % n];
    out[i] = sum / (2 * half + 1);
  }
  return out;
}

/** 0 at t ≤ 0, 1 at t ≥ 1, with zero slope at both ends. */
function smoothstep(t: number): number {
  const c = Math.max(0, Math.min(1, t));
  return c * c * (3 - 2 * c);
}
