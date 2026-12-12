import { angleDiff } from "../../sim/angles";
import type { Segment, SegmentIndex } from "../../sim/segmentIndex";
import { castRays, type LidarConfig } from "../../sim/sensors/lidar";
import { STATE, STATE_SIZE } from "../estimator";
import type { Vector } from "../linalg";

/** What the lidar should read along one beam, if the car were where the state says. */
export interface ExpectedBeam {
  /** which beam of the scan */
  beam: number;
  /** expected range [m] */
  range: number;
  /** how the range changes with each state entry (one row of the Jacobian) */
  H: Vector;
  /**
   * cosine of the angle between the beam and the wall's normal: 1 head on, near
   * 0 grazing along the wall, where a tiny turn moves the hit a long way
   */
  incidence: number;
  /** where the beam hits the wall, in world coordinates */
  hitX: number;
  hitY: number;
}

/**
 * The lidar measurement model: for the pose in state `s`, the range each of the
 * chosen beams should read, cast against the map, with its derivatives.
 *
 * A beam leaves the lidar at p (mountForward ahead of the centre of mass) in
 * direction d (the heading plus the beam's angle) and hits a wall segment whose
 * line is {q : n·q = c}, n its unit normal. So
 *
 *   range = (c − n·p) / (n·d)
 *
 * Moving the car by δ changes n·p by n·δ, so ∂range/∂(x, y) = −n / (n·d).
 * Turning it moves p round the centre of mass and swings d, so
 * ∂range/∂heading = −(n·∂p/∂h + range · n·∂d/∂h) / (n·d).
 * The biases don't change what the lidar sees.
 *
 * Beams that hit nothing are left out (an absent wall gives no slope to follow).
 */
export function expectedBeams(
  map: SegmentIndex<unknown>, lidar: LidarConfig, s: Vector, beamCount: number, beams: readonly number[],
): ExpectedBeam[] {
  const h = s[STATE.heading];
  const ch = Math.cos(h), sh = Math.sin(h);
  const px = s[STATE.x] + lidar.mountForward * ch, py = s[STATE.y] + lidar.mountForward * sh;
  const segments = map.near(px, py, lidar.maxRange);
  const hits = new Int32Array(beamCount);
  const ranges = castRays(segments, px, py, h, beamCount, lidar.maxRange, hits);
  const step = (2 * Math.PI) / beamCount;
  // ∂p/∂heading: the lidar swings round the centre of mass
  const dpx = -lidar.mountForward * sh, dpy = lidar.mountForward * ch;

  const out: ExpectedBeam[] = [];
  for (const i of beams) {
    const seg = segments[hits[i]];
    if (!seg) continue;
    const r = ranges[i];
    const a = h + i * step;
    const dx = Math.cos(a), dy = Math.sin(a);
    const ex = seg.bx - seg.ax, ey = seg.by - seg.ay;
    const len = Math.hypot(ex, ey);
    const nx = -ey / len, ny = ex / len;
    const nd = nx * dx + ny * dy;
    const H = new Array<number>(STATE_SIZE).fill(0);
    H[STATE.x] = -nx / nd;
    H[STATE.y] = -ny / nd;
    // ∂d/∂heading = (−dy, dx)
    H[STATE.heading] = -(nx * dpx + ny * dpy + r * (nx * -dy + ny * dx)) / nd;
    out.push({ beam: i, range: r, H, incidence: Math.abs(nd), hitX: px + r * dx, hitY: py + r * dy });
  }
  return out;
}

/**
 * Just the ranges the chosen beams should read from the pose in state `s`
 * (Infinity where a beam hits nothing): the measurement model without its
 * derivatives, for filters that don't linearise.
 */
export function predictedRanges(
  map: SegmentIndex<unknown>, lidar: LidarConfig, s: Vector, beamCount: number, beams: readonly number[],
): number[] {
  const h = s[STATE.heading];
  const px = s[STATE.x] + lidar.mountForward * Math.cos(h), py = s[STATE.y] + lidar.mountForward * Math.sin(h);
  const ranges = castRays(map.near(px, py, lidar.maxRange), px, py, h, beamCount, lidar.maxRange);
  return beams.map((i) => ranges[i]);
}

/**
 * A fixed set of a scan's beams, cast cheaply from many nearby poses: what a
 * particle filter needs, a few hundred times per scan. The same geometry as
 * castRays, but beams outside the set cost nothing and the beams' directions
 * relative to the car are worked out once.
 */
export class BeamSubset {
  readonly beams: readonly number[];
  private readonly beamCount: number;
  /** for each beam of the scan, its place in `beams`, or −1 */
  private readonly slot: Int32Array;
  private readonly cosA: Float64Array;
  private readonly sinA: Float64Array;

  constructor(beamCount: number, beams: readonly number[]) {
    this.beamCount = beamCount;
    this.beams = beams;
    this.slot = new Int32Array(beamCount).fill(-1);
    beams.forEach((b, j) => (this.slot[b] = j));
    const step = (2 * Math.PI) / beamCount;
    this.cosA = Float64Array.from(beams, (b) => Math.cos(b * step));
    this.sinA = Float64Array.from(beams, (b) => Math.sin(b * step));
  }

  /**
   * Ranges of the set's beams from the lidar at (x, y) facing `heading`, into
   * `out` (Infinity where nothing is within `maxRange`).
   */
  cast(segments: readonly Segment<unknown>[], x: number, y: number, heading: number, maxRange: number, out: Float64Array): void {
    out.fill(Infinity);
    const n = this.beamCount, step = (2 * Math.PI) / n;
    const ch = Math.cos(heading), sh = Math.sin(heading);
    for (const sg of segments) {
      // the beams that can hit this segment lie between the directions of its ends
      const a0 = angleDiff(heading, Math.atan2(sg.ay - y, sg.ax - x));
      const a1 = angleDiff(heading, Math.atan2(sg.by - y, sg.bx - x));
      const span = angleDiff(a0, a1);
      const from = span >= 0 ? a0 : a1;
      const first = Math.ceil(from / step), last = Math.floor((from + Math.abs(span)) / step);
      const ex = sg.bx - sg.ax, ey = sg.by - sg.ay;
      const wx = sg.ax - x, wy = sg.ay - y;
      for (let k = first; k <= last; k++) {
        const j = this.slot[((k % n) + n) % n];
        if (j < 0) continue;
        const dx = ch * this.cosA[j] - sh * this.sinA[j], dy = sh * this.cosA[j] + ch * this.sinA[j];
        const den = dx * ey - dy * ex;
        if (Math.abs(den) < 1e-12) continue;
        const r = (wx * ey - wy * ex) / den;
        const u = (wx * dy - wy * dx) / den;
        if (r > 0 && r <= maxRange && u >= -1e-9 && u <= 1 + 1e-9 && r < out[j]) out[j] = r;
      }
    }
  }
}
