import type { SegmentIndex } from "../../sim/segmentIndex";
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
