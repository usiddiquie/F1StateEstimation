import { angleDiff } from "../angles";
import { Random } from "../random";
import type { Segment, SegmentIndex } from "../segmentIndex";
import type { CarState } from "../vehicle/car";

export interface LidarConfig {
  /** beams per scan, evenly spaced over a full turn; at most MAX_LIDAR_BEAMS */
  beams: number;
  /** longest and shortest distance the lidar reports [m] */
  maxRange: number;
  minRange: number;
  /** where the lidar sits: forward of the centre of mass [m] */
  mountForward: number;
}

/** The most beams the panel offers (0.25° apart); the 3D view has room for this many. */
export const MAX_LIDAR_BEAMS = 1440;

export const DEFAULT_LIDAR_CONFIG: LidarConfig = {
  beams: 360,
  maxRange: 80,
  minRange: 0.5,
  mountForward: 0.5,
};

export interface LidarNoise {
  /** standard deviation of the noise on each range [m] */
  rangeNoise: number;
  /** chance that a beam that hits something returns nothing (0..1) */
  dropout: number;
}

export const DEFAULT_LIDAR_NOISE: LidarNoise = {
  rangeNoise: 0.03,
  dropout: 0.01,
};

/** One full turn of the lidar. */
export interface LidarScan {
  t: number;
  /**
   * Range along each beam [m], or Infinity for no return (nothing within range,
   * or a dropout). Beam i points at angle i · angleStep from the car's nose,
   * anticlockwise (so beam beams/4 points left).
   */
  ranges: Float32Array;
  angleStep: number;
  maxRange: number;
  /**
   * Where the lidar really was (world frame), for drawing the scan and judging
   * filters. A filter must not read this.
   */
  truth: { x: number; y: number; heading: number; ranges: Float64Array };
}

/**
 * A 2D scanning lidar on the car's roof: one horizontal ring of beams.
 *
 * Simplifications, all reasonable for this track:
 * - The scan is taken all at once (a real one sweeps over 0.1 s, so a fast car
 *   smears it slightly).
 * - It works in the plane of the road: it sees the barrier walls (1 m tall, so
 *   level with a roof-height beam) and nothing else; it doesn't see the ground
 *   or over the walls.
 *
 * The beams are cast against the barrier walls. Rather than intersecting every
 * beam with every nearby wall segment, each segment fills in only the few beams
 * that point at it, keeping the nearest hit per beam (like a z-buffer).
 */
export class Lidar {
  readonly config: LidarConfig;
  noise: LidarNoise;
  private readonly walls: SegmentIndex<unknown>;
  private readonly random: Random;

  constructor(walls: SegmentIndex<unknown>, config: LidarConfig = DEFAULT_LIDAR_CONFIG,
    noise: LidarNoise = DEFAULT_LIDAR_NOISE, seed = 3) {
    this.walls = walls;
    this.config = { ...config };
    this.noise = { ...noise };
    this.random = new Random(seed);
  }

  scan(t: number, car: CarState): LidarScan {
    const c = this.config;
    const x = car.x + c.mountForward * Math.cos(car.yaw);
    const y = car.y + c.mountForward * Math.sin(car.yaw);
    const truth = castRays(this.walls.near(x, y, c.maxRange), x, y, car.yaw, c.beams, c.maxRange);

    const ranges = new Float32Array(c.beams);
    for (let i = 0; i < c.beams; i++) {
      const r = truth[i];
      if (r === Infinity || this.random.uniform() < this.noise.dropout) {
        ranges[i] = Infinity;
        continue;
      }
      const noisy = r + this.random.gaussian(this.noise.rangeNoise);
      ranges[i] = noisy < c.minRange || noisy > c.maxRange ? Infinity : noisy;
    }
    return { t, ranges, angleStep: (2 * Math.PI) / c.beams, maxRange: c.maxRange, truth: { x, y, heading: car.yaw, ranges: truth } };
  }
}

/**
 * Exact range along each of `beams` rays from (x, y), the first at `heading`,
 * to the nearest of `segments`; Infinity where none is within `maxRange`.
 * If `hits` is given, it is filled with the index in `segments` of the segment
 * each beam hit (-1 for none).
 */
export function castRays(
  segments: readonly Segment<unknown>[], x: number, y: number, heading: number, beams: number, maxRange: number,
  hits?: Int32Array,
): Float64Array {
  // full precision: filters take derivatives of these
  const ranges = new Float64Array(beams).fill(Infinity);
  hits?.fill(-1);
  const step = (2 * Math.PI) / beams;
  for (let s = 0; s < segments.length; s++) {
    const sg = segments[s];
    // the beams that can hit this segment lie between the directions of its ends
    const a0 = angleDiff(heading, Math.atan2(sg.ay - y, sg.ax - x));
    const a1 = angleDiff(heading, Math.atan2(sg.by - y, sg.bx - x));
    const span = angleDiff(a0, a1);
    const from = span >= 0 ? a0 : a1;
    const first = Math.ceil(from / step), last = Math.floor((from + Math.abs(span)) / step);
    const ex = sg.bx - sg.ax, ey = sg.by - sg.ay;
    for (let k = first; k <= last; k++) {
      const i = ((k % beams) + beams) % beams;
      const dx = Math.cos(heading + i * step), dy = Math.sin(heading + i * step);
      // solve (x, y) + r·(dx, dy) = a + u·e for r and u
      const den = dx * ey - dy * ex;
      if (Math.abs(den) < 1e-12) continue;
      const wx = sg.ax - x, wy = sg.ay - y;
      const r = (wx * ey - wy * ex) / den;
      const u = (wx * dy - wy * dx) / den;
      if (r > 0 && r <= maxRange && u >= -1e-9 && u <= 1 + 1e-9 && r < ranges[i]) {
        ranges[i] = r;
        if (hits) hits[i] = s;
      }
    }
  }
  return ranges;
}
