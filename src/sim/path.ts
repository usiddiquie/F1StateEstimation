import { angleDiff } from "./angles";

/** A point on a closed path, at distance s along it. */
export interface PathPoint {
  /** distance along the path from its start, in [0, length) [m] */
  s: number;
  x: number;
  y: number;
  z: number;
  /** direction of travel, anticlockwise from east [rad] */
  heading: number;
  /** curvature 1/R, positive = turning left [1/m] */
  kappa: number;
  /** dz/ds, positive = uphill */
  grade: number;
  /**
   * d(grade)/ds, averaged over about 40 m [1/m]: positive in a dip (a car is
   * pressed down), negative over a crest (it goes light)
   */
  verticalCurvature: number;
}

export interface PathSamples {
  x: number[];
  y: number[];
  z: number[];
  heading: number[];
  kappa: number[];
  /** if missing, worked out from z */
  grade?: number[];
}

/** Where a point lies relative to a path. */
export interface Projection {
  /** distance along the path of the nearest path point [m] */
  s: number;
  /** signed offset from the path, positive = left of the direction of travel [m] */
  lateral: number;
  /** horizontal distance to that nearest point (= |lateral|) [m] */
  distance: number;
}

/**
 * A closed loop sampled every `ds` metres of arc length, as a smooth curve.
 *
 * Between samples we use cubic Hermite interpolation: the curve passes through
 * every sample, and its slope there is the stored heading (for x, y) and grade
 * (for z). Because the samples are spaced by arc length, those slopes are exact,
 * so the curve is smooth (no kinks at samples) and stays within millimetres of
 * the spline the data came from. Curvature is interpolated linearly.
 */
export class ClosedPath {
  readonly n: number;
  readonly ds: number;
  readonly length: number;
  readonly x: readonly number[];
  readonly y: readonly number[];
  readonly z: readonly number[];
  readonly heading: readonly number[];
  readonly kappa: readonly number[];
  readonly grade: readonly number[];
  readonly verticalCurvature: readonly number[];

  constructor(samples: PathSamples, ds: number) {
    this.x = samples.x;
    this.y = samples.y;
    this.z = samples.z;
    this.heading = samples.heading;
    this.kappa = samples.kappa;
    this.n = samples.x.length;
    this.ds = ds;
    this.length = this.n * ds;
    this.grade = samples.grade ?? centralDifference(samples.z, ds);
    // The second derivative of lidar heights is noisy: single samples can show a
    // crest of 50 m radius that would launch a car at 80 km/h. A car's wheelbase
    // and suspension average over a few tens of metres, so we do too.
    const halfWindow = Math.max(1, Math.round(VERTICAL_SMOOTHING / 4 / ds));
    this.verticalCurvature = boxSmooth(boxSmooth(centralDifference(this.grade, ds), halfWindow), halfWindow);
  }

  /** Wrap any distance into [0, length). */
  wrapS(s: number): number {
    const w = s % this.length;
    return w < 0 ? w + this.length : w;
  }

  /** Signed shortest distance along the loop from s1 to s2, in (-length/2, length/2]. */
  deltaS(s1: number, s2: number): number {
    const d = this.wrapS(s2 - s1);
    return d > this.length / 2 ? d - this.length : d;
  }

  /** The two samples either side of s, and how far s is between them (0..1). */
  protected locate(sIn: number): { s: number; i0: number; i1: number; u: number } {
    const s = this.wrapS(sIn);
    const f = s / this.ds;
    const i0 = Math.min(Math.floor(f), this.n - 1);
    return { s, i0, i1: (i0 + 1) % this.n, u: f - i0 };
  }

  /** The path at any distance s (wraps around the loop). */
  at(sIn: number): PathPoint {
    const { s, i0, i1, u } = this.locate(sIn);
    const h = this.ds;

    // Hermite basis functions and their derivatives with respect to u
    const u2 = u * u, u3 = u2 * u;
    const h00 = 2 * u3 - 3 * u2 + 1, h10 = u3 - 2 * u2 + u;
    const h01 = -2 * u3 + 3 * u2, h11 = u3 - u2;
    const d00 = 6 * u2 - 6 * u, d10 = 3 * u2 - 4 * u + 1;
    const d01 = -6 * u2 + 6 * u, d11 = 3 * u2 - 2 * u;

    const t0x = Math.cos(this.heading[i0]), t0y = Math.sin(this.heading[i0]);
    const t1x = Math.cos(this.heading[i1]), t1y = Math.sin(this.heading[i1]);
    const X = this.x, Y = this.y, Z = this.z, G = this.grade;

    const x = h00 * X[i0] + h10 * h * t0x + h01 * X[i1] + h11 * h * t1x;
    const y = h00 * Y[i0] + h10 * h * t0y + h01 * Y[i1] + h11 * h * t1y;
    const z = h00 * Z[i0] + h10 * h * G[i0] + h01 * Z[i1] + h11 * h * G[i1];
    // heading from the curve's own derivative, so it matches the interpolated position
    const dx = d00 * X[i0] + d10 * h * t0x + d01 * X[i1] + d11 * h * t1x;
    const dy = d00 * Y[i0] + d10 * h * t0y + d01 * Y[i1] + d11 * h * t1y;
    const dz = d00 * Z[i0] + d10 * h * G[i0] + d01 * Z[i1] + d11 * h * G[i1];

    const lerp = (a: readonly number[]) => a[i0] + (a[i1] - a[i0]) * u;
    return {
      s, x, y, z,
      heading: Math.atan2(dy, dx),
      kappa: lerp(this.kappa),
      grade: dz / h,
      verticalCurvature: lerp(this.verticalCurvature),
    };
  }

  /**
   * Distances along the path at which to place mesh vertices: close together where
   * the path turns sharply, further apart on straights.
   *
   * Each sample interval is split so that the heading changes by at most `maxTurn`
   * radians and no piece is longer than `maxStep` metres.
   */
  adaptiveStations(maxTurn: number, maxStep: number): number[] {
    const out: number[] = [];
    for (let i = 0; i < this.n; i++) {
      const turn = Math.abs(angleDiff(this.heading[i], this.heading[(i + 1) % this.n]));
      const pieces = Math.max(1, Math.ceil(turn / maxTurn), Math.ceil(this.ds / maxStep));
      for (let k = 0; k < pieces; k++) out.push((i + k / pieces) * this.ds);
    }
    return out;
  }

  /**
   * Nearest point on the path to (x, y), searching from a starting guess `sGuess`.
   *
   * Newton's method on the smooth curve: the nearest point is where the offset to
   * (x, y) is perpendicular to the path direction. Fast and exact when the guess is
   * near the answer (for a moving car, last step's answer). With a poor guess it
   * can settle on the wrong part of the loop; TrackIndex does the global search.
   */
  projectFrom(x: number, y: number, sGuess: number): Projection {
    let s = this.wrapS(sGuess);
    let lateral = 0;
    for (let it = 0; it < 6; it++) {
      const p = this.at(s);
      const tx = Math.cos(p.heading), ty = Math.sin(p.heading);
      const along = (x - p.x) * tx + (y - p.y) * ty;
      lateral = -(x - p.x) * ty + (y - p.y) * tx;
      // moving along a curve of curvature k at offset `lateral` scales by (1 - k * lateral)
      const scale = Math.max(0.2, 1 - p.kappa * lateral);
      // cap each step so a far-off guess walks towards the answer instead of jumping
      s = this.wrapS(s + Math.max(-50, Math.min(50, along / scale)));
      if (Math.abs(along) < 1e-6) break;
    }
    return { s, lateral, distance: Math.abs(lateral) };
  }
}

/** Unit vector pointing to the left of a direction of travel. */
export function leftNormal(heading: number): [number, number] {
  return [-Math.sin(heading), Math.cos(heading)];
}

/** Length over which vertical curvature is averaged [m]. */
const VERTICAL_SMOOTHING = 40;

/** Moving average of a periodic sequence over 2·halfWidth + 1 samples. */
function boxSmooth(v: readonly number[], halfWidth: number): number[] {
  const n = v.length;
  return v.map((_, i) => {
    let sum = 0;
    for (let k = -halfWidth; k <= halfWidth; k++) sum += v[(i + k + n) % n];
    return sum / (2 * halfWidth + 1);
  });
}

/** Slope of a periodic sequence, by central differences. */
function centralDifference(v: readonly number[], ds: number): number[] {
  const n = v.length;
  return v.map((_, i) => (v[(i + 1) % n] - v[(i - 1 + n) % n]) / (2 * ds));
}
