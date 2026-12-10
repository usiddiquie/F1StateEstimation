import { angleDiff } from "./angles";
import type { TrackJSON } from "./trackData";

/** Everything known about the centreline at one distance along the lap. */
export interface TrackPoint {
  /** distance along the centreline from the start line, in [0, length) [m] */
  s: number;
  x: number;
  y: number;
  z: number;
  heading: number;
  kappa: number;
  bank: number;
  grade: number;
  widthLeft: number;
  widthRight: number;
}

/**
 * The track centreline as a smooth closed curve.
 *
 * The JSON stores samples every `ds` metres. Between samples we use cubic Hermite
 * interpolation: the curve passes through every sample, and its slope there is the
 * stored heading (for x, y) and grade (for z). Because the data is parameterised by
 * arc length, those slopes are exact, so the interpolated curve is smooth (no
 * kinks at samples) and stays within millimetres of the original spline.
 * Curvature, camber and widths change slowly and are interpolated linearly.
 */
export class Track {
  readonly id: string;
  readonly name: string;
  readonly n: number;
  readonly ds: number;
  readonly length: number;
  readonly json: TrackJSON;
  private readonly c: TrackJSON["centerline"];

  constructor(json: TrackJSON) {
    this.json = json;
    this.id = json.id;
    this.name = json.name;
    this.c = json.centerline;
    this.n = this.c.x.length;
    this.ds = json.ds;
    this.length = this.n * this.ds;
  }

  /** Wrap any distance into [0, length). */
  wrapS(s: number): number {
    const w = s % this.length;
    return w < 0 ? w + this.length : w;
  }

  /** Centreline sample i (index wraps around the lap). */
  sample(i: number): TrackPoint {
    const k = ((i % this.n) + this.n) % this.n;
    const c = this.c;
    return {
      s: k * this.ds,
      x: c.x[k], y: c.y[k], z: c.z[k],
      heading: c.heading[k], kappa: c.kappa[k], bank: c.bank[k], grade: c.grade[k],
      widthLeft: c.widthLeft[k], widthRight: c.widthRight[k],
    };
  }

  /** The centreline at any distance s along the lap (wraps). */
  at(sIn: number): TrackPoint {
    const s = this.wrapS(sIn);
    const f = s / this.ds;
    const i0 = Math.min(Math.floor(f), this.n - 1);
    const i1 = (i0 + 1) % this.n;
    const u = f - i0;
    const h = this.ds;
    const c = this.c;

    // Hermite basis functions and their derivatives with respect to u
    const u2 = u * u, u3 = u2 * u;
    const h00 = 2 * u3 - 3 * u2 + 1, h10 = u3 - 2 * u2 + u;
    const h01 = -2 * u3 + 3 * u2, h11 = u3 - u2;
    const d00 = 6 * u2 - 6 * u, d10 = 3 * u2 - 4 * u + 1;
    const d01 = -6 * u2 + 6 * u, d11 = 3 * u2 - 2 * u;

    const t0x = Math.cos(c.heading[i0]), t0y = Math.sin(c.heading[i0]);
    const t1x = Math.cos(c.heading[i1]), t1y = Math.sin(c.heading[i1]);

    const x = h00 * c.x[i0] + h10 * h * t0x + h01 * c.x[i1] + h11 * h * t1x;
    const y = h00 * c.y[i0] + h10 * h * t0y + h01 * c.y[i1] + h11 * h * t1y;
    const z = h00 * c.z[i0] + h10 * h * c.grade[i0] + h01 * c.z[i1] + h11 * h * c.grade[i1];
    // heading from the curve's own derivative, so it matches the interpolated position
    const dx = d00 * c.x[i0] + d10 * h * t0x + d01 * c.x[i1] + d11 * h * t1x;
    const dy = d00 * c.y[i0] + d10 * h * t0y + d01 * c.y[i1] + d11 * h * t1y;
    const dz = d00 * c.z[i0] + d10 * h * c.grade[i0] + d01 * c.z[i1] + d11 * h * c.grade[i1];

    const lerp = (a: number[]) => a[i0] + (a[i1] - a[i0]) * u;
    return {
      s, x, y, z,
      heading: Math.atan2(dy, dx),
      kappa: lerp(c.kappa), bank: lerp(c.bank), grade: dz / h,
      widthLeft: lerp(c.widthLeft), widthRight: lerp(c.widthRight),
    };
  }

  /**
   * Distances along the lap at which to place mesh vertices: close together where
   * the track turns sharply, further apart on straights.
   *
   * Each sample interval is split so that the heading changes by at most `maxTurn`
   * radians and no piece is longer than `maxStep` metres.
   */
  adaptiveStations(maxTurn: number, maxStep: number): number[] {
    const out: number[] = [];
    const hd = this.c.heading;
    for (let i = 0; i < this.n; i++) {
      const turn = Math.abs(angleDiff(hd[i], hd[(i + 1) % this.n]));
      const pieces = Math.max(1, Math.ceil(turn / maxTurn), Math.ceil(this.ds / maxStep));
      for (let k = 0; k < pieces; k++) out.push((i + k / pieces) * this.ds);
    }
    return out;
  }
}

/** Unit vector pointing to the driver's left at a given heading. */
export function leftNormal(heading: number): [number, number] {
  return [-Math.sin(heading), Math.cos(heading)];
}

/**
 * Height of the road surface at `lateral` metres left of the centreline (negative =
 * right), assuming the camber is a straight tilt across the road.
 */
export function roadHeightAt(p: TrackPoint, lateral: number): number {
  return p.z + lateral * Math.tan(p.bank);
}
