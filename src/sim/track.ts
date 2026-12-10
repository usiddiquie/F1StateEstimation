import { ClosedPath, leftNormal, type PathPoint } from "./path";
import type { TrackJSON } from "./trackData";

export { leftNormal };

/** Everything known about the centreline at one distance along the lap. */
export interface TrackPoint extends PathPoint {
  /** camber, positive = left edge higher [rad] */
  bank: number;
  widthLeft: number;
  widthRight: number;
}

/**
 * The track centreline: a smooth closed path (see ClosedPath) that also knows the
 * road's camber and width at every point. Camber and widths change slowly and are
 * interpolated linearly between samples.
 */
export class Track extends ClosedPath {
  readonly id: string;
  readonly name: string;
  readonly json: TrackJSON;
  private readonly c: TrackJSON["centerline"];

  constructor(json: TrackJSON) {
    super(json.centerline, json.ds);
    this.json = json;
    this.id = json.id;
    this.name = json.name;
    this.c = json.centerline;
  }

  /** Centreline sample i (index wraps around the lap). */
  sample(i: number): TrackPoint {
    const k = ((i % this.n) + this.n) % this.n;
    const c = this.c;
    return {
      s: k * this.ds,
      x: c.x[k], y: c.y[k], z: c.z[k],
      heading: c.heading[k], kappa: c.kappa[k], bank: c.bank[k], grade: c.grade[k],
      verticalCurvature: this.verticalCurvature[k],
      widthLeft: c.widthLeft[k], widthRight: c.widthRight[k],
    };
  }

  /** The centreline at any distance s along the lap (wraps). */
  override at(sIn: number): TrackPoint {
    const p = super.at(sIn);
    const { i0, i1, u } = this.locate(sIn);
    const lerp = (a: number[]) => a[i0] + (a[i1] - a[i0]) * u;
    return { ...p, bank: lerp(this.c.bank), widthLeft: lerp(this.c.widthLeft), widthRight: lerp(this.c.widthRight) };
  }
}

/**
 * Height of the road surface at `lateral` metres left of the centreline (negative =
 * right), assuming the camber is a straight tilt across the road.
 */
export function roadHeightAt(p: TrackPoint, lateral: number): number {
  return p.z + lateral * Math.tan(p.bank);
}
