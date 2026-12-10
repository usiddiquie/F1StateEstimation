import { leftNormal, type Track } from "./track";

/** Where a point lies relative to the centreline. */
export interface Projection {
  /** distance along the lap of the nearest centreline point [m] */
  s: number;
  /** signed offset from the centreline, positive = left of the driving direction [m] */
  lateral: number;
  /** horizontal distance to that nearest point (= |lateral|) [m] */
  distance: number;
}

/**
 * Answers "where is (x, y) relative to the track?" quickly, for any point.
 *
 * The centreline is cut into its sample-to-sample segments, and each segment is
 * filed in a uniform grid of square cells. A query looks at nearby cells only,
 * finds the closest segment, then refines along the smooth curve (Track.at).
 * Everything is in the horizontal plane: heights are ignored.
 */
export class TrackIndex {
  private readonly cell: number;
  private readonly cells = new Map<number, number[]>();
  private readonly x0: number;
  private readonly y0: number;
  private readonly track: Track;

  constructor(track: Track, cellSize = 25) {
    this.track = track;
    this.cell = cellSize;
    const c = track.json.centerline;
    this.x0 = Math.min(...c.x) - 1000;
    this.y0 = Math.min(...c.y) - 1000;
    for (let i = 0; i < track.n; i++) {
      const j = (i + 1) % track.n;
      // file the segment in every cell its bounding box touches
      const [ia, ja] = this.cellOf(Math.min(c.x[i], c.x[j]), Math.min(c.y[i], c.y[j]));
      const [ib, jb] = this.cellOf(Math.max(c.x[i], c.x[j]), Math.max(c.y[i], c.y[j]));
      for (let ci = ia; ci <= ib; ci++) {
        for (let cj = ja; cj <= jb; cj++) {
          const key = this.key(ci, cj);
          let list = this.cells.get(key);
          if (!list) this.cells.set(key, (list = []));
          list.push(i);
        }
      }
    }
  }

  private cellOf(x: number, y: number): [number, number] {
    return [Math.floor((x - this.x0) / this.cell), Math.floor((y - this.y0) / this.cell)];
  }

  private key(ci: number, cj: number): number {
    return ci * 100_000 + cj;
  }

  /** Nearest point on the centreline to (x, y). */
  project(x: number, y: number): Projection {
    return this.projectWithin(x, y, Infinity)!;
  }

  /**
   * Like project(), but gives up and returns null if the track is further than
   * `maxDistance` away. Much faster for points far from the track.
   */
  projectWithin(x: number, y: number, maxDistance: number): Projection | null {
    const c = this.track.json.centerline;
    const n = this.track.n;
    const [ci, cj] = this.cellOf(x, y);
    let best = Infinity, bestSeg = -1, bestU = 0;
    // search square rings of cells outward until no unsearched cell can be closer
    for (let r = 0; r < 400; r++) {
      for (let di = -r; di <= r; di++) {
        for (let dj = -r; dj <= r; dj++) {
          if (Math.max(Math.abs(di), Math.abs(dj)) !== r) continue; // ring only
          const list = this.cells.get(this.key(ci + di, cj + dj));
          if (!list) continue;
          for (const i of list) {
            const j = (i + 1) % n;
            const ax = c.x[i], ay = c.y[i];
            const ex = c.x[j] - ax, ey = c.y[j] - ay;
            const u = Math.max(0, Math.min(1, ((x - ax) * ex + (y - ay) * ey) / (ex * ex + ey * ey)));
            const d = Math.hypot(x - ax - u * ex, y - ay - u * ey);
            if (d < best) [best, bestSeg, bestU] = [d, i, u];
          }
        }
      }
      // every cell outside ring r is at least r * cell away
      if (bestSeg >= 0 && best < r * this.cell) break;
      if (r * this.cell > maxDistance) break;
    }
    // segments are straight chords of the curve, so allow a little slack before rejecting
    if (bestSeg < 0 || best > maxDistance + 1) return null;
    return this.refine(x, y, (bestSeg + bestU) * this.track.ds);
  }

  /**
   * Polish an approximate s with Newton steps on the smooth curve: the nearest
   * point is where the offset to (x, y) is perpendicular to the track direction.
   */
  refine(x: number, y: number, sGuess: number): Projection {
    let s = sGuess;
    let lateral = 0;
    for (let it = 0; it < 4; it++) {
      const p = this.track.at(s);
      const tx = Math.cos(p.heading), ty = Math.sin(p.heading);
      const [nx, ny] = leftNormal(p.heading);
      const along = (x - p.x) * tx + (y - p.y) * ty;
      lateral = (x - p.x) * nx + (y - p.y) * ny;
      // moving along a curve of curvature k at offset `lateral` scales by (1 - k * lateral)
      const scale = Math.max(0.2, 1 - p.kappa * lateral);
      s = this.track.wrapS(s + along / scale);
      if (Math.abs(along) < 1e-6) break;
    }
    return { s, lateral, distance: Math.abs(lateral) };
  }
}
