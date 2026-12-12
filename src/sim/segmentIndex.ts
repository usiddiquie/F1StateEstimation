/** A straight 2D segment from (ax, ay) to (bx, by), carrying a tag of the caller's choosing. */
export interface Segment<T> {
  ax: number;
  ay: number;
  bx: number;
  by: number;
  tag: T;
}

/**
 * Finds the segments near a point quickly, by filing every segment in each square
 * grid cell its bounding box touches. Used for the barrier walls.
 */
export class SegmentIndex<T> {
  readonly segments: Segment<T>[];
  private readonly cell: number;
  private readonly cells = new Map<number, number[]>();

  constructor(segments: Segment<T>[], cellSize = 10) {
    this.segments = segments;
    this.cell = cellSize;
    segments.forEach((sg, k) => {
      const i0 = this.ci(Math.min(sg.ax, sg.bx)), i1 = this.ci(Math.max(sg.ax, sg.bx));
      const j0 = this.ci(Math.min(sg.ay, sg.by)), j1 = this.ci(Math.max(sg.ay, sg.by));
      for (let i = i0; i <= i1; i++) {
        for (let j = j0; j <= j1; j++) {
          const key = this.key(i, j);
          let list = this.cells.get(key);
          if (!list) this.cells.set(key, (list = []));
          list.push(k);
        }
      }
    });
  }

  /** the grid cells' size [m] */
  get cellSize(): number {
    return this.cell;
  }

  private ci(v: number): number {
    return Math.floor(v / this.cell);
  }

  private key(i: number, j: number): number {
    // pack two cell indices (each within ±2^20) into one number
    return (i + 1_048_576) * 2_097_152 + (j + 1_048_576);
  }

  /**
   * Every segment filed in a grid cell within `radius` of (x, y): all segments
   * closer than `radius`, plus some a little further away.
   */
  near(x: number, y: number, radius: number): Segment<T>[] {
    const found = new Set<number>();
    for (let i = this.ci(x - radius); i <= this.ci(x + radius); i++) {
      for (let j = this.ci(y - radius); j <= this.ci(y + radius); j++) {
        for (const k of this.cells.get(this.key(i, j)) ?? []) found.add(k);
      }
    }
    return [...found].map((k) => this.segments[k]);
  }

  /** The segment closest to (x, y) within `radius`, or null if none is. */
  nearest(x: number, y: number, radius: number): { segment: Segment<T>; distance: number; u: number } | null {
    let best: { segment: Segment<T>; distance: number; u: number } | null = null;
    const seen = new Set<number>();
    for (let i = this.ci(x - radius); i <= this.ci(x + radius); i++) {
      for (let j = this.ci(y - radius); j <= this.ci(y + radius); j++) {
        for (const k of this.cells.get(this.key(i, j)) ?? []) {
          if (seen.has(k)) continue;
          seen.add(k);
          const sg = this.segments[k];
          const ex = sg.bx - sg.ax, ey = sg.by - sg.ay;
          const len2 = ex * ex + ey * ey;
          const u = len2 > 0 ? Math.max(0, Math.min(1, ((x - sg.ax) * ex + (y - sg.ay) * ey) / len2)) : 0;
          const d = Math.hypot(x - sg.ax - u * ex, y - sg.ay - u * ey);
          if (d <= radius && (!best || d < best.distance)) best = { segment: sg, distance: d, u };
        }
      }
    }
    return best;
  }
}
