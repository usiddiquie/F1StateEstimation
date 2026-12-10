import type { TerrainJSON } from "./trackData";

/**
 * The natural ground height around the track, from the 40 m lidar grid.
 *
 * Interpolated with Catmull-Rom splines in both directions (bicubic), so the
 * surface is smooth with no creases along grid lines. Points outside the grid
 * take the height of the nearest edge.
 */
export class Terrain {
  private readonly t: TerrainJSON;

  constructor(t: TerrainJSON) {
    this.t = t;
  }

  get bounds() {
    const { x0, y0, step, nx, ny } = this.t;
    return { xMin: x0, yMin: y0, xMax: x0 + (nx - 1) * step, yMax: y0 + (ny - 1) * step };
  }

  private node(i: number, j: number): number {
    const { nx, ny, z } = this.t;
    const ci = Math.max(0, Math.min(nx - 1, i));
    const cj = Math.max(0, Math.min(ny - 1, j));
    return z[cj * nx + ci];
  }

  height(x: number, y: number): number {
    const { x0, y0, step, nx, ny } = this.t;
    const fx = Math.max(0, Math.min(nx - 1, (x - x0) / step));
    const fy = Math.max(0, Math.min(ny - 1, (y - y0) / step));
    const i = Math.min(Math.floor(fx), nx - 2);
    const j = Math.min(Math.floor(fy), ny - 2);
    const u = fx - i, v = fy - j;
    const rows = [-1, 0, 1, 2].map((dj) =>
      catmullRom(this.node(i - 1, j + dj), this.node(i, j + dj), this.node(i + 1, j + dj), this.node(i + 2, j + dj), u),
    );
    return catmullRom(rows[0], rows[1], rows[2], rows[3], v);
  }
}

/** Catmull-Rom spline through p1 (u = 0) and p2 (u = 1), shaped by neighbours p0 and p3. */
function catmullRom(p0: number, p1: number, p2: number, p3: number, u: number): number {
  return (
    p1 +
    0.5 * u * (p2 - p0) +
    u * u * (p0 - 2.5 * p1 + 2 * p2 - 0.5 * p3) +
    u * u * u * (1.5 * (p1 - p2) + 0.5 * (p3 - p0))
  );
}
