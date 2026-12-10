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

  constructor(track: Track, index: TrackIndex, terrain: Terrain) {
    this.track = track;
    this.index = index;
    this.terrain = terrain;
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
    const hidden = tuck && Math.abs(lateral) < halfWidth + RUNOFF_WIDTH;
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

/** 0 at t ≤ 0, 1 at t ≥ 1, with zero slope at both ends. */
function smoothstep(t: number): number {
  const c = Math.max(0, Math.min(1, t));
  return c * c * (3 - 2 * c);
}
