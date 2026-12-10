import { LAYOUT } from "./layout";
import { roadHeightAt, type Track } from "./track";
import type { TrackIndex } from "./trackIndex";
import type { Terrain } from "./terrain";

/**
 * Height of the ground (not the road) anywhere around the track.
 *
 * Near the road the ground is level with the road edge, so the run-off is flush
 * with the tarmac (a car leaving the road stays level) and the barriers stand on
 * flat ground. Underneath the road itself the ground is tucked slightly lower,
 * out of sight, so road and ground never draw on top of each other. Further out it blends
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

  height(x: number, y: number): number {
    const near = this.index.projectWithin(x, y, this.reach);
    if (!near) return this.terrain.height(x, y);
    const { s, lateral, distance } = near;
    const p = this.track.at(s);
    // outside the road the ground continues at the height of the nearest road edge
    const edge = Math.max(-p.widthRight, Math.min(p.widthLeft, lateral));
    const underRoad = lateral < p.widthLeft && lateral > -p.widthRight;
    const roadLevel = roadHeightAt(p, edge) - (underRoad ? LAYOUT.groundSink : 0);
    const halfWidth = lateral >= 0 ? p.widthLeft : p.widthRight;
    const flat = halfWidth + LAYOUT.barrierGap + LAYOUT.barrierThickness + LAYOUT.flatMargin;
    if (distance <= flat) return roadLevel;
    const t = smoothstep((distance - flat) / LAYOUT.blendWidth);
    return roadLevel + (this.terrain.height(x, y) - roadLevel) * t;
  }
}

/** 0 at t ≤ 0, 1 at t ≥ 1, with zero slope at both ends. */
function smoothstep(t: number): number {
  const c = Math.max(0, Math.min(1, t));
  return c * c * (3 - 2 * c);
}
