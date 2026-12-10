import { buildBarriers, type BarrierLine } from "./barriers";
import { Ground } from "./ground";
import { Terrain } from "./terrain";
import { Track } from "./track";
import type { TrackJSON } from "./trackData";
import { TrackIndex } from "./trackIndex";

/**
 * Everything the simulation knows about the static world around the car.
 * Built once from the track JSON; no three.js, so it also works without graphics.
 */
export interface World {
  track: Track;
  index: TrackIndex;
  terrain: Terrain;
  ground: Ground;
  /** walls along both sides of the road; also what the lidar will see */
  barriers: BarrierLine[];
}

export function createWorld(json: TrackJSON): World {
  const track = new Track(json);
  const index = new TrackIndex(track);
  const terrain = new Terrain(json.terrain);
  const ground = new Ground(track, index, terrain);
  const barriers = buildBarriers(track, index, (x, y) => ground.height(x, y));
  return { track, index, terrain, ground, barriers };
}
