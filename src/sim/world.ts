import { buildBarriers, buildWallIndex, wallFaceLines, type BarrierLine, type WallTag } from "./barriers";
import { Ground } from "./ground";
import { ClosedPath } from "./path";
import type { SegmentIndex } from "./segmentIndex";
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
  /** the line the car aims to drive: a separate path with its own s, not offsets from the centreline */
  racingLine: ClosedPath;
  index: TrackIndex;
  terrain: Terrain;
  ground: Ground;
  /** walls along both sides of the road (their middle lines) */
  barriers: BarrierLine[];
  /** the same walls as segments, for collision queries */
  walls: SegmentIndex<WallTag>;
  /** the walls' road-facing surfaces as segments: what the lidar sees */
  wallFaces: SegmentIndex<WallTag>;
}

export function createWorld(json: TrackJSON): World {
  const track = new Track(json);
  const racingLine = new ClosedPath(json.racingLine, json.racingLine.ds);
  const index = new TrackIndex(track);
  const terrain = new Terrain(json.terrain);
  const ground = new Ground(track, index, terrain);
  const barriers = buildBarriers(track, index, (x, y) => ground.height(x, y));
  const walls = buildWallIndex(barriers);
  const wallFaces = buildWallIndex(wallFaceLines(barriers));
  return { track, racingLine, index, terrain, ground, barriers, walls, wallFaces };
}
