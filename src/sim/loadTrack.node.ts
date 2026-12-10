/** Load a track from disk, for tests and for running the simulation without a browser. */
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { Track } from "./track";
import type { TrackJSON } from "./trackData";

export function loadTrackFromDisk(id: string): Track {
  const path = fileURLToPath(new URL(`../../public/tracks/${id}.json`, import.meta.url));
  return new Track(JSON.parse(readFileSync(path, "utf8")) as TrackJSON);
}
