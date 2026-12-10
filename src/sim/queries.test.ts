import { describe, expect, it } from "vitest";
import { Ground, RUNOFF_WIDTH } from "./ground";
import { LAYOUT } from "./layout";
import { loadTrackFromDisk } from "./loadTrackFromDisk";
import { Terrain } from "./terrain";
import { ClosedPath } from "./path";
import { leftNormal, roadHeightAt } from "./track";
import { TrackIndex } from "./trackIndex";

const track = loadTrackFromDisk("spa");
const index = new TrackIndex(track);
const terrain = new Terrain(track.json.terrain);
const ground = new Ground(track, index, terrain);

describe("TrackIndex.project", () => {
  it("recovers s and the lateral offset of points placed beside the track", () => {
    for (let s = 3.3; s < track.length; s += 173.9) {
      for (const lat of [-5, 0, 2.5, 6]) {
        const p = track.at(s);
        const [nx, ny] = leftNormal(p.heading);
        const q = index.project(p.x + lat * nx, p.y + lat * ny);
        const ds = Math.abs(((q.s - s + track.length / 2) % track.length) - track.length / 2);
        expect(ds).toBeLessThan(1e-3);
        expect(q.lateral).toBeCloseTo(lat, 3);
      }
    }
  });

  it("finds the track from far away", () => {
    const q = index.project(5000, 5000);
    expect(q.distance).toBeGreaterThan(4000);
  });
});

describe("Terrain.height", () => {
  it("reproduces the grid values at grid points", () => {
    const t = track.json.terrain;
    for (const [i, j] of [[0, 0], [10, 20], [33, 50], [t.nx - 1, t.ny - 1]]) {
      expect(terrain.height(t.x0 + i * t.step, t.y0 + j * t.step)).toBeCloseTo(t.z[j * t.nx + i], 6);
    }
  });
});

describe("Ground.height", () => {
  it("is the road on the road and flush with its edge beside it", () => {
    for (let s = 50; s < track.length; s += 500) {
      const p = track.at(s);
      expect(ground.height(p.x, p.y)).toBeCloseTo(p.z, 3);
      const [nx, ny] = leftNormal(p.heading);
      const out = p.widthLeft + 2;
      expect(ground.height(p.x + out * nx, p.y + out * ny)).toBeCloseTo(
        roadHeightAt(p, p.widthLeft), 3,
      );
    }
  });

  it("has its mesh tucked under the road and run-off, and flush past the barriers", () => {
    for (let s = 50; s < track.length; s += 500) {
      const p = track.at(s);
      expect(ground.meshHeight(p.x, p.y)).toBeCloseTo(p.z - LAYOUT.groundSink, 3);
      const [nx, ny] = leftNormal(p.heading);
      const edge = roadHeightAt(p, p.widthLeft);
      const inRunoff = p.widthLeft + 2, pastBarrier = p.widthLeft + RUNOFF_WIDTH + 2;
      if (index.project(p.x + pastBarrier * nx, p.y + pastBarrier * ny).distance < pastBarrier - 0.5) continue;
      expect(ground.meshHeight(p.x + inRunoff * nx, p.y + inRunoff * ny)).toBeCloseTo(edge - LAYOUT.groundSink, 3);
      expect(ground.meshHeight(p.x + pastBarrier * nx, p.y + pastBarrier * ny)).toBeCloseTo(edge, 3);
    }
  });

  it("is the natural terrain far from the track", () => {
    expect(ground.height(4000, 4000)).toBeCloseTo(terrain.height(4000, 4000), 6);
  });
});

describe("ClosedPath.projectFrom", () => {
  const line = new ClosedPath(track.json.racingLine, track.json.racingLine.ds);

  it("finds points beside the racing line from a nearby guess", () => {
    for (let s = 7.7; s < line.length; s += 311.3) {
      const p = line.at(s);
      const [nx, ny] = leftNormal(p.heading);
      const q = line.projectFrom(p.x + 1.5 * nx, p.y + 1.5 * ny, s + 20);
      expect(Math.abs(line.deltaS(s, q.s))).toBeLessThan(1e-3);
      expect(q.lateral).toBeCloseTo(1.5, 3);
    }
  });

  it("works out grade from heights when the data has none", () => {
    const p = line.at(1000), q = line.at(1001);
    expect(p.grade).toBeCloseTo(q.z - p.z, 2);
  });
});
