import { describe, expect, it } from "vitest";
import { loadTrackFromDisk } from "../../sim/loadTrackFromDisk";
import { DEFAULT_LIDAR_CONFIG } from "../../sim/sensors/lidar";
import { createWorld } from "../../sim/world";
import { expectedBeams } from "./lidar";

const world = createWorld(loadTrackFromDisk("spa").json);

describe("lidar measurement model", () => {
  it("has derivatives that match moving the car a little", () => {
    // on the Kemmel straight, pointing along the track
    const p = world.track.at(1700);
    const s = [p.x + 1, p.y - 0.5, p.heading + 0.05, 0, 1, 0];
    const beams = [0, 20, 45, 80, 90, 100, 135, 200, 270, 300, 340];
    const base = expectedBeams(world.wallFaces, DEFAULT_LIDAR_CONFIG, s, 360, beams);
    expect(base.length).toBeGreaterThan(5);
    const h = 1e-5;
    for (const j of [0, 1, 2]) {
      const sp = s.slice();
      sp[j] += h;
      const moved = expectedBeams(world.wallFaces, DEFAULT_LIDAR_CONFIG, sp, 360, beams);
      for (const b of base) {
        const m = moved.find((x) => x.beam === b.beam)!;
        // a tolerance relative to the slope: grazing beams have steep ones
        expect(Math.abs((m.range - b.range) / h - b.H[j])).toBeLessThan(1e-3 * (1 + Math.abs(b.H[j])));
      }
    }
  });

  it("puts each hit on the beam at the expected range", () => {
    const p = world.track.at(1700);
    const s = [p.x, p.y, p.heading, 0, 1, 0];
    for (const b of expectedBeams(world.wallFaces, DEFAULT_LIDAR_CONFIG, s, 360, [90, 270])) {
      const lx = s[0] + DEFAULT_LIDAR_CONFIG.mountForward * Math.cos(s[2]);
      const ly = s[1] + DEFAULT_LIDAR_CONFIG.mountForward * Math.sin(s[2]);
      expect(Math.hypot(b.hitX - lx, b.hitY - ly)).toBeCloseTo(b.range, 4);
      // beams across a straight hit the wall nearly head on
      expect(b.incidence).toBeGreaterThan(0.9);
    }
  });
});
