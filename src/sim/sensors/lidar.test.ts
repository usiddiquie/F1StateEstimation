import { describe, expect, it } from "vitest";
import { LAYOUT } from "../layout";
import { loadTrackFromDisk } from "../loadTrackFromDisk";
import { Random } from "../random";
import type { Segment } from "../segmentIndex";
import { initialCarState } from "../vehicle/car";
import { createWorld } from "../world";
import { castRays, Lidar } from "./lidar";

const seg = (ax: number, ay: number, bx: number, by: number): Segment<null> => ({ ax, ay, bx, by, tag: null });
/** A 20 m square room centred on the origin, each wall split into 1 m pieces. */
function room(): Segment<null>[] {
  const out: Segment<null>[] = [];
  for (let k = -10; k < 10; k++) {
    out.push(seg(k, -10, k + 1, -10), seg(10, k, 10, k + 1), seg(k + 1, 10, k, 10), seg(-10, k + 1, -10, k));
  }
  return out;
}

/** Plain version: every beam against every segment. */
function bruteForce(segments: Segment<null>[], x: number, y: number, heading: number, beams: number, maxRange: number) {
  return Array.from({ length: beams }, (_, i) => {
    const a = heading + (i * 2 * Math.PI) / beams, dx = Math.cos(a), dy = Math.sin(a);
    let best = Infinity;
    for (const s of segments) {
      const ex = s.bx - s.ax, ey = s.by - s.ay, den = dx * ey - dy * ex;
      if (Math.abs(den) < 1e-12) continue;
      const wx = s.ax - x, wy = s.ay - y;
      const r = (wx * ey - wy * ex) / den, u = (wx * dy - wy * dx) / den;
      if (r > 0 && r <= maxRange && u >= 0 && u <= 1) best = Math.min(best, r);
    }
    return best;
  });
}

describe("castRays", () => {
  it("measures the walls of a square room", () => {
    const r = castRays(room(), 0, 0, 0, 360, 80);
    expect(r[0]).toBeCloseTo(10, 5); // ahead
    expect(r[90]).toBeCloseTo(10, 5); // left
    expect(r[45]).toBeCloseTo(10 * Math.SQRT2, 4); // into the corner
    expect(r[180]).toBeCloseTo(10, 5);
  });

  it("turns with the sensor's heading", () => {
    const r = castRays(room(), 3, 0, Math.PI / 2, 360, 80);
    expect(r[0]).toBeCloseTo(10, 5); // nose points north
    expect(r[90]).toBeCloseTo(13, 5); // left is west, 13 m to the wall
  });

  it("reports nothing beyond the maximum range", () => {
    const r = castRays(room(), 0, 0, 0, 360, 9);
    expect(r.every((v) => v === Infinity)).toBe(true);
  });

  it("agrees with casting every beam against every segment", () => {
    const rnd = new Random(11);
    const segs = Array.from({ length: 80 }, () => {
      const x = (rnd.uniform() - 0.5) * 60, y = (rnd.uniform() - 0.5) * 60, a = rnd.uniform() * 6.3;
      return seg(x, y, x + 3 * Math.cos(a), y + 3 * Math.sin(a));
    });
    for (const heading of [0, 1, -2.5]) {
      const fast = castRays(segs, 1, -2, heading, 720, 40);
      const slow = bruteForce(segs, 1, -2, heading, 720, 40);
      slow.forEach((v, i) => (v === Infinity ? expect(fast[i]).toBe(Infinity) : expect(fast[i]).toBeCloseTo(v, 3)));
    }
  });
});

describe("Lidar on the track", () => {
  const world = createWorld(loadTrackFromDisk("spa").json);

  it("sees both barriers beside the car on the Kemmel straight", () => {
    const p = world.track.at(1700);
    const car = initialCarState(p.x, p.y, p.heading);
    const lidar = new Lidar(world.walls, undefined, { rangeNoise: 0, dropout: 0 });
    lidar.config.mountForward = 0;
    const scan = lidar.scan(0, car);
    const half = LAYOUT.barrierGap + LAYOUT.barrierThickness / 2; // to the wall's middle line
    // the walls' faces are half a thickness nearer than their middle lines
    expect(scan.ranges[90]).toBeCloseTo(p.widthLeft + half - LAYOUT.barrierThickness / 2, 0);
    expect(scan.ranges[270]).toBeCloseTo(p.widthRight + half - LAYOUT.barrierThickness / 2, 0);
  });

  it("adds noise of the configured size and drops some beams", () => {
    const p = world.track.at(1700);
    const car = initialCarState(p.x, p.y, p.heading);
    const lidar = new Lidar(world.walls, undefined, { rangeNoise: 0.05, dropout: 0.1 }, 9);
    const errors: number[] = [];
    let dropped = 0, returns = 0;
    for (let k = 0; k < 50; k++) {
      const scan = lidar.scan(k, car);
      scan.ranges.forEach((r, i) => {
        if (scan.truth.ranges[i] === Infinity) return;
        returns++;
        if (r === Infinity) dropped++;
        else errors.push(r - scan.truth.ranges[i]);
      });
    }
    const sd = Math.sqrt(errors.reduce((a, e) => a + e * e, 0) / errors.length);
    expect(sd).toBeCloseTo(0.05, 2);
    expect(dropped / returns).toBeCloseTo(0.1, 1);
  });
});
