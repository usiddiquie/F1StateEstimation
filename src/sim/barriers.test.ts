import { describe, expect, it } from "vitest";
import { LAYOUT } from "./layout";
import { loadTrackFromDisk } from "./loadTrackFromDisk";
import { createWorld } from "./world";

const world = createWorld(loadTrackFromDisk("spa").json);

describe("buildBarriers", () => {
  it("builds a wall on each side of the road", () => {
    expect(world.barriers.some((b) => b.side === "left")).toBe(true);
    expect(world.barriers.some((b) => b.side === "right")).toBe(true);
  });

  it("never puts a wall on or next to the road", () => {
    for (const b of world.barriers) {
      b.x.forEach((x, i) => {
        const p = world.index.project(x, b.y[i]);
        const pt = world.track.at(p.s);
        const half = b.side === "left" ? pt.widthLeft : pt.widthRight;
        // the wall face (centre minus half thickness) keeps at least 2 m of run-off
        expect(p.distance - LAYOUT.barrierThickness / 2 - half).toBeGreaterThan(2);
      });
    }
  });

  it("keeps each wall on its own side of the road", () => {
    for (const b of world.barriers) {
      const sign = b.side === "left" ? 1 : -1;
      b.x.forEach((x, i) => expect(Math.sign(world.index.project(x, b.y[i]).lateral)).toBe(sign));
    }
  });

  it("spaces points evenly with no jumps", () => {
    for (const b of world.barriers) {
      const n = b.x.length;
      for (let i = 0; i < (b.closed ? n : n - 1); i++) {
        const j = (i + 1) % n;
        expect(Math.hypot(b.x[j] - b.x[i], b.y[j] - b.y[i])).toBeLessThan(1.5);
      }
    }
  });
});
