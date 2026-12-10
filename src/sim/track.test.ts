import { describe, expect, it } from "vitest";
import { angleDiff } from "./angles";
import { loadTrackFromDisk } from "./loadTrackFromDisk";

const track = loadTrackFromDisk("spa");
const c = track.json.centerline;

describe("Track.at", () => {
  it("passes exactly through the stored samples", () => {
    for (const i of [0, 1, 137, 1500, track.n - 1]) {
      const p = track.at(i * track.ds);
      expect(p.x).toBeCloseTo(c.x[i], 6);
      expect(p.y).toBeCloseTo(c.y[i], 6);
      expect(p.z).toBeCloseTo(c.z[i], 6);
      expect(Math.abs(angleDiff(p.heading, c.heading[i]))).toBeLessThan(1e-4);
    }
  });

  it("wraps around the lap", () => {
    const a = track.at(10), b = track.at(10 + track.length), d = track.at(10 - track.length);
    expect(b.x).toBeCloseTo(a.x, 9);
    expect(d.y).toBeCloseTo(a.y, 9);
  });

  it("is continuous across the start line", () => {
    const before = track.at(track.length - 1e-6), after = track.at(0);
    expect(Math.hypot(before.x - after.x, before.y - after.y)).toBeLessThan(1e-4);
  });

  it("has unit speed: moving 1 cm along s moves the point 1 cm", () => {
    for (let s = 0.3; s < track.length; s += 97.1) {
      const a = track.at(s), b = track.at(s + 0.01);
      expect(Math.hypot(b.x - a.x, b.y - a.y)).toBeCloseTo(0.01, 4);
    }
  });

  it("turns by the stored curvature between samples", () => {
    // the heading change across a short step should match kappa * step
    for (let s = 1.1; s < track.length; s += 211.7) {
      const a = track.at(s), b = track.at(s + 0.5);
      expect(angleDiff(a.heading, b.heading) / 0.5).toBeCloseTo(a.kappa, 2);
    }
  });
});

describe("Track.adaptiveStations", () => {
  it("splits tight corners finely and leaves straights at the sample spacing", () => {
    const st = track.adaptiveStations((1.5 * Math.PI) / 180, 4);
    const steps = st.map((s, i) => (st[(i + 1) % st.length] - s + track.length) % track.length);
    expect(Math.max(...steps)).toBeLessThanOrEqual(track.ds + 1e-9);
    expect(Math.min(...steps)).toBeLessThan(0.3);
    expect(st.length).toBeGreaterThan(track.n);
  });
});
