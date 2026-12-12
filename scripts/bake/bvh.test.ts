import { describe, expect, it } from "vitest";
import { Random } from "../../src/sim/random";
import { buildBvh, BvhQuery } from "./bvh";

/** Brute force: whether any triangle is hit, for comparison. */
function bruteForce(tris: Float32Array, o: number[], d: number[], tMax: number): boolean {
  const q = new BvhQuery({ tris, bounds: new Float32Array([-1e9, -1e9, -1e9, 1e9, 1e9, 1e9]), meta: new Int32Array([0, tris.length / 9, 0]) });
  return q.occluded(o[0], o[1], o[2], d[0], d[1], d[2], tMax);
}

describe("bvh", () => {
  it("finds the same hits as testing every triangle", () => {
    const r = new Random(3);
    const between = (a: number, b: number) => a + (b - a) * r.uniform();
    const n = 2000;
    const tris = new Float32Array(n * 9);
    for (let t = 0; t < n; t++) {
      const c = [between(-50, 50), between(-5, 5), between(-50, 50)];
      for (let k = 0; k < 9; k++) tris[t * 9 + k] = c[k % 3] + between(-1.5, 1.5);
    }
    const q = new BvhQuery(buildBvh(tris));
    let hits = 0;
    for (let i = 0; i < 3000; i++) {
      const o = [between(-60, 60), between(-8, 8), between(-60, 60)];
      const d = [r.gaussian(), r.gaussian(), r.gaussian()];
      const len = Math.hypot(...d);
      const u = d.map((x) => x / len);
      const tMax = between(1, 80);
      const expected = bruteForce(tris, o, u, tMax);
      expect(q.occluded(o[0], o[1], o[2], u[0], u[1], u[2], tMax)).toBe(expected);
      if (expected) hits++;
    }
    // the test means something only if both answers occur often
    expect(hits).toBeGreaterThan(150);
    expect(hits).toBeLessThan(2700);
  });

  it("ignores hits beyond the distance asked about", () => {
    const tris = new Float32Array([-1, -1, 5, 1, -1, 5, 0, 1, 5]); // a triangle at z = 5
    const q = new BvhQuery(buildBvh(tris));
    expect(q.occluded(0, 0, 0, 0, 0, 1, 6)).toBe(true);
    expect(q.occluded(0, 0, 0, 0, 0, 1, 4)).toBe(false);
    expect(q.occluded(0, 0, 0, 0, 0, -1, 10)).toBe(false);
  });
});
