import { describe, expect, it } from "vitest";
import { loadTrackFromDisk } from "../loadTrackFromDisk";
import { ClosedPath } from "../path";
import { DEFAULT_CAR } from "../vehicle/params";
import { SpeedProfile } from "./speedProfile";

const track = loadTrackFromDisk("spa");
const line = new ClosedPath(track.json.racingLine, track.json.racingLine.ds);
const dry = new SpeedProfile(line, track, DEFAULT_CAR, { grip: 1.0, margin: 1.0 });
const wet = new SpeedProfile(line, track, DEFAULT_CAR, { grip: 0.6, margin: 1.0 });

describe("SpeedProfile", () => {
  it("gives a plausible lap time for a GT car on road tyres", () => {
    // real GT3 cars on slicks lap Spa in about 2:18; with grip 1.0 we expect slower
    expect(dry.lapTime).toBeGreaterThan(135);
    expect(dry.lapTime).toBeLessThan(185);
  });

  it("never asks for more than the cornering limit", () => {
    for (let i = 0; i < line.n; i++) expect(dry.speed[i]).toBeLessThanOrEqual(dry.cornerSpeed[i] + 1e-9);
  });

  it("slows right down for La Source and is fast on the Kemmel straight", () => {
    // La Source is around s ≈ 270 on the centreline; the racing line starts at the same place
    const laSource = Math.min(...Array.from({ length: 100 }, (_, k) => dry.speedAt(200 + k)));
    expect(laSource * 3.6).toBeLessThan(90);
    expect(dry.speedAt(2100) * 3.6).toBeGreaterThan(220);
  });

  it("is slower everywhere when told the road is slippery", () => {
    for (let i = 0; i < line.n; i += 7) expect(wet.speed[i]).toBeLessThanOrEqual(dry.speed[i] + 1e-9);
    expect(wet.lapTime).toBeGreaterThan(dry.lapTime + 10);
  });

  it("only asks for accelerations the car can deliver", () => {
    for (let s = 0; s < line.length; s += 3.1) {
      const a = dry.accelAt(s);
      expect(a).toBeLessThan(8); // engine at most 6.9 m/s², plus up to ~1 m/s² going downhill
      expect(a).toBeGreaterThan(-22); // brakes ~17 m/s², plus drag and uphill slope at speed
    }
  });
});
