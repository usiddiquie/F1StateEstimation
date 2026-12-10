import { describe, expect, it } from "vitest";
import { loadTrackFromDisk } from "./loadTrackFromDisk";
import { Simulation } from "./simulation";
import { createWorld } from "./world";

const world = createWorld(loadTrackFromDisk("spa").json);

/** One timed lap from a flying start; returns its stats. */
function oneLap(roadGrip: number, believedGrip: number) {
  const sim = new Simulation(world, { roadGrip, believedGrip });
  const s0 = world.racingLine.length - 300;
  sim.placeCar(s0, sim.profile.speedAt(s0));
  while (sim.laps.length < 1 && sim.time < 600) sim.advance(1);
  expect(sim.laps.length).toBe(1);
  return { lap: sim.laps[0], planned: sim.profile.lapTime };
}

describe("Simulation", () => {
  it("laps cleanly when the controller knows the grip", () => {
    const { lap, planned } = oneLap(1.0, 1.0);
    expect(lap.maxLateralError).toBeLessThan(3);
    expect(lap.wallContactSteps).toBe(0);
    expect(lap.recoveries).toBe(0);
    expect(Math.abs(lap.time - planned)).toBeLessThan(3);
  });

  it("runs wide and hits walls when the road is slipperier than it believes", () => {
    const { lap } = oneLap(0.6, 1.0);
    expect(lap.maxLateralError).toBeGreaterThan(5);
    expect(lap.wallContactSteps).toBeGreaterThan(0);
    expect(lap.offRoadShare).toBeGreaterThan(0.05);
  });

  it("samples each sensor at its rate while driving", () => {
    const sim = new Simulation(world);
    sim.placeCar(0, sim.profile.speedAt(0));
    const counts = { imu: 0, wheelSpeeds: 0, lidar: 0 };
    let returns = 0;
    sim.sensors.subscribe((e) => {
      counts[e.kind]++;
      if (e.kind === "lidar") returns += e.reading.ranges.filter((r) => r < Infinity).length / e.reading.ranges.length;
    });
    sim.advance(10);
    expect(counts.imu).toBeCloseTo(1000, -1);
    expect(counts.wheelSpeeds).toBeCloseTo(1000, -1);
    expect(counts.lidar).toBeCloseTo(100, -1);
    // on a track lined with walls, most beams hit something within 80 m
    expect(returns / counts.lidar).toBeGreaterThan(0.6);
  });
});
