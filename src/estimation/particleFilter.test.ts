import { describe, expect, it } from "vitest";
import { loadTrackFromDisk } from "../sim/loadTrackFromDisk";
import { Simulation } from "../sim/simulation";
import { createWorld } from "../sim/world";
import { STATE } from "./estimator";
import { FilterBank } from "./filterBank";
import { ParticleFilter } from "./particleFilter";

const world = createWorld(loadTrackFromDisk("spa").json);

describe("particle filter", () => {
  it("starts as a cloud spread like the starting guess", () => {
    const sim = new Simulation(world);
    const bank = new FilterBank(sim, []);
    const start = bank.initialGuess();
    const pf = new ParticleFilter(bank.context(), { particles: 4000 });
    pf.reset(start);
    const e = pf.estimate();
    for (const i of [STATE.x, STATE.y, STATE.heading, STATE.speedScale]) {
      const sd = Math.sqrt(start.covariance[i][i]);
      expect(Math.abs(e.mean[i] - start.mean[i])).toBeLessThan(4 * sd / Math.sqrt(4000));
      expect(Math.sqrt(e.covariance[i][i]) / sd).toBeGreaterThan(0.95);
      expect(Math.sqrt(e.covariance[i][i]) / sd).toBeLessThan(1.05);
    }
  });

  it("closes in on the car from a 0.5 m guess and stays within centimetres, honestly", () => {
    const sim = new Simulation(world);
    const bank = new FilterBank(sim, ["pf"]);
    sim.placeCar(world.racingLine.length - 300, sim.profile.speedAt(world.racingLine.length - 300));
    sim.advance(5);
    bank.takeStats(); // let it settle first
    sim.advance(35);
    const stats = bank.takeStats().get("pf")!;
    expect(stats.rmsPosition).toBeLessThan(0.3);
    expect(stats.rmsHeading).toBeLessThan(0.003);
    expect(stats.meanNees).toBeGreaterThan(1);
    expect(stats.meanNees).toBeLessThan(8);
  }, 60_000); // 40 s of driving with 500 particles takes a while

  it("finds the car again after starting 2 m off", () => {
    const sim = new Simulation(world);
    const bank = new FilterBank(sim, ["pf"], { position: 2, heading: 0.03 });
    sim.placeCar(3000, sim.profile.speedAt(3000));
    sim.advance(10);
    expect(bank.entries.get("pf")!.error!.position).toBeLessThan(0.5);
  }, 30_000);
});
