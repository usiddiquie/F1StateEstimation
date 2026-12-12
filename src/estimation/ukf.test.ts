import { describe, expect, it } from "vitest";
import { loadTrackFromDisk } from "../sim/loadTrackFromDisk";
import { Simulation } from "../sim/simulation";
import { createWorld } from "../sim/world";
import { DeadReckoning } from "./deadReckoning";
import { STATE } from "./estimator";
import { FilterBank } from "./filterBank";
import { toMeasurement } from "./measurements";
import { Ukf } from "./ukf";

const world = createWorld(loadTrackFromDisk("spa").json);

/** A UKF that only predicts, to compare with dead reckoning's linearised prediction. */
class PredictingUkf extends Ukf {
  override onLidar(): void {}
}

describe("UKF", () => {
  it("predicts as dead reckoning does, where the motion model is nearly straight", () => {
    const sim = new Simulation(world);
    const bank = new FilterBank(sim, []);
    sim.placeCar(1000, sim.profile.speedAt(1000)); // into Eau Rouge
    const start = bank.initialGuess();
    const dr = new DeadReckoning(bank.context());
    const ukf = new PredictingUkf(bank.context());
    dr.reset(start);
    ukf.reset(start);
    sim.sensors.subscribe((e) => {
      const m = toMeasurement(e);
      for (const f of [dr, ukf]) {
        if (m.kind === "imu") f.onImu(m.m);
        else if (m.kind === "wheelSpeeds") f.onWheelSpeeds(m.m);
      }
    });
    const x0 = sim.car.x, y0 = sim.car.y;
    sim.advance(3);
    const a = dr.estimate(), b = ukf.estimate();
    // Not quite the same mean: with the heading unsure by σ, the average of
    // where the car could be falls short of the average heading's path by
    // about distance × σ²/2 (cos h averages to cos(mean) · e^(−σ²/2)). The
    // UKF sees that; dead reckoning's straight-line approximation can't.
    const travelled = Math.hypot(sim.car.x - x0, sim.car.y - y0);
    const sigmaH = Math.sqrt(start.covariance[STATE.heading][STATE.heading]);
    const shortfall = Math.hypot(a.mean[STATE.x] - b.mean[STATE.x], a.mean[STATE.y] - b.mean[STATE.y]);
    expect(shortfall).toBeGreaterThan(0.5 * travelled * sigmaH ** 2 / 2);
    expect(shortfall).toBeLessThan(2 * travelled * sigmaH ** 2 / 2);
    for (const i of [STATE.x, STATE.y, STATE.heading, STATE.slideError]) {
      expect(b.covariance[i][i] / a.covariance[i][i]).toBeGreaterThan(0.9);
      expect(b.covariance[i][i] / a.covariance[i][i]).toBeLessThan(1.1);
    }
  });

  it("stays within centimetres of the car for a lap, honest about its uncertainty", () => {
    const sim = new Simulation(world);
    const bank = new FilterBank(sim, ["ukf"]);
    sim.placeCar(world.racingLine.length - 300, sim.profile.speedAt(world.racingLine.length - 300));
    sim.advance(5);
    bank.takeStats(); // let it settle first
    sim.advance(170);
    const stats = bank.takeStats().get("ukf")!;
    expect(stats.rmsPosition).toBeLessThan(0.2);
    expect(stats.maxPosition).toBeLessThan(1);
    expect(stats.rmsHeading).toBeLessThan(0.002);
    expect(stats.meanNees).toBeGreaterThan(1);
    expect(stats.meanNees).toBeLessThan(6);
    const e = bank.entries.get("ukf")!.error!;
    expect(Math.abs(e.gyroBias.estimate - e.gyroBias.truth)).toBeLessThan(3 * e.gyroBias.sigma + 1e-4);
    expect(Math.abs(e.speedScale.estimate - e.speedScale.truth)).toBeLessThan(0.001);
  });

  it("finds the car again after starting 2 m off", () => {
    const sim = new Simulation(world);
    const bank = new FilterBank(sim, ["ukf"], { position: 2, heading: 0.03 });
    sim.placeCar(3000, sim.profile.speedAt(3000));
    sim.advance(10);
    expect(bank.entries.get("ukf")!.error!.position).toBeLessThan(0.3);
  });
});
