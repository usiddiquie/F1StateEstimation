import { describe, expect, it } from "vitest";
import { loadTrackFromDisk } from "../sim/loadTrackFromDisk";
import { Simulation } from "../sim/simulation";
import { createWorld } from "../sim/world";
import { STATE } from "./estimator";
import { FilterBank } from "./filterBank";
import { toMeasurement } from "./measurements";

const world = createWorld(loadTrackFromDisk("spa").json);

/** A simulation whose sensors are perfect: no noise, no biases. */
function perfectSim(): Simulation {
  const sim = new Simulation(world);
  Object.assign(sim.sensors.imu.noise, { accelNoise: 0, accelBias: 0, gyroNoise: 0, gyroBias: 0, accelBiasWalk: 0, gyroBiasWalk: 0 });
  Object.assign(sim.sensors.wheelSpeeds.noise, { noise: 0, scaleError: 0 });
  sim.sensors.imu.drawBiases();
  sim.sensors.wheelSpeeds.drawScaleErrors();
  return sim;
}

describe("measurements", () => {
  it("leave the truth behind", () => {
    const sim = new Simulation(world);
    const seen: object[] = [];
    sim.sensors.subscribe((e) => seen.push(toMeasurement(e).m));
    sim.advance(0.2);
    expect(seen.length).toBeGreaterThan(40);
    for (const m of seen) expect(m).not.toHaveProperty("truth");
  });
});

describe("dead reckoning", () => {
  it("follows the car closely for a while with perfect sensors, and knows how closely", () => {
    const sim = perfectSim();
    const bank = new FilterBank(sim, ["deadReckoning"], { position: 0, heading: 0 });
    sim.placeCar(1000, sim.profile.speedAt(1000)); // through Eau Rouge and up Kemmel
    sim.advance(30);
    const e = bank.entries.get("deadReckoning")!.error!;
    // Raidillon is taken at the rear tyres' limit, where the slide model is
    // unsure: a few metres of drift, inside the uncertainty it reports
    expect(e.position).toBeLessThan(5);
    expect(Math.abs(e.along)).toBeLessThan(3 * e.sigmaAlong);
    expect(Math.abs(e.across)).toBeLessThan(3 * e.sigmaAcross);
    expect(Math.abs(e.heading)).toBeLessThan(0.001);
  });

  it("drifts with the gyro bias, and knows it is unsure", () => {
    const sim = new Simulation(world);
    const bank = new FilterBank(sim, ["deadReckoning"]);
    sim.placeCar(1000, sim.profile.speedAt(1000));
    sim.advance(30);
    const e = bank.entries.get("deadReckoning")!.error!;
    // nothing corrects the bias, so the heading drifts by about bias × time
    expect(Math.abs(e.heading)).toBeGreaterThan(Math.abs(e.gyroBias.truth) * 30 * 0.5);
    // but the error stays within what it thinks its uncertainty is
    expect(Math.abs(e.heading)).toBeLessThan(3 * e.sigmaHeading);
    expect(e.gyroBias.estimate).toBe(0);
  });
});

describe("filter bank", () => {
  it("compares the filters with the truth 20 times a second", () => {
    const sim = new Simulation(world);
    const bank = new FilterBank(sim, ["deadReckoning"]);
    const times: number[] = [];
    bank.onSample((id, e) => id === "deadReckoning" && times.push(e.t));
    sim.advance(2);
    expect(times.length).toBeGreaterThanOrEqual(39);
    expect(times.length).toBeLessThanOrEqual(41);
  });

  it("starts the filters again when the car is moved", () => {
    const sim = new Simulation(world);
    const bank = new FilterBank(sim, ["deadReckoning"]);
    let resets = 0;
    bank.onReset(() => resets++);
    sim.advance(5);
    sim.placeCar(3000, 30);
    expect(resets).toBe(1);
    const e = bank.entries.get("deadReckoning")!.estimator.estimate();
    expect(e.t).toBeCloseTo(sim.time, 9);
    // the new starting guess is near the car's new position
    expect(Math.hypot(e.mean[STATE.x] - sim.car.x, e.mean[STATE.y] - sim.car.y)).toBeLessThan(3);
  });

  it("runs only the filters it is asked to", () => {
    const sim = new Simulation(world);
    const bank = new FilterBank(sim, []);
    expect(bank.entries.size).toBe(0);
    bank.enable("deadReckoning", true);
    expect(bank.entries.size).toBe(1);
    bank.enable("deadReckoning", false);
    expect(bank.entries.size).toBe(0);
    expect(() => bank.enable("nope", true)).toThrow();
  });
});

describe("EKF", () => {
  it("stays within centimetres of the car for a lap, honest about its uncertainty", () => {
    const sim = new Simulation(world);
    const bank = new FilterBank(sim, ["ekf"]);
    sim.placeCar(world.racingLine.length - 300, sim.profile.speedAt(world.racingLine.length - 300));
    sim.advance(5);
    bank.takeStats(); // let it settle first
    sim.advance(170);
    const stats = bank.takeStats().get("ekf")!;
    expect(stats.rmsPosition).toBeLessThan(0.2);
    expect(stats.maxPosition).toBeLessThan(1);
    expect(stats.rmsHeading).toBeLessThan(0.002);
    // an honest filter averages 3
    expect(stats.meanNees).toBeGreaterThan(1);
    expect(stats.meanNees).toBeLessThan(6);
    // and it has worked out the gyro's bias and the tyres' size
    const e = bank.entries.get("ekf")!.error!;
    expect(Math.abs(e.gyroBias.estimate - e.gyroBias.truth)).toBeLessThan(3 * e.gyroBias.sigma + 1e-4);
    expect(Math.abs(e.speedScale.estimate - e.speedScale.truth)).toBeLessThan(0.001);
  });

  it("finds the car again after starting 2 m off", () => {
    const sim = new Simulation(world);
    const bank = new FilterBank(sim, ["ekf"], { position: 2, heading: 0.03 });
    sim.placeCar(3000, sim.profile.speedAt(3000));
    sim.advance(10);
    expect(bank.entries.get("ekf")!.error!.position).toBeLessThan(0.3);
  });
});
