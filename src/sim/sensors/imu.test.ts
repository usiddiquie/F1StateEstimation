import { describe, expect, it } from "vitest";
import { initialCarState, stepCar } from "../vehicle/car";
import { DEFAULT_CAR, GRAVITY } from "../vehicle/params";
import { FlatSurface } from "../vehicle/surface";
import { DEFAULT_IMU_NOISE, Imu } from "./imu";

const NO_NOISE = { accelNoise: 0, accelBias: 0, gyroNoise: 0, gyroBias: 0, accelBiasWalk: 0, gyroBiasWalk: 0 };
const DT = 0.001;

/** A car driven in a steady circle on a flat pad, sampled by `imu` every 10 ms. */
function circle(imu: Imu, seconds: number) {
  const car = initialCarState(0, 0, 0, 15);
  const surface = new FlatSurface();
  const readings = [];
  for (let k = 0; k * DT < seconds; k++) {
    stepCar(car, { steer: 0.05, force: 400 }, DEFAULT_CAR, surface, DT);
    if (k % 10 === 0) readings.push(imu.sample(k * DT, car));
  }
  return { car, readings };
}

describe("Imu", () => {
  it("reads the road pushing up, and nothing else, when parked on a flat road", () => {
    const imu = new Imu(NO_NOISE);
    const car = initialCarState(0, 0, 0);
    stepCar(car, { steer: 0, force: 0 }, DEFAULT_CAR, new FlatSurface(), DT);
    const r = imu.sample(0, car);
    expect(r.accel[0]).toBeCloseTo(0, 6);
    expect(r.accel[1]).toBeCloseTo(0, 6);
    expect(r.accel[2]).toBeCloseTo(GRAVITY, 6);
    expect(r.gyro).toEqual([0, 0, 0]);
  });

  it("feels the centripetal acceleration and turn rate in a steady circle", () => {
    const { car, readings } = circle(new Imu(NO_NOISE), 20);
    const last = readings[readings.length - 1];
    expect(last.gyro[2]).toBeCloseTo(car.yawRate, 4); // sampled a few steps before the end
    // steady circle: sideways acceleration = forward speed × turn rate
    expect(last.accel[1]).toBeCloseTo(car.vx * car.yawRate, 1);
    expect(last.accel[1]).toBeGreaterThan(1);
  });

  it("adds noise of the configured size around a fixed bias", () => {
    const noise = { ...DEFAULT_IMU_NOISE, accelBiasWalk: 0, gyroBiasWalk: 0 };
    const imu = new Imu(noise, 7);
    const car = initialCarState(0, 0, 0);
    stepCar(car, { steer: 0, force: 0 }, DEFAULT_CAR, new FlatSurface(), DT);
    const xs = Array.from({ length: 20000 }, (_, k) => imu.sample(k * 0.01, car).accel[0]);
    const mean = xs.reduce((a, b) => a + b) / xs.length;
    const sd = Math.sqrt(xs.reduce((a, b) => a + (b - mean) ** 2, 0) / xs.length);
    expect(mean).toBeCloseTo(imu.biases.accel[0], 2);
    expect(sd).toBeCloseTo(noise.accelNoise, 2);
  });

  it("repeats exactly with the same seed", () => {
    const a = circle(new Imu(DEFAULT_IMU_NOISE, 3), 1).readings;
    const b = circle(new Imu(DEFAULT_IMU_NOISE, 3), 1).readings;
    const c = circle(new Imu(DEFAULT_IMU_NOISE, 4), 1).readings;
    expect(a.map((r) => r.gyro[2])).toEqual(b.map((r) => r.gyro[2]));
    expect(a.map((r) => r.gyro[2])).not.toEqual(c.map((r) => r.gyro[2]));
  });
});
