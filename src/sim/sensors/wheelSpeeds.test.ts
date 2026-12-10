import { describe, expect, it } from "vitest";
import { initialCarState, stepCar } from "../vehicle/car";
import { DEFAULT_CAR } from "../vehicle/params";
import { FlatSurface } from "../vehicle/surface";
import { WheelSpeeds } from "./wheelSpeeds";

const EXACT = { noise: 0, scaleError: 0 };

describe("WheelSpeeds", () => {
  it("reads the car's speed on every wheel when driving straight", () => {
    const car = initialCarState(0, 0, 0, 20);
    const r = new WheelSpeeds(DEFAULT_CAR, EXACT).sample(0, car);
    for (const v of r.speeds) expect(v).toBeCloseTo(20, 9);
  });

  it("has the outside wheels faster by turn rate × track width in a turn", () => {
    const car = initialCarState(0, 0, 0, 15);
    const surface = new FlatSurface();
    for (let k = 0; k < 20000; k++) stepCar(car, { steer: 0.05, force: 400 }, DEFAULT_CAR, surface, 0.001);
    const [, , rearLeft, rearRight] = new WheelSpeeds(DEFAULT_CAR, EXACT).sample(0, car).speeds;
    expect(car.yawRate).toBeGreaterThan(0.1); // turning left
    expect(rearRight - rearLeft).toBeCloseTo(car.yawRate * DEFAULT_CAR.trackWidth, 9);
    expect((rearLeft + rearRight) / 2).toBeCloseTo(car.vx, 9);
  });

  it("reads each wheel a fixed percentage off when the tyre radii are off", () => {
    const sensors = new WheelSpeeds(DEFAULT_CAR, { noise: 0, scaleError: 0.01 }, 5);
    const a = sensors.sample(0, initialCarState(0, 0, 0, 10)).speeds;
    const b = sensors.sample(0, initialCarState(0, 0, 0, 20)).speeds;
    for (let i = 0; i < 4; i++) expect(b[i] / a[i]).toBeCloseTo(2, 9);
    expect(new Set(a).size).toBe(4);
  });
});
