import { describe, expect, it } from "vitest";
import { initialCarState, stepCar, type CarInputs } from "./car";
import { DEFAULT_CAR, GRAVITY, wheelbase } from "./params";
import { FlatSurface } from "./surface";

const DT = 0.001;

function run(seconds: number, input: CarInputs | ((t: number) => CarInputs), speed = 0, grip = 1) {
  const car = initialCarState(0, 0, 0, speed);
  const surface = new FlatSurface(grip);
  for (let t = 0; t < seconds; t += DT) {
    stepCar(car, typeof input === "function" ? input(t) : input, DEFAULT_CAR, surface, DT);
  }
  return car;
}

describe("stepCar on a flat pad", () => {
  it("accelerates from rest to 100 km/h in a plausible time", () => {
    const car = initialCarState(0, 0, 0);
    const surface = new FlatSurface();
    let t = 0;
    while (car.vx < 100 / 3.6 && t < 20) {
      stepCar(car, { steer: 0, force: 1e9 }, DEFAULT_CAR, surface, DT);
      t += DT;
    }
    expect(t).toBeGreaterThan(2.5);
    expect(t).toBeLessThan(6.5); // traction-limited: the rear tyres can push about 0.55 g
    expect(Math.abs(car.y)).toBeLessThan(1e-6); // went straight
  });

  it("has a plausible top speed, set by power against drag", () => {
    const car = run(90, { steer: 0, force: 1e9 });
    expect(car.vx * 3.6).toBeGreaterThan(250);
    expect(car.vx * 3.6).toBeLessThan(320);
  });

  it("stops under braking without going backwards", () => {
    const car = run(8, { steer: 0, force: -1e9 }, 30);
    expect(car.vx).toBe(0);
    // stopping from 108 km/h at ~1 g takes about 46 m
    expect(car.x).toBeGreaterThan(35);
    expect(car.x).toBeLessThan(60);
  });

  it("turns at the geometric rate at walking pace", () => {
    const steer = 0.3;
    const car = run(3, (t) => ({ steer, force: t < 1 ? 600 : 200 }), 2);
    const expected = (car.vx * Math.tan(car.steer)) / wheelbase(DEFAULT_CAR);
    expect(car.yawRate).toBeCloseTo(expected, 2);
  });

  it("never asks the tyres for more lateral force than grip allows", () => {
    for (const grip of [1.0, 0.5]) {
      const car = initialCarState(0, 0, 0, 30);
      const surface = new FlatSurface(grip);
      let maxLateral = 0;
      for (let t = 0; t < 4; t += DT) {
        stepCar(car, { steer: 0.1, force: 2500 }, DEFAULT_CAR, surface, DT);
        maxLateral = Math.max(maxLateral, Math.abs(car.ay));
      }
      const tyreGrip = Math.max(DEFAULT_CAR.tyreFront.gripScale, DEFAULT_CAR.tyreRear.gripScale);
      const downforce = 0.5 * 1.2 * DEFAULT_CAR.downforceArea * 30 ** 2;
      expect(maxLateral).toBeLessThanOrEqual(grip * tyreGrip * (GRAVITY + downforce / DEFAULT_CAR.mass) * 1.001);
      expect(maxLateral).toBeGreaterThan(grip * GRAVITY * 0.8);
    }
  });

  it("settles into a steady circle when steered gently", () => {
    // 0.03 rad at 25 m/s asks for about 7 m/s² (0.7 g), well within grip
    const car = run(8, { steer: 0.03, force: 900 }, 25);
    expect(Math.abs(car.slipRear)).toBeLessThan(0.06);
    expect(car.vx * car.yawRate).toBeCloseTo(car.ay, 0);
  });

  it("makes the car understeer when the front can't grip (stable, no spin)", () => {
    const car = run(5, { steer: 0.45, force: 3000 }, 40);
    expect(Math.abs(car.yawRate)).toBeLessThan(2);
    expect(Number.isFinite(car.x)).toBe(true);
  });
});
