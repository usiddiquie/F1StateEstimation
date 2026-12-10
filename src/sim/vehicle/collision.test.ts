import { describe, expect, it } from "vitest";
import { buildWallIndex, type BarrierLine } from "../barriers";
import { LAYOUT } from "../layout";
import { initialCarState, stepCar } from "./car";
import { resolveWallContacts } from "./collision";
import { DEFAULT_CAR } from "./params";
import { FlatSurface } from "./surface";

// a straight wall along y = 10, running east; as a "left" wall, the road is south of it
const wall: BarrierLine = {
  side: "left",
  closed: false,
  x: Array.from({ length: 201 }, (_, i) => -100 + i),
  y: Array.from({ length: 201 }, () => 10),
  ground: Array.from({ length: 201 }, () => 0),
};
const walls = buildWallIndex([wall]);

function corners(car: ReturnType<typeof initialCarState>) {
  const c = Math.cos(car.yaw), s = Math.sin(car.yaw);
  return [[2.1, 1], [2.1, -1], [-2.4, 1], [-2.4, -1]].map(([bx, by]) => car.y + bx * s + by * c);
}

describe("resolveWallContacts", () => {
  it("points the wall normal at the road", () => {
    expect(walls.segments[0].tag.ny).toBeCloseTo(-1, 9);
  });

  it("stops a car driven into the wall from going through it", () => {
    const car = initialCarState(0, 0, Math.PI / 6, 25); // 30° towards the wall at 90 km/h
    const surface = new FlatSurface();
    let contacts = 0;
    for (let t = 0; t < 3; t += 0.001) {
      stepCar(car, { steer: 0, force: 0 }, DEFAULT_CAR, surface, 0.001);
      contacts += resolveWallContacts(car, DEFAULT_CAR, walls);
      for (const y of corners(car)) expect(y).toBeLessThan(10 - LAYOUT.barrierThickness / 2 + 0.1);
    }
    expect(contacts).toBeGreaterThan(0);
    // the hit costs speed and turns the car away from the wall
    expect(Math.hypot(car.vx, car.vy)).toBeLessThan(25);
    expect(Math.sin(car.yaw)).toBeLessThan(Math.sin(Math.PI / 6));
  });

  it("leaves a car well away from the wall alone", () => {
    const car = initialCarState(0, 0, 0, 20);
    const before = { ...car };
    expect(resolveWallContacts(car, DEFAULT_CAR, walls)).toBe(0);
    expect(car).toEqual(before);
  });
});
