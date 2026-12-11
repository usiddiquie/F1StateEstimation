import { describe, expect, it } from "vitest";
import { DEFAULT_CAR } from "../../sim/vehicle/params";
import { STATE } from "../estimator";
import { INPUTS, motionJacobians, predictState, RearSlip, type OdometryInput } from "./motion";
import { lateralForceFactor } from "../../sim/vehicle/tyre";
import { GRAVITY } from "../../sim/vehicle/params";

const car = DEFAULT_CAR;
const slip = new RearSlip(car);

describe("motion model", () => {
  it("drives straight at the scaled wheel speed", () => {
    const s = predictState([0, 0, Math.PI / 2, 0, 1.01, 0], { gyroYaw: 0, wheelSpeed: 50, forwardAccel: 0, lateralAccel: 0, verticalAccel: 9.81 }, 2, car, slip);
    expect(s[STATE.x]).toBeCloseTo(0, 9);
    expect(s[STATE.y]).toBeCloseTo(101, 9);
  });

  it("goes round a circle of radius v / ω, the bias taken off the gyro", () => {
    const bias = 0.01, w = 0.2, v = 20, dt = 0.01;
    let s = [0, 0, 0, bias, 1, 0];
    const steps = Math.round((2 * Math.PI) / w / dt);
    let maxDev = 0;
    // the centre of mass swings out by ω·cgToRear sideways, so it runs on a
    // circle of radius √((v/ω)² + cgToRear²) about the turn centre
    const R = Math.hypot(v / w, car.cgToRear);
    // the turn centre is v/ω to the left of the rear axle, which starts cgToRear behind
    const cx = -car.cgToRear, cy = v / w;
    for (let i = 0; i < steps; i++) {
      s = predictState(s, { gyroYaw: w + bias, wheelSpeed: v, forwardAccel: 0, lateralAccel: 0, verticalAccel: 9.81 }, dt, car, slip);
      maxDev = Math.max(maxDev, Math.abs(Math.hypot(s[STATE.x] - cx, s[STATE.y] - cy) - R));
    }
    expect(maxDev).toBeLessThan(0.01);
    expect(s[STATE.heading]).toBeCloseTo(steps * w * dt, 9);
  });

  it("has derivatives that match finite differences", () => {
    const s = [10, -5, 0.7, 0.004, 0.995, 0.3];
    const u: OdometryInput = { gyroYaw: 0.3, wheelSpeed: 40, forwardAccel: -4, lateralAccel: 6, verticalAccel: 11 };
    const dt = 0.05, h = 1e-6;
    const { F, G } = motionJacobians(s, u, dt, car, slip);
    const base = predictState(s, u, dt, car, slip);
    for (let j = 0; j < 6; j++) {
      const sp = s.slice();
      sp[j] += h;
      const next = predictState(sp, u, dt, car, slip);
      for (let i = 0; i < 6; i++) expect(F[i][j]).toBeCloseTo((next[i] - base[i]) / h, 5);
    }
    INPUTS.forEach((key, j) => {
      const up = { ...u, [key]: u[key] + h };
      const next = predictState(s, up, dt, car, slip);
      for (let i = 0; i < 6; i++) expect(G[i][j]).toBeCloseTo((next[i] - base[i]) / h, 4);
    });
  });

  it("reads the tyre curve backwards for the rear slip angle", () => {
    const L = car.cgToFront + car.cgToRear;
    const staticLoad = (car.mass * GRAVITY * car.cgToFront) / L;
    for (const a of [-9, -3, 0.5, 4, 9]) {
      // parked-car load (flat road, no downforce): the force share is a / (g · gripScale)
      const r = slip.at(0, a, GRAVITY, 0);
      const fraction = lateralForceFactor(Math.atan(r.tan), car.tyreRear);
      const force = (car.mass * a * car.cgToFront) / L;
      expect(fraction).toBeCloseTo(force / (car.tyreRear.gripScale * staticLoad), 2);
    }
    // more than the tyre can give: the slip stops at the curve's peak
    expect(slip.at(0, -15, GRAVITY, 0).tan).toBeCloseTo(slip.at(0, -13, GRAVITY, 0).tan, 9);
    expect(slip.at(0, -15, GRAVITY, 0).byLateral).toBe(0);
    // more load, from downforce or a compression, needs less slip for the same cornering
    expect(slip.at(0, 8, GRAVITY, 65).tan).toBeLessThan(slip.at(0, 8, GRAVITY, 20).tan);
    expect(slip.at(0, 8, 15, 20).tan).toBeLessThan(slip.at(0, 8, GRAVITY, 20).tan);
  });
});
