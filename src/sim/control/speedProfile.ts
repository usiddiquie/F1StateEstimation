import type { ClosedPath } from "../path";
import type { Track } from "../track";
import { AIR_DENSITY, GRAVITY, wheelbase, type VehicleParams } from "../vehicle/params";

export interface SpeedProfileOptions {
  /** the road grip coefficient the controller believes it has */
  grip: number;
  /** share of that grip the controller is willing to use (0..1) */
  margin: number;
}

/**
 * The speed the car should be doing at every point of the racing line.
 *
 * The classic quasi-steady-state method:
 * 1. At each point, the fastest the car can take the curvature there: the tyres
 *    must supply the centripetal force (adjusted for camber), and they can supply
 *    at most grip × normal load, where the load includes downforce and is reduced
 *    over crests.
 * 2. A forward pass limits how fast the car can gain speed (engine power, rear
 *    tyre traction, drag, slope), and a backward pass limits how fast it can lose
 *    it (braking grip, helped by drag and uphill slopes). Accelerating and braking
 *    share the tyres' grip with cornering (friction circle).
 *
 * The result depends on the grip it is *told*. If the real road is slipperier,
 * the car arrives at corners too fast: that is the effect the grip sliders show.
 */
export class SpeedProfile {
  readonly path: ClosedPath;
  /** target speed at each racing line sample [m/s] */
  readonly speed: Float64Array;
  /** most cornering speed at each sample, before the acceleration passes [m/s] */
  readonly cornerSpeed: Float64Array;
  /** estimated lap time following this profile [s] */
  readonly lapTime: number;

  constructor(path: ClosedPath, track: Track, car: VehicleParams, options: SpeedProfileOptions) {
    this.path = path;
    const n = path.n, ds = path.ds;
    const mu = options.grip * options.margin * Math.min(car.tyreFront.gripScale, car.tyreRear.gripScale);
    const downforcePerMass = (0.5 * AIR_DENSITY * car.downforceArea) / car.mass;
    const dragPerMass = (0.5 * AIR_DENSITY * car.dragArea) / car.mass;
    const L = wheelbase(car);
    const muRear = options.grip * options.margin * car.tyreRear.gripScale;

    // camber under each racing line point, from the nearest centreline point
    const bank = new Float64Array(n);
    let hint = 0;
    for (let i = 0; i < n; i++) {
      const pr = track.projectFrom(path.x[i], path.y[i], hint);
      hint = pr.s;
      bank[i] = track.at(pr.s).bank;
    }
    // positive in dips, negative over crests
    const vertical = path.verticalCurvature;

    // grip available, and lateral acceleration needed, at speed v at sample i
    const normal = (i: number, v: number) =>
      Math.max(0, GRAVITY / Math.sqrt(1 + path.grade[i] ** 2) + v * v * (vertical[i] + downforcePerMass));
    const lateral = (i: number, v: number) => Math.abs(v * v * path.kappa[i] + GRAVITY * Math.sin(bank[i]));
    // share of grip left for accelerating or braking after cornering
    const remaining = (i: number, v: number) => {
      const limit = mu * normal(i, v);
      const lat = lateral(i, v);
      return lat >= limit ? 0 : Math.sqrt(limit * limit - lat * lat);
    };

    // ---- 1. cornering limit, by bisection on speed
    const vMax = 120;
    const corner = new Float64Array(n);
    for (let i = 0; i < n; i++) {
      let lo = 0, hi = vMax;
      if (lateral(i, hi) <= mu * normal(i, hi)) {
        corner[i] = vMax;
        continue;
      }
      for (let it = 0; it < 40; it++) {
        const mid = 0.5 * (lo + hi);
        if (lateral(i, mid) <= mu * normal(i, mid)) lo = mid;
        else hi = mid;
      }
      corner[i] = lo;
    }
    this.cornerSpeed = corner;

    // ---- 2. acceleration and braking limits, going round the loop from the slowest point
    const v = Float64Array.from(corner);
    let start = 0;
    for (let i = 1; i < n; i++) if (corner[i] < corner[start]) start = i;

    for (let lap = 0; lap < 2; lap++) {
      // forward: v[i+1]² ≤ v[i]² + 2 a ds
      for (let k = 0; k < n; k++) {
        const i = (start + k) % n, j = (i + 1) % n;
        const vi = v[i];
        // the rear axle's share of the load (static, downforce, and the extra weight
        // that shifts onto it as the car accelerates), and the grip left for driving
        // after its share of the cornering
        const rearLoad = (normal(i, vi) - vi * vi * downforcePerMass) * (car.cgToFront / L) +
          vi * vi * downforcePerMass * (1 - car.downforceFront);
        const rearLimit = (muRear * rearLoad) / (1 - (muRear * car.cgHeight) / L);
        // in a steady corner each axle uses the same share of its grip for cornering
        const cornering = Math.min(1, lateral(i, vi) / Math.max(1e-6, mu * normal(i, vi)));
        const traction = rearLimit * Math.sqrt(1 - cornering * cornering);
        const engine = Math.min(car.maxDriveForce, car.power / Math.max(vi, 1)) / car.mass;
        const a = Math.min(traction, engine) - dragPerMass * vi * vi - GRAVITY * path.grade[i];
        v[j] = Math.min(v[j], Math.sqrt(Math.max(0, vi * vi + 2 * a * ds)));
      }
      // backward: v[i]² ≤ v[i+1]² + 2 b ds, where b is the deceleration possible at i+1
      for (let k = 0; k < n; k++) {
        const j = (start - k + n) % n, i = (j - 1 + n) % n;
        const vj = v[j];
        const brakes = Math.min(remaining(j, vj), car.maxBrakeForce / car.mass);
        const b = brakes + dragPerMass * vj * vj + GRAVITY * path.grade[j];
        v[i] = Math.min(v[i], Math.sqrt(Math.max(0, vj * vj + 2 * Math.max(0, b) * ds)));
      }
    }
    this.speed = v;

    let t = 0;
    for (let i = 0; i < n; i++) t += ds / Math.max(0.5, 0.5 * (v[i] + v[(i + 1) % n]));
    this.lapTime = t;
  }

  /** Target speed at distance s along the racing line [m/s]. */
  speedAt(s: number): number {
    const p = this.path, f = p.wrapS(s) / p.ds;
    const i = Math.min(Math.floor(f), p.n - 1), j = (i + 1) % p.n;
    return this.speed[i] + (this.speed[j] - this.speed[i]) * (f - i);
  }

  /** Rate of change of the target speed with time, at s: dv/dt = v dv/ds [m/s²]. */
  accelAt(s: number): number {
    const p = this.path, f = p.wrapS(s) / p.ds;
    const i = Math.min(Math.floor(f), p.n - 1), j = (i + 1) % p.n;
    return (this.speed[j] ** 2 - this.speed[i] ** 2) / (2 * p.ds);
  }
}
