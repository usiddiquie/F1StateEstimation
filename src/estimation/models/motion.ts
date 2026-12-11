import type { ImuNoise } from "../../sim/sensors/imu";
import type { WheelSpeedNoise } from "../../sim/sensors/wheelSpeeds";
import { AIR_DENSITY, GRAVITY, wheelbase, type VehicleParams } from "../../sim/vehicle/params";
import { lateralForceFactor } from "../../sim/vehicle/tyre";
import { STATE, STATE_SIZE } from "../estimator";
import { diag, sandwich, type Matrix, type Vector } from "../linalg";
import type { WheelSpeedMeasurement } from "../measurements";

/** What drives the motion model forward over one step. */
export interface OdometryInput {
  /** the yaw gyro's reading, bias and all [rad/s] */
  gyroYaw: number;
  /** the rear wheels' mean speed, as measured [m/s] */
  wheelSpeed: number;
  /** the accelerometer's readings: forward, sideways and up [m/s²] */
  forwardAccel: number;
  lateralAccel: number;
  verticalAccel: number;
}

/** The inputs in the order the columns of G follow. */
export const INPUTS = ["gyroYaw", "wheelSpeed", "forwardAccel", "lateralAccel", "verticalAccel"] as const;

/**
 * Forward speed of the car as the wheel speed sensors see it: the mean of the
 * rear wheels. They aren't steered, and in a turn the inner one is as much
 * slower as the outer one is faster, so their mean is the forward speed of the
 * middle of the rear axle, which is the centre of mass's forward speed too.
 */
export function wheelSpeedOf(m: WheelSpeedMeasurement): number {
  return (m.speeds[2] + m.speeds[3]) / 2;
}

/** How hard the rear tyres are working, and what slip angle that takes. */
export interface RearSlipResult {
  /** tan(rear slip angle); positive when cornering left */
  tan: number;
  /**
   * the share of the rear tyres' grip the cornering takes (0..1, more past the
   * limit): how trustworthy `tan` is (see slideErrorSigma)
   */
  usage: number;
  /** derivatives of `tan` by each acceleration and by the speed */
  byForward: number;
  byLateral: number;
  byVertical: number;
  bySpeed: number;
}

/**
 * How far the rear tyres slide sideways while cornering, worked out from the
 * accelerometer and the speed with the car's own tyre data.
 *
 * 1. Sideways force the rear tyres must give: their share of the car's mass
 *    times the sideways acceleration, m · a_y · cgToFront / wheelbase.
 * 2. The most they can give: grip × the load on them, a little less per newton
 *    the harder they are loaded (load sensitivity). The load is their share of
 *    what presses the car into the road (the vertical acceleration: more in
 *    Eau Rouge's compression, less over a crest), plus what braking or
 *    accelerating shifts on or off them (the forward acceleration), plus their
 *    share of the downforce (growing with speed²).
 * 3. The tyre curve (vehicle/tyre.ts) gives the force as a share of the most
 *    for each slip angle; read backwards, it gives the slip angle for 1 ÷ 2.
 *
 * Measured in the simulation, this gets the car's sideways speed to within
 * 0.1–0.35 m/s whenever the rear tyres use less than 90% of their grip. Above
 * that, near the peak of the curve, a little more force takes a lot more slip,
 * and errors of several m/s are common: there the motion model has to be unsure
 * (slideErrorSigma).
 *
 * It assumes the road's grip is 1 and the car corners steadily (it leaves out
 * the force that changing the yaw rate takes).
 */
export class RearSlip {
  private readonly table: Float64Array; // tan(slip) at evenly spaced force shares
  private readonly step: number;
  private readonly car: VehicleParams;
  private readonly grip: number;
  private readonly L: number;
  private readonly staticLoad: number;
  private readonly downforce: number; // rear downforce per (m/s)²

  constructor(car: VehicleParams, grip = 1) {
    this.car = car;
    this.grip = grip;
    this.L = wheelbase(car);
    this.staticLoad = (car.mass * GRAVITY * car.cgToFront) / this.L;
    this.downforce = 0.5 * AIR_DENSITY * car.downforceArea * (1 - car.downforceFront);
    const tyre = car.tyreRear;
    // the peak of the curve: beyond it, more slip gives less force
    let peakSlip = 0, peak = 0;
    for (let a = 0; a < 0.5; a += 1e-4) {
      const f = lateralForceFactor(a, tyre);
      if (f > peak) [peak, peakSlip] = [f, a];
    }
    const n = 256;
    this.step = peak / (n - 1);
    this.table = new Float64Array(n);
    for (let i = 0; i < n; i++) {
      // bisect for the slip angle giving this share of the force
      const f = Math.min(i * this.step, peak * (1 - 1e-9));
      let lo = 0, hi = peakSlip;
      for (let k = 0; k < 50; k++) {
        const mid = (lo + hi) / 2;
        if (lateralForceFactor(mid, tyre) < f) lo = mid;
        else hi = mid;
      }
      this.table[i] = Math.tan((lo + hi) / 2);
    }
  }

  at(forwardAccel: number, lateralAccel: number, verticalAccel: number, speed: number): RearSlipResult {
    const p = this.car, m = p.mass;
    // 2. the most the rear tyres can give, and its slope by the load
    const load = Math.max(1, (m * (verticalAccel * p.cgToFront + forwardAccel * p.cgHeight)) / this.L +
      this.downforce * speed * speed);
    let sens = 1 - p.loadSensitivity * (load / this.staticLoad - 1);
    let dSens = -p.loadSensitivity / this.staticLoad;
    if (sens < 0.5) [sens, dSens] = [0.5, 0];
    const k = this.grip * p.tyreRear.gripScale;
    const limit = k * load * sens;
    const dLimit = k * (sens + load * dSens);
    // 1. the force they must give, as a share of that
    const force = (m * Math.abs(lateralAccel) * p.cgToFront) / this.L;
    const usage = force / limit;
    const dUsageByLoad = (-usage / limit) * dLimit;

    // 3. read the curve backwards
    const n = this.table.length;
    const x = Math.min(usage / this.step, n - 1 - 1e-9);
    const i = Math.floor(x), frac = x - i;
    const tan = this.table[i] + frac * (this.table[i + 1] - this.table[i]);
    // past the peak the table is flat: no extra slip is predicted
    const dTan = usage / this.step >= n - 1 ? 0 : (this.table[i + 1] - this.table[i]) / this.step;

    const sign = Math.sign(lateralAccel);
    const byLoad = sign * dTan * dUsageByLoad;
    return {
      tan: sign * tan,
      usage,
      byLateral: (dTan * ((m * p.cgToFront) / this.L)) / limit,
      byForward: byLoad * ((m * p.cgHeight) / this.L),
      byVertical: byLoad * ((m * p.cgToFront) / this.L),
      bySpeed: byLoad * 2 * this.downforce * speed,
    };
  }
}

/**
 * How long the slide model's errors last [s]: measured in the simulation, they
 * are about half gone after half a second. The state's slideError fades towards
 * zero over this time, so an error the lidar found at the limit is let go of as
 * the car comes off it.
 */
export const SLIDE_ERROR_TIME = 0.5;

/**
 * How far off RearSlip's sideways speed typically is [m/s], by how hard the rear
 * tyres are working: as measured in the simulation, about 0.1 m/s gently,
 * rising to 0.35 m/s at 85% of their grip and to 3.5 m/s at the limit, where the
 * curve is flat and the slip angle can't be told from the force.
 *
 * slideError is kept stirred up to about this spread (a first-order
 * Gauss–Markov process whose spread follows the tyres): the filter trusts the
 * model on the straights and in gentle corners, and leans on the lidar at the
 * limit.
 */
export function slideErrorSigma(usage: number): number {
  const u = Math.min(Math.abs(usage), 1.2);
  const t = Math.min(1, Math.max(0, (u - 0.85) / 0.12)); // 0 at 85%, 1 at 97%
  return 0.08 + 0.35 * u * u + 3.3 * t * t * (3 - 2 * t);
}

/**
 * The motion model all the filters share: where the state goes in `dt` seconds.
 *
 *   ω = gyroYaw − gyroBias                     true yaw rate
 *   v = speedScale · wheelSpeed                true forward speed
 *   sideways speed = ω · cgToRear − v · tan(rear slip angle) + slideError
 *       the rear axle moves along the rear tyres' direction of travel: straight
 *       ahead but for their slip angle (RearSlip); the centre of mass, ahead of
 *       the axle, also swings out at ω · cgToRear as the car turns; slideError
 *       is what RearSlip gets wrong
 *   heading += ω · dt
 *   position += (forward, sideways) speeds turned by the heading halfway through
 *               the step
 *   gyroBias, speedScale unchanged             (they only drift slowly)
 *   slideError fades: × exp(−dt / SLIDE_ERROR_TIME)
 *
 * The inputs should be the average over the step (the filters average the
 * readings at its two ends): taking either end alone puts the car centimetres
 * off every time it brakes or turns in hard.
 */
export function predictState(s: Vector, u: OdometryInput, dt: number, car: VehicleParams, slip: RearSlip): Vector {
  const w = u.gyroYaw - s[STATE.gyroBias];
  const v = s[STATE.speedScale] * u.wheelSpeed;
  const T = slip.at(u.forwardAccel, u.lateralAccel, u.verticalAccel, v).tan;
  const side = w * car.cgToRear - v * T + s[STATE.slideError];
  const h = s[STATE.heading] + (w * dt) / 2;
  const c = Math.cos(h), sn = Math.sin(h);
  const out = s.slice();
  out[STATE.x] += (v * c - side * sn) * dt;
  out[STATE.y] += (v * sn + side * c) * dt;
  out[STATE.heading] += w * dt;
  out[STATE.slideError] *= Math.exp(-dt / SLIDE_ERROR_TIME);
  return out;
}

/**
 * The motion model's derivatives at state `s`:
 * - F: how a small change in the state changes the next state (6 × 6);
 * - G: how a small change in the inputs changes it (6 × 5, columns as INPUTS).
 * Filters push their covariance through these. Also returns how hard the rear
 * tyres are working, for the process noise.
 */
export function motionJacobians(
  s: Vector, u: OdometryInput, dt: number, car: VehicleParams, slip: RearSlip,
): { F: Matrix; G: Matrix; usage: number } {
  const lr = car.cgToRear;
  const w = u.gyroYaw - s[STATE.gyroBias];
  const k = s[STATE.speedScale];
  const v = k * u.wheelSpeed;
  const r = slip.at(u.forwardAccel, u.lateralAccel, u.verticalAccel, v);
  const T = r.tan;
  const side = w * lr - v * T + s[STATE.slideError];
  const h = s[STATE.heading] + (w * dt) / 2;
  const c = Math.cos(h), sn = Math.sin(h);

  // derivatives of the position step by the heading used in it, and by the
  // forward and sideways speeds
  const dxdh = (-v * sn - side * c) * dt, dydh = (v * c - side * sn) * dt;
  const dxdv = c * dt, dydv = sn * dt;
  const dxds = -sn * dt, dyds = c * dt;
  // by the yaw rate ω: through the mid-step heading and the sideways speed
  const dxdw = dxdh * (dt / 2) + dxds * lr;
  const dydw = dydh * (dt / 2) + dyds * lr;
  // by the forward speed v, which also scales the slide (and changes the slip
  // angle, through the downforce)
  const dSidedv = -(T + v * r.bySpeed);
  const dxdvAll = dxdv + dxds * dSidedv, dydvAll = dydv + dyds * dSidedv;

  const F = diag(new Array<number>(STATE_SIZE).fill(1));
  F[STATE.x][STATE.heading] = dxdh;
  F[STATE.y][STATE.heading] = dydh;
  // ω = gyroYaw − gyroBias, so by the bias it's minus the derivative by ω
  F[STATE.x][STATE.gyroBias] = -dxdw;
  F[STATE.y][STATE.gyroBias] = -dydw;
  F[STATE.heading][STATE.gyroBias] = -dt;
  F[STATE.x][STATE.speedScale] = dxdvAll * u.wheelSpeed;
  F[STATE.y][STATE.speedScale] = dydvAll * u.wheelSpeed;
  F[STATE.x][STATE.slideError] = dxds;
  F[STATE.y][STATE.slideError] = dyds;
  F[STATE.slideError][STATE.slideError] = Math.exp(-dt / SLIDE_ERROR_TIME);

  // the accelerations only act through the slip angle: sideways speed −v · tan
  const G = Array.from({ length: STATE_SIZE }, () => new Array<number>(INPUTS.length).fill(0));
  const viaSlip = (dTan: number, col: number) => {
    G[STATE.x][col] = dxds * -v * dTan;
    G[STATE.y][col] = dyds * -v * dTan;
  };
  G[STATE.x][0] = dxdw;
  G[STATE.y][0] = dydw;
  G[STATE.heading][0] = dt;
  G[STATE.x][1] = dxdvAll * k;
  G[STATE.y][1] = dydvAll * k;
  viaSlip(r.byForward, 2);
  viaSlip(r.byLateral, 3);
  viaSlip(r.byVertical, 4);
  return { F, G, usage: r.usage };
}

/** How noisy the motion model's inputs are, from the sensors' spec sheets. */
export interface MotionNoise {
  /** standard deviation of one gyro reading's noise [rad/s] */
  gyro: number;
  /** standard deviation of the rear wheels' mean speed noise [m/s] */
  wheelSpeed: number;
  /** standard deviation of one accelerometer reading's error, each axis [m/s²] */
  accel: number;
  /** how fast the gyro bias drifts [rad/s per √s] */
  gyroBiasWalk: number;
}

export function motionNoiseFrom(imu: ImuNoise, wheels: WheelSpeedNoise): MotionNoise {
  return {
    gyro: imu.gyroNoise,
    wheelSpeed: wheels.noise / Math.SQRT2, // the mean of two wheels
    // the accelerometer's bias too: the model takes the readings at face value
    accel: Math.hypot(imu.accelNoise, imu.accelBias),
    gyroBiasWalk: imu.gyroBiasWalk,
  };
}

/**
 * The covariance the motion model adds over one step: the input noise pushed
 * through G, the gyro bias's drift, and what keeps the slide error stirred up
 * to the spread slideErrorSigma gives for how hard the tyres are working.
 */
export function processNoise(G: Matrix, dt: number, noise: MotionNoise, usage: number): Matrix {
  const a = noise.accel ** 2;
  const Q = sandwich(G, diag([noise.gyro ** 2, noise.wheelSpeed ** 2, a, a, a]));
  Q[STATE.gyroBias][STATE.gyroBias] += noise.gyroBiasWalk ** 2 * dt;
  Q[STATE.slideError][STATE.slideError] += slideErrorSigma(usage) ** 2 * (1 - Math.exp((-2 * dt) / SLIDE_ERROR_TIME));
  return Q;
}
