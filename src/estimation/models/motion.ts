import type { WheelSpeedNoise } from "../../sim/sensors/wheelSpeeds";
import type { ImuNoise } from "../../sim/sensors/imu";
import { GRAVITY, type VehicleParams } from "../../sim/vehicle/params";
import { lateralForceFactor } from "../../sim/vehicle/tyre";
import { STATE, STATE_SIZE } from "../estimator";
import { add, diag, sandwich, type Matrix, type Vector } from "../linalg";
import type { WheelSpeedMeasurement } from "../measurements";

/** What drives the motion model forward over one step. */
export interface OdometryInput {
  /** the yaw gyro's reading, bias and all [rad/s] */
  gyroYaw: number;
  /** the rear wheels' mean speed, as measured [m/s] */
  wheelSpeed: number;
  /** the accelerometer's sideways reading [m/s²] */
  lateralAccel: number;
}

/**
 * Forward speed of the car as the wheel speed sensors see it: the mean of the
 * rear wheels. They aren't steered, and in a turn the inner one is as much
 * slower as the outer one is faster, so their mean is the forward speed of the
 * middle of the rear axle, which is the centre of mass's forward speed too.
 */
export function wheelSpeedOf(m: WheelSpeedMeasurement): number {
  return (m.speeds[2] + m.speeds[3]) / 2;
}

/**
 * How far the rear tyres slide sideways while cornering, from the sideways
 * acceleration: tan(slip angle) as a function of lateral accel, with its slope.
 *
 * To corner at `a` m/s², the rear tyres must push sideways with about a/(g ·
 * grip) of everything they can (their share of the car's weight times the
 * acceleration, over their share of the weight times g times grip). The tyre
 * curve (vehicle/tyre.ts) says what slip angle gives that fraction; this is that
 * curve read backwards, from a lookup table.
 *
 * It assumes a road grip of 1 and leaves out downforce and the load shifting
 * between axles: what's left over goes into the process noise.
 */
export class RearSlip {
  private readonly table: Float64Array; // tan(slip) at evenly spaced force fractions
  private readonly step: number;
  private readonly scale: number; // lateral accel → force fraction

  constructor(car: VehicleParams, grip = 1) {
    const tyre = car.tyreRear;
    this.scale = 1 / (GRAVITY * grip * tyre.gripScale);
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
      // bisect for the slip angle giving this force fraction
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

  /** tan(rear slip angle) and its derivative by the lateral acceleration [per m/s²]. */
  at(lateralAccel: number): { tan: number; slope: number } {
    const f = Math.abs(lateralAccel) * this.scale;
    const n = this.table.length;
    const x = Math.min(f / this.step, n - 1 - 1e-9);
    const i = Math.floor(x), frac = x - i;
    const tan = this.table[i] + frac * (this.table[i + 1] - this.table[i]);
    // past the peak the table is flat: no extra slip is predicted
    const slope = f / this.step >= n - 1 ? 0 : ((this.table[i + 1] - this.table[i]) / this.step) * this.scale;
    return { tan: Math.sign(lateralAccel) * tan, slope };
  }
}

/**
 * The motion model all the filters share: where the state goes in `dt` seconds.
 *
 *   ω = gyroYaw − gyroBias                     true yaw rate
 *   v = speedScale · wheelSpeed                true forward speed
 *   sideways speed = ω · cgToRear − v · tan(rear slip angle)
 *       the rear axle moves along the rear tyres' direction of travel: straight
 *       ahead but for their slip angle (RearSlip, from the sideways
 *       acceleration); the centre of mass, ahead of the axle, also swings out
 *       at ω · cgToRear as the car turns
 *   heading += ω · dt
 *   position += (forward, sideways) speeds turned by the heading halfway through
 *               the step
 *   gyroBias, speedScale unchanged             (they only drift slowly)
 */
export function predictState(s: Vector, u: OdometryInput, dt: number, car: VehicleParams, slip: RearSlip): Vector {
  const w = u.gyroYaw - s[STATE.gyroBias];
  const v = s[STATE.speedScale] * u.wheelSpeed;
  const side = w * car.cgToRear - v * slip.at(u.lateralAccel).tan;
  const h = s[STATE.heading] + (w * dt) / 2;
  const c = Math.cos(h), sn = Math.sin(h);
  const out = s.slice();
  out[STATE.x] += (v * c - side * sn) * dt;
  out[STATE.y] += (v * sn + side * c) * dt;
  out[STATE.heading] += w * dt;
  return out;
}

/**
 * The motion model's derivatives at state `s`:
 * - F: how a small change in the state changes the next state (5 × 5);
 * - G: how a small change in the inputs (gyroYaw, wheelSpeed, lateralAccel)
 *   changes it (5 × 3).
 * Filters push their covariance through these.
 */
export function motionJacobians(
  s: Vector, u: OdometryInput, dt: number, car: VehicleParams, slip: RearSlip,
): { F: Matrix; G: Matrix } {
  const lr = car.cgToRear;
  const w = u.gyroYaw - s[STATE.gyroBias];
  const k = s[STATE.speedScale];
  const v = k * u.wheelSpeed;
  const { tan: T, slope: dT } = slip.at(u.lateralAccel);
  const side = w * lr - v * T;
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
  // by the forward speed v, which also scales the slide
  const dxdvAll = dxdv - dxds * T, dydvAll = dydv - dyds * T;

  const F = diag([1, 1, 1, 1, 1]);
  F[STATE.x][STATE.heading] = dxdh;
  F[STATE.y][STATE.heading] = dydh;
  // ω = gyroYaw − gyroBias, so by the bias it's minus the derivative by ω
  F[STATE.x][STATE.gyroBias] = -dxdw;
  F[STATE.y][STATE.gyroBias] = -dydw;
  F[STATE.heading][STATE.gyroBias] = -dt;
  F[STATE.x][STATE.speedScale] = dxdvAll * u.wheelSpeed;
  F[STATE.y][STATE.speedScale] = dydvAll * u.wheelSpeed;

  const G = Array.from({ length: STATE_SIZE }, () => [0, 0, 0]);
  G[STATE.x][0] = dxdw;
  G[STATE.y][0] = dydw;
  G[STATE.heading][0] = dt;
  G[STATE.x][1] = dxdvAll * k;
  G[STATE.y][1] = dydvAll * k;
  G[STATE.x][2] = -dxds * v * dT;
  G[STATE.y][2] = -dyds * v * dT;
  return { F, G };
}

/** How unsure the motion model is, from the sensors' spec sheets. */
export interface MotionNoise {
  /** standard deviation of one gyro reading's noise [rad/s] */
  gyro: number;
  /** standard deviation of the rear wheels' mean speed noise [m/s] */
  wheelSpeed: number;
  /** standard deviation of one sideways accelerometer reading's noise [m/s²] */
  lateralAccel: number;
  /** how fast the gyro bias drifts [rad/s per √s] */
  gyroBiasWalk: number;
  /**
   * The model's own error: how far off its sideways speed is (RearSlip leaves
   * out downforce, load shifts and the road's real grip). The error lasts a
   * couple of seconds at a time, so it is modelled as noise whose effect on
   * position builds up with time: position variance grows by sideSlip² per
   * second [m/√s]. Measured in the simulation: errors of about 0.75 m/s lasting
   * about 2 s.
   */
  sideSlip: number;
}

export function motionNoiseFrom(imu: ImuNoise, wheels: WheelSpeedNoise): MotionNoise {
  return {
    gyro: imu.gyroNoise,
    wheelSpeed: wheels.noise / Math.SQRT2, // the mean of two wheels
    lateralAccel: imu.accelNoise,
    gyroBiasWalk: imu.gyroBiasWalk,
    sideSlip: 1.5, // √(0.75² · 2 · 2 s)
  };
}

/**
 * The covariance the motion model adds over one step: the input noise pushed
 * through G, the gyro bias's drift, and the sideways slide the model ignores.
 */
export function processNoise(s: Vector, G: Matrix, dt: number, noise: MotionNoise): Matrix {
  let Q = sandwich(G, diag([noise.gyro ** 2, noise.wheelSpeed ** 2, noise.lateralAccel ** 2]));
  const slide = diag([0, 0, 0, noise.gyroBiasWalk ** 2 * dt, 0]);
  // the slide is sideways to the car: spread it along the car's left direction
  const h = s[STATE.heading], e = noise.sideSlip * Math.sqrt(dt);
  const lx = -Math.sin(h) * e, ly = Math.cos(h) * e;
  slide[STATE.x][STATE.x] = lx * lx;
  slide[STATE.x][STATE.y] = slide[STATE.y][STATE.x] = lx * ly;
  slide[STATE.y][STATE.y] = ly * ly;
  Q = add(Q, slide);
  return Q;
}
