import type { Estimate, Estimator, FilterContext, InitialGuess } from "./estimator";
import { add, sandwich, symmetrize, type Matrix, type Vector } from "./linalg";
import type { ImuMeasurement, LidarMeasurement, WheelSpeedMeasurement } from "./measurements";
import {
  motionJacobians, motionNoiseFrom, predictState, processNoise, RearSlip, wheelSpeedOf, type MotionNoise,
  INPUTS, type OdometryInput,
} from "./models/motion";

/**
 * The baseline: integrate the gyro and wheel speeds and never look at the lidar.
 *
 * It keeps track of its own uncertainty the same way the EKF will between
 * lidar scans (the covariance pushed through the motion model's derivatives),
 * so its ±3σ band grows for ever. Its biases stay at their starting guesses,
 * since nothing ever corrects them: the heading error grows with the gyro bias,
 * and the position error with the heading error and the tyre size error.
 *
 * Every other filter has to beat this.
 */
export class DeadReckoning implements Estimator {
  readonly name: string = "dead reckoning";
  protected readonly ctx: FilterContext;
  protected readonly noise: MotionNoise;
  protected readonly slip: RearSlip;
  protected t = 0;
  protected mean: Vector = [];
  protected cov: Matrix = [];
  /** the latest rear wheel speed, held until the next reading */
  protected wheelSpeed = 0;
  /** the inputs at the end of the last step, to average with the next */
  protected lastInput: OdometryInput | null = null;

  constructor(ctx: FilterContext) {
    this.ctx = ctx;
    this.noise = motionNoiseFrom(ctx.imuNoise, ctx.wheelSpeedNoise);
    this.slip = new RearSlip(ctx.car);
  }

  reset(start: InitialGuess): void {
    this.t = start.t;
    this.mean = start.mean.slice();
    this.cov = start.covariance.map((r) => r.slice());
    this.wheelSpeed = 0;
    this.lastInput = null;
  }

  /**
   * The IMU drives the prediction: move the state forward to this sample's time,
   * with the inputs averaged over the step (this sample's and the last one's).
   * The sensors deliver the wheel speeds before the IMU sample taken at the
   * same moment, so `wheelSpeed` is already this moment's.
   */
  onImu(m: ImuMeasurement): void {
    const dt = m.t - this.t;
    const now: OdometryInput = {
      gyroYaw: m.gyro[2],
      wheelSpeed: this.wheelSpeed,
      forwardAccel: m.accel[0],
      lateralAccel: m.accel[1],
      verticalAccel: m.accel[2],
    };
    const last = this.lastInput ?? now;
    this.lastInput = now;
    this.t = m.t;
    if (dt <= 0) return;
    const u = { ...now };
    for (const k of INPUTS) u[k] = (last[k] + now[k]) / 2;
    this.step(u, dt);
  }

  /**
   * Move the mean and covariance on by `dt` with inputs `u`: the mean through
   * the motion model, the covariance through its derivatives (as the EKF
   * does), plus the noise the inputs and the drifting states add.
   */
  protected step(u: OdometryInput, dt: number): void {
    const { F, G, usage } = motionJacobians(this.mean, u, dt, this.ctx.car, this.slip);
    this.cov = symmetrize(add(sandwich(F, this.cov), processNoise(G, dt, this.noise, usage)));
    this.mean = predictState(this.mean, u, dt, this.ctx.car, this.slip);
  }

  onWheelSpeeds(m: WheelSpeedMeasurement): void {
    this.wheelSpeed = wheelSpeedOf(m);
  }

  onLidar(_m: LidarMeasurement): void {
    // dead reckoning ignores the lidar
  }

  estimate(): Estimate {
    return { t: this.t, mean: this.mean.slice(), covariance: this.cov.map((r) => r.slice()) };
  }
}
