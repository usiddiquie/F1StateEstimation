import { Random } from "../random";
import type { CarState } from "../vehicle/car";

/** Noise of one IMU (both its accelerometer and its gyroscope). */
export interface ImuNoise {
  /** standard deviation of the white noise on each accelerometer sample [m/s²] */
  accelNoise: number;
  /** standard deviation of each accelerometer axis' starting bias [m/s²] */
  accelBias: number;
  /** standard deviation of the white noise on each gyroscope sample [rad/s] */
  gyroNoise: number;
  /** standard deviation of each gyroscope axis' starting bias [rad/s] */
  gyroBias: number;
  /**
   * How fast the biases wander: the standard deviation of the change in a bias
   * over one second (a random walk) [m/s² or rad/s per √s]. Real IMU biases
   * drift with temperature and time; a filter has to keep estimating them.
   */
  accelBiasWalk: number;
  gyroBiasWalk: number;
}

/**
 * Roughly a good automotive MEMS IMU. The gyro bias (0.3 °/s) is the part that
 * matters most: integrated over a 2:50 lap it would turn the heading by ~50°.
 */
export const DEFAULT_IMU_NOISE: ImuNoise = {
  accelNoise: 0.05,
  accelBias: 0.05,
  gyroNoise: 0.002,
  gyroBias: 0.005,
  accelBiasWalk: 0.001,
  gyroBiasWalk: 0.0001,
};

/** One IMU sample. Vectors are in the car frame: x forward, y left, z up. */
export interface ImuReading {
  /** simulated time of the sample [s] */
  t: number;
  /** specific force: acceleration from everything but gravity [m/s²] */
  accel: [number, number, number];
  /** angular rate: roll, pitch and yaw rates [rad/s] */
  gyro: [number, number, number];
  /**
   * The noise-free values, for plots and for judging filters. A filter must not
   * read these.
   */
  truth: { accel: [number, number, number]; gyro: [number, number, number] };
}

/**
 * An inertial measurement unit fixed at the car's centre of mass, aligned with
 * the car.
 *
 * Accelerometer: measures specific force, everything pushing on the car except
 * gravity. Parked on a flat road it reads (0, 0, +9.81), the road pushing up.
 * Because the car tilts with the road, the slopes of Eau Rouge and the camber
 * show up in it: on a 15% climb the road holds the car back, so x reads about
 * -1.5 m/s² even at constant speed.
 *
 * Gyroscope: rotation rates about the car's axes. The yaw rate comes straight
 * from the car model; roll and pitch rates are worked out from how the road's
 * tilt under the car changes between samples (the car model doesn't simulate
 * body roll, so they are small).
 *
 * Each axis reads truth + bias + white noise. Biases start at a random value and
 * then wander slowly (random walk).
 */
export class Imu {
  noise: ImuNoise;
  private readonly random: Random;
  private readonly accelBias: [number, number, number] = [0, 0, 0];
  private readonly gyroBias: [number, number, number] = [0, 0, 0];
  private last: { t: number; roll: number; pitch: number } | null = null;

  constructor(noise: ImuNoise = DEFAULT_IMU_NOISE, seed = 1) {
    this.noise = { ...noise };
    this.random = new Random(seed);
    this.drawBiases();
  }

  /** Pick new starting biases (as if the car had been switched off and on). */
  drawBiases(): void {
    for (let i = 0; i < 3; i++) {
      this.accelBias[i] = this.random.gaussian(this.noise.accelBias);
      this.gyroBias[i] = this.random.gaussian(this.noise.gyroBias);
    }
  }

  /** The biases right now, for plots and for judging filters. */
  get biases(): { accel: readonly number[]; gyro: readonly number[] } {
    return { accel: this.accelBias, gyro: this.gyroBias };
  }

  /** Forget the previous sample, after the car has been moved. */
  reset(): void {
    this.last = null;
  }

  sample(t: number, car: CarState): ImuReading {
    const n = this.noise, r = this.random;
    // roll and pitch rates from the change in tilt since the last sample
    const dt = this.last ? t - this.last.t : 0;
    const rollRate = dt > 0 ? (car.roll - this.last!.roll) / dt : 0;
    const pitchRate = dt > 0 ? (car.pitch - this.last!.pitch) / dt : 0;
    this.last = { t, roll: car.roll, pitch: car.pitch };

    // biases wander: each sample adds a step whose size grows with √dt
    if (dt > 0) {
      for (let i = 0; i < 3; i++) {
        this.accelBias[i] += r.gaussian(n.accelBiasWalk * Math.sqrt(dt));
        this.gyroBias[i] += r.gaussian(n.gyroBiasWalk * Math.sqrt(dt));
      }
    }

    const accel: [number, number, number] = [car.ax, car.ay, car.az];
    const gyro: [number, number, number] = [rollRate, pitchRate, car.yawRate];
    return {
      t,
      accel: [0, 1, 2].map((i) => accel[i] + this.accelBias[i] + r.gaussian(n.accelNoise)) as [number, number, number],
      gyro: [0, 1, 2].map((i) => gyro[i] + this.gyroBias[i] + r.gaussian(n.gyroNoise)) as [number, number, number],
      truth: { accel, gyro },
    };
  }
}
