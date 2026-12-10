import { Random } from "../random";
import type { CarState } from "../vehicle/car";
import type { VehicleParams } from "../vehicle/params";

export interface WheelSpeedNoise {
  /** standard deviation of the white noise on each reading [m/s] */
  noise: number;
  /**
   * standard deviation of each wheel's scale error: its rolling radius differs
   * from the nominal one (tyre wear, pressure), so it reads a fixed percentage
   * high or low (0.005 = 0.5%)
   */
  scaleError: number;
}

export const DEFAULT_WHEEL_SPEED_NOISE: WheelSpeedNoise = {
  noise: 0.05,
  scaleError: 0.005,
};

/** One reading of all four wheel speed sensors. */
export interface WheelSpeedReading {
  t: number;
  /** speed of each wheel's rim along the ground: front left, front right, rear left, rear right [m/s] */
  speeds: [number, number, number, number];
  /** the noise-free values, for plots and for judging filters; a filter must not read these */
  truth: [number, number, number, number];
}

/**
 * Wheel speed sensors (the ABS sensors every car has), one per wheel.
 *
 * Each measures how fast its wheel turns, times its rolling radius: the speed of
 * the wheel's centre along the direction the wheel points. The car model has no
 * wheel spin or lock-up (traction control and ABS), so that is the true speed of
 * that corner of the car.
 *
 * Speeds differ between wheels: in a left turn the right wheels travel further
 * than the left ones (by the yaw rate times the track width), and the steered
 * front wheels point a little across the car's direction of travel. So wheel
 * speeds give a filter both forward speed and, from the left–right difference,
 * a second measure of the yaw rate.
 */
export class WheelSpeeds {
  noise: WheelSpeedNoise;
  private readonly random: Random;
  private readonly scale: [number, number, number, number] = [1, 1, 1, 1];
  private readonly car: VehicleParams;

  constructor(car: VehicleParams, noise: WheelSpeedNoise = DEFAULT_WHEEL_SPEED_NOISE, seed = 2) {
    this.car = car;
    this.noise = { ...noise };
    this.random = new Random(seed);
    this.drawScaleErrors();
  }

  /** Pick new scale errors (as if the tyres had been changed). */
  drawScaleErrors(): void {
    for (let i = 0; i < 4; i++) this.scale[i] = 1 + this.random.gaussian(this.noise.scaleError);
  }

  /**
   * Each wheel's scale error (front left, front right, rear left, rear right):
   * 1.004 reads 0.4% high. For the panel and for judging filters.
   */
  get scaleErrors(): readonly number[] {
    return this.scale;
  }

  sample(t: number, car: CarState): WheelSpeedReading {
    const p = this.car;
    const half = p.trackWidth / 2;
    const cd = Math.cos(car.steer), sd = Math.sin(car.steer);
    // velocity of a point (x forward, y left of the centre of mass) on the car:
    // (vx - yawRate·y, vy + yawRate·x)
    const along = (x: number, y: number, steered: boolean) => {
      const u = car.vx - car.yawRate * y, v = car.vy + car.yawRate * x;
      return steered ? u * cd + v * sd : u;
    };
    const truth: [number, number, number, number] = [
      along(p.cgToFront, half, true),
      along(p.cgToFront, -half, true),
      along(-p.cgToRear, half, false),
      along(-p.cgToRear, -half, false),
    ];
    const speeds = truth.map((v, i) => v * this.scale[i] + this.random.gaussian(this.noise.noise)) as [
      number, number, number, number,
    ];
    return { t, speeds, truth };
  }
}
