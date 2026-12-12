import { Random } from "../sim/random";
import type { Simulation } from "../sim/simulation";
import { STATE, STATE_SIZE, type FilterContext, type InitialGuess } from "./estimator";
import type { FilterInput } from "./filterRunner";
import { diag } from "./linalg";
import { toMeasurement } from "./measurements";
import type { Truth } from "./metrics";
import { RearSlip, slideErrorSigma } from "./models/motion";

/**
 * How well the car's starting pose is known: about as well as a GPS fix on the
 * grid would give it. The biases start at their expected value (0, and 1 for
 * the speed scale) with the spread their spec sheets give.
 */
export interface StartUncertainty {
  position: number; // [m]
  heading: number; // [rad]
}

export const DEFAULT_START_UNCERTAINTY: StartUncertainty = { position: 0.5, heading: (1 * Math.PI) / 180 };

/** How often filters are compared with the truth [Hz]. */
const SAMPLE_RATE = 20;

/**
 * The experiment's side of the filters: the only part that may read the
 * simulation's truth.
 *
 * It strips the truth off each sensor reading before a filter sees it, gives
 * the filters what they know of the world and their starting guess (the true
 * pose, plus an error drawn from the starting uncertainty), and attaches the
 * truth they are judged by.
 */
export class Harness {
  readonly start: StartUncertainty;
  private readonly sim: Simulation;
  private readonly random: Random;
  private readonly slip: RearSlip;
  private nextSample = 0;

  constructor(sim: Simulation, start = DEFAULT_START_UNCERTAINTY, seed = 7) {
    this.sim = sim;
    this.start = { ...start };
    this.random = new Random(seed);
    this.slip = new RearSlip(sim.options.car);
  }

  /**
   * Call `listener` with every sensor reading from now on, as a filter's input:
   * with each IMU sample the true pose, and SAMPLE_RATE times a second the
   * full truth to judge the filters by.
   */
  onInput(listener: (input: FilterInput) => void): void {
    this.sim.sensors.subscribe((e) => {
      const m = toMeasurement(e);
      if (m.kind !== "imu") {
        listener(m);
        return;
      }
      const { car } = this.sim;
      const input: FilterInput = { ...m, pose: { x: car.x, y: car.y, heading: car.yaw } };
      if (m.m.t >= this.nextSample - 1e-9) {
        this.nextSample = m.m.t + 1 / SAMPLE_RATE;
        input.truth = this.truth();
      }
      listener(input);
    });
  }

  /** The filters are starting again: judge them from now on. */
  restart(): void {
    this.nextSample = this.sim.time;
  }

  /** The true values of the estimated state, right now. */
  truth(): Truth {
    const { car, sensors } = this.sim;
    const scale = sensors.wheelSpeeds.scaleErrors;
    // the motion model's sideways speed from the true values, against the real one
    const tan = this.slip.at(car.ax, car.ay, car.az, car.vx).tan;
    const modelSide = car.yawRate * this.sim.options.car.cgToRear - car.vx * tan;
    return {
      t: this.sim.time,
      x: car.x,
      y: car.y,
      heading: car.yaw,
      gyroBias: sensors.imu.biases.gyro[2],
      // the rear wheels' mean reads (scale[2] + scale[3]) / 2 times too fast
      speedScale: 2 / (scale[2] + scale[3]),
      slideError: car.vy - modelSide,
    };
  }

  /**
   * What a filter is told about the world. The sensors' noise comes from their
   * current settings, as if the spec sheet were exact.
   */
  context(): FilterContext {
    const s = this.sim.sensors;
    return {
      map: this.sim.world.wallFaces,
      car: this.sim.options.car,
      imuNoise: { ...s.imu.noise },
      wheelSpeedNoise: { ...s.wheelSpeeds.noise },
      lidarNoise: { ...s.lidar.noise },
      lidar: { ...s.lidar.config },
    };
  }

  /** A fresh starting guess near the car: the truth plus the start uncertainty's error. */
  initialGuess(): InitialGuess {
    const truth = this.truth();
    const { position, heading } = this.start;
    const s = this.sim.sensors;
    const biasSigma = s.imu.noise.gyroBias;
    const scaleSigma = s.wheelSpeeds.noise.scaleError / Math.SQRT2;
    const mean = new Array<number>(STATE_SIZE);
    mean[STATE.x] = truth.x + this.random.gaussian(position);
    mean[STATE.y] = truth.y + this.random.gaussian(position);
    mean[STATE.heading] = truth.heading + this.random.gaussian(heading);
    mean[STATE.gyroBias] = 0;
    mean[STATE.speedScale] = 1;
    mean[STATE.slideError] = 0;
    // tiny floors keep the covariance invertible when a slider is at zero
    const v = (sd: number) => Math.max(sd * sd, 1e-12);
    return {
      t: this.sim.time,
      mean,
      covariance: diag([v(position), v(position), v(heading), v(biasSigma), v(scaleSigma), v(slideErrorSigma(0.5))]),
    };
  }
}
