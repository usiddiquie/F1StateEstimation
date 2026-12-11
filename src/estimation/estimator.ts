import type { SegmentIndex } from "../sim/segmentIndex";
import type { ImuNoise } from "../sim/sensors/imu";
import type { LidarConfig, LidarNoise } from "../sim/sensors/lidar";
import type { WheelSpeedNoise } from "../sim/sensors/wheelSpeeds";
import type { VehicleParams } from "../sim/vehicle/params";
import type { Matrix, Vector } from "./linalg";
import type { ImuMeasurement, LidarMeasurement, WheelSpeedMeasurement } from "./measurements";

/**
 * The state every filter estimates, as a vector:
 *
 *   [ x, y, heading, gyroBias, speedScale, slideError ]
 *
 * - x, y: position of the car's centre of mass [m], heading [rad, anticlockwise
 *   from east];
 * - gyroBias: the yaw gyro's bias [rad/s]. Left alone it turns into a heading
 *   error that grows with time, so the filter estimates it;
 * - speedScale: what to multiply the rear wheels' speed by to get the true
 *   speed (about 1; tyre size errors make it 0.99 or 1.01). Left alone it
 *   turns into a distance error that grows with every metre driven;
 * - slideError: how far the motion model's sideways speed is off [m/s]. The
 *   model works out how much the rear tyres slide from the sideways
 *   acceleration, but leaves out downforce, load shifts and the road's real
 *   grip; the error that leaves lasts a couple of seconds at a time, so it is
 *   tracked as a state that fades back towards zero (see models/motion.ts).
 *
 * Speed itself is not in the state: the wheel speeds measure it directly, 100
 * times a second, so it is an input to the motion model (see models/motion.ts).
 */
export const STATE = { x: 0, y: 1, heading: 2, gyroBias: 3, speedScale: 4, slideError: 5 } as const;
export const STATE_SIZE = 6;
export const STATE_NAMES = ["x", "y", "heading", "gyro bias", "speed scale", "slide error"] as const;

/** A filter's answer: its best guess and how unsure it is. */
export interface Estimate {
  t: number;
  /** the state vector (see STATE) */
  mean: Vector;
  /**
   * Covariance of the state: on the diagonal the variance of each entry, off it
   * how errors in two entries go together. A particle filter reports the
   * covariance of its particles.
   */
  covariance: Matrix;
}

/** Where the car starts and how sure we are of it. */
export interface InitialGuess {
  t: number;
  mean: Vector;
  covariance: Matrix;
}

/**
 * What a filter knows about the world when it starts: the same things a real
 * car's engineers would know. Nothing here comes from the simulation's truth.
 */
export interface FilterContext {
  /** the walls' road-facing surfaces: the map the lidar is matched against */
  map: SegmentIndex<unknown>;
  /** the car's dimensions (where the wheels and the lidar are) */
  car: VehicleParams;
  /** the sensors' noise, as on their spec sheets */
  imuNoise: ImuNoise;
  wheelSpeedNoise: WheelSpeedNoise;
  lidarNoise: LidarNoise;
  lidar: LidarConfig;
}

/**
 * A state estimator: fed measurements in time order, asked for its estimate
 * at any time. Every filter implements this, so they can be swapped or run
 * side by side.
 */
export interface Estimator {
  /** short name for the panel, plots and lap runner */
  readonly name: string;
  /** forget everything and start from `start` */
  reset(start: InitialGuess): void;
  onImu(m: ImuMeasurement): void;
  onWheelSpeeds(m: WheelSpeedMeasurement): void;
  onLidar(m: LidarMeasurement): void;
  /** the current best guess (as of the last measurement) */
  estimate(): Estimate;
}
