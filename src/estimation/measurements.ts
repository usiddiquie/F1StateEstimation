import type { SensorEvent } from "../sim/sensors/sensorSuite";

/**
 * What a filter gets from the sensors: the readings with the truth taken off.
 *
 * The simulation's readings carry their noise-free values for plotting and
 * judging. These types have no such field, so a filter that tried to peek
 * would not compile.
 */

/** One IMU sample, in the car frame: x forward, y left, z up. */
export interface ImuMeasurement {
  t: number;
  /** specific force [m/s²] */
  accel: readonly [number, number, number];
  /** roll, pitch and yaw rates [rad/s] */
  gyro: readonly [number, number, number];
}

export interface WheelSpeedMeasurement {
  t: number;
  /** front left, front right, rear left, rear right [m/s] */
  speeds: readonly [number, number, number, number];
}

export interface LidarMeasurement {
  t: number;
  /**
   * Range along each beam [m], Infinity for no return. Beam i points at
   * i · angleStep from the car's nose, anticlockwise.
   */
  ranges: Float32Array;
  angleStep: number;
  maxRange: number;
}

export type Measurement =
  | { kind: "imu"; m: ImuMeasurement }
  | { kind: "wheelSpeeds"; m: WheelSpeedMeasurement }
  | { kind: "lidar"; m: LidarMeasurement };

/** A sensor reading as a filter may see it. Copies, so nothing links back to the truth. */
export function toMeasurement(e: SensorEvent): Measurement {
  switch (e.kind) {
    case "imu": {
      const r = e.reading;
      return { kind: "imu", m: { t: r.t, accel: [...r.accel], gyro: [...r.gyro] } };
    }
    case "wheelSpeeds": {
      const r = e.reading;
      return { kind: "wheelSpeeds", m: { t: r.t, speeds: [...r.speeds] } };
    }
    case "lidar": {
      const r = e.reading;
      return { kind: "lidar", m: { t: r.t, ranges: r.ranges.slice(), angleStep: r.angleStep, maxRange: r.maxRange } };
    }
  }
}
