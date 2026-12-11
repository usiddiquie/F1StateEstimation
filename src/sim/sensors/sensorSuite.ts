import type { SegmentIndex } from "../segmentIndex";
import type { CarState } from "../vehicle/car";
import type { VehicleParams } from "../vehicle/params";
import { DEFAULT_IMU_NOISE, Imu, type ImuReading } from "./imu";
import { DEFAULT_LIDAR_CONFIG, DEFAULT_LIDAR_NOISE, Lidar, type LidarScan } from "./lidar";
import { DEFAULT_WHEEL_SPEED_NOISE, WheelSpeeds, type WheelSpeedReading } from "./wheelSpeeds";

/** How often each sensor reports [Hz]. */
export interface SensorRates {
  imu: number;
  wheelSpeeds: number;
  lidar: number;
}

export const DEFAULT_SENSOR_RATES: SensorRates = { imu: 100, wheelSpeeds: 100, lidar: 10 };

/** A reading from any sensor, tagged with which one. */
export type SensorEvent =
  | { kind: "imu"; reading: ImuReading }
  | { kind: "wheelSpeeds"; reading: WheelSpeedReading }
  | { kind: "lidar"; reading: LidarScan };

/**
 * All of the car's sensors, sampled at their own rates as the simulation steps.
 *
 * Readings go to listeners as they are taken (a filter will be one), and the
 * latest of each kind is kept for drawing.
 */
export class SensorSuite {
  readonly imu: Imu;
  readonly wheelSpeeds: WheelSpeeds;
  readonly lidar: Lidar;
  readonly rates: SensorRates;
  latest: { imu: ImuReading | null; wheelSpeeds: WheelSpeedReading | null; lidar: LidarScan | null } = {
    imu: null, wheelSpeeds: null, lidar: null,
  };
  private readonly listeners: ((e: SensorEvent) => void)[] = [];
  private next = { imu: 0, wheelSpeeds: 0, lidar: 0 };

  /** `wallFaces`: the walls' road-facing surfaces, which the lidar sees (World.wallFaces) */
  constructor(car: VehicleParams, wallFaces: SegmentIndex<unknown>, seed = 1, rates: SensorRates = DEFAULT_SENSOR_RATES) {
    this.rates = { ...rates };
    // each sensor gets its own random stream, so changing one's noise doesn't
    // change the others'
    this.imu = new Imu(DEFAULT_IMU_NOISE, seed * 3 + 1);
    this.wheelSpeeds = new WheelSpeeds(car, DEFAULT_WHEEL_SPEED_NOISE, seed * 3 + 2);
    this.lidar = new Lidar(wallFaces, DEFAULT_LIDAR_CONFIG, DEFAULT_LIDAR_NOISE, seed * 3 + 3);
  }

  /** Call `listener` with every reading from now on. Returns a function that stops it. */
  subscribe(listener: (e: SensorEvent) => void): () => void {
    this.listeners.push(listener);
    return () => this.listeners.splice(this.listeners.indexOf(listener), 1);
  }

  /**
   * Take whichever readings are due at time `t`. Readings taken at the same
   * moment go out wheel speeds first, then IMU, then lidar: filters predict on
   * each IMU sample, and then have that moment's wheel speeds to hand.
   */
  step(t: number, car: CarState): void {
    const eps = 1e-9;
    if (t >= this.next.wheelSpeeds - eps) {
      this.next.wheelSpeeds += 1 / this.rates.wheelSpeeds;
      this.emit({ kind: "wheelSpeeds", reading: (this.latest.wheelSpeeds = this.wheelSpeeds.sample(t, car)) });
    }
    if (t >= this.next.imu - eps) {
      this.next.imu += 1 / this.rates.imu;
      this.emit({ kind: "imu", reading: (this.latest.imu = this.imu.sample(t, car)) });
    }
    if (t >= this.next.lidar - eps) {
      this.next.lidar += 1 / this.rates.lidar;
      this.emit({ kind: "lidar", reading: (this.latest.lidar = this.lidar.scan(t, car)) });
    }
  }

  /** Start sampling afresh from time `t` (after the car has been moved). */
  restart(t: number): void {
    this.next = { imu: t, wheelSpeeds: t, lidar: t };
    this.imu.reset();
  }

  private emit(e: SensorEvent): void {
    for (const l of this.listeners) l(e);
  }
}
