import type { Estimate } from "./estimator";
import type { LidarUpdateReport } from "./lidarUpdate";
import type { ErrorSample } from "./metrics";
import type { ResampleReport } from "./particleFilter";

/**
 * What the screen is shown of the filters.
 *
 * The drawings, plots and HUD never touch a filter itself: once a frame they
 * are handed a snapshot of each running filter, and they listen for the
 * filters' events, all through a FilterFeed. Snapshots and events are plain
 * data (no methods, nothing that points back into a filter), so they could as
 * well come from filters running somewhere else, such as a web worker.
 */

/** Where the car is and which way it points, in the world: [m], [rad]. */
export interface Pose {
  x: number;
  y: number;
  heading: number;
}

/** One running filter, as of its last measurement. */
export interface FilterSnapshot {
  /** which filter (see ESTIMATOR_KINDS) */
  id: string;
  estimate: Estimate;
  /**
   * The true pose when the filter last stepped (its last IMU sample). The
   * screen is drawn later, when the car has moved on by up to 0.8 m: to see
   * the filter's error, compare its estimate with this.
   */
  truthAtStep: Pose;
  /** its errors at the last comparison with the truth, or null before the first */
  error: ErrorSample | null;
  /** for a UKF: its sigma points, each a state vector */
  sigmaPoints?: number[][];
  /** for a particle filter: its particles' states, STATE_SIZE numbers each, one after another */
  particles?: Float64Array;
  /** for a filter that uses the lidar: what it made of the last scan, or null before the first */
  lidar?: LidarUpdateReport | null;
  /**
   * Lidar scans since it started: taken in, and skipped because it was still
   * busy with earlier measurements when they came (only a filter in a web
   * worker skips any; see WorkerBank)
   */
  lidarScans: { taken: number; skipped: number };
}

/** A filter that uses the lidar has just taken in a scan. */
export interface LidarUpdateEvent {
  /** which filter */
  id: string;
  report: LidarUpdateReport;
  /** for a particle filter: its last resampling, or null if it hasn't resampled yet */
  resample?: ResampleReport | null;
}

/**
 * Where the screen gets the filters from: their snapshots, their events, and
 * the few things the control panel can ask of them.
 */
export interface FilterFeed {
  /** A snapshot of each running filter, by id, in the order they were turned on. */
  snapshots(): ReadonlyMap<string, FilterSnapshot>;
  isRunning(id: string): boolean;
  /** Start or stop running the filter `id`. */
  enable(id: string, on: boolean): void;
  /** Every filter starts again from a fresh guess at where the car is now. */
  reset(): void;
  /** Call `listener` with each filter's errors whenever they are compared with the truth (20 Hz). */
  onSample(listener: (id: string, e: ErrorSample) => void): void;
  /** Call `listener` each time a filter that uses the lidar has taken in a scan. */
  onLidarUpdate(listener: (e: LidarUpdateEvent) => void): void;
  /** Call `listener` whenever the filters start again. */
  onReset(listener: () => void): void;
}
