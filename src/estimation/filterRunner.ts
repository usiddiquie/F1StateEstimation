import type { Estimate, Estimator, FilterContext, InitialGuess } from "./estimator";
import type { EstimatorKind } from "./kinds";
import { isLidarMatching } from "./lidarUpdate";
import type { ImuMeasurement, LidarMeasurement, WheelSpeedMeasurement } from "./measurements";
import { compare, ErrorStats, type ErrorSample, type Truth } from "./metrics";
import { ParticleFilter } from "./particleFilter";
import type { FilterSnapshot, LidarUpdateEvent, Pose } from "./snapshot";
import { Ukf } from "./ukf";

/**
 * What a filter is fed: one measurement, in time order. With each IMU sample
 * comes the true pose at that moment, and now and then (20 Hz) the full truth
 * to judge the filter by. The filter itself never sees either: they are for
 * the bookkeeping round it (see FilterRunner).
 */
export type FilterInput =
  | { kind: "imu"; m: ImuMeasurement; pose: Pose; truth?: Truth }
  | { kind: "wheelSpeeds"; m: WheelSpeedMeasurement }
  | { kind: "lidar"; m: LidarMeasurement };

/** What a runner has to tell since it was last asked. */
export interface RunnerReport {
  /** its errors, each time it was judged */
  samples: ErrorSample[];
  /** what it made of each lidar scan */
  lidarUpdates: LidarUpdateEvent[];
}

/**
 * One running filter and the bookkeeping round it: feeds it its inputs, judges
 * it against the truth when told to, and keeps what the screen is shown of it.
 *
 * The same code runs a filter in the page (FilterBank) or in a web worker of
 * its own (filterWorker.ts).
 */
export class FilterRunner {
  readonly id: string;
  readonly kind: EstimatorKind;
  readonly estimator: Estimator;
  /** its estimate at the last comparison */
  latest: Estimate | null = null;
  /** its errors at the last comparison */
  error: ErrorSample | null = null;
  /** error statistics since they were last taken (see FilterBank.takeStats) */
  stats = new ErrorStats();
  /** the true pose at its last step (its last IMU sample) */
  private pose: Pose = { x: 0, y: 0, heading: 0 };
  private scansTaken = 0;
  private report: RunnerReport = { samples: [], lidarUpdates: [] };

  constructor(kind: EstimatorKind, ctx: FilterContext, start: InitialGuess) {
    this.id = kind.id;
    this.kind = kind;
    this.estimator = kind.create(ctx);
    this.estimator.reset(start);
  }

  take(input: FilterInput): void {
    const f = this.estimator;
    switch (input.kind) {
      case "imu":
        f.onImu(input.m);
        this.pose = input.pose;
        if (input.truth) this.judge(input.truth);
        break;
      case "wheelSpeeds":
        f.onWheelSpeeds(input.m);
        break;
      case "lidar":
        f.onLidar(input.m);
        this.scansTaken++;
        if (isLidarMatching(f) && f.lastUpdate) {
          const event: LidarUpdateEvent = { id: this.id, report: f.lastUpdate };
          if (f instanceof ParticleFilter) event.resample = f.lastResample;
          this.report.lidarUpdates.push(event);
        }
        break;
    }
  }

  /** What happened since the last call. */
  takeReport(): RunnerReport {
    const r = this.report;
    this.report = { samples: [], lidarUpdates: [] };
    return r;
  }

  /** What the screen is shown of the filter now (see FilterSnapshot). */
  snapshot(): FilterSnapshot {
    const f = this.estimator;
    return {
      id: this.id,
      estimate: f.estimate(),
      truthAtStep: { ...this.pose },
      error: this.error,
      sigmaPoints: f instanceof Ukf ? f.sigmaPoints() : undefined,
      particles: f instanceof ParticleFilter ? f.particleStates() : undefined,
      lidar: isLidarMatching(f) ? f.lastUpdate : undefined,
      lidarScans: { taken: this.scansTaken, skipped: 0 },
    };
  }

  private judge(truth: Truth): void {
    this.latest = this.estimator.estimate();
    this.error = compare(this.latest, truth);
    this.stats.add(this.error);
    this.report.samples.push(this.error);
  }
}
