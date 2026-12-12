import { DeadReckoning } from "./deadReckoning";
import type { Estimator, FilterContext, InitialGuess } from "./estimator";
import type { LidarMeasurement } from "./measurements";

/** How a filter uses the lidar: the same choices for every filter that does. */
export interface LidarUpdateOptions {
  /** about how many beams of each scan to use (spread evenly round the car) */
  beamsPerScan: number;
  /** reject a beam whose reading is more than this many standard deviations from what was expected */
  gate: number;
  /**
   * ignore beams meeting the wall at a shallower angle than this: cosine of the
   * angle from the wall's normal. 0.25 is about 75°; beyond that the range
   * changes so fast with heading that the beam is little use.
   */
  minIncidence: number;
  /**
   * error of the map and model, added to the lidar's own range noise [m]: the
   * walls are straight segments between survey points, and the model ignores
   * that the car tilts
   */
  modelError: number;
  /**
   * If more than this share of a scan's usable beams is rejected, the beams are
   * not the problem: the filter is more sure of its pose than it should be. It
   * then widens its uncertainty by `inflation` and tries the scan again (up to
   * `maxInflations` times).
   */
  lostShare: number;
  inflation: number;
  maxInflations: number;
}

export const DEFAULT_LIDAR_UPDATE_OPTIONS: LidarUpdateOptions = {
  beamsPerScan: 36,
  gate: 3,
  minIncidence: 0.25,
  modelError: 0.01,
  lostShare: 0.5,
  inflation: 4,
  maxInflations: 3,
};

/** One beam of a lidar update: what the filter expected, and what it got. */
export interface BeamMatch {
  /** which beam of the scan */
  beam: number;
  /** its direction in the world, from the estimated heading [rad] */
  angle: number;
  /** the range expected from the estimate [m] */
  expected: number;
  /** the range the lidar read [m] */
  measured: number;
  /** measured − expected [m] */
  innovation: number;
  /** the innovation in the filter's own standard deviations */
  normalized: number;
}

/** What the last lidar update did, for plots and drawing. */
export interface LidarUpdateReport {
  t: number;
  /** where the filter thought the lidar was when the scan came in */
  originX: number;
  originY: number;
  /** beams used */
  used: BeamMatch[];
  /** beams rejected by the gate (probably hitting something other than expected) */
  rejected: BeamMatch[];
  /** beams with no reading, nothing expected, or too grazing to use */
  skipped: number;
  /** how many times the uncertainty had to be widened before the scan fitted */
  inflations: number;
}

/** A filter that reports its lidar updates (for the plots and the beam view). */
export interface LidarMatching extends Estimator {
  readonly lastUpdate: LidarUpdateReport | null;
}

export function isLidarMatching(e: Estimator): e is LidarMatching {
  return "lastUpdate" in e;
}

/**
 * What every lidar-using filter shares: it predicts as dead reckoning does
 * (unless it overrides `step`), and with each scan it picks the beams to use
 * and runs its own `correct`. If that rejects most of them, it widens its
 * uncertainty and tries again: rejecting everything would lock it out for good.
 */
export abstract class LidarFilter extends DeadReckoning implements LidarMatching {
  readonly options: LidarUpdateOptions;
  lastUpdate: LidarUpdateReport | null = null;
  private scans = 0;

  constructor(ctx: FilterContext, options: Partial<LidarUpdateOptions> = {}) {
    super(ctx);
    this.options = { ...DEFAULT_LIDAR_UPDATE_OPTIONS, ...options };
  }

  override reset(start: InitialGuess): void {
    super.reset(start);
    this.lastUpdate = null;
    this.scans = 0;
  }

  /** the lidar's range noise and the map's error together, as a variance [m²] */
  protected get rangeVariance(): number {
    return this.ctx.lidarNoise.rangeNoise ** 2 + this.options.modelError ** 2;
  }

  override onLidar(m: LidarMeasurement): void {
    const o = this.options;
    const n = m.ranges.length;
    // every step-th beam, starting one further on each scan so that, over a
    // few scans, every direction gets used
    const step = Math.max(1, Math.round(n / o.beamsPerScan));
    const offset = this.scans++ % step;
    const chosen: number[] = [];
    for (let i = offset; i < n; i += step) chosen.push(i);

    const prior = this.mean.slice();
    const priorCov = this.cov;
    let report = this.correct(m, chosen);
    let inflations = 0;
    while (report.rejected.length > o.lostShare * (report.used.length + report.rejected.length) &&
      inflations < o.maxInflations) {
      inflations++;
      this.mean = prior.slice();
      this.cov = priorCov.map((row) => row.map((v) => v * o.inflation ** inflations));
      report = this.correct(m, chosen);
    }
    report.inflations = inflations;
    this.lastUpdate = report;
  }

  /** Correct the mean and covariance with the `chosen` beams of scan `m`. */
  protected abstract correct(m: LidarMeasurement, chosen: number[]): LidarUpdateReport;
}
