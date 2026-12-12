import { DeadReckoning } from "./deadReckoning";
import { STATE, STATE_SIZE, type FilterContext, type InitialGuess } from "./estimator";
import { symmetrize, type Matrix } from "./linalg";
import type { LidarMeasurement } from "./measurements";
import { expectedBeams, type ExpectedBeam } from "./models/lidar";

export interface EkfOptions {
  /** about how many beams of each scan to use (spread evenly round the car) */
  beamsPerScan: number;
  /** reject a beam whose reading is more than this many standard deviations from what was expected */
  gate: number;
  /**
   * ignore beams meeting the wall at a shallower angle than this: cosine of the
   * angle from the wall's normal. 0.25 is about 75°; beyond that the range
   * changes so fast with heading that the linear model breaks down.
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

export const DEFAULT_EKF_OPTIONS: EkfOptions = {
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
  /** the range expected from the estimated pose (moved along by earlier beams) [m] */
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

/**
 * Extended Kalman filter.
 *
 * Predict (100 Hz, with every IMU sample): exactly as dead reckoning, pushing the
 * mean through the motion model and the covariance through its Jacobians.
 *
 * Correct (10 Hz, with every lidar scan): for each chosen beam, the range it
 * should read from the estimated pose (cast against the map), and how that range
 * changes with the pose (one row H of the Jacobian). Then, beam by beam:
 *
 *   innovation ν = measured − expected             how surprised the filter is
 *   S = H P Hᵀ + R                                 how surprised it should be
 *   K = P Hᵀ / S                                   how much to move each state entry
 *   mean += K ν
 *   P = (I − K H) P (I − K H)ᵀ + K R Kᵀ            (Joseph form: stays symmetric
 *                                                  and positive even with rounding)
 *
 * All beams are linearised once, at the pose before the scan, and each beam's
 * expected range is moved along by H × (how far earlier beams moved the mean):
 * the same answer as one big update with all beams at once, without inverting a
 * 36 × 36 matrix.
 *
 * A beam whose innovation is more than `gate` standard deviations out is
 * rejected: it has probably hit a different wall from the expected one, and
 * believing it would drag the estimate away. But if most of a scan is rejected,
 * the filter has become overconfident (the car did something the motion model
 * didn't expect): rejecting everything would lock it out for good, so it widens
 * its uncertainty and tries again.
 *
 * The lidar sees only walls, so the update pins down what walls can: the
 * distance to each side and the heading relative to them. On a straight, how
 * far along the car is stays unknown, and the 3σ ellipse stretches along the
 * track until the next corner.
 */
export class Ekf extends DeadReckoning {
  override readonly name: string = "EKF";
  readonly options: EkfOptions;
  lastUpdate: LidarUpdateReport | null = null;
  private scans = 0;

  constructor(ctx: FilterContext, options: Partial<EkfOptions> = {}) {
    super(ctx);
    this.options = { ...DEFAULT_EKF_OPTIONS, ...options };
  }

  override reset(start: InitialGuess): void {
    super.reset(start);
    this.lastUpdate = null;
    this.scans = 0;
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
    const expected = expectedBeams(this.ctx.map, this.ctx.lidar, prior, n, chosen);
    let report = this.update(m, prior, expected, chosen.length);
    let inflations = 0;
    while (report.rejected.length > o.lostShare * (report.used.length + report.rejected.length) &&
      inflations < o.maxInflations) {
      inflations++;
      this.mean = prior.slice();
      this.cov = priorCov.map((row) => row.map((v) => v * o.inflation ** inflations));
      report = this.update(m, prior, expected, chosen.length);
    }
    report.inflations = inflations;
    this.lastUpdate = report;
  }

  /** One pass of the beam-by-beam update, from the current mean and covariance. */
  private update(m: LidarMeasurement, prior: number[], expected: ExpectedBeam[], chosen: number): LidarUpdateReport {
    const o = this.options;
    const R = this.ctx.lidarNoise.rangeNoise ** 2 + o.modelError ** 2;
    const h = prior[STATE.heading];
    const report: LidarUpdateReport = {
      t: m.t,
      originX: prior[STATE.x] + this.ctx.lidar.mountForward * Math.cos(h),
      originY: prior[STATE.y] + this.ctx.lidar.mountForward * Math.sin(h),
      used: [], rejected: [], skipped: chosen - expected.length, inflations: 0,
    };
    const beamStep = (2 * Math.PI) / m.ranges.length;

    for (const b of expected) {
      const z = m.ranges[b.beam];
      if (!Number.isFinite(z) || b.incidence < o.minIncidence) {
        report.skipped++;
        continue;
      }
      // expected range, moved along by what earlier beams did to the mean
      let predicted = b.range;
      for (let j = 0; j < STATE_SIZE; j++) predicted += b.H[j] * (this.mean[j] - prior[j]);
      const nu = z - predicted;

      const PHt = this.cov.map((row) => row.reduce((acc, v, j) => acc + v * b.H[j], 0));
      const S = b.H.reduce((acc, hj, j) => acc + hj * PHt[j], 0) + R;
      const match: BeamMatch = {
        beam: b.beam, angle: h + b.beam * beamStep, expected: predicted, measured: z,
        innovation: nu, normalized: nu / Math.sqrt(S),
      };
      if (nu * nu > o.gate * o.gate * S) {
        report.rejected.push(match);
        continue;
      }
      const K = PHt.map((v) => v / S);
      for (let j = 0; j < STATE_SIZE; j++) this.mean[j] += K[j] * nu;
      this.cov = josephUpdate(this.cov, K, b.H, R);
      report.used.push(match);
    }
    return report;
  }
}

/** P ← (I − K H) P (I − K H)ᵀ + K R Kᵀ for one scalar measurement. */
function josephUpdate(P: Matrix, K: number[], H: number[], R: number): Matrix {
  const n = P.length;
  // A = I − K H
  const A = Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => (i === j ? 1 : 0) - K[i] * H[j]));
  const AP = A.map((row) => P[0].map((_, j) => row.reduce((acc, v, k) => acc + v * P[k][j], 0)));
  const out = AP.map((row) => A.map((arow) => row.reduce((acc, v, k) => acc + v * arow[k], 0)));
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) out[i][j] += K[i] * R * K[j];
  return symmetrize(out);
}
