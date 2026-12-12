import { STATE, STATE_SIZE } from "./estimator";
import { LidarFilter, type BeamMatch, type LidarUpdateReport } from "./lidarUpdate";
import { symmetrize, type Matrix } from "./linalg";
import type { LidarMeasurement } from "./measurements";
import { expectedBeams } from "./models/lidar";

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
 * believing it would drag the estimate away. (If most of a scan is rejected,
 * LidarFilter widens the uncertainty and tries again.)
 *
 * The lidar sees only walls, so the update pins down what walls can: the
 * distance to each side and the heading relative to them. On a straight, how
 * far along the car is stays unknown, and the 3σ ellipse stretches along the
 * track until the next corner.
 */
export class Ekf extends LidarFilter {
  override readonly name: string = "EKF";

  /** The beam-by-beam update, linearised at the current mean. */
  protected correct(m: LidarMeasurement, chosen: number[]): LidarUpdateReport {
    const prior = this.mean.slice();
    const expected = expectedBeams(this.ctx.map, this.ctx.lidar, prior, m.ranges.length, chosen);
    const o = this.options;
    const R = this.rangeVariance;
    const h = prior[STATE.heading];
    const report: LidarUpdateReport = {
      t: m.t,
      originX: prior[STATE.x] + this.ctx.lidar.mountForward * Math.cos(h),
      originY: prior[STATE.y] + this.ctx.lidar.mountForward * Math.sin(h),
      used: [], rejected: [], skipped: chosen.length - expected.length, inflations: 0,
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
