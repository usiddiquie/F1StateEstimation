import { STATE, STATE_SIZE, type FilterContext } from "./estimator";
import { LidarFilter, type BeamMatch, type LidarUpdateOptions, type LidarUpdateReport } from "./lidarUpdate";
import { cholesky, choleskySolve, symmetrize, type Matrix, type Vector } from "./linalg";
import type { LidarMeasurement } from "./measurements";
import { expectedBeams, predictedRanges } from "./models/lidar";
import { INPUTS, predictState, SLIDE_ERROR_TIME, slideErrorSigma, type OdometryInput } from "./models/motion";
import { angleDiff } from "../sim/angles";

/**
 * Unscented Kalman filter.
 *
 * Where the EKF pushes the mean through a model and the covariance through
 * the model's derivatives (a straight-line approximation), the UKF never
 * takes a derivative. It picks a handful of "sigma points": the mean, and a
 * pair on either side of it along each direction of the covariance's square
 * root, as far out as the spread. It pushes every point through the real,
 * curved model, and takes the mean and covariance of where they land. For a
 * model that bends within the spread (the heading turning the direction of
 * travel, a beam's range changing faster as it grazes a wall) that is
 * accurate to the second order where the EKF is only to the first.
 *
 * Predict (100 Hz): the sigma points are spread over the state and over the
 * noise of the five inputs (gyro, wheel speed, three accelerations), 2 × 11 + 1
 * = 23 points, each moved by the motion model with its own perturbed inputs.
 * The drift of the gyro bias and of the slide error is added as plain noise.
 *
 * Correct (10 Hz, with every lidar scan): 13 sigma points over the state, and
 * for each the ranges the chosen beams should read from its pose (cast against
 * the map). Their spread, plus the lidar's noise, is how surprised the filter
 * should be by each beam (S), and how they move with each state entry is how
 * a surprise should move the estimate (the cross-covariance). All the beams go
 * in at once:
 *
 *   K = Pxz S⁻¹,   mean += K (measured − expected),   P −= K S Kᵀ
 *
 * Beams more than `gate` σ out are rejected first, and the rest used; if most
 * are rejected, LidarFilter widens the uncertainty and tries again.
 */
export class Ukf extends LidarFilter {
  override readonly name: string = "UKF";
  readonly spread: SigmaSpread;

  constructor(ctx: FilterContext, options: Partial<LidarUpdateOptions> = {}, spread: Partial<SigmaSpread> = {}) {
    super(ctx, options);
    this.spread = { ...DEFAULT_SIGMA_SPREAD, ...spread };
  }

  /** The sigma points of the current estimate, for drawing (state vectors). */
  sigmaPoints(): Vector[] {
    return sigmaPoints(this.mean, this.cov, this.spread).points;
  }

  protected override step(u: OdometryInput, dt: number): void {
    const n = STATE_SIZE, m = INPUTS.length;
    const inputSigma = [this.noise.gyro, this.noise.wheelSpeed, this.noise.accel, this.noise.accel, this.noise.accel];
    // the state and the input noise, stacked: their covariance is block
    // diagonal, so its square root is the state's and the inputs' σ side by side
    const L = n + m;
    const w = weights(L, this.spread);
    const root = squareRoot(this.cov);
    const points: Vector[] = [predictState(this.mean, u, dt, this.ctx.car, this.slip)];
    const push = (offset: Vector, du: number[]) => {
      const s = this.mean.map((v, i) => v + offset[i]);
      const uu = { ...u };
      INPUTS.forEach((k, i) => (uu[k] += du[i]));
      points.push(predictState(s, uu, dt, this.ctx.car, this.slip));
    };
    const zeroInputs = new Array<number>(m).fill(0);
    const zeroState = new Array<number>(n).fill(0);
    for (let j = 0; j < n; j++) {
      const col = root.map((row) => row[j] * w.scale);
      push(col, zeroInputs);
      push(col.map((v) => -v), zeroInputs);
    }
    for (let k = 0; k < m; k++) {
      const du = zeroInputs.slice();
      du[k] = inputSigma[k] * w.scale;
      push(zeroState, du);
      du[k] = -du[k];
      push(zeroState, du);
    }
    const { mean, cov } = meanAndCovariance(points, w);

    // the states that drift by themselves: noise with nothing to push through
    const usage = this.slip.at(u.forwardAccel, u.lateralAccel, u.verticalAccel, mean[STATE.speedScale] * u.wheelSpeed).usage;
    cov[STATE.gyroBias][STATE.gyroBias] += this.noise.gyroBiasWalk ** 2 * dt;
    cov[STATE.slideError][STATE.slideError] += slideErrorSigma(usage) ** 2 * (1 - Math.exp((-2 * dt) / SLIDE_ERROR_TIME));
    this.mean = mean;
    this.cov = symmetrize(cov);
  }

  protected correct(m: LidarMeasurement, chosen: number[]): LidarUpdateReport {
    const o = this.options;
    const n = m.ranges.length;
    const h = this.mean[STATE.heading];
    const report: LidarUpdateReport = {
      t: m.t,
      originX: this.mean[STATE.x] + this.ctx.lidar.mountForward * Math.cos(h),
      originY: this.mean[STATE.y] + this.ctx.lidar.mountForward * Math.sin(h),
      used: [], rejected: [], skipped: 0, inflations: 0,
    };

    // beams worth trying: a reading, and (from the mean) a wall met not too
    // obliquely: past that the sigma points can land on different walls
    const fromMean = new Map(expectedBeams(this.ctx.map, this.ctx.lidar, this.mean, n, chosen).map((b) => [b.beam, b]));
    let beams = chosen.filter((i) => {
      const b = fromMean.get(i);
      return Number.isFinite(m.ranges[i]) && b !== undefined && b.incidence >= o.minIncidence;
    });

    const { points, weights: w } = sigmaPoints(this.mean, this.cov, this.spread);
    const all = points.map((s) => predictedRanges(this.ctx.map, this.ctx.lidar, s, n, beams));
    // ...and every sigma point sees a wall along it
    const seen = beams.map((_, j) => all.every((z) => Number.isFinite(z[j])));
    let Z = all.map((z) => z.filter((_, j) => seen[j]));
    beams = beams.filter((_, j) => seen[j]);
    report.skipped = chosen.length - beams.length;

    // what to expect, and how surprised to be, beam by beam
    let { zMean, S, Pxz } = this.statistics(points, Z, w);
    const beamStep = (2 * Math.PI) / n;
    const matches: BeamMatch[] = beams.map((beam, j) => {
      const nu = m.ranges[beam] - zMean[j];
      return {
        beam, angle: h + beam * beamStep, expected: zMean[j], measured: m.ranges[beam],
        innovation: nu, normalized: nu / Math.sqrt(S[j][j]),
      };
    });
    const keep = matches.map((b) => Math.abs(b.normalized) <= o.gate);
    report.used = matches.filter((_, j) => keep[j]);
    report.rejected = matches.filter((_, j) => !keep[j]);
    if (report.used.length === 0) return report;
    if (report.rejected.length > 0) {
      Z = Z.map((z) => z.filter((_, j) => keep[j]));
      ({ zMean, S, Pxz } = this.statistics(points, Z, w));
    }

    // K = Pxz S⁻¹, one row per state entry (S is symmetric)
    const Ls = cholesky(S);
    const K = Pxz.map((row) => choleskySolve(Ls, row));
    const nu = report.used.map((b) => b.innovation);
    for (let i = 0; i < STATE_SIZE; i++) this.mean[i] += K[i].reduce((acc, k, j) => acc + k * nu[j], 0);
    // P −= K S Kᵀ = K Pxzᵀ
    this.cov = symmetrize(this.cov.map((row, i) => row.map((v, j) =>
      v - K[i].reduce((acc, k, q) => acc + k * Pxz[j][q], 0))));
    return report;
  }

  /** Mean of the predicted ranges, their covariance plus noise, and the state–range cross-covariance. */
  private statistics(points: Vector[], Z: number[][], w: Weights): { zMean: number[]; S: Matrix; Pxz: Matrix } {
    const k = Z[0].length;
    const zMean = new Array<number>(k).fill(0);
    Z.forEach((z, p) => z.forEach((v, j) => (zMean[j] += w.mean[p] * v)));
    const S = Array.from({ length: k }, (_, i) => Array.from({ length: k }, (_, j) => (i === j ? this.rangeVariance : 0)));
    const Pxz = Array.from({ length: STATE_SIZE }, () => new Array<number>(k).fill(0));
    points.forEach((s, p) => {
      const dz = Z[p].map((v, j) => v - zMean[j]);
      const dx = difference(s, this.mean);
      for (let i = 0; i < k; i++) for (let j = 0; j < k; j++) S[i][j] += w.cov[p] * dz[i] * dz[j];
      for (let i = 0; i < STATE_SIZE; i++) for (let j = 0; j < k; j++) Pxz[i][j] += w.cov[p] * dx[i] * dz[j];
    });
    return { zMean, S, Pxz };
  }
}

/**
 * How far out the sigma points go, in the usual (α, β, κ) form: with n
 * dimensions they sit at α √(n + κ) standard deviations. β = 2 makes the
 * covariance exact for a Gaussian's fourth moment. α = 1, κ = 0 puts them at
 * √n σ (2.4σ for the state, 3.3σ with the inputs) and weights the centre point
 * zero for the mean: no negative weights, so the covariance can't lose its
 * positiveness to rounding.
 */
export interface SigmaSpread {
  alpha: number;
  beta: number;
  kappa: number;
}

export const DEFAULT_SIGMA_SPREAD: SigmaSpread = { alpha: 1, beta: 2, kappa: 0 };

interface Weights {
  /** how far out the points go, in standard deviations */
  scale: number;
  mean: number[];
  cov: number[];
}

function weights(n: number, { alpha, beta, kappa }: SigmaSpread): Weights {
  const lambda = alpha * alpha * (n + kappa) - n;
  const wi = 1 / (2 * (n + lambda));
  const mean = [lambda / (n + lambda), ...new Array<number>(2 * n).fill(wi)];
  const cov = [lambda / (n + lambda) + 1 - alpha * alpha + beta, ...new Array<number>(2 * n).fill(wi)];
  return { scale: Math.sqrt(n + lambda), mean, cov };
}

/** The 2n + 1 sigma points of (mean, cov), and their weights. */
function sigmaPoints(mean: Vector, cov: Matrix, spread: SigmaSpread): { points: Vector[]; weights: Weights } {
  const n = mean.length;
  const w = weights(n, spread);
  const root = squareRoot(cov);
  const points = [mean.slice()];
  for (let j = 0; j < n; j++) {
    points.push(mean.map((v, i) => v + w.scale * root[i][j]));
    points.push(mean.map((v, i) => v - w.scale * root[i][j]));
  }
  return { points, weights: w };
}

/** Cholesky factor, nudging the diagonal up if rounding has made the covariance lose positiveness. */
function squareRoot(cov: Matrix): Matrix {
  for (let jitter = 0; ; jitter = jitter === 0 ? 1e-15 : jitter * 100) {
    try {
      return cholesky(jitter === 0 ? cov : cov.map((row, i) => row.map((v, j) => (i === j ? v + jitter * (1 + v) : v))));
    } catch (e) {
      if (jitter > 1e-6) throw e;
    }
  }
}

/** a − b, with the heading difference taken the short way round. */
function difference(a: Vector, b: Vector): Vector {
  const d = a.map((v, i) => v - b[i]);
  d[STATE.heading] = angleDiff(b[STATE.heading], a[STATE.heading]);
  return d;
}

/** Weighted mean and covariance of sigma points that have been through a model. */
function meanAndCovariance(points: Vector[], w: Weights): { mean: Vector; cov: Matrix } {
  const n = points[0].length;
  // headings averaged as offsets from the first point's, so ±π can't split them
  const ref = points[0];
  const mean = new Array<number>(n).fill(0);
  points.forEach((p, k) => difference(p, ref).forEach((v, i) => (mean[i] += w.mean[k] * v)));
  for (let i = 0; i < n; i++) mean[i] += ref[i];
  const cov = Array.from({ length: n }, () => new Array<number>(n).fill(0));
  points.forEach((p, k) => {
    const d = difference(p, mean);
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) cov[i][j] += w.cov[k] * d[i] * d[j];
  });
  return { mean, cov };
}
