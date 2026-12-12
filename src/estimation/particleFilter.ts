import { angleDiff } from "../sim/angles";
import { Random } from "../sim/random";
import { STATE, STATE_SIZE, type Estimate, type FilterContext, type InitialGuess } from "./estimator";
import {
  chooseBeams, DEFAULT_LIDAR_UPDATE_OPTIONS, type BeamMatch, type LidarMatching, type LidarUpdateOptions,
  type LidarUpdateReport,
} from "./lidarUpdate";
import { squareRoot, type Matrix, type Vector } from "./linalg";
import type { ImuMeasurement, LidarMeasurement, WheelSpeedMeasurement } from "./measurements";
import { BeamSubset } from "./models/lidar";
import {
  INPUTS, motionNoiseFrom, predictState, RearSlip, SLIDE_ERROR_TIME, slideErrorSigma, wheelSpeedOf,
  type MotionNoise, type OdometryInput,
} from "./models/motion";

export interface ParticleOptions {
  /** how many particles */
  particles: number;
  /** resample when the effective number of particles falls below this share of them */
  resampleBelow: number;
  /**
   * After resampling, each particle is nudged by this many times the cloud's
   * spread (and pulled that much towards the cloud's mean, so the spread stays
   * the same): copies of one particle then become different guesses again.
   */
  roughening: number;
  /** most stages a scan's likelihood is taken in (see tempering in onLidar) */
  maxStages: number;
  /**
   * Random walks given to the gyro bias [rad/s per √s] and the speed scale
   * [per √s], which really are constant: every resampling keeps fewer of their
   * values, and with nothing to make new ones a cloud ends up with a single
   * value, right or wrong. A small drift keeps them alive.
   */
  biasDrift: number;
  scaleDrift: number;
  /** seed of the filter's own random numbers */
  seed: number;
}

export const DEFAULT_PARTICLE_OPTIONS: ParticleOptions = {
  particles: 500,
  resampleBelow: 0.5,
  roughening: 0.5,
  maxStages: 10,
  biasDrift: (0.002 * Math.PI) / 180,
  scaleDrift: 5e-5,
  seed: 11,
};

/** The states a scan that doesn't fit is blamed on. */
const POSE_STATES = [STATE.x, STATE.y, STATE.heading, STATE.slideError] as const;

/** How wide [m] the cloud may be widened when it can't place a scan (see onLidar). */
const MAX_LOST_SPREAD = 3;

/** The states that change slowly or not at all, which one scan says next to nothing about. */
const SLOW_STATES = [STATE.gyroBias, STATE.speedScale] as const;

/** What the last resampling did. */
export interface ResampleReport {
  t: number;
  /** the effective number of particles before it (1 / Σ w²), out of all of them */
  effective: number;
  /** how many different particles survived it */
  unique: number;
}

/**
 * Particle filter.
 *
 * Instead of a mean and a covariance, a cloud of particles: each a complete
 * guess at the state (position, heading, biases, slide error), each with a
 * weight saying how well it has explained the measurements so far.
 *
 * Predict (100 Hz): every particle is moved by the motion model with its own
 * random draw of the inputs' noise (and of the drifting states'), so the cloud
 * spreads the way the uncertainty grows. No derivatives, no Gaussian
 * assumption: a cloud can bend round a corner or split in two.
 *
 * Correct (10 Hz, with every lidar scan): each particle's weight is multiplied
 * by how likely the scan is from its pose: the chosen beams cast against the
 * map from there, compared with what the lidar read (a Gaussian on each
 * beam's difference). Beams far from what the whole cloud expects are
 * rejected first, as in the Kalman filters, and if most are, the cloud has
 * become too narrow: it is spread out and the scan tried again.
 *
 * Resample: after a few scans most weight sits on a few particles, and the
 * rest are wasted. When the effective number (1 / Σ w²) falls below half, a
 * new cloud is drawn from the old in proportion to weight (systematic
 * resampling): good guesses are copied, bad ones dropped. Then roughening
 * (Liu and West's shrinkage) nudges each copy apart, or the biases, which no
 * noise ever moves, would end up as a single value.
 *
 * The estimate is the cloud's weighted mean and covariance.
 */
export class ParticleFilter implements LidarMatching {
  readonly name: string = "particle filter";
  readonly options: LidarUpdateOptions & ParticleOptions;
  lastUpdate: LidarUpdateReport | null = null;
  lastResample: ResampleReport | null = null;
  private readonly ctx: FilterContext;
  private readonly noise: MotionNoise;
  private readonly slip: RearSlip;
  private readonly random: Random;
  private t = 0;
  /** the particles' states, one after another */
  private states: Float64Array;
  private weights: Float64Array;
  private wheelSpeed = 0;
  private lastInput: OdometryInput | null = null;
  private scans = 0;
  private cached: Estimate | null = null;

  constructor(ctx: FilterContext, options: Partial<LidarUpdateOptions & ParticleOptions> = {}) {
    this.ctx = ctx;
    this.options = { ...DEFAULT_LIDAR_UPDATE_OPTIONS, ...DEFAULT_PARTICLE_OPTIONS, ...options };
    this.noise = motionNoiseFrom(ctx.imuNoise, ctx.wheelSpeedNoise);
    this.slip = new RearSlip(ctx.car);
    this.random = new Random(this.options.seed);
    this.states = new Float64Array(this.options.particles * STATE_SIZE);
    this.weights = new Float64Array(this.options.particles);
  }

  get count(): number {
    return this.options.particles;
  }

  /** Particle i's state (a copy). */
  particle(i: number): Vector {
    return Array.from(this.states.subarray(i * STATE_SIZE, (i + 1) * STATE_SIZE));
  }

  /** Particle i's weight (they add up to 1). */
  weight(i: number): number {
    return this.weights[i];
  }

  reset(start: InitialGuess): void {
    this.t = start.t;
    this.wheelSpeed = 0;
    this.lastInput = null;
    this.lastUpdate = this.lastResample = null;
    this.scans = 0;
    const L = squareRoot(start.covariance);
    const z = new Array<number>(STATE_SIZE);
    for (let p = 0; p < this.count; p++) {
      for (let i = 0; i < STATE_SIZE; i++) z[i] = this.random.gaussian();
      for (let i = 0; i < STATE_SIZE; i++) {
        let v = start.mean[i];
        for (let j = 0; j <= i; j++) v += L[i][j] * z[j];
        this.states[p * STATE_SIZE + i] = v;
      }
    }
    this.weights.fill(1 / this.count);
    this.cached = null;
  }

  /** Inputs averaged over the step, as dead reckoning does. */
  onImu(m: ImuMeasurement): void {
    const dt = m.t - this.t;
    const now: OdometryInput = {
      gyroYaw: m.gyro[2], wheelSpeed: this.wheelSpeed,
      forwardAccel: m.accel[0], lateralAccel: m.accel[1], verticalAccel: m.accel[2],
    };
    const last = this.lastInput ?? now;
    this.lastInput = now;
    this.t = m.t;
    if (dt <= 0) return;
    const u = { ...now };
    for (const k of INPUTS) u[k] = (last[k] + now[k]) / 2;
    this.predict(u, dt);
  }

  onWheelSpeeds(m: WheelSpeedMeasurement): void {
    this.wheelSpeed = wheelSpeedOf(m);
  }

  private predict(u: OdometryInput, dt: number): void {
    const n = this.noise, r = this.random;
    const sigmas = [n.gyro, n.wheelSpeed, n.accel, n.accel, n.accel];
    const usage = this.slip.at(u.forwardAccel, u.lateralAccel, u.verticalAccel, u.wheelSpeed).usage;
    const biasStep = Math.hypot(n.gyroBiasWalk, this.options.biasDrift) * Math.sqrt(dt);
    const scaleStep = this.options.scaleDrift * Math.sqrt(dt);
    const slideStep = slideErrorSigma(usage) * Math.sqrt(1 - Math.exp((-2 * dt) / SLIDE_ERROR_TIME));
    const uu = { ...u };
    const s = new Array<number>(STATE_SIZE);
    for (let p = 0; p < this.count; p++) {
      const o = p * STATE_SIZE;
      for (let i = 0; i < STATE_SIZE; i++) s[i] = this.states[o + i];
      INPUTS.forEach((k, i) => (uu[k] = u[k] + r.gaussian(sigmas[i])));
      const next = predictState(s, uu, dt, this.ctx.car, this.slip);
      next[STATE.gyroBias] += r.gaussian(biasStep);
      next[STATE.speedScale] += r.gaussian(scaleStep);
      next[STATE.slideError] += r.gaussian(slideStep);
      for (let i = 0; i < STATE_SIZE; i++) this.states[o + i] = next[i];
    }
    this.cached = null;
  }

  onLidar(m: LidarMeasurement): void {
    const o = this.options;
    const n = m.ranges.length;
    const chosen = chooseBeams(n, o.beamsPerScan, this.scans++);
    const mean = this.estimate().mean;
    const h = mean[STATE.heading];
    const report: LidarUpdateReport = {
      t: m.t,
      originX: mean[STATE.x] + this.ctx.lidar.mountForward * Math.cos(h),
      originY: mean[STATE.y] + this.ctx.lidar.mountForward * Math.sin(h),
      used: [], rejected: [], skipped: 0, inflations: 0,
    };
    // beams worth trying: any with a reading. (Unlike the Kalman filters, no
    // check from the mean pose: the particles needn't agree, and their mean
    // can be somewhere no particle is, with no walls in sight.)
    const beams = chosen.filter((i) => Number.isFinite(m.ranges[i]));
    report.skipped = chosen.length - beams.length;
    this.lastUpdate = report;
    if (beams.length === 0) return;

    const subset = new BeamSubset(n, beams);
    const k = beams.length;
    const R = this.ctx.lidarNoise.rangeNoise ** 2 + o.modelError ** 2;
    const Z = new Float64Array(this.count * k);
    let matches: BeamMatch[] = [];
    let keep: boolean[] = [];
    for (let inflations = 0; ; inflations++) {
      this.castAll(subset, report.originX, report.originY, Z);
      // what the cloud expects each beam to read, and how spread its guesses are
      matches = beams.map((beam, j) => {
        let mz = 0, wsum = 0;
        for (let p = 0; p < this.count; p++) {
          const z = Z[p * k + j];
          if (Number.isFinite(z)) {
            mz += this.weights[p] * z;
            wsum += this.weights[p];
          }
        }
        mz /= wsum;
        let vz = 0;
        for (let p = 0; p < this.count; p++) {
          const z = Z[p * k + j];
          if (Number.isFinite(z)) vz += this.weights[p] * (z - mz) ** 2;
        }
        vz /= wsum;
        const nu = m.ranges[beam] - mz;
        return {
          beam, angle: h + (beam * 2 * Math.PI) / n, expected: mz, measured: m.ranges[beam],
          innovation: nu, normalized: nu / Math.sqrt(vz + R),
        };
      });
      keep = matches.map((b) => Math.abs(b.normalized) <= o.gate);
      const rejected = keep.filter((v) => !v).length;
      report.inflations = inflations;
      if (rejected <= o.lostShare * k || inflations >= o.maxInflations) break;
      this.spread(Math.sqrt(o.inflation));
    }
    report.used = matches.filter((_, j) => keep[j]);
    report.rejected = matches.filter((_, j) => !keep[j]);

    // reweight by how likely each particle makes the beams kept: a Gaussian on
    // each beam's difference. A particle that sees no wall where the lidar did
    // is as unlikely as one `gate` σ out.
    const logLikelihood = () => {
      const ll = new Float64Array(this.count);
      for (let p = 0; p < this.count; p++) {
        let q = 0;
        for (let j = 0; j < k; j++) {
          if (!keep[j]) continue;
          const z = Z[p * k + j];
          q += Number.isFinite(z) ? (m.ranges[beams[j]] - z) ** 2 / R : o.gate * o.gate;
        }
        ll[p] = -q / 2;
      }
      return ll;
    };

    // Tempering: if the whole likelihood at once would leave fewer than
    // `resampleBelow` of the particles effective (when the cloud is wide and
    // the lidar sharp, all the weight would land on the one or two particles
    // that happen to be nearest, and the cloud would collapse onto them), take
    // only the fraction of it that keeps that many, resample and roughen so the
    // cloud gathers where it points, cast again and take the next fraction.
    // If the stages run out first, the rest of the scan is left unused: better
    // than collapsing the cloud, and the next scan carries on from there.
    //
    // Each stage's resampling keeps the particles whose pose fits best, with
    // whatever gyro bias and speed scale they happen to carry; one scan says
    // next to nothing about those, but after a few stages only a handful of
    // ancestors' values would be left (and maybe all wrong). So after each
    // stage their spread is put back to what it was before the scan.
    const before = this.estimate().covariance;
    const slowSpread = SLOW_STATES.map((i) => before[i][i]);
    let remaining = 1;
    report.stages = 0;
    while (remaining > 0 && report.stages < o.maxStages) {
      const ll = logLikelihood();
      const target = o.resampleBelow * this.count;
      let beta = remaining;
      if (this.effectiveAfter(ll, beta) < target) {
        let lo = 0, hi = remaining;
        for (let it = 0; it < 30; it++) {
          const mid = (lo + hi) / 2;
          if (this.effectiveAfter(ll, mid) >= target) lo = mid;
          else hi = mid;
        }
        beta = Math.max(lo, remaining * 1e-3);
      }
      this.reweight(ll, beta);
      remaining -= beta;
      report.stages++;
      if (remaining <= 1e-12) break;
      this.resample(m.t, this.effective());
      this.restoreSpread(SLOW_STATES, slowSpread);
      this.castAll(subset, report.originX, report.originY, Z);
    }
    report.unused = Math.max(0, remaining);
    // Most of the scan unused: the car has done something the cloud didn't
    // cover (a slide the motion model didn't expect). Widen its pose a little
    // so the next scan finds particles where the car is; but only up to a
    // point, or a cloud that is lost would keep widening without end.
    if (report.unused > 0.5) {
      const c = this.estimate().covariance;
      if (Math.sqrt(c[STATE.x][STATE.x] + c[STATE.y][STATE.y]) < MAX_LOST_SPREAD) this.spread(1 + report.unused);
    }
    const effective = this.effective();
    if (effective < o.resampleBelow * this.count) this.resample(m.t, effective);
  }

  /** The effective number of particles, 1 / Σ w². */
  private effective(): number {
    let sumSq = 0;
    for (let p = 0; p < this.count; p++) sumSq += this.weights[p] ** 2;
    return 1 / sumSq;
  }

  /** What the effective number would be after multiplying the weights by likelihood^beta. */
  private effectiveAfter(ll: Float64Array, beta: number): number {
    let best = -Infinity;
    for (let p = 0; p < this.count; p++) best = Math.max(best, Math.log(this.weights[p]) + beta * ll[p]);
    let sum = 0, sumSq = 0;
    for (let p = 0; p < this.count; p++) {
      const w = Math.exp(Math.log(this.weights[p]) + beta * ll[p] - best);
      sum += w;
      sumSq += w * w;
    }
    return (sum * sum) / sumSq;
  }

  /** Multiply the weights by likelihood^beta and normalise them. */
  private reweight(ll: Float64Array, beta: number): void {
    let best = -Infinity;
    const logw = new Float64Array(this.count);
    for (let p = 0; p < this.count; p++) {
      logw[p] = Math.log(this.weights[p]) + beta * ll[p];
      if (logw[p] > best) best = logw[p];
    }
    let total = 0;
    for (let p = 0; p < this.count; p++) total += this.weights[p] = Math.exp(logw[p] - best);
    for (let p = 0; p < this.count; p++) this.weights[p] /= total;
    this.cached = null;
  }

  /** Cast the beam subset from every particle's lidar into Z (particle by particle). */
  private castAll(subset: BeamSubset, cx: number, cy: number, Z: Float64Array): void {
    const k = subset.beams.length;
    const lidar = this.ctx.lidar;
    // one map lookup for the whole cloud: round its mean, wide enough for its spread
    let reach = 0;
    for (let p = 0; p < this.count; p++) {
      const o = p * STATE_SIZE;
      reach = Math.max(reach, Math.hypot(this.states[o + STATE.x] - cx, this.states[o + STATE.y] - cy));
    }
    const segments = this.ctx.map.near(cx, cy, lidar.maxRange + reach + lidar.mountForward);
    const out = new Float64Array(k);
    for (let p = 0; p < this.count; p++) {
      const o = p * STATE_SIZE;
      const hp = this.states[o + STATE.heading];
      const px = this.states[o + STATE.x] + lidar.mountForward * Math.cos(hp);
      const py = this.states[o + STATE.y] + lidar.mountForward * Math.sin(hp);
      subset.cast(segments, px, py, hp, lidar.maxRange, out);
      Z.set(out, p * k);
    }
  }

  /**
   * Widen the cloud's spread in each of the `dims` back up to `variances`
   * (scaling each particle's offset from the mean; never narrowing).
   */
  private restoreSpread(dims: readonly number[], variances: readonly number[]): void {
    const { mean, covariance } = this.estimate();
    dims.forEach((i, k) => {
      const now = covariance[i][i];
      if (now <= 0 || now >= variances[k]) return;
      const factor = Math.min(10, Math.sqrt(variances[k] / now));
      for (let p = 0; p < this.count; p++) {
        const o = p * STATE_SIZE + i;
        this.states[o] = mean[i] + factor * (this.states[o] - mean[i]);
      }
    });
    this.cached = null;
  }

  /**
   * Spread the cloud's pose (and slide) `factor` times wider about its mean:
   * it had become overconfident. The gyro bias and speed scale are left be,
   * since a scan that doesn't fit says nothing about them.
   */
  private spread(factor: number): void {
    const mean = this.estimate().mean;
    for (let p = 0; p < this.count; p++) {
      const o = p * STATE_SIZE;
      for (const i of POSE_STATES) {
        const d = i === STATE.heading ? angleDiff(mean[i], this.states[o + i]) : this.states[o + i] - mean[i];
        this.states[o + i] = mean[i] + factor * d;
      }
    }
    this.cached = null;
  }

  /**
   * Systematic resampling: one random offset, then N evenly spaced pointers
   * into the running sum of the weights, so each particle is copied about
   * N × weight times. Then roughening.
   */
  private resample(t: number, effective: number): void {
    const N = this.count;
    const { mean, covariance } = this.estimate();
    const old = this.states.slice();
    const parents = new Int32Array(N);
    const u0 = this.random.uniform() / N;
    let cum = this.weights[0], i = 0;
    for (let p = 0; p < N; p++) {
      const u = u0 + p / N;
      while (u > cum && i < N - 1) cum += this.weights[++i];
      parents[p] = i;
      this.states.set(old.subarray(i * STATE_SIZE, (i + 1) * STATE_SIZE), p * STATE_SIZE);
    }
    this.weights.fill(1 / N);

    // Liu and West: x ← a x + (1 − a) mean + h √P z, with a = √(1 − h²), keeps
    // the cloud's mean and spread while giving every copy its own value
    const hh = this.options.roughening;
    const a = Math.sqrt(1 - hh * hh);
    const L = squareRoot(covariance);
    const z = new Array<number>(STATE_SIZE);
    for (let p = 0; p < N; p++) {
      const o = p * STATE_SIZE;
      for (let j = 0; j < STATE_SIZE; j++) z[j] = this.random.gaussian();
      for (let r = 0; r < STATE_SIZE; r++) {
        let jitter = 0;
        for (let c = 0; c <= r; c++) jitter += L[r][c] * z[c];
        const d = r === STATE.heading ? angleDiff(mean[r], this.states[o + r]) : this.states[o + r] - mean[r];
        this.states[o + r] = mean[r] + a * d + hh * jitter;
      }
    }
    this.cached = null;
    this.lastResample = { t, effective, unique: new Set(parents).size };
  }

  /** The cloud's weighted mean and covariance (the heading averaged as offsets, so ±π can't split it). */
  estimate(): Estimate {
    if (this.cached) return { t: this.t, mean: this.cached.mean.slice(), covariance: this.cached.covariance.map((r) => r.slice()) };
    const N = this.count;
    const ref = this.states[STATE.heading];
    const mean = new Array<number>(STATE_SIZE).fill(0);
    for (let p = 0; p < N; p++) {
      const o = p * STATE_SIZE, w = this.weights[p];
      for (let i = 0; i < STATE_SIZE; i++) {
        mean[i] += w * (i === STATE.heading ? angleDiff(ref, this.states[o + i]) : this.states[o + i]);
      }
    }
    mean[STATE.heading] += ref;
    const cov: Matrix = Array.from({ length: STATE_SIZE }, () => new Array<number>(STATE_SIZE).fill(0));
    const d = new Array<number>(STATE_SIZE);
    for (let p = 0; p < N; p++) {
      const o = p * STATE_SIZE, w = this.weights[p];
      for (let i = 0; i < STATE_SIZE; i++) {
        d[i] = i === STATE.heading ? angleDiff(mean[i], this.states[o + i]) : this.states[o + i] - mean[i];
      }
      for (let i = 0; i < STATE_SIZE; i++) for (let j = 0; j < STATE_SIZE; j++) cov[i][j] += w * d[i] * d[j];
    }
    this.cached = { t: this.t, mean, covariance: cov };
    return this.estimate();
  }
}
