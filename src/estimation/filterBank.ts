import { Random } from "../sim/random";
import type { Simulation } from "../sim/simulation";
import { DeadReckoning } from "./deadReckoning";
import { Ekf } from "./ekf";
import { ParticleFilter } from "./particleFilter";
import { Ukf } from "./ukf";
import { STATE, STATE_SIZE, type Estimate, type Estimator, type FilterContext, type InitialGuess } from "./estimator";
import { diag } from "./linalg";
import { toMeasurement } from "./measurements";
import { RearSlip, slideErrorSigma } from "./models/motion";
import { compare, ErrorStats, type ErrorSample, type Truth } from "./metrics";
import { isLidarMatching } from "./lidarUpdate";
import type { FilterFeed, FilterSnapshot, LidarUpdateEvent, Pose } from "./snapshot";

/** A kind of filter the bank can run. */
export interface EstimatorKind {
  id: string;
  name: string;
  /** for its marker, ellipse and plot lines */
  color: string;
  /** whether it uses the lidar (and so reports its matching: see LidarMatching) */
  lidar?: boolean;
  create(ctx: FilterContext): Estimator;
}

/** Every filter there is, in the order they appear in the panel. */
export const ESTIMATOR_KINDS: EstimatorKind[] = [
  { id: "deadReckoning", name: "dead reckoning", color: "#7b5ea7", create: (ctx) => new DeadReckoning(ctx) },
  { id: "ekf", name: "EKF", color: "#2a9d8f", lidar: true, create: (ctx) => new Ekf(ctx) },
  { id: "ukf", name: "UKF", color: "#c2549d", lidar: true, create: (ctx) => new Ukf(ctx) },
  { id: "pf", name: "particle filter", color: "#3d7fd9", lidar: true, create: (ctx) => new ParticleFilter(ctx) },
];

/** The kind of filter called `id`. */
export function estimatorKind(id: string): EstimatorKind {
  const kind = ESTIMATOR_KINDS.find((k) => k.id === id);
  if (!kind) throw new Error(`no filter called ${id}`);
  return kind;
}

/**
 * How well the car's starting pose is known: about as well as a GPS fix on the
 * grid would give it. The biases start at their expected value (0, and 1 for
 * the speed scale) with the spread their spec sheets give.
 */
export interface StartUncertainty {
  position: number; // [m]
  heading: number; // [rad]
}

export const DEFAULT_START_UNCERTAINTY: StartUncertainty = { position: 0.5, heading: (1 * Math.PI) / 180 };

/** How often filters are compared with the truth [Hz]. */
const SAMPLE_RATE = 20;

/** One running filter and how it is doing. */
export interface BankEntry {
  kind: EstimatorKind;
  estimator: Estimator;
  /** its estimate at the last comparison */
  latest: Estimate | null;
  /** its errors at the last comparison */
  error: ErrorSample | null;
  /** error statistics since `takeStats` was last called */
  stats: ErrorStats;
}

/**
 * Runs any number of filters side by side on the same measurements, and judges
 * them against the truth.
 *
 * This is the experiment harness, not a filter, so it may read the truth: it
 * strips the truth off each sensor reading before a filter sees it, gives the
 * filters their starting guess (the true pose, plus an error drawn from the
 * starting uncertainty) and compares their estimates with the true state.
 *
 * Whenever the car is moved, every filter starts again.
 *
 * The screen sees the filters only through `snapshots` and the events (see
 * FilterFeed); the tests and the lap runner may look at `entries` directly.
 */
export class FilterBank implements FilterFeed {
  readonly entries = new Map<string, BankEntry>();
  readonly start: StartUncertainty;
  private readonly sim: Simulation;
  private readonly random: Random;
  /** the true pose when the filters last stepped (their last IMU sample) */
  private poseAtLastStep: Pose = { x: 0, y: 0, heading: 0 };
  private readonly slip: RearSlip;
  private readonly sampleListeners: ((id: string, e: ErrorSample) => void)[] = [];
  private readonly lidarListeners: ((e: LidarUpdateEvent) => void)[] = [];
  private readonly resetListeners: (() => void)[] = [];
  private nextSample = 0;

  constructor(sim: Simulation, enabled: string[] = ["ekf", "ukf"], start = DEFAULT_START_UNCERTAINTY, seed = 7) {
    this.sim = sim;
    this.start = { ...start };
    this.random = new Random(seed);
    this.slip = new RearSlip(sim.options.car);
    for (const id of enabled) this.enable(id, true);
    sim.sensors.subscribe((e) => {
      const m = toMeasurement(e);
      for (const entry of this.entries.values()) {
        const f = entry.estimator;
        if (m.kind === "imu") f.onImu(m.m);
        else if (m.kind === "wheelSpeeds") f.onWheelSpeeds(m.m);
        else f.onLidar(m.m);
      }
      if (m.kind === "lidar") this.reportLidar();
      if (e.kind === "imu") this.poseAtLastStep = { x: this.sim.car.x, y: this.sim.car.y, heading: this.sim.car.yaw };
      if (e.kind === "imu" && e.reading.t >= this.nextSample - 1e-9) {
        this.nextSample = e.reading.t + 1 / SAMPLE_RATE;
        this.judge();
      }
    });
    sim.onCarMoved(() => this.reset());
  }

  /** Start or stop running the filter of kind `id`. */
  enable(id: string, on: boolean): void {
    if (!on) {
      this.entries.delete(id);
      return;
    }
    if (this.entries.has(id)) return;
    const kind = estimatorKind(id);
    const estimator = kind.create(this.context());
    estimator.reset(this.initialGuess());
    this.entries.set(id, { kind, estimator, latest: null, error: null, stats: new ErrorStats() });
  }

  isRunning(id: string): boolean {
    return this.entries.has(id);
  }

  /** Every filter starts again from a fresh guess at where the car is now. */
  reset(): void {
    for (const entry of this.entries.values()) {
      // a new instance, so it picks up the sensors' current noise settings
      entry.estimator = entry.kind.create(this.context());
      entry.estimator.reset(this.initialGuess());
      entry.latest = entry.error = null;
      entry.stats = new ErrorStats();
    }
    this.nextSample = this.sim.time;
    for (const l of this.resetListeners) l();
  }

  /** Call `listener` with each filter's errors, SAMPLE_RATE times a second. */
  onSample(listener: (id: string, e: ErrorSample) => void): void {
    this.sampleListeners.push(listener);
  }

  /** Call `listener` each time a filter that uses the lidar has taken in a scan. */
  onLidarUpdate(listener: (e: LidarUpdateEvent) => void): void {
    this.lidarListeners.push(listener);
  }

  /** Call `listener` whenever the filters start again. */
  onReset(listener: () => void): void {
    this.resetListeners.push(listener);
  }

  /** A snapshot of each running filter: what the screen is shown of it (see FilterSnapshot). */
  snapshots(): Map<string, FilterSnapshot> {
    const out = new Map<string, FilterSnapshot>();
    for (const [id, entry] of this.entries) {
      const f = entry.estimator;
      out.set(id, {
        id,
        estimate: f.estimate(),
        truthAtStep: { ...this.poseAtLastStep },
        error: entry.error,
        sigmaPoints: f instanceof Ukf ? f.sigmaPoints() : undefined,
        particles: f instanceof ParticleFilter ? f.particleStates() : undefined,
        lidar: isLidarMatching(f) ? f.lastUpdate : undefined,
      });
    }
    return out;
  }

  /** Each filter's statistics since the last call, which starts them afresh. */
  takeStats(): Map<string, ErrorStats> {
    const out = new Map<string, ErrorStats>();
    for (const [id, entry] of this.entries) {
      out.set(id, entry.stats);
      entry.stats = new ErrorStats();
    }
    return out;
  }

  /** The true values of the estimated state, right now. */
  truth(): Truth {
    const { car, sensors } = this.sim;
    const scale = sensors.wheelSpeeds.scaleErrors;
    // the motion model's sideways speed from the true values, against the real one
    const tan = this.slip.at(car.ax, car.ay, car.az, car.vx).tan;
    const modelSide = car.yawRate * this.sim.options.car.cgToRear - car.vx * tan;
    return {
      t: this.sim.time,
      x: car.x,
      y: car.y,
      heading: car.yaw,
      gyroBias: sensors.imu.biases.gyro[2],
      // the rear wheels' mean reads (scale[2] + scale[3]) / 2 times too fast
      speedScale: 2 / (scale[2] + scale[3]),
      slideError: car.vy - modelSide,
    };
  }

  /**
   * What a filter is told about the world. The sensors' noise comes from their
   * current settings, as if the spec sheet were exact.
   */
  context(): FilterContext {
    const s = this.sim.sensors;
    return {
      map: this.sim.world.wallFaces,
      car: this.sim.options.car,
      imuNoise: { ...s.imu.noise },
      wheelSpeedNoise: { ...s.wheelSpeeds.noise },
      lidarNoise: { ...s.lidar.noise },
      lidar: { ...s.lidar.config },
    };
  }

  /** A fresh starting guess near the car: the truth plus the start uncertainty's error. */
  initialGuess(): InitialGuess {
    const truth = this.truth();
    const { position, heading } = this.start;
    const s = this.sim.sensors;
    const biasSigma = s.imu.noise.gyroBias;
    const scaleSigma = s.wheelSpeeds.noise.scaleError / Math.SQRT2;
    const mean = new Array<number>(STATE_SIZE);
    mean[STATE.x] = truth.x + this.random.gaussian(position);
    mean[STATE.y] = truth.y + this.random.gaussian(position);
    mean[STATE.heading] = truth.heading + this.random.gaussian(heading);
    mean[STATE.gyroBias] = 0;
    mean[STATE.speedScale] = 1;
    mean[STATE.slideError] = 0;
    // tiny floors keep the covariance invertible when a slider is at zero
    const v = (sd: number) => Math.max(sd * sd, 1e-12);
    return {
      t: this.sim.time,
      mean,
      covariance: diag([v(position), v(position), v(heading), v(biasSigma), v(scaleSigma), v(slideErrorSigma(0.5))]),
    };
  }

  /** Tell the listeners what each filter that uses the lidar made of the scan just in. */
  private reportLidar(): void {
    for (const [id, entry] of this.entries) {
      const f = entry.estimator;
      if (!isLidarMatching(f) || !f.lastUpdate) continue;
      const event: LidarUpdateEvent = { id, report: f.lastUpdate };
      if (f instanceof ParticleFilter) event.resample = f.lastResample;
      for (const l of this.lidarListeners) l(event);
    }
  }

  private judge(): void {
    const truth = this.truth();
    for (const [id, entry] of this.entries) {
      entry.latest = entry.estimator.estimate();
      entry.error = compare(entry.latest, truth);
      entry.stats.add(entry.error);
      for (const l of this.sampleListeners) l(id, entry.error);
    }
  }
}
