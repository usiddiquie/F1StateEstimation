import type { Simulation } from "../sim/simulation";
import type { FilterContext, InitialGuess } from "./estimator";
import { FilterRunner, type RunnerReport } from "./filterRunner";
import { DEFAULT_START_UNCERTAINTY, Harness, type StartUncertainty } from "./harness";
import { estimatorKind } from "./kinds";
import { ErrorStats, type ErrorSample, type Truth } from "./metrics";
import type { FilterFeed, FilterSnapshot, LidarUpdateEvent } from "./snapshot";

/**
 * Runs any number of filters side by side on the same measurements, in the
 * page, and judges them against the truth (through a Harness). Each filter
 * takes every measurement as it comes, so the results are the same on every
 * run: the tests and the lap runner use this. The browser runs each filter in
 * a web worker instead (see WorkerBank), which the screen can't tell apart.
 *
 * Whenever the car is moved, every filter starts again.
 *
 * The screen sees the filters only through `snapshots` and the events (see
 * FilterFeed); the tests and the lap runner may look at `entries` directly.
 */
export class FilterBank implements FilterFeed {
  readonly entries = new Map<string, FilterRunner>();
  readonly harness: Harness;
  private readonly sampleListeners: ((id: string, e: ErrorSample) => void)[] = [];
  private readonly lidarListeners: ((e: LidarUpdateEvent) => void)[] = [];
  private readonly resetListeners: (() => void)[] = [];

  constructor(sim: Simulation, enabled: string[] = ["ekf", "ukf"], start = DEFAULT_START_UNCERTAINTY, seed = 7) {
    this.harness = new Harness(sim, start, seed);
    for (const id of enabled) this.enable(id, true);
    this.harness.onInput((input) => {
      for (const runner of this.entries.values()) {
        runner.take(input);
        this.tell(runner.id, runner.takeReport());
      }
    });
    sim.onCarMoved(() => this.reset());
  }

  get start(): StartUncertainty {
    return this.harness.start;
  }

  /** Start or stop running the filter of kind `id`. */
  enable(id: string, on: boolean): void {
    if (!on) {
      this.entries.delete(id);
      return;
    }
    if (this.entries.has(id)) return;
    this.entries.set(id, new FilterRunner(estimatorKind(id), this.context(), this.initialGuess()));
  }

  isRunning(id: string): boolean {
    return this.entries.has(id);
  }

  /** Every filter starts again from a fresh guess at where the car is now. */
  reset(): void {
    for (const [id, runner] of this.entries) {
      // a new runner, so the filter picks up the sensors' current noise settings
      this.entries.set(id, new FilterRunner(runner.kind, this.context(), this.initialGuess()));
    }
    this.harness.restart();
    for (const l of this.resetListeners) l();
  }

  onSample(listener: (id: string, e: ErrorSample) => void): void {
    this.sampleListeners.push(listener);
  }

  onLidarUpdate(listener: (e: LidarUpdateEvent) => void): void {
    this.lidarListeners.push(listener);
  }

  onReset(listener: () => void): void {
    this.resetListeners.push(listener);
  }

  snapshots(): Map<string, FilterSnapshot> {
    const out = new Map<string, FilterSnapshot>();
    for (const [id, runner] of this.entries) out.set(id, runner.snapshot());
    return out;
  }

  /** Each filter's statistics since the last call, which starts them afresh. */
  takeStats(): Map<string, ErrorStats> {
    const out = new Map<string, ErrorStats>();
    for (const [id, runner] of this.entries) {
      out.set(id, runner.stats);
      runner.stats = new ErrorStats();
    }
    return out;
  }

  /** The true values of the estimated state, right now. */
  truth(): Truth {
    return this.harness.truth();
  }

  /** What a filter is told about the world (see Harness.context). */
  context(): FilterContext {
    return this.harness.context();
  }

  /** A fresh starting guess near the car (see Harness.initialGuess). */
  initialGuess(): InitialGuess {
    return this.harness.initialGuess();
  }

  private tell(id: string, report: RunnerReport): void {
    for (const e of report.samples) for (const l of this.sampleListeners) l(id, e);
    for (const e of report.lidarUpdates) for (const l of this.lidarListeners) l(e);
  }
}
