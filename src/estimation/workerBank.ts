import type { Segment, SegmentIndex } from "../sim/segmentIndex";
import type { Simulation } from "../sim/simulation";
import type { FilterContext, InitialGuess } from "./estimator";
import type { FilterInput, RunnerReport } from "./filterRunner";
import { DEFAULT_START_UNCERTAINTY, Harness } from "./harness";
import type { ErrorSample } from "./metrics";
import type { FilterFeed, FilterSnapshot, LidarUpdateEvent } from "./snapshot";

/** What the page sends a filter's worker (see filterWorker.ts). */
export type ToWorker =
  /** the walls the lidar is matched against, once, before anything else */
  | { type: "map"; segments: Segment<unknown>[]; cellSize: number }
  /** (re)start the filter: run `run` begins */
  | { type: "start"; run: number; id: string; context: Omit<FilterContext, "map">; start: InitialGuess }
  /** measurements to take in, in time order */
  | { type: "inputs"; run: number; inputs: FilterInput[] };

/** What a filter's worker answers each "start" and "inputs" with. */
export interface FromWorker {
  replyTo: "start" | "inputs";
  /** the run the worker's filter is in */
  run: number;
  snapshot: FilterSnapshot;
  report: RunnerReport;
}

/**
 * Runs each filter in a web worker of its own, so the page's thread is left
 * to the simulation and the drawing, and the filters run on other cores.
 *
 * The simulation still runs here, and so does the Harness (it reads the
 * truth). Its inputs for the filters pile up for each worker, and `send`
 * passes them on, once a frame. A worker gets one batch at a time: while it is
 * busy, the next batch waits, and of the lidar scans that come in meanwhile
 * only the newest is kept. Every IMU and wheel speed reading is kept (the
 * filters' predictions add them all up, and they are cheap), so a filter that
 * can't keep up simply takes fewer lidar scans: the particle filter, at 500
 * particles, can't at more than about 2× real time.
 *
 * Whenever the car is moved, every filter starts again (a new "run"); what the
 * workers send back from an earlier run is ignored.
 *
 * To the screen this looks like a FilterBank, except that what it shows of
 * each filter is up to a frame or two old.
 */
export class WorkerBank implements FilterFeed {
  private readonly harness: Harness;
  private readonly walls: SegmentIndex<unknown>;
  private readonly workers = new Map<string, FilterWorker>();
  private run = 0;
  private readonly sampleListeners: ((id: string, e: ErrorSample) => void)[] = [];
  private readonly lidarListeners: ((e: LidarUpdateEvent) => void)[] = [];
  private readonly resetListeners: (() => void)[] = [];

  constructor(sim: Simulation, enabled: string[] = ["ekf", "ukf"], start = DEFAULT_START_UNCERTAINTY, seed = 7) {
    this.harness = new Harness(sim, start, seed);
    this.walls = sim.world.wallFaces;
    for (const id of enabled) this.enable(id, true);
    this.harness.onInput((input) => {
      for (const w of this.workers.values()) w.push(input);
    });
    sim.onCarMoved(() => this.reset());
  }

  enable(id: string, on: boolean): void {
    if (!on) {
      this.workers.get(id)?.terminate();
      this.workers.delete(id);
      return;
    }
    if (this.workers.has(id)) return;
    const w = new FilterWorker(id, this.walls, (report) => this.tell(id, report));
    w.start(this.run, this.harness.context(), this.harness.initialGuess());
    this.workers.set(id, w);
  }

  isRunning(id: string): boolean {
    return this.workers.has(id);
  }

  reset(): void {
    this.run++;
    // a fresh context, so the filters pick up the sensors' current noise settings
    for (const w of this.workers.values()) w.start(this.run, this.harness.context(), this.harness.initialGuess());
    this.harness.restart();
    for (const l of this.resetListeners) l();
  }

  /** Pass each worker the measurements taken since the last call, if it is ready for them. Call once a frame. */
  send(): void {
    for (const w of this.workers.values()) w.send();
  }

  snapshots(): Map<string, FilterSnapshot> {
    const out = new Map<string, FilterSnapshot>();
    for (const [id, w] of this.workers) if (w.latest) out.set(id, w.latest);
    return out;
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

  private tell(id: string, report: RunnerReport): void {
    for (const e of report.samples) for (const l of this.sampleListeners) l(id, e);
    for (const e of report.lidarUpdates) for (const l of this.lidarListeners) l(e);
  }
}

/** The page's end of one filter's worker. */
class FilterWorker {
  /** what the worker last sent back of its filter, if it is in the current run */
  latest: FilterSnapshot | null = null;
  private readonly id: string;
  private readonly worker: Worker;
  private readonly onReport: (r: RunnerReport) => void;
  private run = 0;
  /** inputs not yet sent */
  private pending: FilterInput[] = [];
  /** whether a batch is with the worker */
  private busy = false;
  /** lidar scans dropped this run because the worker was busy */
  private skipped = 0;

  constructor(id: string, walls: SegmentIndex<unknown>, onReport: (r: RunnerReport) => void) {
    this.id = id;
    this.onReport = onReport;
    this.worker = new Worker(new URL("./filterWorker.ts", import.meta.url), { type: "module" });
    this.worker.onmessage = (e: MessageEvent<FromWorker>) => this.receive(e.data);
    this.worker.onerror = (e) => console.error(`the ${id} filter's worker failed:`, e.message);
    this.post({ type: "map", segments: walls.segments, cellSize: walls.cellSize });
  }

  start(run: number, context: FilterContext, start: InitialGuess): void {
    this.run = run;
    this.pending = [];
    this.skipped = 0;
    this.latest = null;
    const { map: _, ...rest } = context;
    this.post({ type: "start", run, id: this.id, context: rest, start });
  }

  push(input: FilterInput): void {
    if (input.kind === "lidar" && this.busy) {
      // the worker is behind: a newer scan replaces one still waiting
      const i = this.pending.findIndex((p) => p.kind === "lidar");
      if (i >= 0) {
        this.pending.splice(i, 1);
        this.skipped++;
      }
    }
    this.pending.push(input);
  }

  send(): void {
    if (this.busy || this.pending.length === 0) return;
    this.post({ type: "inputs", run: this.run, inputs: this.pending });
    this.pending = [];
    this.busy = true;
  }

  terminate(): void {
    this.worker.terminate();
  }

  private receive(reply: FromWorker): void {
    if (reply.replyTo === "inputs") this.busy = false;
    if (reply.run === this.run) {
      const { snapshot } = reply;
      snapshot.lidarScans.skipped = this.skipped;
      this.latest = snapshot;
      this.onReport(reply.report);
    }
    // whatever came in while it was busy goes straight away
    this.send();
  }

  private post(message: ToWorker): void {
    this.worker.postMessage(message);
  }
}
