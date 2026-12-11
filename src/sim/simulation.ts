import { DEFAULT_GAINS, PathFollower, type ControllerDiagnostics, type ControllerGains } from "./control/controller";
import { SpeedProfile } from "./control/speedProfile";
import { SensorSuite } from "./sensors/sensorSuite";
import { TrackIndex } from "./trackIndex";
import { initialCarState, stepCar, type CarInputs, type CarState } from "./vehicle/car";
import { resolveWallContacts } from "./vehicle/collision";
import { DEFAULT_CAR, type VehicleParams } from "./vehicle/params";
import { TrackSurface } from "./vehicle/surface";
import type { World } from "./world";

export interface SimulationOptions {
  /** grip coefficient of the road (the real one) */
  roadGrip: number;
  /** grip the controller believes the road has; it plans its speeds with this */
  believedGrip: number;
  /** share of the believed grip the controller plans to use (0..1) */
  margin: number;
  /** physics step [s] */
  physicsDt: number;
  /** controller update interval [s]; inputs are held between updates */
  controlDt: number;
  car: VehicleParams;
  gains: ControllerGains;
  /** seed for the sensors' noise; the same seed gives the same noise */
  sensorSeed: number;
}

export const DEFAULT_OPTIONS: SimulationOptions = {
  roadGrip: 1.0,
  believedGrip: 1.0,
  margin: 0.9,
  physicsDt: 0.001,
  controlDt: 0.01,
  car: DEFAULT_CAR,
  gains: DEFAULT_GAINS,
  sensorSeed: 1,
};

/** Statistics for one lap. */
export interface LapStats {
  lap: number;
  time: number;
  /** largest and root-mean-square distance from the racing line [m] */
  maxLateralError: number;
  rmsLateralError: number;
  /** physics steps with the car touching a wall */
  wallContactSteps: number;
  /** share of the lap with a wheel off the tarmac (0..1) */
  offRoadShare: number;
  /** times the car got stuck and was put back on the track */
  recoveries: number;
}

/** A car slower than this while the controller wants to go is stuck [m/s]. */
const STUCK_SPEED = 1.5;
/** How long a car may stay stuck before it is put back on the track [s]. */
const STUCK_TIME = 3;

/**
 * The whole simulation: world, car and controller, stepped at a fixed rate.
 *
 * Has no graphics and no clock of its own, so it runs as fast as the computer
 * allows (see scripts/run-laps.ts) or in step with the screen (the browser app).
 */
export class Simulation {
  readonly world: World;
  readonly options: SimulationOptions;
  readonly surface: TrackSurface;
  readonly controller: PathFollower;
  readonly car: CarState;
  readonly sensors: SensorSuite;
  /** simulated time [s] */
  time = 0;
  inputs: CarInputs = { steer: 0, force: 0 };
  diagnostics: ControllerDiagnostics | null = null;
  /** completed laps, oldest first */
  readonly laps: LapStats[] = [];
  /** wall contact points this physics step */
  wallContacts = 0;
  /** times the car has been put back on the track since the start */
  recoveries = 0;

  private readonly carMovedListeners: (() => void)[] = [];
  private nextControl = 0;
  private lapStart = 0;
  private lapCount = 0;
  private lapAcc = { maxErr: 0, sumErr2: 0, samples: 0, wallSteps: 0, offRoadSteps: 0, steps: 0, recoveries: 0 };
  private lastCentreS = 0;
  private timedLap = false;
  private stuckFor = 0;

  constructor(world: World, options: Partial<SimulationOptions> = {}) {
    this.world = world;
    this.options = { ...DEFAULT_OPTIONS, ...options };
    this.surface = new TrackSurface(world.track);
    this.surface.roadGrip = this.options.roadGrip;
    const profile = this.buildProfile();
    this.controller = new PathFollower(
      world.racingLine, new TrackIndex(world.racingLine), profile,
      this.options.car, this.options.believedGrip, this.options.gains,
    );
    this.car = initialCarState(0, 0, 0);
    this.sensors = new SensorSuite(this.options.car, world.wallFaces, this.options.sensorSeed);
    this.placeCar(0, 0);
  }

  /** Speed profile for the grip the controller believes in. */
  private buildProfile(): SpeedProfile {
    const o = this.options;
    return new SpeedProfile(this.world.racingLine, this.world.track, o.car, { grip: o.believedGrip, margin: o.margin });
  }

  /** The current speed profile. */
  get profile(): SpeedProfile {
    return this.controller.profile;
  }

  setRoadGrip(grip: number): void {
    this.options.roadGrip = grip;
    this.surface.roadGrip = grip;
  }

  /** Change what the controller believes, and replan its speeds. */
  setBelievedGrip(grip: number, margin = this.options.margin): void {
    this.options.believedGrip = grip;
    this.options.margin = margin;
    this.controller.believedGrip = grip;
    this.controller.profile = this.buildProfile();
  }

  /**
   * Put the car on the racing line at distance `s`, pointing along it, at `speed`.
   * Lap timing restarts; the first lap counts once the car next crosses the line.
   */
  placeCar(s: number, speed: number): void {
    this.moveCar(s, speed);
    this.timedLap = false;
    this.resetLapAccumulators();
  }

  private moveCar(s: number, speed: number): void {
    const p = this.world.racingLine.at(s);
    const centre = this.world.index.project(p.x, p.y).s;
    Object.assign(this.car, initialCarState(p.x, p.y, p.heading, speed, centre));
    // settle it on the road straight away, so it isn't drawn at height 0 before the first step
    const contact = this.surface.contact(p.x, p.y, p.heading, centre);
    this.car.z = contact.z;
    this.controller.reset();
    this.inputs = { steer: 0, force: 0 };
    this.nextControl = this.time;
    this.lastCentreS = centre;
    this.stuckFor = 0;
    this.sensors.restart(this.time);
    for (const l of this.carMovedListeners) l();
  }

  /**
   * Call `listener` whenever the car is put somewhere new (placed, or towed back
   * after getting stuck): anything tracking it, like a filter, has to start
   * again. Returns a function that stops it.
   */
  onCarMoved(listener: () => void): () => void {
    this.carMovedListeners.push(listener);
    return () => this.carMovedListeners.splice(this.carMovedListeners.indexOf(listener), 1);
  }

  /**
   * The car has crashed and can't get going again (the controller only drives
   * forwards, and a car nose-first in a wall needs to reverse). Like a marshal's
   * tow: put it back on the racing line where it was, slowly rolling. Lap timing
   * carries on, and the recovery is counted.
   */
  private recover(): void {
    const s = this.diagnostics?.s ?? 0;
    this.moveCar(s + 5, 5);
    this.recoveries++;
    this.lapAcc.recoveries++;
  }

  private resetLapAccumulators(): void {
    this.lapStart = this.time;
    this.lapAcc = { maxErr: 0, sumErr2: 0, samples: 0, wallSteps: 0, offRoadSteps: 0, steps: 0, recoveries: 0 };
  }

  /** Advance one physics step. */
  step(): void {
    const o = this.options;
    if (this.time >= this.nextControl - 1e-9) {
      const { inputs, diagnostics } = this.controller.update(this.car, o.controlDt);
      this.inputs = inputs;
      this.diagnostics = diagnostics;
      this.nextControl += o.controlDt;
      const e = Math.abs(diagnostics.lateralError);
      this.lapAcc.maxErr = Math.max(this.lapAcc.maxErr, e);
      this.lapAcc.sumErr2 += e * e;
      this.lapAcc.samples++;
    }
    stepCar(this.car, this.inputs, o.car, this.surface, o.physicsDt);
    this.wallContacts = resolveWallContacts(this.car, o.car, this.world.walls);
    this.time += o.physicsDt;
    this.sensors.step(this.time, this.car);

    this.lapAcc.steps++;
    if (this.wallContacts > 0) this.lapAcc.wallSteps++;
    if (this.car.gripFront < this.surface.roadGrip * o.car.tyreFront.gripScale - 1e-9 ||
        this.car.gripRear < this.surface.roadGrip * o.car.tyreRear.gripScale - 1e-9) this.lapAcc.offRoadSteps++;
    this.checkLap();

    const wantsToGo = (this.diagnostics?.targetSpeed ?? 0) > 2 * STUCK_SPEED;
    this.stuckFor = this.car.vx < STUCK_SPEED && wantsToGo ? this.stuckFor + o.physicsDt : 0;
    if (this.stuckFor > STUCK_TIME) this.recover();
  }

  /** Advance by `seconds` of simulated time. */
  advance(seconds: number): void {
    const steps = Math.round(seconds / this.options.physicsDt);
    for (let i = 0; i < steps; i++) this.step();
  }

  /** A lap ends when the car's position along the centreline wraps from the end back to the start. */
  private checkLap(): void {
    const s = this.car.hints[2];
    const L = this.world.track.length;
    const crossed = this.lastCentreS > L - 100 && s < 100;
    this.lastCentreS = s;
    if (!crossed) return;
    if (this.timedLap) {
      const a = this.lapAcc;
      this.laps.push({
        lap: ++this.lapCount,
        time: this.time - this.lapStart,
        maxLateralError: a.maxErr,
        rmsLateralError: Math.sqrt(a.sumErr2 / Math.max(1, a.samples)),
        wallContactSteps: a.wallSteps,
        offRoadShare: a.offRoadSteps / Math.max(1, a.steps),
        recoveries: a.recoveries,
      });
    }
    this.timedLap = true;
    this.resetLapAccumulators();
  }

  /** Time into the current lap, or null before the first crossing of the line. */
  get currentLapTime(): number | null {
    return this.timedLap ? this.time - this.lapStart : null;
  }
}
