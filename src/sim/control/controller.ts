import { angleDiff } from "../angles";
import type { ClosedPath } from "../path";
import type { TrackIndex } from "../trackIndex";
import type { CarInputs } from "../vehicle/car";
import { AIR_DENSITY, GRAVITY, wheelbase, type VehicleParams } from "../vehicle/params";
import type { SpeedProfile } from "./speedProfile";

/**
 * What the controller knows about the car. For now this is the true state; later
 * it will come from a state estimator, and estimation errors will show up as
 * driving errors.
 */
export interface StateEstimate {
  x: number;
  y: number;
  yaw: number;
  /** forward and leftward velocity in the car frame [m/s] */
  vx: number;
  vy: number;
  yawRate: number;
}

export interface ControllerGains {
  /** steering per metre of lookahead error [rad/m] */
  lateralGain: number;
  /** distance ahead at which the lateral error is projected [m] */
  lookahead: number;
  /** how far ahead in time to read the path curvature, covering steering lag [s] */
  curvaturePreview: number;
  /** how far ahead in time to read the target speed [s] */
  speedPreview: number;
  /** speed error feedback [1/s] and its integral [1/s²] */
  speedGain: number;
  speedIntegralGain: number;
}

export const DEFAULT_GAINS: ControllerGains = {
  lateralGain: 0.05,
  lookahead: 14,
  curvaturePreview: 0.08,
  speedPreview: 0.15,
  speedGain: 1.5,
  speedIntegralGain: 0.3,
};

/** What the controller worked out this tick, for display and logging. */
export interface ControllerDiagnostics {
  /** distance along the racing line [m] */
  s: number;
  /** offset from the racing line, positive = car is left of it [m] */
  lateralError: number;
  /** car heading minus racing line heading [rad] */
  headingError: number;
  targetSpeed: number;
  feedforwardSteer: number;
}

/**
 * Drives the car along the racing line at the speed profile's target speed.
 *
 * Steering: feedforward plus lookahead feedback (as in Kapania & Gerdes, "Design
 * of a feedback-feedforward steering controller for accurate path tracking and
 * stability at the limits of handling", 2015).
 * - Feedforward: the steering angle a car following the line's curvature needs,
 *   L·κ, plus the understeer the tyres add as lateral acceleration builds up.
 * - Feedback: the car's lateral offset projected `lookahead` metres ahead along
 *   its heading, e + x·Δψ, times a gain. Looking ahead makes heading error count,
 *   which damps the response without a separate yaw-rate term.
 * - In a steady corner a car's heading differs from its direction of travel by
 *   its sideslip angle, which the feedback would see as heading error and fight.
 *   The feedforward adds the expected sideslip back so the car holds the line.
 *
 * Speed: feedforward of the force needed to follow the profile's acceleration
 * (plus drag and slope), with proportional-integral feedback on speed error.
 *
 * The model constants it uses (mass, cornering stiffness, drag) come from the
 * VehicleParams it is given, which could differ from the real car's.
 */
export class PathFollower {
  private readonly line: ClosedPath;
  private readonly lineIndex: TrackIndex;
  private readonly car: VehicleParams;
  private readonly gains: ControllerGains;
  profile: SpeedProfile;
  /** grip the controller believes the road has (used for the understeer estimate) */
  believedGrip: number;
  private s: number | null = null;
  private speedIntegral = 0;

  constructor(
    line: ClosedPath,
    lineIndex: TrackIndex,
    profile: SpeedProfile,
    car: VehicleParams,
    believedGrip: number,
    gains: ControllerGains = DEFAULT_GAINS,
  ) {
    this.line = line;
    this.lineIndex = lineIndex;
    this.profile = profile;
    this.car = car;
    this.believedGrip = believedGrip;
    this.gains = gains;
  }

  /** Forget the car's position on the line (after the car is moved). */
  reset(): void {
    this.s = null;
    this.speedIntegral = 0;
  }

  update(est: StateEstimate, dt: number): { inputs: CarInputs; diagnostics: ControllerDiagnostics } {
    const g = this.gains, p = this.car;
    const L = wheelbase(p);
    const v = Math.max(est.vx, 0);

    // ---- where is the car relative to the racing line?
    // follow it from last tick; search the whole line if we have no idea or lost it
    let pr = this.s === null ? this.lineIndex.project(est.x, est.y) : this.line.projectFrom(est.x, est.y, this.s);
    if (pr.distance > 20) pr = this.lineIndex.project(est.x, est.y);
    this.s = pr.s;
    const here = this.line.at(pr.s);
    const e = pr.lateral;
    const dPsi = angleDiff(here.heading, est.yaw);

    // ---- steering
    const kappa = this.line.at(pr.s + v * g.curvaturePreview).kappa;
    // axle cornering stiffnesses [N/rad] at static load: slope of the magic formula at zero slip
    const mu = this.believedGrip;
    const loadFront = (p.mass * GRAVITY * p.cgToRear) / L;
    const loadRear = (p.mass * GRAVITY * p.cgToFront) / L;
    const stiffFront = p.tyreFront.B * p.tyreFront.C * mu * p.tyreFront.gripScale * loadFront;
    const stiffRear = p.tyreRear.B * p.tyreRear.C * mu * p.tyreRear.gripScale * loadRear;
    const understeerGradient = (p.mass / L) * (p.cgToRear / stiffFront - p.cgToFront / stiffRear);
    const sideslip = kappa * (p.cgToRear - (p.cgToFront * p.mass * v * v) / (L * stiffRear));
    const feedforward = kappa * (L + understeerGradient * v * v) - g.lateralGain * g.lookahead * sideslip;
    const steer = feedforward - g.lateralGain * (e + g.lookahead * dPsi);

    // ---- speed
    const sAhead = pr.s + v * g.speedPreview;
    const targetSpeed = this.profile.speedAt(sAhead);
    const targetAccel = this.profile.accelAt(sAhead);
    const drag = 0.5 * AIR_DENSITY * p.dragArea * v * v;
    const rolling = p.rollingResistance * p.mass * GRAVITY;
    const slope = p.mass * GRAVITY * here.grade;
    const speedError = targetSpeed - v;
    // integral only while the error is modest, so a big slowdown doesn't wind it up
    if (Math.abs(speedError) < 5) this.speedIntegral += speedError * dt;
    this.speedIntegral = Math.max(-10, Math.min(10, this.speedIntegral));
    const force =
      p.mass * targetAccel + drag + rolling + slope +
      p.mass * (g.speedGain * speedError + g.speedIntegralGain * this.speedIntegral);

    return {
      inputs: { steer, force },
      diagnostics: { s: pr.s, lateralError: e, headingError: dPsi, targetSpeed, feedforwardSteer: feedforward },
    };
  }
}
