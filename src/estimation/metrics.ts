import { angleDiff } from "../sim/angles";
import { STATE, type Estimate } from "./estimator";
import { solveSpd } from "./linalg";

/** The true values of what the filters estimate, from the simulation. */
export interface Truth {
  t: number;
  x: number;
  y: number;
  heading: number;
  gyroBias: number;
  speedScale: number;
  /** what the motion model's slide estimate gets wrong right now [m/s] */
  slideError: number;
}

/**
 * How wrong an estimate is, next to how wrong it thinks it is (σ, one standard
 * deviation). Position errors are measured along and across the car's true
 * direction, which says more than east/north: on a straight, lidar pins down
 * the across error but not the along one.
 */
export interface ErrorSample {
  t: number;
  along: number;
  across: number;
  /** distance from the true position [m] */
  position: number;
  /** [rad] */
  heading: number;
  sigmaAlong: number;
  sigmaAcross: number;
  sigmaHeading: number;
  gyroBias: { estimate: number; sigma: number; truth: number };
  speedScale: { estimate: number; sigma: number; truth: number };
  slideError: { estimate: number; sigma: number; truth: number };
  /**
   * Normalised estimation error squared for the pose (x, y, heading): the error
   * measured in the filter's own standard deviations, squared and summed. A
   * filter that is honest about its uncertainty averages 3 (one per value); far
   * more means it is overconfident.
   */
  nees: number;
}

export function compare(e: Estimate, truth: Truth): ErrorSample {
  const m = e.mean, P = e.covariance;
  const dx = m[STATE.x] - truth.x, dy = m[STATE.y] - truth.y;
  const dh = angleDiff(truth.heading, m[STATE.heading]); // estimate − truth
  const c = Math.cos(truth.heading), s = Math.sin(truth.heading);
  const along = dx * c + dy * s, across = -dx * s + dy * c;
  // the position covariance turned into the same along/across axes
  const pxx = P[STATE.x][STATE.x], pxy = P[STATE.x][STATE.y], pyy = P[STATE.y][STATE.y];
  const varAlong = c * c * pxx + 2 * c * s * pxy + s * s * pyy;
  const varAcross = s * s * pxx - 2 * c * s * pxy + c * c * pyy;

  const pose = [STATE.x, STATE.y, STATE.heading];
  const err = [dx, dy, dh];
  let nees = NaN;
  try {
    const sol = solveSpd(pose.map((i) => pose.map((j) => P[i][j])), err);
    nees = err.reduce((acc, v, i) => acc + v * sol[i], 0);
  } catch {
    // a degenerate covariance has no NEES
  }
  const sd = (i: number) => Math.sqrt(Math.max(0, P[i][i]));
  return {
    t: e.t,
    along,
    across,
    position: Math.hypot(dx, dy),
    heading: dh,
    sigmaAlong: Math.sqrt(Math.max(0, varAlong)),
    sigmaAcross: Math.sqrt(Math.max(0, varAcross)),
    sigmaHeading: sd(STATE.heading),
    gyroBias: { estimate: m[STATE.gyroBias], sigma: sd(STATE.gyroBias), truth: truth.gyroBias },
    speedScale: { estimate: m[STATE.speedScale], sigma: sd(STATE.speedScale), truth: truth.speedScale },
    slideError: { estimate: m[STATE.slideError], sigma: sd(STATE.slideError), truth: truth.slideError },
    nees,
  };
}

/** Error statistics over a stretch of time (a lap, say). */
export class ErrorStats {
  samples = 0;
  maxPosition = 0;
  private sumPosition2 = 0;
  private sumHeading2 = 0;
  private sumNees = 0;
  private neesSamples = 0;

  add(e: ErrorSample): void {
    this.samples++;
    this.maxPosition = Math.max(this.maxPosition, e.position);
    this.sumPosition2 += e.position ** 2;
    this.sumHeading2 += e.heading ** 2;
    if (Number.isFinite(e.nees)) {
      this.sumNees += e.nees;
      this.neesSamples++;
    }
  }

  get rmsPosition(): number {
    return Math.sqrt(this.sumPosition2 / Math.max(1, this.samples));
  }
  get rmsHeading(): number {
    return Math.sqrt(this.sumHeading2 / Math.max(1, this.samples));
  }
  /** about 3 for an honest filter */
  get meanNees(): number {
    return this.sumNees / Math.max(1, this.neesSamples);
  }
}
