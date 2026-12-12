import * as THREE from "three";
import { STATE, STATE_SIZE } from "../estimation/estimator";
import { estimatorKind } from "../estimation/kinds";
import type { FilterFeed, FilterSnapshot, Pose } from "../estimation/snapshot";
import type { Simulation } from "../sim/simulation";
import type { SceneFrame } from "./frame";
import { GroundLight, groundLightMap, lightSpotMaterial } from "./groundLights";

const SEGMENTS = 64;
/** radius of the dot at the estimated position [m] */
const MARKER_RADIUS = 0.6;
/** radius of the dots at a UKF's sigma points [m] */
const SIGMA_RADIUS = 0.3;
/** radius of the dots at a particle filter's particles [m] */
const PARTICLE_RADIUS = 0.16;
/** how bright the light is, about like a lamp's intensity */
const LIGHT_STRENGTH = 3;
/** and how much it leans from the filter's colour towards white, as coloured light looks */
const LIGHT_WHITENESS = 0.2;
/**
 * Light of the sigma points' and particles' spots, as fill and white rim (×
 * the strength), and the rim's share of the radius. A particle's is faint:
 * where they crowd, their light adds up, so the cloud is brightest where the
 * filter thinks the car most likely is.
 */
const SIGMA_LOOK = { fill: 1.5, rim: 1.4, rimFraction: 0.2 };
const PARTICLE_LOOK = { fill: 0.6, rim: 0, rimFraction: 0 };

/**
 * Where each running filter thinks the car is, as light on the ground in the
 * filter's colour (see groundLights.ts): it follows every bump, takes on
 * what it falls on, and goes under the barriers and the car.
 * - a dot with a white rim at its estimated position;
 * - its uncertainty: a filled ellipse with a solid edge at 3σ (inside which it
 *   is 99% sure the car is);
 * - for a UKF, its sigma points: the 13 states it pushes through the models
 *   instead of taking derivatives, as small spots where each puts the car;
 * - for a particle filter, its particles: the cloud of guesses that is its
 *   whole estimate, as tiny spots. Particles have no lasting identity (each
 *   scan copies some and drops others), so they can't be averaged one by one
 *   like the sigma points: the cloud's spread about its mean is drawn as it
 *   is, around the averaged dot.
 *
 * The dot and ellipse are exact at every pixel (GroundLight); the spots,
 * hundreds of them, are drawn from above into the light map (GroundLightMap),
 * which `group` belongs to.
 *
 * Both are drawn from the filter's error relative to the true car, in the
 * car's own frame (along, across, and the position covariance turned the same
 * way), added back onto where the car is now. That allows two things
 * for the eye, neither of which touches the filters or the plots:
 *
 * - `magnify`: a good filter's errors and uncertainty can be far smaller than
 *   the car (the EKF's are millimetres). The error and the patch are drawn
 *   that many times larger; whether the true car sits inside the patch is the
 *   same question at every zoom. Dead reckoning, which drifts by metres, is
 *   always drawn at true scale (EstimatorKind.trueScale).
 * - `smoothing`: the error and covariance are averaged over about this many
 *   seconds. A filter's estimate jumps a little with every lidar scan (10
 *   times a second) and its uncertainty grows between scans and shrinks at
 *   each; magnified, that is a blur. Averaging in the car's frame, not the
 *   world's, keeps the drawing on the car at any speed: only the offset and
 *   the shape lag, never the position.
 */
export class EstimatesView {
  /** the spots, in the light map's scene */
  readonly group = new THREE.Group();
  private readonly views = new Map<string, FilterView>();
  private readonly frame: SceneFrame;
  private readonly sim: Simulation;
  private flags = { markers: true, uncertainty: true, sigmaPoints: true, particles: true };
  /** how many times the errors and uncertainty are drawn larger than they are */
  magnify = 100;
  /** time constant of the display averaging [s]; 0 for none */
  smoothing = 0.5;

  /** `sim`: where the car really is now, which the drawings are placed round */
  constructor(frame: SceneFrame, feed: FilterFeed, sim: Simulation) {
    this.frame = frame;
    this.sim = sim;
    groundLightMap.scene.add(this.group);
    feed.onReset(() => {
      for (const v of this.views.values()) v.restart();
    });
  }

  get showMarkers(): boolean { return this.flags.markers; }
  set showMarkers(v: boolean) { this.flags.markers = v; }
  get showUncertainty(): boolean { return this.flags.uncertainty; }
  set showUncertainty(v: boolean) { this.flags.uncertainty = v; }
  get showSigmaPoints(): boolean { return this.flags.sigmaPoints; }
  set showSigmaPoints(v: boolean) { this.flags.sigmaPoints = v; }
  get showParticles(): boolean { return this.flags.particles; }
  set showParticles(v: boolean) { this.flags.particles = v; }

  /**
   * Move everything to the filters' latest estimates, given a snapshot of
   * each running filter. Call once a frame.
   *
   * Uses each filter's latest estimate rather than the 20 Hz comparisons, and
   * takes its error against the true pose at the filter's last step (the
   * frame is drawn up to 10 ms later, when the car has moved on by up to
   * 0.8 m: magnified, that would be tens of metres of error that isn't there).
   */
  update(snapshots: ReadonlyMap<string, FilterSnapshot>): void {
    const { car } = this.sim;
    const now = { t: this.sim.time, x: car.x, y: car.y, heading: car.yaw };
    const spots = new Bounds();
    for (const [id, view] of this.views) {
      const shot = snapshots.get(id);
      view.root.visible = shot !== undefined;
      view.setVisible(shot !== undefined && this.flags.uncertainty, shot !== undefined && this.flags.markers);
      if (!shot) continue;
      const { estimate: est, truthAtStep: then } = shot;
      const magnify = estimatorKind(id).trueScale ? 1 : this.magnify;
      const e = view.smoother.step(carFrameError(est.mean, est.covariance, then), now.t, this.smoothing);
      const at = view.place(now, e, magnify);
      if (this.flags.sigmaPoints && shot.sigmaPoints) {
        view.placeSigmaPoints(shot.sigmaPoints, now, then, magnify, this.smoothing, spots);
      } else {
        view.hideSigmaPoints();
      }
      if (this.flags.particles && shot.particles) {
        view.placeParticles(shot.particles, est.mean, at, now, then, magnify, spots);
      } else {
        view.hideParticles();
      }
    }
    for (const id of snapshots.keys()) if (!this.views.has(id)) this.viewFor(id);
    groundLightMap.frame(spots.x0, spots.y0, spots.x1, spots.y1);
  }

  /** Draw the spots into the light map. Call once a frame, after `update`. */
  render(renderer: THREE.WebGLRenderer): void {
    groundLightMap.render(renderer);
  }

  private viewFor(id: string): FilterView {
    let v = this.views.get(id);
    if (!v) {
      v = new FilterView(estimatorKind(id).color, this.frame);
      this.views.set(id, v);
      this.group.add(v.root);
    }
    return v;
  }
}

/** The area some spots cover, in simulation coordinates; empty until one is added. */
class Bounds {
  x0 = Infinity;
  y0 = Infinity;
  x1 = -Infinity;
  y1 = -Infinity;

  /** Take in a spot at (x, y), `r` across. */
  add(x: number, y: number, r: number): void {
    this.x0 = Math.min(this.x0, x - r);
    this.y0 = Math.min(this.y0, y - r);
    this.x1 = Math.max(this.x1, x + r);
    this.y1 = Math.max(this.y1, y + r);
  }
}

/** A filter's error and position covariance, in the true car's frame. */
interface CarFrameError {
  along: number;
  across: number;
  /** covariance of (along, across) */
  pAA: number;
  pAC: number;
  pCC: number;
}

function carFrameError(mean: number[], cov: number[][], truth: Pose): CarFrameError {
  const c = Math.cos(truth.heading), s = Math.sin(truth.heading);
  const dx = mean[STATE.x] - truth.x, dy = mean[STATE.y] - truth.y;
  const a = cov[STATE.x][STATE.x], b = cov[STATE.x][STATE.y], d = cov[STATE.y][STATE.y];
  return {
    along: c * dx + s * dy,
    across: -s * dx + c * dy,
    // R P Rᵀ with R the turn into the car's frame
    pAA: c * c * a + 2 * c * s * b + s * s * d,
    pAC: -c * s * a + (c * c - s * s) * b + c * s * d,
    pCC: s * s * a - 2 * c * s * b + c * c * d,
  };
}

/**
 * Exponential moving average of a CarFrameError, in simulation time (so it
 * stands still when paused and keeps pace at any time scale). Averaging
 * covariances gives a covariance, so the patch stays a proper ellipse.
 */
class ErrorSmoother {
  private value: CarFrameError | null = null;
  private t = 0;

  step(raw: CarFrameError, t: number, timeConstant: number): CarFrameError {
    const dt = t - this.t;
    this.t = t;
    if (!this.value || dt < 0 || timeConstant <= 0) return (this.value = { ...raw });
    const w = 1 - Math.exp(-dt / timeConstant);
    const v = this.value;
    for (const key of Object.keys(v) as (keyof CarFrameError)[]) v[key] += w * (raw[key] - v[key]);
    return v;
  }

  restart(): void {
    this.value = null;
  }
}

class FilterView {
  /** the spots, in the light map */
  readonly root = new THREE.Group();
  /** the 3σ ellipse and the dot at the estimated position */
  private readonly light: GroundLight;
  private showDot = true;
  /** the unit disc every spot is stretched from */
  private readonly disc = new THREE.CircleGeometry(1, SEGMENTS);
  /** the average the dot and ellipse are drawn from */
  readonly smoother = new ErrorSmoother();
  /** spots at the sigma points, one instanced mesh, made when first needed */
  private sigmaDots: THREE.InstancedMesh | null = null;
  /** their averaged errors in the car's frame (along, across per point), and when */
  private sigmaErrors: Float64Array | null = null;
  private sigmaT = 0;
  /** spots at the particles, one instanced mesh, made when first needed */
  private particleDots: THREE.InstancedMesh | null = null;
  /** the light's colour, linear */
  private readonly color: THREE.Color;
  private readonly frame: SceneFrame;

  constructor(color: string, frame: SceneFrame) {
    this.color = new THREE.Color(color).lerp(new THREE.Color("#ffffff"), LIGHT_WHITENESS);
    this.frame = frame;
    this.light = new GroundLight(this.color, LIGHT_STRENGTH);
  }

  /** Show or hide the ellipse and the dot. */
  setVisible(ellipse: boolean, dot: boolean): void {
    this.light.visible = ellipse;
    this.showDot = dot;
    if (!dot) this.light.placeDot(0, 0, 0);
  }

  /**
   * Draw the dot and ellipse: the car's position now, plus k × the error `e`.
   * Returns where the dot went.
   */
  place(now: Pose, e: CarFrameError, k: number): { x: number; y: number } {
    const c = Math.cos(now.heading), s = Math.sin(now.heading);
    const x = now.x + k * (c * e.along - s * e.across);
    const y = now.y + k * (s * e.along + c * e.across);
    if (this.showDot) this.light.placeDot(x, y, MARKER_RADIUS);

    // the 3σ ellipse from the eigenvectors of the 2×2 covariance, in the car's
    // frame, then turned with the car
    const a = e.pAA, b = e.pAC, d = e.pCC;
    const mid = (a + d) / 2, r = Math.hypot((a - d) / 2, b);
    const l1 = Math.max(0, mid + r), l2 = Math.max(0, mid - r);
    const angle = now.heading + 0.5 * Math.atan2(2 * b, a - d);
    // tiny but not zero, so the matrix can still be inverted
    const r1 = Math.max(1e-4, 3 * k * Math.sqrt(l1)), r2 = Math.max(1e-4, 3 * k * Math.sqrt(l2));
    this.light.place(x, y, angle, r1, r2);
    return { x, y };
  }

  /** The car was moved: forget the averages. */
  restart(): void {
    this.smoother.restart();
    this.sigmaErrors = null;
  }

  /**
   * Draw the sigma points: like the dot, the car's position now plus k × each
   * point's error from the truth at the filter's time, averaged per point.
   */
  placeSigmaPoints(points: number[][], now: Pose & { t: number }, then: Pose, k: number, timeConstant: number, spots: Bounds): void {
    const n = points.length;
    const cosT = Math.cos(then.heading), sinT = Math.sin(then.heading);
    const raw = new Float64Array(2 * n);
    points.forEach((p, i) => {
      const dx = p[STATE.x] - then.x, dy = p[STATE.y] - then.y;
      raw[2 * i] = cosT * dx + sinT * dy;
      raw[2 * i + 1] = -sinT * dx + cosT * dy;
    });
    const dt = now.t - this.sigmaT;
    this.sigmaT = now.t;
    if (!this.sigmaErrors || this.sigmaErrors.length !== raw.length || dt < 0 || timeConstant <= 0) {
      this.sigmaErrors = raw;
    } else {
      const w = 1 - Math.exp(-dt / timeConstant);
      for (let i = 0; i < raw.length; i++) this.sigmaErrors[i] += w * (raw[i] - this.sigmaErrors[i]);
    }

    const dots = (this.sigmaDots = this.spots(this.sigmaDots, n, SIGMA_LOOK));
    const c = Math.cos(now.heading), s = Math.sin(now.heading);
    const m = new THREE.Matrix4();
    for (let i = 0; i < n; i++) {
      const along = this.sigmaErrors[2 * i], across = this.sigmaErrors[2 * i + 1];
      const x = now.x + k * (c * along - s * across);
      const y = now.y + k * (s * along + c * across);
      dots.setMatrixAt(i, this.spotMatrix(m, x, y, SIGMA_RADIUS));
      spots.add(x, y, SIGMA_RADIUS);
    }
    dots.instanceMatrix.needsUpdate = true;
  }

  hideSigmaPoints(): void {
    if (this.sigmaDots) this.sigmaDots.visible = false;
  }

  /**
   * Draw the particles around the dot at `at`: each particle's offset from
   * the cloud's `mean`, turned into the car's frame at the filter's time
   * (`then`) and back out with the car now, k times larger. Unaveraged.
   */
  placeParticles(states: Float64Array, mean: readonly number[], at: { x: number; y: number }, now: Pose, then: Pose, k: number, spots: Bounds): void {
    const n = states.length / STATE_SIZE;
    const dots = (this.particleDots = this.spots(this.particleDots, n, PARTICLE_LOOK));
    // turn by the heading change from then to now: into then's car frame, out of now's
    const turn = now.heading - then.heading;
    const c = Math.cos(turn), s = Math.sin(turn);
    const m = new THREE.Matrix4();
    for (let i = 0; i < n; i++) {
      const o = i * STATE_SIZE;
      const dx = states[o + STATE.x] - mean[STATE.x], dy = states[o + STATE.y] - mean[STATE.y];
      const x = at.x + k * (c * dx - s * dy);
      const y = at.y + k * (s * dx + c * dy);
      dots.setMatrixAt(i, this.spotMatrix(m, x, y, PARTICLE_RADIUS));
      spots.add(x, y, PARTICLE_RADIUS);
    }
    dots.instanceMatrix.needsUpdate = true;
  }

  hideParticles(): void {
    if (this.particleDots) this.particleDots.visible = false;
  }

  /**
   * `dots`, shown with room for `n` spots of light of `look`: a new instanced
   * mesh if there isn't one or it is too small.
   */
  private spots(dots: THREE.InstancedMesh | null, n: number, look: typeof SIGMA_LOOK): THREE.InstancedMesh {
    if (!dots || dots.instanceMatrix.count < n) {
      if (dots) {
        this.root.remove(dots);
        dots.dispose();
      }
      const fill = this.color.clone().multiplyScalar(LIGHT_STRENGTH * look.fill);
      const rim = new THREE.Color(1, 1, 1).multiplyScalar(LIGHT_STRENGTH * look.rim);
      dots = new THREE.InstancedMesh(this.disc, lightSpotMaterial({ fill, rim, rimFraction: look.rimFraction }), n);
      dots.frustumCulled = false; // its instances move every frame
      this.root.add(dots);
    }
    dots.visible = true;
    dots.count = n;
    return dots;
  }

  /** Set `m` to the matrix that lays the unit disc flat at simulation (x, y), radius `r`; returns it. */
  private spotMatrix(m: THREE.Matrix4, x: number, y: number, r: number): THREE.Matrix4 {
    // the light map is seen from straight above, so the height doesn't matter
    const centre = this.frame.toVector(x, y, this.frame.zRef);
    return m.makeBasis(new THREE.Vector3(r, 0, 0), new THREE.Vector3(0, 0, -r), new THREE.Vector3(0, 1, 0)).setPosition(centre);
  }
}
