import * as THREE from "three";
import { STATE } from "../estimation/estimator";
import type { BankEntry, FilterBank } from "../estimation/filterBank";
import { angleDiff } from "../sim/angles";
import type { VehicleParams } from "../sim/vehicle/params";
import type { World } from "../sim/world";
import type { SceneFrame } from "./frame";

type Pose = { x: number; y: number; heading: number };

const RING_POINTS = 64;
/** drawn this far above the ground, so lines don't sink into it [m] */
const LIFT = 0.15;

/**
 * Where each running filter thinks the car is:
 * - a ghost car: a translucent box in the filter's colour at its estimated
 *   pose;
 * - its uncertainty: a patch on the ground, strongest at the estimate and
 *   fading out with the filter's own probability of the car being there, with
 *   a faint ring at 3σ (inside which it is 99% sure the car is).
 *
 * Everything is drawn from the filter's error relative to the true car, in the
 * car's own frame (along, across, heading, and the position covariance turned
 * the same way), added back onto where the car is now. That allows two things
 * for the eye, neither of which touches the filters or the plots:
 *
 * - `magnify`: a good filter's errors and uncertainty can be far smaller than
 *   the car (the EKF's are millimetres). The error and the patch are drawn
 *   that many times larger; whether the true car sits inside the patch is the
 *   same question at every zoom.
 * - `smoothing`: the error and covariance are averaged over about this many
 *   seconds. A filter's estimate jumps a little with every lidar scan (10
 *   times a second) and its uncertainty grows between scans and shrinks at
 *   each; magnified, that is a blur. Averaging in the car's frame, not the
 *   world's, keeps the drawing on the car at any speed: only the offset and
 *   the shape lag, never the position.
 */
export class EstimatesView {
  readonly group = new THREE.Group();
  private readonly views = new Map<string, FilterView>();
  private readonly world: World;
  private readonly frame: SceneFrame;
  private readonly car: VehicleParams;
  private readonly bank: FilterBank;
  private flags = { ghosts: true, uncertainty: true };
  /** how many times the errors and uncertainty are drawn larger than they are */
  magnify = 1;
  /** time constant of the display averaging [s]; 0 for none */
  smoothing = 0.5;

  constructor(world: World, frame: SceneFrame, car: VehicleParams, bank: FilterBank) {
    this.world = world;
    this.frame = frame;
    this.car = car;
    this.bank = bank;
    this.group.userData.noAmbientOcclusion = true;
    bank.onReset(() => {
      for (const v of this.views.values()) v.smoother.restart();
    });
  }

  get showGhosts(): boolean { return this.flags.ghosts; }
  set showGhosts(v: boolean) { this.flags.ghosts = v; }
  get showUncertainty(): boolean { return this.flags.uncertainty; }
  set showUncertainty(v: boolean) { this.flags.uncertainty = v; }

  /**
   * Move everything to the filters' current estimates. Call once a frame.
   *
   * Asks each filter directly rather than using the bank's 20 Hz comparisons,
   * and takes its error against the true pose at the filter's last step (the
   * frame is drawn up to 10 ms later, when the car has moved on by up to
   * 0.8 m: magnified, that would be tens of metres of error that isn't there).
   */
  update(): void {
    const now = this.bank.truth();
    const then = this.bank.poseAtLastStep;
    for (const [id, view] of this.views) {
      const entry = this.bank.entries.get(id);
      view.root.visible = entry !== undefined;
      if (!entry) continue;
      view.ghost.visible = this.flags.ghosts;
      view.uncertainty.visible = this.flags.uncertainty;
      const est = entry.estimator.estimate();
      const e = view.smoother.step(carFrameError(est.mean, est.covariance, then), now.t, this.smoothing);
      view.place(now, e, this.magnify);
    }
    for (const [id, entry] of this.bank.entries) if (!this.views.has(id)) this.viewFor(id, entry);
  }

  private viewFor(id: string, entry: BankEntry): FilterView {
    let v = this.views.get(id);
    if (!v) {
      v = new FilterView(entry.kind.color, this.world, this.frame, this.car);
      this.views.set(id, v);
      this.group.add(v.root);
    }
    return v;
  }
}

/** A filter's error and position covariance, in the true car's frame. */
interface CarFrameError {
  along: number;
  across: number;
  heading: number;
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
    heading: angleDiff(truth.heading, mean[STATE.heading]),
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

/**
 * A disc of radius 1 whose colour fades as a 2D Gaussian with σ = 1/3: so,
 * stretched to the 3σ ellipse, its opacity follows the filter's probability
 * density, from full at the estimate to about 1% of that at the edge.
 */
function fadingDiscMaterial(color: string): THREE.ShaderMaterial {
  return new THREE.ShaderMaterial({
    uniforms: { color: { value: new THREE.Color(color) }, peak: { value: 0.75 } },
    vertexShader: /* glsl */ `
      varying vec2 vUnit;
      void main() {
        vUnit = position.xy;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }`,
    fragmentShader: /* glsl */ `
      uniform vec3 color;
      uniform float peak;
      varying vec2 vUnit;
      void main() {
        float r2 = dot(vUnit, vUnit);         // (distance / 3σ)²
        gl_FragColor = vec4(color, peak * exp(-4.5 * r2));
      }`,
    transparent: true,
    depthTest: false,
    depthWrite: false,
    side: THREE.DoubleSide,
  });
}

class FilterView {
  readonly root = new THREE.Group();
  readonly ghost: THREE.Mesh;
  /** the fading patch and its 3σ ring */
  readonly uncertainty = new THREE.Group();
  /** the average the ghost and patch are drawn from */
  readonly smoother = new ErrorSmoother();
  private readonly world: World;
  private readonly frame: SceneFrame;

  constructor(color: string, world: World, frame: SceneFrame, car: VehicleParams) {
    this.world = world;
    this.frame = frame;
    // the box is built in three.js axes: x forward, y up, z to the right
    this.ghost = new THREE.Mesh(
      new THREE.BoxGeometry(car.length, 1.2, car.width).translate(0, 0.6, 0),
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.35, depthWrite: false }),
    );
    const edges = new THREE.LineSegments(
      new THREE.EdgesGeometry(this.ghost.geometry),
      new THREE.LineBasicMaterial({ color }),
    );
    this.ghost.add(edges);

    // the uncertainty is an overlay: drawn over the scene, so an estimate that
    // has wandered off across the hills doesn't vanish into them
    // both in a unit circle, stretched and turned onto the ellipse by the group's matrix
    const patch = new THREE.Mesh(new THREE.CircleGeometry(1, RING_POINTS), fadingDiscMaterial(color));
    const ringGeometry = new THREE.BufferGeometry().setFromPoints(
      Array.from({ length: RING_POINTS }, (_, i) => {
        const t = (2 * Math.PI * i) / RING_POINTS;
        return new THREE.Vector3(Math.cos(t), Math.sin(t), 0);
      }),
    );
    const ring = new THREE.LineLoop(
      ringGeometry,
      new THREE.LineBasicMaterial({ color, depthTest: false, transparent: true, opacity: 0.5 }),
    );
    for (const o of [patch, ring]) {
      o.frustumCulled = false;
      o.renderOrder = 9;
    }
    this.uncertainty.add(patch, ring);
    this.uncertainty.matrixAutoUpdate = false;

    this.root.add(this.ghost, this.uncertainty);
  }

  /** Draw the ghost and patch: the car's pose now, plus k × the error `e`. */
  place(now: Pose, e: CarFrameError, k: number): void {
    const c = Math.cos(now.heading), s = Math.sin(now.heading);
    const x = now.x + k * (c * e.along - s * e.across);
    const y = now.y + k * (s * e.along + c * e.across);
    const z = this.world.ground.height(x, y);
    this.ghost.position.copy(this.frame.toVector(x, y, z));
    // three.js turns about its y axis (up); simulation headings are anticlockwise seen from above
    this.ghost.rotation.set(0, now.heading + k * e.heading, 0);

    // the 3σ ellipse from the eigenvectors of the 2×2 covariance, in the car's
    // frame, then turned with the car
    const a = e.pAA, b = e.pAC, d = e.pCC;
    const mid = (a + d) / 2, r = Math.hypot((a - d) / 2, b);
    const l1 = Math.max(0, mid + r), l2 = Math.max(0, mid - r);
    const angle = now.heading + 0.5 * Math.atan2(2 * b, a - d);
    const ca = Math.cos(angle), sa = Math.sin(angle);
    // tiny but not zero, so the matrix can still be inverted
    const r1 = Math.max(1e-4, 3 * k * Math.sqrt(l1)), r2 = Math.max(1e-4, 3 * k * Math.sqrt(l2));
    // the unit circle's x and y axes go to the ellipse's axes; flat at the
    // centre's ground height (an ellipse big enough for the hills to matter is
    // a filter that has lost the car anyway)
    const lift = z + LIFT;
    const centre = this.frame.toVector(x, y, lift);
    const axis1 = this.frame.toVector(x + r1 * ca, y + r1 * sa, lift).sub(centre);
    const axis2 = this.frame.toVector(x - r2 * sa, y + r2 * ca, lift).sub(centre);
    const normal = new THREE.Vector3().crossVectors(axis1, axis2).normalize();
    this.uncertainty.matrix.makeBasis(axis1, axis2, normal).setPosition(centre);
    this.uncertainty.matrixWorldNeedsUpdate = true;
  }
}
