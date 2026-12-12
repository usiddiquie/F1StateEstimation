import * as THREE from "three";
import { STATE } from "../estimation/estimator";
import type { BankEntry, FilterBank } from "../estimation/filterBank";
import type { World } from "../sim/world";
import type { SceneFrame } from "./frame";

type Pose = { x: number; y: number; heading: number };

const SEGMENTS = 64;
/** drawn this far above the ground, so nothing sinks into it [m] */
const LIFT = 0.15;
/** radius of the dot at the estimated position [m] */
const MARKER_RADIUS = 0.6;
/** radius of the dots at a UKF's sigma points [m] */
const SIGMA_RADIUS = 0.3;
/** radius of the dots at a particle filter's particles [m] */
const PARTICLE_RADIUS = 0.16;

/**
 * Where each running filter thinks the car is, on the ground in the filter's
 * colour:
 * - a dot with a white rim at its estimated position;
 * - its uncertainty: a filled ellipse with a solid edge at 3σ (inside which it
 *   is 99% sure the car is);
 * - for a UKF, its sigma points: the 13 states it pushes through the models
 *   instead of taking derivatives, as small dots where each puts the car;
 * - for a particle filter, its particles: the cloud of guesses that is its
 *   whole estimate, as tiny dots. Particles have no lasting identity (each
 *   scan copies some and drops others), so they can't be averaged one by one
 *   like the sigma points: the cloud's spread about its mean is drawn as it
 *   is, around the averaged dot.
 *
 * Both are drawn from the filter's error relative to the true car, in the
 * car's own frame (along, across, and the position covariance turned the same
 * way), added back onto where the car is now. That allows two things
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
  private readonly bank: FilterBank;
  private flags = { markers: true, uncertainty: true, sigmaPoints: true, particles: true };
  /** how many times the errors and uncertainty are drawn larger than they are */
  magnify = 100;
  /** time constant of the display averaging [s]; 0 for none */
  smoothing = 0.5;

  constructor(world: World, frame: SceneFrame, bank: FilterBank) {
    this.world = world;
    this.frame = frame;
    this.bank = bank;
    this.group.userData.noAmbientOcclusion = true;
    bank.onReset(() => {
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
      view.marker.visible = this.flags.markers;
      view.uncertainty.visible = this.flags.uncertainty;
      const est = entry.estimator.estimate();
      const e = view.smoother.step(carFrameError(est.mean, est.covariance, then), now.t, this.smoothing);
      const at = view.place(now, e, this.magnify);
      const f = entry.estimator as Partial<HasSigmaPoints & HasParticles>;
      if (this.flags.sigmaPoints && typeof f.sigmaPoints === "function") {
        view.placeSigmaPoints(f.sigmaPoints(), now, then, this.magnify, this.smoothing);
      } else {
        view.hideSigmaPoints();
      }
      if (this.flags.particles && typeof f.particle === "function" && f.count !== undefined) {
        view.placeParticles(f as HasParticles, est.mean, at, now, then, this.magnify);
      } else {
        view.hideParticles();
      }
    }
    for (const [id, entry] of this.bank.entries) if (!this.views.has(id)) this.viewFor(id, entry);
  }

  private viewFor(id: string, entry: BankEntry): FilterView {
    let v = this.views.get(id);
    if (!v) {
      v = new FilterView(entry.kind.color, this.world, this.frame);
      this.views.set(id, v);
      this.group.add(v.root);
    }
    return v;
  }
}

/** A filter that works with sigma points (the UKF). */
interface HasSigmaPoints {
  sigmaPoints(): number[][];
}

/** A filter that works with particles (the particle filter). */
interface HasParticles {
  readonly count: number;
  particle(i: number): ArrayLike<number>;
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

/**
 * A disc of radius 1, to be stretched onto a circle or ellipse: filled with
 * `color`, from `fillCentre` opacity in the middle to `fillEdge` at the rim,
 * with a solid rim `edgePx` pixels wide (the same on screen however the disc
 * is stretched or far away).
 */
function discMaterial(o: { color: string; edgeColor: string; fillCentre: number; fillEdge: number; edgePx: number }): THREE.ShaderMaterial {
  return new THREE.ShaderMaterial({
    uniforms: {
      color: { value: new THREE.Color(o.color) },
      edgeColor: { value: new THREE.Color(o.edgeColor) },
      fillCentre: { value: o.fillCentre },
      fillEdge: { value: o.fillEdge },
      edgePx: { value: o.edgePx },
    },
    vertexShader: /* glsl */ `
      varying vec2 vUnit;
      void main() {
        vUnit = position.xy;
        vec4 p = vec4(position, 1.0);
        #ifdef USE_INSTANCING
          p = instanceMatrix * p;
        #endif
        gl_Position = projectionMatrix * modelViewMatrix * p;
      }`,
    fragmentShader: /* glsl */ `
      uniform vec3 color;
      uniform vec3 edgeColor;
      uniform float fillCentre;
      uniform float fillEdge;
      uniform float edgePx;
      varying vec2 vUnit;
      void main() {
        float r = length(vUnit);
        float px = fwidth(r);                 // one pixel, in units of the radius
        float rim = smoothstep(1.0 - (edgePx + 1.0) * px, 1.0 - edgePx * px, r);
        float outside = smoothstep(1.0 - px, 1.0, r);
        float fill = mix(fillCentre, fillEdge, r * r);
        gl_FragColor = vec4(mix(color, edgeColor, rim), mix(fill, 1.0, rim) * (1.0 - outside));
      }`,
    // blended, but in the opaque pass so renderOrder can place it among the
    // ground and the car (see ELLIPSE_ORDER)
    transparent: false,
    blending: THREE.CustomBlending,
    blendSrc: THREE.SrcAlphaFactor,
    blendDst: THREE.OneMinusSrcAlphaFactor,
    depthTest: false,
    depthWrite: false,
    side: THREE.DoubleSide,
  });
}

/** Order of drawing: the ground and everything else (0), the ellipse, the dot, then the car. */
export const ELLIPSE_ORDER = 1;
/** a particle filter's particles: over its ellipse, under its dot */
const PARTICLE_ORDER = 1.5;
export const MARKER_ORDER = 2;
export const CAR_ORDER = 3;

class FilterView {
  readonly root = new THREE.Group();
  /** a dot at the estimated position */
  readonly marker: THREE.Mesh;
  /** the 3σ ellipse */
  readonly uncertainty: THREE.Mesh;
  /** the average the dot and ellipse are drawn from */
  readonly smoother = new ErrorSmoother();
  /** dots at the sigma points, made when first needed */
  private readonly sigmaDots: THREE.Mesh[] = [];
  /** their averaged errors in the car's frame (along, across per point), and when */
  private sigmaErrors: Float64Array | null = null;
  private sigmaT = 0;
  /** dots at the particles, one instanced mesh, made when first needed */
  private particleDots: THREE.InstancedMesh | null = null;
  private readonly color: string;
  private readonly world: World;
  private readonly frame: SceneFrame;

  constructor(color: string, world: World, frame: SceneFrame) {
    this.color = color;
    this.world = world;
    this.frame = frame;
    // both are overlays, drawn over the scene so an estimate that has wandered
    // off across the hills doesn't vanish into them; both are a unit disc,
    // stretched and turned into place by their matrix
    const disc = new THREE.CircleGeometry(1, SEGMENTS);
    this.uncertainty = new THREE.Mesh(disc, discMaterial({ color, edgeColor: color, fillCentre: 0.65, fillEdge: 0.45, edgePx: 3 }));
    this.uncertainty.renderOrder = ELLIPSE_ORDER;
    this.marker = new THREE.Mesh(disc, discMaterial({ color, edgeColor: "#ffffff", fillCentre: 1, fillEdge: 1, edgePx: 2.5 }));
    this.marker.renderOrder = MARKER_ORDER;
    for (const m of [this.uncertainty, this.marker]) {
      m.frustumCulled = false;
      m.matrixAutoUpdate = false;
    }
    this.root.add(this.uncertainty, this.marker);
  }

  /**
   * Draw the dot and ellipse: the car's position now, plus k × the error `e`.
   * Returns where the dot went.
   */
  place(now: Pose, e: CarFrameError, k: number): { x: number; y: number } {
    const c = Math.cos(now.heading), s = Math.sin(now.heading);
    const x = now.x + k * (c * e.along - s * e.across);
    const y = now.y + k * (s * e.along + c * e.across);
    // flat at the estimate's ground height (an ellipse big enough for the
    // hills to matter is a filter that has lost the car anyway)
    const lift = this.world.ground.height(x, y) + LIFT;
    this.stretch(this.marker, x, y, lift, 0, MARKER_RADIUS, MARKER_RADIUS);

    // the 3σ ellipse from the eigenvectors of the 2×2 covariance, in the car's
    // frame, then turned with the car
    const a = e.pAA, b = e.pAC, d = e.pCC;
    const mid = (a + d) / 2, r = Math.hypot((a - d) / 2, b);
    const l1 = Math.max(0, mid + r), l2 = Math.max(0, mid - r);
    const angle = now.heading + 0.5 * Math.atan2(2 * b, a - d);
    // tiny but not zero, so the matrix can still be inverted
    this.stretch(this.uncertainty, x, y, lift, angle,
      Math.max(1e-4, 3 * k * Math.sqrt(l1)), Math.max(1e-4, 3 * k * Math.sqrt(l2)));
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
  placeSigmaPoints(points: number[][], now: Pose & { t: number }, then: Pose, k: number, timeConstant: number): void {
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

    while (this.sigmaDots.length < n) {
      const dot = new THREE.Mesh(
        this.marker.geometry,
        discMaterial({ color: this.color, edgeColor: "#ffffff", fillCentre: 1, fillEdge: 1, edgePx: 1.5 }),
      );
      dot.renderOrder = MARKER_ORDER;
      dot.frustumCulled = false;
      dot.matrixAutoUpdate = false;
      this.sigmaDots.push(dot);
      this.root.add(dot);
    }
    const c = Math.cos(now.heading), s = Math.sin(now.heading);
    this.sigmaDots.forEach((dot, i) => {
      dot.visible = i < n;
      if (i >= n) return;
      const along = this.sigmaErrors![2 * i], across = this.sigmaErrors![2 * i + 1];
      const x = now.x + k * (c * along - s * across);
      const y = now.y + k * (s * along + c * across);
      this.stretch(dot, x, y, this.world.ground.height(x, y) + LIFT, 0, SIGMA_RADIUS, SIGMA_RADIUS);
    });
  }

  hideSigmaPoints(): void {
    for (const dot of this.sigmaDots) dot.visible = false;
  }

  /**
   * Draw the particles around the dot at `at`: each particle's offset from
   * the cloud's `mean`, turned into the car's frame at the filter's time
   * (`then`) and back out with the car now, k times larger. Unaveraged.
   */
  placeParticles(f: HasParticles, mean: readonly number[], at: { x: number; y: number }, now: Pose, then: Pose, k: number): void {
    const n = f.count;
    if (!this.particleDots || this.particleDots.count < n) {
      if (this.particleDots) {
        this.root.remove(this.particleDots);
        this.particleDots.dispose();
      }
      const dots = new THREE.InstancedMesh(
        this.marker.geometry,
        discMaterial({ color: this.color, edgeColor: "#ffffff", fillCentre: 0.9, fillEdge: 0.9, edgePx: 1 }),
        n,
      );
      dots.renderOrder = PARTICLE_ORDER;
      dots.frustumCulled = false;
      dots.matrixAutoUpdate = false;
      this.root.add(dots);
      this.particleDots = dots;
    }
    const dots = this.particleDots;
    dots.visible = true;
    dots.count = n;
    // turn by the heading change from then to now: into then's car frame, out of now's
    const turn = now.heading - then.heading;
    const c = Math.cos(turn), s = Math.sin(turn);
    const lift = this.world.ground.height(at.x, at.y) + LIFT;
    const m = new THREE.Matrix4();
    for (let i = 0; i < n; i++) {
      const p = f.particle(i);
      const dx = p[STATE.x] - mean[STATE.x], dy = p[STATE.y] - mean[STATE.y];
      const x = at.x + k * (c * dx - s * dy);
      const y = at.y + k * (s * dx + c * dy);
      dots.setMatrixAt(i, this.discMatrix(m, x, y, lift, 0, PARTICLE_RADIUS, PARTICLE_RADIUS));
    }
    dots.instanceMatrix.needsUpdate = true;
  }

  hideParticles(): void {
    if (this.particleDots) this.particleDots.visible = false;
  }

  /** Put the unit disc `m` at (x, y), its x axis along `angle` stretched to r1, its y axis to r2. */
  private stretch(m: THREE.Mesh, x: number, y: number, z: number, angle: number, r1: number, r2: number): void {
    this.discMatrix(m.matrix, x, y, z, angle, r1, r2);
    m.matrixWorldNeedsUpdate = true;
  }

  /** Set `m` to the matrix that puts the unit disc at (x, y, z), as `stretch` does; returns it. */
  private discMatrix(m: THREE.Matrix4, x: number, y: number, z: number, angle: number, r1: number, r2: number): THREE.Matrix4 {
    const ca = Math.cos(angle), sa = Math.sin(angle);
    const centre = this.frame.toVector(x, y, z);
    const axis1 = this.frame.toVector(x + r1 * ca, y + r1 * sa, z).sub(centre);
    const axis2 = this.frame.toVector(x - r2 * sa, y + r2 * ca, z).sub(centre);
    const normal = new THREE.Vector3().crossVectors(axis1, axis2).normalize();
    return m.makeBasis(axis1, axis2, normal).setPosition(centre);
  }
}
