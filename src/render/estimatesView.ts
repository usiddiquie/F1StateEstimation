import * as THREE from "three";
import { STATE } from "../estimation/estimator";
import type { BankEntry, FilterBank } from "../estimation/filterBank";
import type { VehicleParams } from "../sim/vehicle/params";
import type { World } from "../sim/world";
import type { SceneFrame } from "./frame";

/** Trail points kept per filter: 10 minutes at the bank's 20 Hz. */
const TRAIL_POINTS = 12_000;
const ELLIPSE_POINTS = 64;
/** drawn this far above the ground, so lines don't sink into it [m] */
const LIFT = 0.15;

/**
 * Where each running filter thinks the car is:
 * - a ghost car: a translucent box in the filter's colour at its estimated
 *   pose;
 * - a trail: the path of its estimates since the car was last moved;
 * - an uncertainty ellipse on the ground: where the filter is 99% sure the
 *   car is (3σ of its position covariance). It grows while the filter only
 *   predicts and shrinks when a measurement pins the car down.
 */
export class EstimatesView {
  readonly group = new THREE.Group();
  private readonly views = new Map<string, FilterView>();
  private readonly world: World;
  private readonly frame: SceneFrame;
  private readonly car: VehicleParams;
  private readonly bank: FilterBank;
  private flags = { ghosts: true, trails: true, uncertainty: true };

  constructor(world: World, frame: SceneFrame, car: VehicleParams, bank: FilterBank) {
    this.world = world;
    this.frame = frame;
    this.car = car;
    this.bank = bank;
    bank.onSample((id) => {
      const entry = bank.entries.get(id);
      if (entry?.latest) this.viewFor(id, entry).addTrailPoint(entry.latest.mean);
    });
    bank.onReset(() => {
      for (const v of this.views.values()) v.clearTrail();
    });
  }

  get showGhosts(): boolean { return this.flags.ghosts; }
  set showGhosts(v: boolean) { this.flags.ghosts = v; }
  get showTrails(): boolean { return this.flags.trails; }
  set showTrails(v: boolean) { this.flags.trails = v; }
  get showUncertainty(): boolean { return this.flags.uncertainty; }
  set showUncertainty(v: boolean) { this.flags.uncertainty = v; }

  /**
   * Move everything to the filters' current estimates. Call once a frame.
   *
   * Asks each filter directly rather than using the bank's 20 Hz comparisons:
   * the filters update with every IMU sample (100 Hz), so the ghost is never
   * more than 10 ms behind, where the comparisons would leave it standing still
   * for a couple of frames and then jumping metres to catch up.
   */
  update(): void {
    for (const [id, view] of this.views) {
      const entry = this.bank.entries.get(id);
      view.root.visible = entry !== undefined;
      if (!entry) continue;
      view.ghost.visible = this.flags.ghosts;
      view.trail.visible = this.flags.trails;
      view.ellipse.visible = this.flags.uncertainty;
      const e = entry.estimator.estimate();
      view.place(e.mean, e.covariance);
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

class FilterView {
  readonly root = new THREE.Group();
  readonly ghost: THREE.Mesh;
  readonly trail: THREE.Line;
  readonly ellipse: THREE.LineLoop;
  private trailCount = 0;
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

    const trailGeometry = new THREE.BufferGeometry();
    trailGeometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(TRAIL_POINTS * 3), 3));
    trailGeometry.setDrawRange(0, 0);
    // trails and ellipses are overlays: drawn over the scene, so an estimate that
    // has wandered off across the hills doesn't vanish into them
    const overlay = () => new THREE.LineBasicMaterial({ color, depthTest: false, transparent: true, opacity: 0.85 });
    this.trail = new THREE.Line(trailGeometry, overlay());
    this.trail.frustumCulled = false;
    this.trail.renderOrder = 10;

    const ellipseGeometry = new THREE.BufferGeometry();
    ellipseGeometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(ELLIPSE_POINTS * 3), 3));
    this.ellipse = new THREE.LineLoop(ellipseGeometry, overlay());
    this.ellipse.frustumCulled = false;
    this.ellipse.renderOrder = 10;

    this.root.add(this.ghost, this.trail, this.ellipse);
  }

  place(mean: number[], cov: number[][]): void {
    const x = mean[STATE.x], y = mean[STATE.y], h = mean[STATE.heading];
    const z = this.world.ground.height(x, y);
    this.ghost.position.copy(this.frame.toVector(x, y, z));
    // three.js turns about its y axis (up); simulation headings are anticlockwise seen from above
    this.ghost.rotation.set(0, h, 0);

    // 3σ ellipse from the eigenvectors of the 2×2 position covariance
    const a = cov[STATE.x][STATE.x], b = cov[STATE.x][STATE.y], d = cov[STATE.y][STATE.y];
    const mid = (a + d) / 2, r = Math.hypot((a - d) / 2, b);
    const l1 = Math.max(0, mid + r), l2 = Math.max(0, mid - r);
    const angle = 0.5 * Math.atan2(2 * b, a - d);
    const c = Math.cos(angle), s = Math.sin(angle);
    const r1 = 3 * Math.sqrt(l1), r2 = 3 * Math.sqrt(l2);
    const pos = this.ellipse.geometry.getAttribute("position") as THREE.BufferAttribute;
    const arr = pos.array as Float32Array;
    for (let i = 0; i < ELLIPSE_POINTS; i++) {
      const t = (2 * Math.PI * i) / ELLIPSE_POINTS;
      const u = r1 * Math.cos(t), v = r2 * Math.sin(t);
      const px = x + u * c - v * s, py = y + u * s + v * c;
      this.frame.write(arr, i * 3, px, py, this.world.ground.height(px, py) + LIFT);
    }
    pos.needsUpdate = true;
  }

  addTrailPoint(mean: number[]): void {
    const pos = this.trail.geometry.getAttribute("position") as THREE.BufferAttribute;
    const arr = pos.array as Float32Array;
    if (this.trailCount === TRAIL_POINTS) {
      // full: drop the older half
      arr.copyWithin(0, (TRAIL_POINTS / 2) * 3);
      this.trailCount = TRAIL_POINTS / 2;
    }
    const x = mean[STATE.x], y = mean[STATE.y];
    this.frame.write(arr, this.trailCount * 3, x, y, this.world.ground.height(x, y) + LIFT);
    this.trailCount++;
    this.trail.geometry.setDrawRange(0, this.trailCount);
    pos.needsUpdate = true;
  }

  clearTrail(): void {
    this.trailCount = 0;
    this.trail.geometry.setDrawRange(0, 0);
  }
}
