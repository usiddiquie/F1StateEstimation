import * as THREE from "three";
import type { LidarScan } from "../sim/sensors/lidar";
import type { World } from "../sim/world";
import type { SceneFrame } from "./frame";

const HIT_HEIGHT = 0.6; // drawn this far above the ground under each hit, about mid-barrier [m]
const BEAM_HEIGHT = 1.0; // beams start this far above the road under the car [m]
const PULL_BACK = 0.1; // dots are drawn this much short of the hit, so most of each sticks out of the wall [m]
const DOT_RADIUS = 0.15; // [m]

/**
 * The latest lidar scan in the scene: a dot where each beam hit, and optionally
 * the beams themselves as faint lines from the lidar.
 *
 * Hits are placed with the measured (noisy) ranges from where the lidar really
 * was, so the dots show what the sensor reports: scattered around the barrier
 * face by the range noise, with gaps where beams dropped out.
 */
export class LidarView {
  readonly group = new THREE.Group();
  private readonly dots: THREE.InstancedMesh;
  private readonly beams: THREE.LineSegments;
  private readonly world: World;
  private readonly frame: SceneFrame;
  private lastScan = -1;

  /** `beamCount`: the most beams a scan can have */
  constructor(world: World, frame: SceneFrame, beamCount: number) {
    this.world = world;
    this.frame = frame;

    // small spheres rather than point sprites: a sprite is depth-tested at one depth
    // across its whole square, so against a wall seen at a grazing angle most of it
    // disappears behind the wall face
    this.dots = new THREE.InstancedMesh(
      new THREE.SphereGeometry(DOT_RADIUS, 10, 6),
      new THREE.MeshBasicMaterial({ color: 0xe4572e }),
      beamCount,
    );
    this.dots.count = 0;
    this.dots.frustumCulled = false;

    const beamGeometry = new THREE.BufferGeometry();
    beamGeometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(beamCount * 6), 3));
    this.beams = new THREE.LineSegments(
      beamGeometry,
      new THREE.LineBasicMaterial({ color: 0xe4572e, transparent: true, opacity: 0.18, depthWrite: false }),
    );
    this.beams.frustumCulled = false;
    this.beams.visible = false;

    this.group.add(this.dots, this.beams);
  }

  set showHits(v: boolean) {
    this.dots.visible = v;
  }
  get showHits(): boolean {
    return this.dots.visible;
  }
  set showBeams(v: boolean) {
    this.beams.visible = v;
  }
  get showBeams(): boolean {
    return this.beams.visible;
  }

  /** Show `scan`, taken with the car's road surface at height `carZ` (simulation z). */
  update(scan: LidarScan | null, carZ: number): void {
    if (!scan || scan.t === this.lastScan) return;
    this.lastScan = scan.t;
    const { x, y, heading } = scan.truth;
    const lines = this.beams.geometry.getAttribute("position") as THREE.BufferAttribute;
    const l = lines.array as Float32Array;
    const place = new THREE.Matrix4();
    let n = 0;
    for (let i = 0; i < scan.ranges.length; i++) {
      const r = scan.ranges[i];
      if (r === Infinity) continue;
      const a = heading + i * scan.angleStep;
      const d = Math.max(0, r - PULL_BACK);
      const hx = x + d * Math.cos(a), hy = y + d * Math.sin(a);
      const hz = this.world.ground.height(hx, hy) + HIT_HEIGHT;
      this.dots.setMatrixAt(n, place.makeTranslation(this.frame.toVector(hx, hy, hz)));
      this.frame.write(l, n * 6, x, y, carZ + BEAM_HEIGHT);
      this.frame.write(l, n * 6 + 3, hx, hy, hz);
      n++;
    }
    this.dots.count = n;
    this.dots.instanceMatrix.needsUpdate = true;
    this.beams.geometry.setDrawRange(0, n * 2);
    lines.needsUpdate = true;
  }
}
