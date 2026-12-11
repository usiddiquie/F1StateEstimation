import * as THREE from "three";
import { Ekf } from "../estimation/ekf";
import type { FilterBank } from "../estimation/filterBank";
import { MAX_LIDAR_BEAMS } from "../sim/sensors/lidar";
import type { World } from "../sim/world";
import type { SceneFrame } from "./frame";

const USED = new THREE.Color(0x2a9d8f);
const REJECTED = new THREE.Color(0xd1495b);
const RADIUS = 0.22; // [m]
const HEIGHT = 0.6; // above the ground, about mid-barrier [m]

/**
 * What the EKF made of the last lidar scan: a ball where it expected each beam
 * it looked at to hit the wall, seen from its estimated pose. Green: the
 * reading agreed well enough and was used. Red: it was too far from what was
 * expected and was rejected.
 *
 * With "show lidar hits" also on, the green balls sit on the orange dots
 * (what the lidar really measured) when the estimate is good.
 */
export class EkfLidarView {
  readonly group = new THREE.Group();
  private readonly balls: THREE.InstancedMesh;
  private readonly world: World;
  private readonly frame: SceneFrame;
  private readonly bank: FilterBank;
  private shownT = -1;

  constructor(world: World, frame: SceneFrame, bank: FilterBank) {
    this.world = world;
    this.frame = frame;
    this.bank = bank;
    this.balls = new THREE.InstancedMesh(
      new THREE.SphereGeometry(RADIUS, 10, 6),
      new THREE.MeshBasicMaterial({ color: 0xffffff }),
      MAX_LIDAR_BEAMS,
    );
    this.balls.count = 0;
    this.balls.frustumCulled = false;
    this.group.add(this.balls);
    this.group.visible = false;
  }

  get show(): boolean {
    return this.group.visible;
  }
  set show(v: boolean) {
    this.group.visible = v;
  }

  update(): void {
    const ekf = this.bank.entries.get("ekf")?.estimator;
    const r = ekf instanceof Ekf ? ekf.lastUpdate : null;
    if (!r) {
      this.balls.count = 0;
      return;
    }
    if (!this.group.visible || r.t === this.shownT) return;
    this.shownT = r.t;
    const m = new THREE.Matrix4();
    let n = 0;
    const put = (x: number, y: number, color: THREE.Color) => {
      m.makeTranslation(this.frame.toVector(x, y, this.world.ground.height(x, y) + HEIGHT));
      this.balls.setMatrixAt(n, m);
      this.balls.setColorAt(n, color);
      n++;
    };
    for (const b of r.used) put(b.hitX, b.hitY, USED);
    for (const b of r.rejected) put(b.hitX, b.hitY, REJECTED);
    this.balls.count = n;
    this.balls.instanceMatrix.needsUpdate = true;
    if (this.balls.instanceColor) this.balls.instanceColor.needsUpdate = true;
  }
}
