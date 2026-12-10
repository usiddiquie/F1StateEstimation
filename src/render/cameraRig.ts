import * as THREE from "three";
import { angleDiff } from "../sim/angles";
import type { View } from "./view";

export type CameraMode = "chase" | "orbit" | "free";

const CHASE_DISTANCE = 11; // behind the car [m]
const CHASE_HEIGHT = 3.5; // above it [m]
const HEADING_SMOOTHING = 3; // how quickly the chase camera swings round behind the car [1/s]
const HEIGHT_SMOOTHING = 4; // how quickly it follows the car up and down [1/s]

/**
 * Moves the camera with the car.
 *
 * - chase: a fixed distance behind and above the car. It swings round behind the
 *   car a little late, so turns and slides are visible, and follows height
 *   changes smoothly so crests don't jolt the view;
 * - orbit: the orbit controls still work, but their centre moves with the car;
 * - free: the plain orbit controls, nothing follows the car.
 */
export class CameraRig {
  mode: CameraMode = "chase";
  private readonly view: View;
  private readonly lastTarget = new THREE.Vector3();
  private hasLast = false;
  private yaw = 0;
  private height = 0;

  constructor(view: View) {
    this.view = view;
  }

  setMode(mode: CameraMode): void {
    this.mode = mode;
    this.view.controls.enabled = mode !== "chase";
    this.hasLast = false;
  }

  /**
   * @param carPosition where the car is (three.js coordinates)
   * @param carYaw its heading in simulation terms (anticlockwise from east)
   */
  update(carPosition: THREE.Vector3, carYaw: number, dt: number): void {
    const { camera, controls } = this.view;
    const target = carPosition.clone().add(new THREE.Vector3(0, 1.0, 0));
    if (this.mode === "chase") {
      if (!this.hasLast) {
        this.yaw = carYaw;
        this.height = target.y;
      }
      this.yaw += angleDiff(this.yaw, carYaw) * (1 - Math.exp(-HEADING_SMOOTHING * dt));
      this.height += (target.y - this.height) * (1 - Math.exp(-HEIGHT_SMOOTHING * dt));
      // forward in three.js: east = +x, north = -z
      const forward = new THREE.Vector3(Math.cos(this.yaw), 0, -Math.sin(this.yaw));
      camera.position.copy(target).addScaledVector(forward, -CHASE_DISTANCE);
      camera.position.y = this.height + CHASE_HEIGHT;
      controls.target.copy(target);
      camera.lookAt(target);
    } else if (this.mode === "orbit") {
      // move camera and orbit centre together, so the view the user set up is kept
      if (this.hasLast) camera.position.add(target.clone().sub(this.lastTarget));
      controls.target.copy(target);
    }
    this.lastTarget.copy(target);
    this.hasLast = true;
  }
}
