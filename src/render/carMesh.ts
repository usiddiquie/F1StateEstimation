import * as THREE from "three";
import { RoundedBoxGeometry } from "three/addons/geometries/RoundedBoxGeometry.js";
import type { CarState } from "../sim/vehicle/car";
import type { VehicleParams } from "../sim/vehicle/params";
import type { SceneFrame } from "./frame";

const WHEEL_RADIUS = 0.33;
const WHEEL_WIDTH = 0.3;
const RIDE_HEIGHT = 0.12; // gap under the body [m]

/**
 * A simple, smooth car: rounded body and cabin, four wheels. The front wheels
 * turn with the steering angle and all wheels roll with the distance driven.
 *
 * Built in the car's own frame with three.js axes: x forward, y up, z to the
 * right, with the origin on the road under the centre of mass.
 */
export class CarMesh {
  readonly group = new THREE.Group();
  private readonly frontPivots: THREE.Group[] = [];
  private readonly wheels: THREE.Mesh[] = [];
  private readonly frame: SceneFrame;
  private rolled = 0;

  constructor(p: VehicleParams, frame: SceneFrame) {
    this.frame = frame;
    const overhang = (p.length - p.cgToFront - p.cgToRear) / 2;
    const front = p.cgToFront + overhang, back = -(p.cgToRear + overhang);
    const bodyHeight = 0.62;

    const paint = new THREE.MeshStandardMaterial({ color: 0xf7f6f2, roughness: 0.35, metalness: 0.05 });
    const glass = new THREE.MeshStandardMaterial({ color: 0x8e979f, roughness: 0.15, metalness: 0.2 });
    const rubber = new THREE.MeshStandardMaterial({ color: 0x3b3b3b, roughness: 0.9 });
    const hub = new THREE.MeshStandardMaterial({ color: 0xc9c9c6, roughness: 0.5, metalness: 0.3 });

    const body = new THREE.Mesh(new RoundedBoxGeometry(front - back, bodyHeight, p.width - 2 * WHEEL_WIDTH - 0.04, 6, 0.22), paint);
    body.position.set((front + back) / 2, RIDE_HEIGHT + bodyHeight / 2 + 0.08, 0);
    this.group.add(body);

    const cabin = new THREE.Mesh(new RoundedBoxGeometry(1.9, 0.48, p.width * 0.6, 6, 0.2), glass);
    cabin.position.set(-0.45, RIDE_HEIGHT + bodyHeight + 0.2, 0);
    this.group.add(cabin);

    // wheels: cylinders turned to roll about the car's lateral axis
    const tyreGeometry = new THREE.CylinderGeometry(WHEEL_RADIUS, WHEEL_RADIUS, WHEEL_WIDTH, 40, 1);
    tyreGeometry.rotateX(Math.PI / 2);
    const hubGeometry = new THREE.CylinderGeometry(WHEEL_RADIUS * 0.6, WHEEL_RADIUS * 0.6, WHEEL_WIDTH + 0.01, 24, 1);
    hubGeometry.rotateX(Math.PI / 2);
    const track = p.width / 2 - WHEEL_WIDTH / 2; // wheels outside the body, flush with the car's width
    for (const [x, isFront] of [[p.cgToFront, true], [-p.cgToRear, false]] as const) {
      for (const z of [-track, track]) {
        const pivot = new THREE.Group(); // steers (front only)
        pivot.position.set(x, WHEEL_RADIUS, z);
        const wheel = new THREE.Mesh(tyreGeometry, rubber); // spins
        wheel.add(new THREE.Mesh(hubGeometry, hub));
        pivot.add(wheel);
        this.group.add(pivot);
        this.wheels.push(wheel);
        if (isFront) this.frontPivots.push(pivot);
      }
    }

    this.group.traverse((o) => {
      if ((o as THREE.Mesh).isMesh) o.castShadow = o.receiveShadow = true;
    });
  }

  /** Place the car where the simulation has it; `distance` is how far it moved since last time. */
  update(car: CarState, distance: number): void {
    this.group.position.copy(this.frame.toVector(car.x, car.y, car.z));
    // yaw about the vertical, then pitch (nose up) and roll (left side up) on the
    // car's own axes; the car's left is three.js -z in its frame
    this.group.rotation.set(car.roll, car.yaw, car.pitch, "YZX");
    for (const pivot of this.frontPivots) pivot.rotation.y = car.steer;
    this.rolled -= distance / WHEEL_RADIUS;
    for (const wheel of this.wheels) wheel.rotation.z = this.rolled;
  }
}
