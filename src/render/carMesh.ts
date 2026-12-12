import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import type { CarState } from "../sim/vehicle/car";
import type { VehicleParams } from "../sim/vehicle/params";
import { CAR_ORDER } from "./estimatesView";
import type { SceneFrame } from "./frame";

const MODEL_URL = "/models/race_car.glb";

/**
 * The car, drawn from the glTF model in public/models (made in Blender; see
 * assets/). The front wheels turn with the steering angle and all wheels roll
 * with the distance driven.
 *
 * The model is built in the car's own frame with three.js axes: x forward, y up,
 * z to the right, origin on the ground midway between the axles. Each wheel
 * hangs from a `WheelPivot_XX` node at its hub (FL, FR, RL, RR), which steers
 * about y, and spins about its own z, the axle. The model is scaled so its
 * axles land on the simulated car's, and moved so the origin of `group` is on
 * the road under the centre of mass.
 */
export class CarMesh {
  readonly group = new THREE.Group();
  private readonly frontPivots: THREE.Object3D[] = [];
  private readonly wheels: THREE.Object3D[] = [];
  private readonly frame: SceneFrame;
  private readonly wheelRadius: number;
  private rolled = 0;

  static async load(p: VehicleParams, frame: SceneFrame): Promise<CarMesh> {
    const gltf = await new GLTFLoader().loadAsync(MODEL_URL);
    return new CarMesh(p, frame, gltf.scene);
  }

  private constructor(p: VehicleParams, frame: SceneFrame, model: THREE.Object3D) {
    this.frame = frame;
    const pivot = (tag: string) => {
      const o = model.getObjectByName(`WheelPivot_${tag}`);
      if (!o) throw new Error(`car model has no WheelPivot_${tag}`);
      return o;
    };
    for (const tag of ["FL", "FR", "RL", "RR"]) {
      const wheel = model.getObjectByName(`Wheel_${tag}`);
      if (!wheel) throw new Error(`car model has no Wheel_${tag}`);
      this.wheels.push(wheel);
    }
    this.frontPivots.push(pivot("FL"), pivot("FR"));

    const wheelbase = pivot("FL").position.x - pivot("RL").position.x;
    const scale = (p.cgToFront + p.cgToRear) / wheelbase;
    this.wheelRadius = pivot("FL").position.y * scale;
    model.scale.setScalar(scale);
    model.position.x = (p.cgToFront - p.cgToRear) / 2; // midway between the axles
    this.group.add(model);

    this.group.traverse((o) => {
      if (!(o as THREE.Mesh).isMesh) return;
      o.castShadow = o.receiveShadow = true;
      // over the filters' ellipses, under their dots (see estimatesView). Only on
      // meshes: three.js sorts first by the nearest group's renderOrder
      o.renderOrder = CAR_ORDER;
    });
  }

  /** Place the car where the simulation has it; `distance` is how far it moved since last time. */
  update(car: CarState, distance: number): void {
    this.group.position.copy(this.frame.toVector(car.x, car.y, car.z));
    // yaw about the vertical, then pitch (nose up) and roll (left side up) on the
    // car's own axes; the car's left is three.js -z in its frame
    this.group.rotation.set(car.roll, car.yaw, car.pitch, "YZX");
    for (const pivot of this.frontPivots) pivot.rotation.y = car.steer;
    this.rolled -= distance / this.wheelRadius;
    for (const wheel of this.wheels) wheel.rotation.z = this.rolled;
  }
}
