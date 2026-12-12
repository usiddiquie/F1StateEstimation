import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import type { CarState } from "../sim/vehicle/car";
import type { VehicleParams } from "../sim/vehicle/params";
import { shadeSunBy } from "./bakedLighting";
import { CAR_ORDER } from "./estimatesView";
import type { SceneFrame } from "./frame";

const MODEL_URL = "/models/race_car.glb";
/** the model's painted materials: given a glossy clear coat over their colour */
const PAINTS = new Set(["RC_Paint", "RC_LightRed"]);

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
 *
 * The car casts the only live shadow (see Lighting). It also has a soft dark
 * patch under it, standing in for the sky light it blocks, which grounds it.
 * Where the baked lighting has the road in shadow, the car's sunlight is dimmed
 * to match (see setSunlight).
 */
export class CarMesh {
  readonly group = new THREE.Group();
  private readonly frontPivots: THREE.Object3D[] = [];
  private readonly wheels: THREE.Object3D[] = [];
  private readonly frame: SceneFrame;
  private readonly wheelRadius: number;
  private readonly sunlight = { value: 1 };
  private readonly materials = new Set<THREE.Material>();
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

    const materials = this.materials;
    const coated = new Map<THREE.Material, THREE.Material>();
    this.group.traverse((o) => {
      if (!(o as THREE.Mesh).isMesh) return;
      const mesh = o as THREE.Mesh;
      if (!Array.isArray(mesh.material) && PAINTS.has(mesh.material.name)) {
        if (!coated.has(mesh.material)) coated.set(mesh.material, clearCoated(mesh.material as THREE.MeshStandardMaterial));
        mesh.material = coated.get(mesh.material)!;
      }
      o.castShadow = o.receiveShadow = true;
      // over the filters' ellipses and dots (see estimatesView). Only on
      // meshes: three.js sorts first by the nearest group's renderOrder
      o.renderOrder = CAR_ORDER;
      const m = (o as THREE.Mesh).material;
      for (const x of Array.isArray(m) ? m : [m]) materials.add(x);
    });
    for (const m of materials) shadeSunBy(m, this.sunlight);
    this.group.add(contactShadow(new THREE.Box3().setFromObject(model)));
  }

  /**
   * Reflect `env` (see buildEnvironment) in the car's paint, glass and rims.
   * The sky light already lights the car evenly, so the reflection's own
   * diffuse light is turned down to `intensity`, enough for the shine to show.
   */
  setEnvironment(env: THREE.Texture, intensity = 0.35): void {
    for (const m of this.materials) {
      if (!(m instanceof THREE.MeshStandardMaterial)) continue;
      m.envMap = env;
      m.envMapIntensity = intensity;
      m.needsUpdate = true;
    }
  }

  /** How much sun reaches the car, 0 to 1: less in the shade of a barrier or a hill. */
  setSunlight(amount: number): void {
    this.sunlight.value = amount;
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

/** Car paint: the model's colour under a glossy clear coat, which mirrors the sky. */
function clearCoated(m: THREE.MeshStandardMaterial): THREE.MeshPhysicalMaterial {
  const p = new THREE.MeshPhysicalMaterial();
  THREE.MeshStandardMaterial.prototype.copy.call(p, m);
  p.roughness = 0.45;
  p.clearcoat = 1;
  p.clearcoatRoughness = 0.06;
  return p;
}

/** how far the dark patch reaches beyond the car's outline [m] */
const CONTACT_SPREAD = 0.5;
const CONTACT_DARKNESS = 0.55;

/**
 * A soft dark patch on the road under a car whose model fills `box` (in the
 * car's own frame): darkest in the middle, fading out a little beyond the
 * car's outline.
 */
function contactShadow(box: THREE.Box3): THREE.Mesh {
  const size = 128;
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = size;
  const ctx = canvas.getContext("2d")!;
  // a black rounded rectangle on transparent, blurred: its edge fades over the outer quarter
  ctx.filter = `blur(${size / 10}px)`;
  ctx.fillStyle = "#000";
  ctx.beginPath();
  ctx.roundRect(size * 0.2, size * 0.2, size * 0.6, size * 0.6, size * 0.15);
  ctx.fill();
  const texture = new THREE.CanvasTexture(canvas);
  const length = box.max.x - box.min.x + 2 * CONTACT_SPREAD, width = box.max.z - box.min.z + 2 * CONTACT_SPREAD;
  // the canvas square maps to the plane; its shape covers the middle 60%
  const patch = new THREE.Mesh(
    new THREE.PlaneGeometry(length / 0.6, width / 0.6).rotateX(-Math.PI / 2),
    new THREE.MeshBasicMaterial({ map: texture, transparent: true, opacity: CONTACT_DARKNESS, depthWrite: false }),
  );
  patch.position.set((box.min.x + box.max.x) / 2, 0.01, (box.min.z + box.max.z) / 2);
  // under the car, over the filters' ellipses on the road
  patch.renderOrder = CAR_ORDER - 0.5;
  patch.userData.noAmbientOcclusion = true;
  return patch;
}
