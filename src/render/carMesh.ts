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
 * patch under it (`contactPatch`, added to the scene separately: it lies on
 * the ground, not in the car's frame), standing in for the sky light it
 * blocks, which grounds it.
 * Where the baked lighting has the road in shadow, the car's sunlight is dimmed
 * to match (see setSunlight).
 */
export class CarMesh {
  readonly group = new THREE.Group();
  readonly contactPatch: THREE.Mesh;
  private readonly contact: ContactPatch;
  private readonly frontPivots: THREE.Object3D[] = [];
  private readonly wheels: THREE.Object3D[] = [];
  private readonly frame: SceneFrame;
  private readonly wheelRadius: number;
  private readonly sunlight = { value: 1 };
  private readonly materials = new Set<THREE.Material>();
  private rolled = 0;

  /** `groundHeight`: height of the surface at simulation (x, y), for the patch under the car */
  static async load(p: VehicleParams, frame: SceneFrame, groundHeight: (x: number, y: number) => number): Promise<CarMesh> {
    const gltf = await new GLTFLoader().loadAsync(MODEL_URL);
    return new CarMesh(p, frame, gltf.scene, groundHeight);
  }

  private constructor(p: VehicleParams, frame: SceneFrame, model: THREE.Object3D, groundHeight: (x: number, y: number) => number) {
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
    this.contact = new ContactPatch(new THREE.Box3().setFromObject(model), frame, groundHeight);
    this.contactPatch = this.contact.mesh;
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
    this.contact.update(car);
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
const CONTACT_SPREAD = 0.6;
/** rounding of the outline's corners [m] */
const CONTACT_CORNER = 0.5;
const CONTACT_DARKNESS = 0.5;
/** above the ground, clear of the kerbs (3 cm) [m] */
const CONTACT_LIFT = 0.04;
/** grid of the patch: it bends with the ground at every vertex */
const CONTACT_SEGMENTS: [number, number] = [12, 6];

/**
 * A soft dark patch on the ground under the car: darkest under its outline,
 * fading to nothing CONTACT_SPREAD beyond it.
 *
 * It is a small grid draped over the ground, every vertex moved to the surface
 * under it each frame. A flat patch in the car's frame would follow the road's
 * slope only under the centre of the car, and where the road curves away its
 * ends would dip under the road, cutting the patch off along a line.
 */
class ContactPatch {
  readonly mesh: THREE.Mesh;
  /** each vertex's place in the car's frame: forward, right [m] */
  private readonly local: Float32Array;
  private readonly frame: SceneFrame;
  private readonly groundHeight: (x: number, y: number) => number;

  /** `box`: the car model's extent in its own frame (x forward, z right) */
  constructor(box: THREE.Box3, frame: SceneFrame, groundHeight: (x: number, y: number) => number) {
    this.frame = frame;
    this.groundHeight = groundHeight;
    const half = new THREE.Vector2((box.max.x - box.min.x) / 2, (box.max.z - box.min.z) / 2);
    const centre = new THREE.Vector2((box.max.x + box.min.x) / 2, (box.max.z + box.min.z) / 2);
    const size = half.clone().addScalar(CONTACT_SPREAD).multiplyScalar(2);
    const [nu, nv] = CONTACT_SEGMENTS;
    const geometry = new THREE.PlaneGeometry(size.x, size.y, nu, nv);
    const plane = geometry.getAttribute("position");
    this.local = new Float32Array(plane.count * 2);
    for (let k = 0; k < plane.count; k++) {
      // the plane's y is the car's right, for a texture seen the right way up from above
      this.local[k * 2] = centre.x + plane.getX(k);
      this.local[k * 2 + 1] = centre.y - plane.getY(k);
    }
    geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(plane.count * 3), 3));

    // the shade, from the distance outside a rounded rectangle the size of the car
    const [tw, th] = [128, 64];
    const alpha = new Uint8Array(tw * th * 4);
    for (let j = 0; j < th; j++) {
      for (let i = 0; i < tw; i++) {
        const x = Math.abs(((i + 0.5) / tw - 0.5) * size.x), y = Math.abs(((j + 0.5) / th - 0.5) * size.y);
        const qx = x - (half.x - CONTACT_CORNER), qy = y - (half.y - CONTACT_CORNER);
        const d = Math.hypot(Math.max(qx, 0), Math.max(qy, 0)) + Math.min(Math.max(qx, qy), 0) - CONTACT_CORNER;
        const t = THREE.MathUtils.clamp((d + 0.3) / (CONTACT_SPREAD + 0.3), 0, 1);
        alpha[(j * tw + i) * 4 + 3] = Math.round(255 * (1 - t * t * (3 - 2 * t)));
      }
    }
    const texture = new THREE.DataTexture(alpha, tw, th);
    texture.magFilter = texture.minFilter = THREE.LinearFilter;
    texture.needsUpdate = true;
    this.mesh = new THREE.Mesh(
      geometry,
      new THREE.MeshBasicMaterial({ color: 0x000000, map: texture, transparent: true, opacity: CONTACT_DARKNESS, depthWrite: false }),
    );
    this.mesh.frustumCulled = false; // its vertices move every frame
    // under the car, over the filters' ellipses on the road
    this.mesh.renderOrder = CAR_ORDER - 0.5;
  }

  /** Drape the patch over the ground under the car. */
  update(car: CarState): void {
    const pos = this.mesh.geometry.getAttribute("position") as THREE.BufferAttribute;
    const out = pos.array as Float32Array;
    const c = Math.cos(car.yaw), s = Math.sin(car.yaw);
    for (let k = 0; k < pos.count; k++) {
      const f = this.local[k * 2], r = this.local[k * 2 + 1];
      // forward is (c, s), right is (s, -c)
      const x = car.x + f * c + r * s, y = car.y + f * s - r * c;
      this.frame.write(out, k * 3, x, y, this.groundHeight(x, y) + CONTACT_LIFT);
    }
    pos.needsUpdate = true;
  }
}
