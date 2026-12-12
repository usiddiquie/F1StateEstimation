import * as THREE from "three";

const SHADOW_MAP_SIZE = 4096;
/** direction the sunlight comes from (three.js axes: x east, y up, z south) */
export const SUN_FROM = new THREE.Vector3(-0.55, 0.6, 0.45).normalize(); // about 40° above the south-west horizon
/** the shadow camera sits this far from what it looks at, and sees this deep a slab around it [m] */
const SUN_DISTANCE = 3000;
const DEPTH_RANGE = 5000;
/**
 * Smallest half-size of the shadow box [m]. Sets how far ahead shadows reach in
 * the chase view: 150 m gives shadows up to about 250 m ahead, with 7 cm shadow
 * texels, plenty for the soft shadows of a car and barriers.
 */
const MIN_HALF_SIZE = 150;
/** width of the soft edge of shadows close up [m] */
const SOFTNESS = 0.06;
/** depth offset against shadow acne [m] */
const DEPTH_BIAS = 0.03;

/**
 * Sky light plus a sun that casts shadows.
 *
 * One shadow map can't cover a 2 km scene sharply, so the sun's shadow box
 * follows the camera and is sized by how far away it is from what it looks at:
 * tighter and crisper close up, wide and soft when zoomed out. Close to the
 * ground the camera sees far down the road, so the box is pushed forward along
 * the view, covering mostly what lies ahead rather than what is behind.
 */
export class Lighting {
  readonly sun: THREE.DirectionalLight;
  readonly sky: THREE.HemisphereLight;

  constructor(scene: THREE.Scene) {
    // white from above, warm grey bounce from below
    this.sky = new THREE.HemisphereLight(0xffffff, 0xc9c3b8, 0.9);
    scene.add(this.sky);

    this.sun = new THREE.DirectionalLight(0xffffff, 2.4);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(SHADOW_MAP_SIZE, SHADOW_MAP_SIZE);
    scene.add(this.sun);
    scene.add(this.sun.target);
  }

  /** Re-aim the shadow box for a camera at `cameraPosition` looking at `target`. */
  follow(cameraPosition: THREE.Vector3, target: THREE.Vector3): void {
    const distance = cameraPosition.distanceTo(target);
    const half = THREE.MathUtils.clamp(distance * 0.9, MIN_HALF_SIZE, 1800);
    // centre: from the target, most of the way to the far side of the box along the
    // view direction (flattened onto the ground)
    const ahead = target.clone().sub(cameraPosition).setY(0);
    const centre = target.clone();
    if (ahead.lengthSq() > 1e-6) centre.addScaledVector(ahead.normalize(), half * 0.7);
    const cam = this.sun.shadow.camera;
    cam.left = -half;
    cam.right = half;
    cam.top = half;
    cam.bottom = -half;
    cam.near = SUN_DISTANCE - DEPTH_RANGE / 2;
    cam.far = SUN_DISTANCE + DEPTH_RANGE / 2;
    cam.updateProjectionMatrix();
    this.sun.target.position.copy(centre);
    this.sun.position.copy(centre).addScaledVector(SUN_FROM, SUN_DISTANCE);
    // offsets that stop surfaces shadowing themselves. normalBias is in metres,
    // scaled to the shadow texel size. bias is a fraction of the shadow camera's
    // depth range, so it is converted from metres: a fixed fraction of a range
    // kilometres deep would lift shadows a metre or more off whatever casts them.
    const texel = (2 * half) / SHADOW_MAP_SIZE;
    this.sun.shadow.normalBias = texel * 1.5;
    // soften shadow edges by about the same few centimetres whatever the texel size
    this.sun.shadow.radius = THREE.MathUtils.clamp(SOFTNESS / texel, 1, 4);
    this.sun.shadow.bias = -DEPTH_BIAS / DEPTH_RANGE;
  }
}
