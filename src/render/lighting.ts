import * as THREE from "three";

const SHADOW_MAP_SIZE = 4096;
/** direction the sunlight comes from (three.js axes: x east, y up, z south) */
const SUN_FROM = new THREE.Vector3(-0.55, 0.6, 0.45).normalize(); // about 40° above the south-west horizon
/** the shadow camera sits this far from what it looks at, and sees this deep a slab around it [m] */
const SUN_DISTANCE = 3000;
const DEPTH_RANGE = 5000;
/** depth offset against shadow acne [m] */
const DEPTH_BIAS = 0.03;

/**
 * Sky light plus a sun that casts shadows.
 *
 * One shadow map can't cover a 2 km scene sharply, so the sun's shadow box is
 * centred on whatever the camera is looking at and sized by how far away the
 * camera is: tight and crisp close up, wide and soft when zoomed out.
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
    this.sun.shadow.radius = 3;
    scene.add(this.sun);
    scene.add(this.sun.target);
  }

  /** Re-aim the shadow box at `target`, sized for a camera `distance` away. */
  follow(target: THREE.Vector3, distance: number): void {
    const half = THREE.MathUtils.clamp(distance * 0.9, 40, 1800);
    const cam = this.sun.shadow.camera;
    cam.left = -half;
    cam.right = half;
    cam.top = half;
    cam.bottom = -half;
    cam.near = SUN_DISTANCE - DEPTH_RANGE / 2;
    cam.far = SUN_DISTANCE + DEPTH_RANGE / 2;
    cam.updateProjectionMatrix();
    this.sun.target.position.copy(target);
    this.sun.position.copy(target).addScaledVector(SUN_FROM, SUN_DISTANCE);
    // offsets that stop surfaces shadowing themselves. normalBias is in metres,
    // scaled to the shadow texel size. bias is a fraction of the shadow camera's
    // depth range, so it is converted from metres: a fixed fraction of a range
    // kilometres deep would lift shadows a metre or more off whatever casts them.
    const texel = (2 * half) / SHADOW_MAP_SIZE;
    this.sun.shadow.normalBias = texel * 1.5;
    this.sun.shadow.bias = -DEPTH_BIAS / DEPTH_RANGE;
  }
}
