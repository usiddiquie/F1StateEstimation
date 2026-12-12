import * as THREE from "three";

/** direction the sunlight comes from (three.js axes: x east, y up, z south) */
export const SUN_FROM = new THREE.Vector3(-0.55, 0.6, 0.45).normalize(); // about 40° above the south-west horizon
/** half the width of the shadow box around the car: the car and its shadow, with room to spare [m] */
const HALF_SIZE = 6;
/** shadow texels: 2048 over 12 m is 6 mm, sharp enough for wings and suspension arms */
const SHADOW_MAP_SIZE = 2048;
/** the shadow camera sits this far up-sun of the car, and sees this deep a slab [m] */
const SUN_DISTANCE = 50;
const DEPTH_RANGE = 100;

/**
 * Sky light plus a sun.
 *
 * The static scene's shadows are baked (see BakedLighting), so the sun's
 * shadow map only has the car in it: a small box that follows the car, sharp
 * whatever the camera does.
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
    const shadow = this.sun.shadow;
    shadow.mapSize.set(SHADOW_MAP_SIZE, SHADOW_MAP_SIZE);
    const cam = shadow.camera;
    cam.left = cam.bottom = -HALF_SIZE;
    cam.right = cam.top = HALF_SIZE;
    cam.near = SUN_DISTANCE - DEPTH_RANGE / 2;
    cam.far = SUN_DISTANCE + DEPTH_RANGE / 2;
    cam.updateProjectionMatrix();
    // offsets that stop the car shadowing itself in stripes
    const texel = (2 * HALF_SIZE) / SHADOW_MAP_SIZE;
    shadow.normalBias = texel * 1.5;
    shadow.bias = -0.0005;
    shadow.radius = 2;
    scene.add(this.sun);
    scene.add(this.sun.target);
  }

  /** Centre the shadow box on `position` (the car). */
  follow(position: THREE.Vector3): void {
    this.sun.target.position.copy(position);
    this.sun.position.copy(position).addScaledVector(SUN_FROM, SUN_DISTANCE);
  }
}
