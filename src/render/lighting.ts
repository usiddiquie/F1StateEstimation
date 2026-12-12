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
const TEXEL = (2 * HALF_SIZE) / SHADOW_MAP_SIZE;
/** the shadow camera's own axes across the map (three.js points a light's camera with y up) */
const MAP_X = new THREE.Vector3(0, 1, 0).cross(SUN_FROM).normalize();
const MAP_Y = SUN_FROM.clone().cross(MAP_X);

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
    // a bright, nearly neutral sky from above (a touch cooler than the sun, so shade
    // still reads as shade), a muted green bounce off the grass from below
    this.sky = new THREE.HemisphereLight(0xf4f1ec, 0xa3a890, 1.4);
    scene.add(this.sky);

    // a late-afternoon gold; a little stronger to make up for the brightness the warmer colour loses
    this.sun = new THREE.DirectionalLight(0xffe6c4, 3.0);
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
    shadow.normalBias = TEXEL * 1.5;
    shadow.bias = -0.0005;
    shadow.radius = 2;
    scene.add(this.sun);
    scene.add(this.sun.target);
  }

  /**
   * Centre the shadow box on `position` (the car), moved to the nearest whole
   * texel across the map: shifted by fractions of a texel, the map would
   * sample the car differently every frame and its shadow's edges would crawl.
   */
  follow(position: THREE.Vector3): void {
    const snap = (axis: THREE.Vector3) => Math.round(position.dot(axis) / TEXEL) * TEXEL;
    const centre = new THREE.Vector3()
      .addScaledVector(MAP_X, snap(MAP_X))
      .addScaledVector(MAP_Y, snap(MAP_Y))
      .addScaledVector(SUN_FROM, position.dot(SUN_FROM));
    this.sun.target.position.copy(centre);
    this.sun.position.copy(centre).addScaledVector(SUN_FROM, SUN_DISTANCE);
  }
}
