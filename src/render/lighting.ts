import * as THREE from "three";

const SHADOW_MAP_SIZE = 4096;
/** direction the sunlight comes from (three.js axes: x east, y up, z south) */
const SUN_FROM = new THREE.Vector3(-0.55, 0.6, 0.45).normalize(); // about 40° above the south-west horizon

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
    cam.near = 1;
    cam.far = 6000;
    cam.updateProjectionMatrix();
    this.sun.target.position.copy(target);
    this.sun.position.copy(target).addScaledVector(SUN_FROM, 3000);
    // offsets that stop surfaces shadowing themselves, scaled to the shadow texel size
    const texel = (2 * half) / SHADOW_MAP_SIZE;
    this.sun.shadow.normalBias = texel * 1.5;
    this.sun.shadow.bias = -0.0002;
  }
}
