import * as THREE from "three";

/**
 * Converts simulation coordinates to three.js coordinates.
 *
 * Simulation: x = east, y = north, z = height above sea level (z-up).
 * three.js:   x = east, y = up, z = south (y-up, right-handed).
 *
 * Heights are shifted by `zRef` so the scene sits near y = 0 instead of ~400 m.
 */
export class SceneFrame {
  readonly zRef: number;

  constructor(zRef: number) {
    this.zRef = zRef;
  }

  /** Write the three.js position of simulation point (x, y, z) into `out` at `offset`. */
  write(out: Float32Array | number[], offset: number, x: number, y: number, z: number): void {
    out[offset] = x;
    out[offset + 1] = z - this.zRef;
    out[offset + 2] = -y;
  }

  toVector(x: number, y: number, z: number): THREE.Vector3 {
    return new THREE.Vector3(x, z - this.zRef, -y);
  }

  /** Inverse of toVector: three.js point back to simulation (x, y, z). */
  fromVector(v: THREE.Vector3): [number, number, number] {
    return [v.x, -v.z, v.y + this.zRef];
  }
}
