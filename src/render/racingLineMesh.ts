import * as THREE from "three";
import type { World } from "../sim/world";
import { leftNormal, roadHeightAt } from "../sim/track";
import type { SceneFrame } from "./frame";
import { receiveGroundLights } from "./groundLights";

const WIDTH = 0.3; // [m]
const LIFT = 0.03; // above the road surface, so it is drawn on top [m]

/**
 * The racing line painted on the road as a thin strip. Its height follows the
 * road surface (including camber) under each point.
 */
export function buildRacingLineMesh(world: World, frame: SceneFrame): THREE.Mesh {
  const line = world.racingLine;
  const stations = line.adaptiveStations((1.5 * Math.PI) / 180, 2);
  const positions = new Float32Array(stations.length * 2 * 3);
  let hint = 0;
  stations.forEach((s, k) => {
    const p = line.at(s);
    const [nx, ny] = leftNormal(p.heading);
    for (const [side, lat] of [[0, -WIDTH / 2], [1, WIDTH / 2]] as const) {
      const x = p.x + lat * nx, y = p.y + lat * ny;
      const pr = world.track.projectFrom(x, y, hint);
      hint = pr.s;
      const z = roadHeightAt(world.track.at(pr.s), pr.lateral) + LIFT;
      frame.write(positions, (k * 2 + side) * 3, x, y, z);
    }
  });
  const indices: number[] = [];
  const n = stations.length;
  for (let k = 0; k < n; k++) {
    const a = k * 2, b = ((k + 1) % n) * 2;
    indices.push(a, b, a + 1, a + 1, b, b + 1);
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setIndex(indices);
  geometry.computeVertexNormals();
  const mesh = new THREE.Mesh(
    geometry,
    receiveGroundLights(new THREE.MeshStandardMaterial({
      color: 0x7f97b0,
      roughness: 0.8,
      polygonOffset: true,
      polygonOffsetFactor: -2,
      polygonOffsetUnits: -2,
    })),
  );
  mesh.receiveShadow = true;
  return mesh;
}
