import * as THREE from "three";
import { LAYOUT } from "../sim/layout";
import type { World } from "../sim/world";
import type { SceneFrame } from "./frame";

const GRID_STEP = 4; // spacing of the platform's top surface grid [m]

export interface PlatformGeometry {
  top: THREE.BufferGeometry;
  sides: THREE.BufferGeometry;
}

/**
 * The ground the track sits on, cut out as a rectangular block: a smooth top
 * surface following World.ground, and vertical sides down to a flat base.
 *
 * The block covers the track's bounding box plus LAYOUT.platformMargin on each
 * side. The top is a regular grid; its normals are averaged across triangles so
 * the hills shade smoothly. The sides have their own vertices so their edge with
 * the top stays sharp.
 */
export function buildPlatformGeometry(world: World, frame: SceneFrame): PlatformGeometry {
  const c = world.track.json.centerline;
  const m = LAYOUT.platformMargin;
  const xMin = Math.min(...c.x) - m, xMax = Math.max(...c.x) + m;
  const yMin = Math.min(...c.y) - m, yMax = Math.max(...c.y) + m;
  const nx = Math.ceil((xMax - xMin) / GRID_STEP) + 1;
  const ny = Math.ceil((yMax - yMin) / GRID_STEP) + 1;
  const gx = (i: number) => xMin + ((xMax - xMin) * i) / (nx - 1);
  const gy = (j: number) => yMin + ((yMax - yMin) * j) / (ny - 1);

  // ---- top surface
  const heights = new Float64Array(nx * ny);
  const positions = new Float32Array(nx * ny * 3);
  for (let j = 0; j < ny; j++) {
    for (let i = 0; i < nx; i++) {
      const k = j * nx + i;
      heights[k] = world.ground.meshHeight(gx(i), gy(j));
      frame.write(positions, k * 3, gx(i), gy(j), heights[k]);
    }
  }
  const indices: number[] = [];
  for (let j = 0; j < ny - 1; j++) {
    for (let i = 0; i < nx - 1; i++) {
      const a = j * nx + i, b = a + 1, d = a + nx, e = d + 1;
      // two triangles per cell, wound so the front faces up
      indices.push(a, b, e, a, e, d);
    }
  }
  const top = new THREE.BufferGeometry();
  top.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  top.setIndex(indices);
  top.computeVertexNormals();

  // ---- sides: walk the rim anticlockwise (seen from above), dropping a wall to the base
  let lowest = Infinity;
  for (const h of heights) lowest = Math.min(lowest, h);
  const base = lowest - LAYOUT.platformDepth;
  const rim: [number, number][] = [];
  for (let i = 0; i < nx - 1; i++) rim.push([i, 0]); // south edge, west → east
  for (let j = 0; j < ny - 1; j++) rim.push([nx - 1, j]); // east edge, south → north
  for (let i = nx - 1; i > 0; i--) rim.push([i, ny - 1]); // north edge, east → west
  for (let j = ny - 1; j > 0; j--) rim.push([0, j]); // west edge, north → south

  const sidePos: number[] = [];
  const sideIdx: number[] = [];
  for (let r = 0; r < rim.length; r++) {
    const [i0, j0] = rim[r];
    const [i1, j1] = rim[(r + 1) % rim.length];
    const v = sidePos.length / 3;
    for (const [i, j] of [[i0, j0], [i1, j1]]) {
      const top3 = frame.toVector(gx(i), gy(j), heights[j * nx + i]);
      const bot3 = frame.toVector(gx(i), gy(j), base);
      sidePos.push(top3.x, top3.y, top3.z, bot3.x, bot3.y, bot3.z);
    }
    // v: top0, v+1: bottom0, v+2: top1, v+3: bottom1 — faces point outward
    sideIdx.push(v, v + 1, v + 3, v, v + 3, v + 2);
  }
  const sides = new THREE.BufferGeometry();
  sides.setAttribute("position", new THREE.Float32BufferAttribute(sidePos, 3));
  sides.setIndex(sideIdx);
  sides.computeVertexNormals();

  return { top, sides };
}
