import * as THREE from "three";
import { LAYOUT } from "../sim/layout";
import type { World } from "../sim/world";
import type { SceneFrame } from "./frame";

const GRID_STEP = 4; // spacing of the platform's top surface grid [m]
/** grid points this close to the track get a ribbon coordinate (see below) [m] */
const RIBBON_REACH = 24;
/** within this far of the lap's end, distances along it are stored negative, so they run on through the start [m] */
const UNWRAP = 60;

/**
 * The heights of the platform's top: a regular grid over the track's bounding
 * box plus LAYOUT.platformMargin, in simulation coordinates.
 */
export interface PlatformGrid {
  xMin: number;
  xMax: number;
  yMin: number;
  yMax: number;
  /** grid points along x and y */
  nx: number;
  ny: number;
  /** World.ground.meshHeight at grid point (i, j), at index j * nx + i */
  heights: Float64Array;
  gx(i: number): number;
  gy(j: number): number;
  /**
   * Height of the mesh at (x, y), as drawn: each cell is two flat triangles, split
   * along the diagonal from (i, j) to (i + 1, j + 1).
   */
  heightAt(x: number, y: number): number;
}

export function platformGrid(world: World): PlatformGrid {
  const c = world.track.json.centerline;
  const m = LAYOUT.platformMargin;
  const xMin = Math.min(...c.x) - m, xMax = Math.max(...c.x) + m;
  const yMin = Math.min(...c.y) - m, yMax = Math.max(...c.y) + m;
  const nx = Math.ceil((xMax - xMin) / GRID_STEP) + 1;
  const ny = Math.ceil((yMax - yMin) / GRID_STEP) + 1;
  const gx = (i: number) => xMin + ((xMax - xMin) * i) / (nx - 1);
  const gy = (j: number) => yMin + ((yMax - yMin) * j) / (ny - 1);
  const heights = new Float64Array(nx * ny);
  for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) heights[j * nx + i] = world.ground.meshHeight(gx(i), gy(j));
  const heightAt = (x: number, y: number) => {
    const fx = ((x - xMin) / (xMax - xMin)) * (nx - 1), fy = ((y - yMin) / (yMax - yMin)) * (ny - 1);
    const i = Math.min(nx - 2, Math.max(0, Math.floor(fx))), j = Math.min(ny - 2, Math.max(0, Math.floor(fy)));
    const u = fx - i, v = fy - j;
    const a = heights[j * nx + i], b = heights[j * nx + i + 1], d = heights[(j + 1) * nx + i], e = heights[(j + 1) * nx + i + 1];
    return u >= v ? a + u * (b - a) + v * (e - b) : a + v * (d - a) + u * (e - d);
  };
  return { xMin, xMax, yMin, yMax, nx, ny, heights, gx, gy, heightAt };
}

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
 *
 * Near the track, the top's vertices carry `ribbon`: distance along the lap and
 * offset from the centreline, like the road's, so the ground beside the barriers
 * can use the road's finer baked lighting (see bakedLighting). Elsewhere the
 * offset is huge, which marks them as far away.
 */
export function buildPlatformGeometry(world: World, frame: SceneFrame): PlatformGeometry {
  const grid = platformGrid(world);
  const { nx, ny, heights, gx, gy } = grid;

  // ---- top surface
  const positions = new Float32Array(nx * ny * 3);
  const ribbon = new Float32Array(nx * ny * 2);
  const { length } = world.track;
  for (let j = 0; j < ny; j++) {
    for (let i = 0; i < nx; i++) {
      const k = j * nx + i;
      frame.write(positions, k * 3, gx(i), gy(j), heights[k]);
      const near = world.index.projectWithin(gx(i), gy(j), RIBBON_REACH);
      ribbon[k * 2] = near ? (near.s > length - UNWRAP ? near.s - length : near.s) : 0;
      ribbon[k * 2 + 1] = near ? near.lateral : 1e4;
    }
  }
  const indices: number[] = [];
  for (let j = 0; j < ny - 1; j++) {
    for (let i = 0; i < nx - 1; i++) {
      const a = j * nx + i, b = a + 1, d = a + nx, e = d + 1;
      // two triangles per cell, wound so the front faces up (see PlatformGrid.heightAt)
      indices.push(a, b, e, a, e, d);
    }
  }
  const top = new THREE.BufferGeometry();
  top.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  top.setAttribute("ribbon", new THREE.BufferAttribute(ribbon, 2));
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
