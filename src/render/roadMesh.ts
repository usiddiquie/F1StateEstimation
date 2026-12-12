import * as THREE from "three";
import { leftNormal, roadHeightAt, type Track } from "../sim/track";
import type { SceneFrame } from "./frame";

const STRIPS_ACROSS = 8; // road surface is split into this many strips across its width
const MAX_TURN = (1.5 * Math.PI) / 180; // at most this much heading change between rows
const MAX_STEP = 4; // and at most this far apart on straights [m]
const SKIRT_DEPTH = 0.3; // edge skirt hangs this far below the road [m]

/**
 * The road surface as one closed ribbon.
 *
 * Rows of vertices go across the road at stations along the lap (closer together
 * in tight corners). Each row has the road surface, tilted by the camber, and a
 * short vertical skirt at each edge so no gap shows between road and ground when
 * seen from a low angle. The skirts have their own vertices so their normals stay
 * horizontal and don't round off the road's edges.
 *
 * Each vertex also carries `ribbon`: its distance along the lap and offset from
 * the centreline, where the baked lighting is looked up (see bakedLighting). The
 * last row repeats the first at the lap's length, so that distance never jumps
 * back to 0 inside a triangle.
 */
export function buildRoadGeometry(track: Track, frame: SceneFrame): THREE.BufferGeometry {
  const stations = [...track.adaptiveStations(MAX_TURN, MAX_STEP), track.length];
  const across = STRIPS_ACROSS + 1;
  // per row: right skirt (bottom, top), road surface, left skirt (top, bottom)
  const perRow = across + 4;
  const positions = new Float32Array(stations.length * perRow * 3);
  const ribbon = new Float32Array(stations.length * perRow * 2);

  stations.forEach((s, row) => {
    const p = track.at(s);
    const [nx, ny] = leftNormal(p.heading);
    let v = row * perRow;
    const put = (lat: number, dz: number) => {
      frame.write(positions, v * 3, p.x + lat * nx, p.y + lat * ny, roadHeightAt(p, lat) + dz);
      ribbon[v * 2] = s;
      ribbon[v * 2 + 1] = lat;
      v++;
    };
    put(-p.widthRight, -SKIRT_DEPTH);
    put(-p.widthRight, 0);
    for (let k = 0; k < across; k++) put(-p.widthRight + ((p.widthLeft + p.widthRight) * k) / STRIPS_ACROSS, 0);
    put(p.widthLeft, 0);
    put(p.widthLeft, -SKIRT_DEPTH);
  });

  // quads between this row and the next; the two zero-width gaps between skirt
  // tops and road edges are skipped
  const indices: number[] = [];
  const rows = stations.length;
  const skip = new Set([1, across + 1]);
  for (let r = 0; r < rows - 1; r++) {
    const a = r * perRow, b = (r + 1) * perRow;
    for (let k = 0; k < perRow - 1; k++) {
      if (skip.has(k)) continue;
      // wound so the road's front face points up
      indices.push(a + k, b + k, a + k + 1, a + k + 1, b + k, b + k + 1);
    }
  }

  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute("ribbon", new THREE.BufferAttribute(ribbon, 2));
  geometry.setIndex(indices);
  geometry.computeVertexNormals();
  joinSeamNormals(geometry, perRow);
  return geometry;
}

/**
 * The first and last rows of a ribbon mesh are the same place (the start line),
 * but have their own vertices: give both the average of their normals, so no
 * crease shows there.
 */
export function joinSeamNormals(geometry: THREE.BufferGeometry, perRow: number): void {
  const n = geometry.getAttribute("normal") as THREE.BufferAttribute;
  const last = n.count - perRow;
  const v = new THREE.Vector3(), w = new THREE.Vector3();
  for (let k = 0; k < perRow; k++) {
    v.fromBufferAttribute(n, k).add(w.fromBufferAttribute(n, last + k)).normalize();
    n.setXYZ(k, v.x, v.y, v.z);
    n.setXYZ(last + k, v.x, v.y, v.z);
  }
}
