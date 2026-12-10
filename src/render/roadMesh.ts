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
 */
export function buildRoadGeometry(track: Track, frame: SceneFrame): THREE.BufferGeometry {
  const stations = track.adaptiveStations(MAX_TURN, MAX_STEP);
  const across = STRIPS_ACROSS + 1;
  // per row: right skirt (bottom, top), road surface, left skirt (top, bottom)
  const perRow = across + 4;
  const positions = new Float32Array(stations.length * perRow * 3);

  stations.forEach((s, row) => {
    const p = track.at(s);
    const [nx, ny] = leftNormal(p.heading);
    let v = row * perRow * 3;
    const put = (lat: number, dz: number) => {
      frame.write(positions, v, p.x + lat * nx, p.y + lat * ny, roadHeightAt(p, lat) + dz);
      v += 3;
    };
    put(-p.widthRight, -SKIRT_DEPTH);
    put(-p.widthRight, 0);
    for (let k = 0; k < across; k++) put(-p.widthRight + ((p.widthLeft + p.widthRight) * k) / STRIPS_ACROSS, 0);
    put(p.widthLeft, 0);
    put(p.widthLeft, -SKIRT_DEPTH);
  });

  // quads between this row and the next (the last row joins the first); the two
  // zero-width gaps between skirt tops and road edges are skipped
  const indices: number[] = [];
  const rows = stations.length;
  const skip = new Set([1, across + 1]);
  for (let r = 0; r < rows; r++) {
    const a = r * perRow, b = ((r + 1) % rows) * perRow;
    for (let k = 0; k < perRow - 1; k++) {
      if (skip.has(k)) continue;
      // wound so the road's front face points up
      indices.push(a + k, b + k, a + k + 1, a + k + 1, b + k, b + k + 1);
    }
  }

  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setIndex(indices);
  geometry.computeVertexNormals();
  return geometry;
}
