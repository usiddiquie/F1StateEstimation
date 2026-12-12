import * as THREE from "three";
import type { RunoffWidths } from "../sim/ground";
import { leftNormal, roadHeightAt, type Track } from "../sim/track";
import type { SceneFrame } from "./frame";
import { joinSeamNormals } from "./roadMesh";

const MAX_TURN = (1.5 * Math.PI) / 180; // same row spacing as the road mesh
const MAX_STEP = 4;
const SKIRT_DEPTH = 0.3; // the outer edge hangs down this far, inside the barrier [m]

/**
 * The run-off beside each road edge, as a flat strip following the road exactly:
 * from the road edge, level with it, out to the middle of the barrier (less on the
 * inside of very tight corners, see RunoffWidths).
 *
 * The ground could be drawn by the platform mesh alone, but its 4 m grid can't
 * follow the curving road edge: triangles reaching over the edge poke through the
 * road. So the platform is tucked out of sight under road and run-off (see
 * Ground.meshHeight) and this strip draws the run-off instead. Its outer edge,
 * where it meets the platform, is hidden inside the barrier.
 *
 * Like the road, each vertex carries `ribbon` (distance along the lap, offset
 * from the centreline), and the last row repeats the first at the lap's length.
 */
export function buildRunoffGeometry(track: Track, widths: RunoffWidths, frame: SceneFrame): THREE.BufferGeometry {
  const stations = [...track.adaptiveStations(MAX_TURN, MAX_STEP), track.length];
  // per row, right to left: right skirt bottom, right outer, right edge | left edge, left outer, left skirt bottom
  const perRow = 6;
  const positions = new Float32Array(stations.length * perRow * 3);
  const ribbon = new Float32Array(stations.length * perRow * 2);
  stations.forEach((s, row) => {
    const p = track.at(s);
    const [nx, ny] = leftNormal(p.heading);
    const right = roadHeightAt(p, -p.widthRight), left = roadHeightAt(p, p.widthLeft);
    const wl = widths.at(s, 1), wr = widths.at(s, -1);
    let v = row * perRow;
    const put = (lat: number, z: number) => {
      frame.write(positions, v * 3, p.x + lat * nx, p.y + lat * ny, z);
      ribbon[v * 2] = s;
      ribbon[v * 2 + 1] = lat;
      v++;
    };
    put(-p.widthRight - wr, right - SKIRT_DEPTH);
    put(-p.widthRight - wr, right);
    put(-p.widthRight, right);
    put(p.widthLeft, left);
    put(p.widthLeft + wl, left);
    put(p.widthLeft + wl, left - SKIRT_DEPTH);
  });

  // quads between rows, wound like the road's so the strips face up; the road
  // itself (between vertices 2 and 3) is left out
  const indices: number[] = [];
  const rows = stations.length;
  for (let r = 0; r < rows - 1; r++) {
    const a = r * perRow, b = (r + 1) * perRow;
    for (const k of [0, 1, 3, 4]) indices.push(a + k, b + k, a + k + 1, a + k + 1, b + k, b + k + 1);
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute("ribbon", new THREE.BufferAttribute(ribbon, 2));
  geometry.setIndex(indices);
  geometry.computeVertexNormals();
  joinSeamNormals(geometry, perRow);
  return geometry;
}
