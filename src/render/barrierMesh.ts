import * as THREE from "three";
import type { BarrierLine } from "../sim/barriers";
import { LAYOUT } from "../sim/layout";
import type { SceneFrame } from "./frame";

const TOP_RADIUS = 0.12; // rounding of the wall's top edges [m]
const ARC_STEPS = 5; // segments per rounded edge

/**
 * Cross-section of the wall: (across, up) pairs in metres, from the bottom of one
 * face, over the rounded top, to the bottom of the other. "Across" is measured to
 * the left of the barrier line's direction; "up" from the ground.
 */
function wallProfile(): [number, number][] {
  const a = LAYOUT.barrierThickness / 2, h = LAYOUT.barrierHeight, r = TOP_RADIUS;
  const pts: [number, number][] = [[-a, -LAYOUT.barrierFooting]];
  const arc = (cx: number, from: number, to: number) => {
    for (let k = 0; k <= ARC_STEPS; k++) {
      const t = from + ((to - from) * k) / ARC_STEPS;
      pts.push([cx + r * Math.cos(t), h - r + r * Math.sin(t)]);
    }
  };
  arc(-a + r, Math.PI, Math.PI / 2);
  arc(a - r, Math.PI / 2, 0);
  pts.push([a, -LAYOUT.barrierFooting]);
  return pts;
}

/**
 * Sweeps the wall profile along every barrier line. The walls stand vertical (they
 * don't lean with the road camber) and are buried LAYOUT.barrierFooting into the
 * ground so no gap shows on slopes. Walls that don't go all the way round get a
 * flat cap at each end.
 */
export function buildBarrierGeometry(lines: BarrierLine[], frame: SceneFrame): THREE.BufferGeometry {
  const profile = wallProfile();
  const cols = profile.length;
  const positions: number[] = [];
  const indices: number[] = [];
  // cap vertices get their own flat normals, so they are added after computing the rest
  const caps: { verts: [number, number, number][]; normal: [number, number, number] }[] = [];

  for (const line of lines) {
    const n = line.x.length;
    const base = positions.length / 3;
    for (let i = 0; i < n; i++) {
      // direction along the line from its neighbours (one-sided at open ends)
      const ip = line.closed ? (i - 1 + n) % n : Math.max(0, i - 1);
      const inx = line.closed ? (i + 1) % n : Math.min(n - 1, i + 1);
      let tx = line.x[inx] - line.x[ip], ty = line.y[inx] - line.y[ip];
      const len = Math.hypot(tx, ty);
      tx /= len; ty /= len;
      const mx = -ty, my = tx; // left of the line
      const ring: [number, number, number][] = [];
      for (const [u, v] of profile) {
        const p: [number, number, number] = [line.x[i] + u * mx, line.y[i] + u * my, line.ground[i] + v];
        positions.push(0, 0, 0);
        frame.write(positions, positions.length - 3, ...p);
        ring.push(p);
      }
      if (!line.closed && (i === 0 || i === n - 1)) {
        const out = i === 0 ? -1 : 1; // cap faces away from the wall
        caps.push({ verts: ring, normal: [out * tx, out * ty, 0] });
      }
    }
    const segments = line.closed ? n : n - 1;
    for (let r = 0; r < segments; r++) {
      const a = base + r * cols, b = base + ((r + 1) % n) * cols;
      for (let k = 0; k < cols - 1; k++) {
        indices.push(a + k, b + k, a + k + 1, a + k + 1, b + k, b + k + 1);
      }
    }
  }

  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
  geometry.setIndex(indices);
  geometry.computeVertexNormals();

  // append end caps: a fan over the profile, which is convex
  if (caps.length) {
    const pos = Array.from(geometry.getAttribute("position").array);
    const nor = Array.from(geometry.getAttribute("normal").array);
    for (const cap of caps) {
      const start = pos.length / 3;
      for (const p of cap.verts) {
        pos.push(0, 0, 0);
        frame.write(pos, pos.length - 3, ...p);
        const [nx, ny, nz] = cap.normal;
        nor.push(nx, nz, -ny); // direction, so no height offset
      }
      // wind the fan so its front face points along the cap normal (checked in
      // simulation coordinates; the mapping to three.js is a rotation, so it agrees)
      const [p0, p1, p2] = cap.verts;
      const e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
      const e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
      const cross = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
      const forward = cross[0] * cap.normal[0] + cross[1] * cap.normal[1] + cross[2] * cap.normal[2] > 0;
      for (let k = 1; k < cols - 1; k++) {
        if (forward) indices.push(start, start + k, start + k + 1);
        else indices.push(start, start + k + 1, start + k);
      }
    }
    geometry.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
    geometry.setAttribute("normal", new THREE.Float32BufferAttribute(nor, 3));
    geometry.setIndex(indices);
  }
  return geometry;
}
