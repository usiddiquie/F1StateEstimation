import * as THREE from "three";
import type { RunoffWidths } from "../sim/ground";
import { leftNormal, roadHeightAt, type Track, type TrackPoint } from "../sim/track";
import type { SceneFrame } from "./frame";

/** corners tighter than this get kerbs [m] */
const KERB_RADIUS = 250;
/** kerbs start this far before a corner and end this far after; closer corners share one [m] */
const KERB_LEAD = 12;
const KERB_WIDTH = 1.0; // [m]
/** kerbs stand this far above the run-off, with a sloped outer edge [m] */
const KERB_HEIGHT = 0.03;
const KERB_STEP = 1; // row spacing along the lap [m]
/** length of each red or white block [m] */
const KERB_BLOCK = 1.2;
const KERB_RED = new THREE.Color(0xc8453a);
const KERB_WHITE = new THREE.Color(0xf6f4ef);

const LINE_WIDTH = 0.2; // the white lines along the road edges [m]
const LINE_LIFT = 0.004; // [m]
const START_LINE_WIDTH = 0.6; // across the road at s = 0 [m]
const LINE_COLOR = 0xf8f7f3;

/** Stretches of the lap [start, end) where there are kerbs, on both sides. */
export function kerbStretches(track: Track): [number, number][] {
  const out: [number, number][] = [];
  for (let i = 0; i < track.n; i++) {
    if (Math.abs(track.kappa[i]) <= 1 / KERB_RADIUS) continue;
    const s = i * track.ds;
    const last = out[out.length - 1];
    if (last && s - KERB_LEAD <= last[1]) last[1] = s + track.ds + KERB_LEAD;
    else out.push([s - KERB_LEAD, s + track.ds + KERB_LEAD]);
  }
  return out;
}

/**
 * Red and white kerbs on the run-off beside the road, at every corner tighter
 * than KERB_RADIUS: a strip from the road edge outwards, slightly raised, with
 * a sloped outer edge. Narrower where the run-off is (inside tight corners).
 *
 * Its vertices carry `ribbon` (s, lat) like the road's: for the baked lighting,
 * and for the colour, which alternates in blocks along s (see kerbMaterial).
 */
export function buildKerbGeometry(track: Track, runoff: RunoffWidths, frame: SceneFrame): THREE.BufferGeometry {
  const positions: number[] = [];
  const ribbon: number[] = [];
  const indices: number[] = [];
  // per row, from the road edge out: edge, top outer, bottom outer
  const perRow = 3;
  for (const [s0, s1] of kerbStretches(track)) {
    const rows = Math.ceil((s1 - s0) / KERB_STEP) + 1;
    for (const side of [1, -1]) {
      const base = positions.length / 3;
      for (let r = 0; r < rows; r++) {
        const s = s0 + ((s1 - s0) * r) / (rows - 1);
        const p = track.at(s);
        const [nx, ny] = leftNormal(p.heading);
        const edge = side > 0 ? p.widthLeft : -p.widthRight;
        const z = roadHeightAt(p, edge);
        const width = Math.min(KERB_WIDTH, 0.8 * runoff.at(s, side));
        const put = (lat: number, dz: number) => {
          positions.push(0, 0, 0);
          frame.write(positions, positions.length - 3, p.x + lat * nx, p.y + lat * ny, z + dz);
          ribbon.push(s, lat);
        };
        put(edge, KERB_HEIGHT);
        put(edge + side * width, KERB_HEIGHT);
        put(edge + side * (width + 2 * KERB_HEIGHT), 0);
      }
      for (let r = 0; r < rows - 1; r++) {
        const a = base + r * perRow, b = a + perRow;
        for (let k = 0; k < perRow - 1; k++) {
          // wound so the front faces up on either side
          if (side > 0) indices.push(a + k, b + k, a + k + 1, a + k + 1, b + k, b + k + 1);
          else indices.push(a + k, a + k + 1, b + k, a + k + 1, b + k + 1, b + k);
        }
      }
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
  geometry.setAttribute("ribbon", new THREE.Float32BufferAttribute(ribbon, 2));
  geometry.setIndex(indices);
  geometry.computeVertexNormals();
  return geometry;
}

/**
 * Kerb material: blocks of red and white along the lap, from the `ribbon`
 * attribute. The blocks' edges are blurred by about a pixel, so they don't
 * shimmer in the distance.
 */
export function kerbMaterial(): THREE.MeshStandardMaterial {
  const m = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.6, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
  m.onBeforeCompile = (shader) => {
    shader.uniforms.kerbRed = { value: KERB_RED };
    shader.uniforms.kerbWhite = { value: KERB_WHITE };
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nattribute vec2 ribbon;\nvarying float vKerbS;")
      .replace("#include <begin_vertex>", "#include <begin_vertex>\nvKerbS = ribbon.x;");
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nuniform vec3 kerbRed, kerbWhite;\nvarying float vKerbS;")
      .replace(
        "#include <color_fragment>",
        /* glsl */ `#include <color_fragment>
        {
          // a square wave along s, its steps widened to one pixel
          float t = vKerbS / ${(2 * KERB_BLOCK).toFixed(3)};
          float w = max(fwidth(t), 1e-4);
          float f = fract(t);
          float red = smoothstep(0.5 - w, 0.5 + w, f) - smoothstep(1.0 - w, 1.0 + w, f) + 1.0 - smoothstep(-w, w, f);
          // far away, where blocks are under a few pixels, both blur to pink
          red = mix(red, 0.5, smoothstep(0.15, 0.4, w));
          diffuseColor.rgb *= mix(kerbWhite, kerbRed, red);
        }`,
      );
  };
  m.customProgramCacheKey = () => "kerb";
  return m;
}

/**
 * White lines painted along both road edges, just inside them, and the start
 * line across the road at s = 0. Like the road, the edge lines run once round
 * the lap and their vertices carry `ribbon`.
 */
export function buildLineGeometry(track: Track, frame: SceneFrame): THREE.BufferGeometry {
  const stations = [...track.adaptiveStations((1.5 * Math.PI) / 180, 4), track.length];
  const positions: number[] = [];
  const ribbon: number[] = [];
  const indices: number[] = [];
  const put = (s: number, lat: number) => {
    const p = track.at(s);
    const [nx, ny] = leftNormal(p.heading);
    positions.push(0, 0, 0);
    frame.write(positions, positions.length - 3, p.x + lat * nx, p.y + lat * ny, roadHeightAt(p, lat) + LINE_LIFT);
    ribbon.push(s, lat);
  };
  /** A strip of quads; row r runs from (sa, la) to (sb, lb), which must be on its left looking along the rows. */
  const strip = (rows: number, at: (r: number) => [number, number, number, number]) => {
    const base = positions.length / 3;
    for (let r = 0; r < rows; r++) {
      const [sa, la, sb, lb] = at(r);
      put(sa, la);
      put(sb, lb);
    }
    for (let r = 0; r < rows - 1; r++) {
      const a = base + r * 2, b = a + 2;
      // wound so the front faces up
      indices.push(a, b, a + 1, a + 1, b, b + 1);
    }
  };
  // the edge lines, along the lap
  for (const [lo, hi] of [[(p: TrackPoint) => p.widthLeft - LINE_WIDTH, (p: TrackPoint) => p.widthLeft], [(p: TrackPoint) => -p.widthRight, (p: TrackPoint) => -p.widthRight + LINE_WIDTH]]) {
    strip(stations.length, (r) => {
      const p = track.at(stations[r]);
      return [stations[r], lo(p), stations[r], hi(p)];
    });
  }
  // the start line, across the road from its right edge to its left
  const across = 8;
  const p0 = track.at(0);
  strip(across + 1, (r) => {
    const lat = -p0.widthRight + ((p0.widthLeft + p0.widthRight) * r) / across;
    return [START_LINE_WIDTH / 2, lat, -START_LINE_WIDTH / 2, lat];
  });

  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
  geometry.setAttribute("ribbon", new THREE.Float32BufferAttribute(ribbon, 2));
  geometry.setIndex(indices);
  geometry.computeVertexNormals();
  return geometry;
}

export function lineMaterial(): THREE.MeshStandardMaterial {
  return new THREE.MeshStandardMaterial({ color: LINE_COLOR, roughness: 0.7, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
}
