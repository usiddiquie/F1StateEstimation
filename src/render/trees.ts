import * as THREE from "three";
import { mergeGeometries } from "three/addons/utils/BufferGeometryUtils.js";
import { LAYOUT } from "../sim/layout";
import { Random } from "../sim/random";
import type { World } from "../sim/world";
import type { SceneFrame } from "./frame";
import { makeNoise } from "./surfaces";

/**
 * Where trees grow, and how they look. All lengths in metres.
 *
 * Placement is seeded, so the page and the lighting bake (which traces the
 * trees' shadows onto the ground, see scripts/bake-lighting.ts) get the same
 * trees: change anything here and re-bake.
 */
export const TREES = {
  seed: 0x7ee5,
  /** one candidate spot per cell of this size, jittered within it */
  spacing: 7.5,
  /** no trees nearer the road edge than this: beyond the barrier and the flat ground behind it */
  clearance: LAYOUT.barrierGap + LAYOUT.barrierThickness + LAYOUT.flatMargin + 3,
  /** nor nearer the platform's edge than this, so none hangs over it */
  edge: 6,
  /**
   * A belt of woods along the track, so from the car the view out is mostly
   * trees: this dense from the clearance out to `beltWidth` beyond it, then
   * thinning to nothing over `beltFade`.
   */
  beltDensity: 1,
  beltWidth: 50,
  beltFade: 40,
  /**
   * The belt's clumps and clearings: the noise texture's medium blotches over
   * a tile this wide, from `beltSparse` of the full density where they are
   * lowest (below `beltFrom`) to all of it (above `beltTo`).
   */
  beltTile: 1700,
  beltFrom: 0.4,
  beltTo: 0.55,
  beltSparse: 0.35,
  /** woods behind the belt: the noise texture's large patches over a tile this wide, dense between these two values... */
  forestTile: 2600,
  forestFrom: 0.5,
  forestTo: 0.6,
  /** ...but only this dense at most... */
  forestDensity: 0.3,
  /**
   * ...and only near the track: full from the clearance out to `forestNear`
   * beyond it, gone by `forestFar`, so no trees are spent on ground nobody
   * sees from the car
   */
  forestNear: 60,
  forestFar: 180,
  /** the chance of a lone tree in open ground */
  scattered: 0.015,
  /** the share of trees that are broadleaf; the rest are conifers */
  broadleafShare: 0.3,
  /** sizes, as multiples of the models' (conifers about 10 m tall, broadleaf about 9 m) */
  scale: [0.9, 1.4],
  /** trunks start this far below the ground, so none shows a gap on a slope */
  sink: 0.6,
  /** trees are drawn in square chunks this wide, so the ones out of view are skipped */
  chunk: 400,
};

/** sRGB colours of the models, before each tree's own variation */
const COLORS = {
  conifer: 0x2c4a2b,
  broadleaf: 0x4f6e33,
  trunk: 0x4a3a2c,
};

export type TreeKind = "conifer" | "broadleaf";

/** One tree, in simulation coordinates. */
export interface Tree {
  kind: TreeKind;
  x: number;
  y: number;
  /** ground height at its foot */
  z: number;
  scale: number;
  /** height on top of `scale`: some trees are lanky, some squat */
  stretch: number;
  /** turn about the vertical [rad] */
  turn: number;
  /** brightness (around 1) and a shift from green to yellow-brown (around 0) */
  shade: number;
  hue: number;
}

/**
 * Scatter trees over the ground: a belt of woods along the track, thinner
 * woods behind it where the forest noise is high, a few lone trees
 * elsewhere, none right by the track or at the platform's edge.
 */
export function placeTrees(world: World): Tree[] {
  const random = new Random(TREES.seed);
  const forest = noiseSampler(2, TREES.forestTile);
  const clumps = noiseSampler(1, TREES.beltTile);
  const beltReach = TREES.clearance + TREES.beltWidth + TREES.beltFade;
  const woodsReach = TREES.clearance + TREES.forestFar;
  const c = world.track.json.centerline;
  const widest = Math.max(...c.widthLeft, ...c.widthRight);
  const m = LAYOUT.platformMargin - TREES.edge;
  const xMin = Math.min(...c.x) - m, xMax = Math.max(...c.x) + m;
  const yMin = Math.min(...c.y) - m, yMax = Math.max(...c.y) + m;
  const step = TREES.spacing;
  const nearBelt = nearTrackMask(c, xMin, yMin, xMax, yMax, widest + beltReach);
  const nearWoods = nearTrackMask(c, xMin, yMin, xMax, yMax, widest + Math.max(beltReach, woodsReach));
  const trees: Tree[] = [];
  for (let y0 = yMin; y0 < yMax; y0 += step) {
    for (let x0 = xMin; x0 < xMax; x0 += step) {
      // draw every number for every cell, kept or not, so changing one rule
      // doesn't reshuffle the trees everywhere else
      const x = x0 + random.uniform() * step, y = y0 + random.uniform() * step;
      const keep = random.uniform();
      const broadleaf = random.uniform() < TREES.broadleafShare;
      const scale = THREE.MathUtils.lerp(TREES.scale[0], TREES.scale[1], random.uniform());
      const stretch = 0.85 + 0.3 * random.uniform();
      const turn = random.uniform() * 2 * Math.PI;
      const shade = 0.8 + 0.35 * random.uniform();
      const hue = random.uniform();
      if (x > xMax || y > yMax) continue;
      let density = TREES.scattered;
      const forested = TREES.forestDensity * smoothstep(TREES.forestFrom, TREES.forestTo, forest(x, y));
      // looking for the track far afield is slow, so only as far as there could be trees
      const near = forested > 0
        ? nearWoods(x, y) ? world.index.projectWithin(x, y, widest + Math.max(beltReach, woodsReach)) : null
        : nearBelt(x, y) ? world.index.projectWithin(x, y, widest + beltReach) : null;
      if (near) {
        const p = world.track.at(near.s);
        // how far beyond the clearance from the road's edge
        const out = Math.abs(near.lateral) - (near.lateral >= 0 ? p.widthLeft : p.widthRight) - TREES.clearance;
        if (out < 0) continue;
        const clump = THREE.MathUtils.lerp(TREES.beltSparse, 1, smoothstep(TREES.beltFrom, TREES.beltTo, clumps(x, y)));
        const belt = TREES.beltDensity * clump * (1 - smoothstep(TREES.beltWidth, TREES.beltWidth + TREES.beltFade, out));
        const woods = forested * (1 - smoothstep(TREES.forestNear, TREES.forestFar, out));
        density = Math.max(density, belt, woods);
      }
      if (keep >= density) continue;
      trees.push({
        kind: broadleaf ? "broadleaf" : "conifer",
        x,
        y,
        z: world.ground.height(x, y),
        scale,
        stretch,
        turn,
        shade,
        hue: hue * hue, // mostly green, a few turning
      });
    }
  }
  return trees;
}

/**
 * The trees, drawn: per chunk of ground (see TREES.chunk), one instanced mesh
 * per kind, so a few dozen draw calls for all of them. Low-poly (about 50
 * triangles each), lit by the sun and the sky but casting no live shadow:
 * their shadows on the ground are baked.
 */
export function buildTrees(trees: Tree[], frame: SceneFrame): THREE.Group {
  const group = new THREE.Group();
  group.name = "trees";
  const models = { conifer: coniferModel(), broadleaf: broadleafModel() };
  const material = new THREE.MeshLambertMaterial({ vertexColors: true });
  const chunks = new Map<string, Tree[]>();
  for (const t of trees) {
    const key = `${t.kind} ${Math.floor(t.x / TREES.chunk)} ${Math.floor(t.y / TREES.chunk)}`;
    let list = chunks.get(key);
    if (!list) chunks.set(key, (list = []));
    list.push(t);
  }
  const matrix = new THREE.Matrix4();
  const color = new THREE.Color();
  const yellow = new THREE.Color(1.25, 1.05, 0.6);
  for (const list of chunks.values()) {
    const mesh = new THREE.InstancedMesh(models[list[0].kind], material, list.length);
    list.forEach((t, k) => {
      mesh.setMatrixAt(k, treeMatrix(t, frame, matrix));
      color.setScalar(t.shade).lerp(yellow.clone().multiplyScalar(t.shade), 0.6 * t.hue);
      mesh.setColorAt(k, color);
    });
    mesh.computeBoundingSphere(); // around its instances, for culling
    group.add(mesh);
  }
  return group;
}

/**
 * Every tree as plain triangles in three.js coordinates (positions only), for
 * the lighting bake to trace.
 */
export function treeTriangles(trees: Tree[], frame: SceneFrame): THREE.BufferGeometry {
  const models = { conifer: coniferModel(), broadleaf: broadleafModel() };
  let count = 0;
  for (const t of trees) count += models[t.kind].getAttribute("position").count;
  const out = new Float32Array(count * 3);
  const matrix = new THREE.Matrix4();
  const v = new THREE.Vector3();
  let o = 0;
  for (const t of trees) {
    treeMatrix(t, frame, matrix);
    const pos = models[t.kind].getAttribute("position");
    for (let i = 0; i < pos.count; i++) {
      v.fromBufferAttribute(pos, i).applyMatrix4(matrix);
      out[o++] = v.x;
      out[o++] = v.y;
      out[o++] = v.z;
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.BufferAttribute(out, 3));
  return g;
}

/** Numbers that change whenever the trees do, for checking the bake is current. */
export function treeFingerprint(trees: Tree[]): Float32Array {
  const out = new Float32Array(trees.length * 6);
  trees.forEach((t, k) => out.set([t.kind === "conifer" ? 0 : 1, t.x, t.y, t.z, t.scale * t.stretch, t.turn], k * 6));
  return out;
}

function treeMatrix(t: Tree, frame: SceneFrame, out: THREE.Matrix4): THREE.Matrix4 {
  const position = frame.toVector(t.x, t.y, t.z - TREES.sink);
  const rotation = new THREE.Quaternion().setFromAxisAngle(new THREE.Object3D().up, t.turn);
  return out.compose(position, rotation, new THREE.Vector3(t.scale, t.scale * t.stretch, t.scale));
}

/** A spruce: three stacked cones on a short trunk, about 10 m tall. */
function coniferModel(): THREE.BufferGeometry {
  const trunk = new THREE.CylinderGeometry(0.18, 0.28, 2.4, 5, 1, true).translate(0, 1.2, 0);
  const tiers = [
    [2.4, 5.0, 1.6],
    [1.85, 4.2, 4.0],
    [1.2, 3.6, 6.4],
  ].map(([r, h, base]) => new THREE.ConeGeometry(r, h, 7, 1).translate(0, base + h / 2, 0));
  return model(trunk, tiers, COLORS.conifer, 1.6, 10);
}

/** A rounded broadleaf: three lumps of crown on a trunk, about 9 m tall. */
function broadleafModel(): THREE.BufferGeometry {
  const trunk = new THREE.CylinderGeometry(0.22, 0.35, 4.2, 5, 1, true).translate(0, 2.1, 0);
  const lumps = [
    [3.0, 0, 5.6, 0],
    [2.2, 1.3, 7.0, -0.6],
    [2.0, -1.2, 6.6, 0.9],
  ].map(([r, x, y, z]) => smoothBlob(r).scale(1, 0.85, 1).translate(x, y, z));
  return model(trunk, lumps, COLORS.broadleaf, 3.0, 9.2);
}

/**
 * Trunk and crown in one geometry, coloured by vertex: the crown darker towards
 * its underside (a cheap stand-in for the shade inside a tree) from `crownFrom`
 * up to `crownTo`.
 */
function model(trunk: THREE.BufferGeometry, crown: THREE.BufferGeometry[], crownColor: number, crownFrom: number, crownTo: number): THREE.BufferGeometry {
  const linear = (hex: number) => new THREE.Color(hex);
  const paint = (g: THREE.BufferGeometry, base: THREE.Color, shadeUnder: boolean) => {
    g = g.index ? g.toNonIndexed() : g;
    g.deleteAttribute("uv");
    const pos = g.getAttribute("position");
    const colors = new Float32Array(pos.count * 3);
    for (let i = 0; i < pos.count; i++) {
      const up = shadeUnder ? smoothstep(crownFrom, crownTo, pos.getY(i)) : 1;
      const c = base.clone().multiplyScalar(0.55 + 0.45 * up);
      colors.set([c.r, c.g, c.b], i * 3);
    }
    g.setAttribute("color", new THREE.BufferAttribute(colors, 3));
    return g;
  };
  return mergeGeometries([paint(trunk, linear(COLORS.trunk), false), ...crown.map((g) => paint(g, linear(crownColor), true))])!;
}

/** An icosahedron (20 triangles) with a sphere's normals, so it shades round rather than faceted. */
function smoothBlob(radius: number): THREE.BufferGeometry {
  const g = new THREE.IcosahedronGeometry(radius, 0);
  const pos = g.getAttribute("position"), nor = g.getAttribute("normal");
  const v = new THREE.Vector3();
  for (let i = 0; i < pos.count; i++) {
    v.fromBufferAttribute(pos, i).normalize();
    nor.setXYZ(i, v.x, v.y, v.z);
  }
  return g;
}

/**
 * Whether the centreline may come within `reach` of (x, y): false only where
 * it surely doesn't, from a coarse grid stamped round every centreline point,
 * so the far ground skips the (slow) search for the nearest point of track.
 */
function nearTrackMask(c: { x: number[]; y: number[] }, xMin: number, yMin: number, xMax: number, yMax: number, reach: number): (x: number, y: number) => boolean {
  const cell = 20;
  const nx = Math.ceil((xMax - xMin) / cell) + 1, ny = Math.ceil((yMax - yMin) / cell) + 1;
  const mask = new Uint8Array(nx * ny);
  // a cell is marked if any of it is within reach of a point; the points are
  // 2 m apart, so add a margin for the track between them
  const r = reach + cell * Math.SQRT1_2 + 2;
  for (let k = 0; k < c.x.length; k++) {
    const i0 = Math.max(0, Math.floor((c.x[k] - r - xMin) / cell)), i1 = Math.min(nx - 1, Math.floor((c.x[k] + r - xMin) / cell));
    const j0 = Math.max(0, Math.floor((c.y[k] - r - yMin) / cell)), j1 = Math.min(ny - 1, Math.floor((c.y[k] + r - yMin) / cell));
    for (let j = j0; j <= j1; j++) {
      const dy = yMin + (j + 0.5) * cell - c.y[k];
      for (let i = i0; i <= i1; i++) {
        const dx = xMin + (i + 0.5) * cell - c.x[k];
        if (dx * dx + dy * dy <= r * r) mask[j * nx + i] = 1;
      }
    }
  }
  return (x, y) => {
    const i = Math.floor((x - xMin) / cell), j = Math.floor((y - yMin) / cell);
    return i < 0 || j < 0 || i >= nx || j >= ny || mask[j * nx + i] === 1;
  };
}

/**
 * The noise texture's channel `channel` (1: medium blotches, 2: large patches)
 * at simulation (x, y), one tile per `tile` metres, 0 to 1, bilinear.
 */
function noiseSampler(channel: number, tile: number): (x: number, y: number) => number {
  const size = 256;
  const noise = makeNoise(size);
  const at = (i: number, j: number) => noise[((((j % size) + size) % size) * size + (((i % size) + size) % size)) * 4 + channel] / 255;
  return (x, y) => {
    const u = (x / tile) * size, v = (y / tile) * size;
    const i = Math.floor(u), j = Math.floor(v), fu = u - i, fv = v - j;
    const top = at(i, j) * (1 - fu) + at(i + 1, j) * fu;
    const bottom = at(i, j + 1) * (1 - fu) + at(i + 1, j + 1) * fu;
    return top * (1 - fv) + bottom * fv;
  };
}

function smoothstep(a: number, b: number, x: number): number {
  const t = Math.min(1, Math.max(0, (x - a) / (b - a)));
  return t * t * (3 - 2 * t);
}
