import * as THREE from "three";
import { LineMaterial } from "three/examples/jsm/lines/LineMaterial.js";
import { LineSegments2 } from "three/examples/jsm/lines/LineSegments2.js";
import { LineSegmentsGeometry } from "three/examples/jsm/lines/LineSegmentsGeometry.js";
import type { FilterBank } from "../estimation/filterBank";
import { isLidarMatching, type BeamMatch } from "../estimation/lidarUpdate";
import { MAX_LIDAR_BEAMS } from "../sim/sensors/lidar";
import type { World } from "../sim/world";
import type { SceneFrame } from "./frame";

/** how surprised the filter was by a beam, as colours along |innovation / σ| */
export const SURPRISE_COLORS = {
  expected: "#3bb273", // 0σ
  unusual: "#f2c14e", // 2σ
  rare: "#f08a24", // 3σ, the gate
  rejected: "#d1495b", // past the gate: not used
};
const HEIGHT = 0.6; // above the ground, about mid-barrier [m]
const TICK = 0.9; // length of the tick across each beam [m]
const BEAM_WIDTH = 2; // [px]
const TICK_WIDTH = 4; // [px]

const expectedColor = new THREE.Color(SURPRISE_COLORS.expected);
const unusualColor = new THREE.Color(SURPRISE_COLORS.unusual);
const rareColor = new THREE.Color(SURPRISE_COLORS.rare);
const rejectedColor = new THREE.Color(SURPRISE_COLORS.rejected);

function surpriseColor(b: BeamMatch, used: boolean, out: THREE.Color): THREE.Color {
  if (!used) return out.copy(rejectedColor);
  const z = Math.abs(b.normalized);
  return z < 2 ? out.lerpColors(expectedColor, unusualColor, z / 2) : out.lerpColors(unusualColor, rareColor, Math.min(1, z - 2));
}

/**
 * The beams a filter (the EKF or UKF) used from the last lidar scan, as it saw them.
 *
 * Each beam is a line from where the filter thought the lidar was out to the
 * range the lidar read, coloured by how surprised the filter was: green when
 * the reading was what it expected, through yellow at 2σ and orange at 3σ;
 * red beams were more than 3σ out and rejected. A tick crosses each beam where
 * the filter expected it to hit the wall: the gap between the tick and the
 * beam's end is the innovation, drawn `magnify` times longer than it is for
 * the beams used.
 *
 * The fan is drawn where the filter was when the scan came in (10 times a
 * second), so with the car moving it trails the ghost by up to a tenth of a
 * second; pause to study it.
 */
export class BeamMatchView {
  readonly group = new THREE.Group();
  /** how many times longer than they are the innovations are drawn (with the estimates' magnifier) */
  magnify = 100;
  private readonly beams: Fan;
  private readonly ticks: Fan;
  private readonly world: World;
  private readonly frame: SceneFrame;
  private readonly bank: FilterBank;
  /** which filter's beams */
  readonly filterId: string;
  private shown: { t: number; magnify: number } = { t: -1, magnify: 1 };

  constructor(world: World, frame: SceneFrame, bank: FilterBank, filterId: string) {
    this.world = world;
    this.frame = frame;
    this.bank = bank;
    this.filterId = filterId;
    this.beams = new Fan(BEAM_WIDTH);
    this.ticks = new Fan(TICK_WIDTH);
    this.group.add(this.beams.lines, this.ticks.lines);
    this.group.userData.noAmbientOcclusion = true;
    this.group.visible = false;
  }

  get show(): boolean {
    return this.group.visible;
  }
  set show(v: boolean) {
    this.group.visible = v;
  }

  update(): void {
    const f = this.bank.entries.get(this.filterId)?.estimator;
    const r = f && isLidarMatching(f) ? f.lastUpdate : null;
    if (!r) {
      this.beams.count = this.ticks.count = 0;
      for (const f of [this.beams, this.ticks]) f.flush(this.frame);
      return;
    }
    for (const f of [this.beams, this.ticks]) f.lines.material.resolution.set(window.innerWidth, window.innerHeight);
    if (!this.group.visible || (r.t === this.shown.t && this.magnify === this.shown.magnify)) return;
    this.shown = { t: r.t, magnify: this.magnify };

    const ox = r.originX, oy = r.originY;
    const oz = this.world.ground.height(ox, oy) + HEIGHT;
    const color = new THREE.Color();
    let n = 0;
    const draw = (b: BeamMatch, used: boolean) => {
      const dx = Math.cos(b.angle), dy = Math.sin(b.angle);
      surpriseColor(b, used, color);
      // the beam, out to the expected hit plus the magnified innovation (a
      // rejected beam's is often metres: drawn as it is)
      const end = b.expected + (used ? this.magnify : 1) * b.innovation;
      const ex = ox + end * dx, ey = oy + end * dy;
      this.beams.set(n, ox, oy, oz, ex, ey, this.world.ground.height(ex, ey) + HEIGHT, color);
      // the tick across it, at the expected hit
      const hx = ox + b.expected * dx, hy = oy + b.expected * dy;
      const hz = this.world.ground.height(hx, hy) + HEIGHT;
      const half = TICK / 2;
      this.ticks.set(n, hx - half * dy, hy + half * dx, hz, hx + half * dy, hy - half * dx, hz, color);
      n++;
    };
    for (const b of r.used) draw(b, true);
    for (const b of r.rejected) draw(b, false);
    this.beams.count = this.ticks.count = n;
    for (const f of [this.beams, this.ticks]) f.flush(this.frame);
  }
}

/** A set of coloured fat line segments, preallocated for a whole scan. */
class Fan {
  readonly lines: LineSegments2;
  private readonly geometry = new LineSegmentsGeometry();
  private readonly ends: Float64Array;
  private readonly positions: THREE.InstancedInterleavedBuffer;
  private readonly colors: THREE.InstancedInterleavedBuffer;
  count = 0;

  constructor(width: number) {
    this.ends = new Float64Array(MAX_LIDAR_BEAMS * 6);
    this.positions = new THREE.InstancedInterleavedBuffer(new Float32Array(MAX_LIDAR_BEAMS * 6), 6, 1);
    this.colors = new THREE.InstancedInterleavedBuffer(new Float32Array(MAX_LIDAR_BEAMS * 6), 6, 1);
    this.geometry.setAttribute("instanceStart", new THREE.InterleavedBufferAttribute(this.positions, 3, 0));
    this.geometry.setAttribute("instanceEnd", new THREE.InterleavedBufferAttribute(this.positions, 3, 3));
    this.geometry.setAttribute("instanceColorStart", new THREE.InterleavedBufferAttribute(this.colors, 3, 0));
    this.geometry.setAttribute("instanceColorEnd", new THREE.InterleavedBufferAttribute(this.colors, 3, 3));
    this.geometry.instanceCount = 0;
    this.lines = new LineSegments2(
      this.geometry,
      new LineMaterial({ vertexColors: true, linewidth: width, depthTest: false, transparent: true }),
    );
    this.lines.frustumCulled = false;
    this.lines.renderOrder = 11;
  }

  set(i: number, x0: number, y0: number, z0: number, x1: number, y1: number, z1: number, color: THREE.Color): void {
    this.ends.set([x0, y0, z0, x1, y1, z1], i * 6);
    const c = this.colors.array as Float32Array;
    c.set([color.r, color.g, color.b, color.r, color.g, color.b], i * 6);
  }

  flush(frame: SceneFrame): void {
    const p = this.positions.array as Float32Array;
    for (let i = 0; i < this.count * 2; i++) {
      frame.write(p, i * 3, this.ends[i * 3], this.ends[i * 3 + 1], this.ends[i * 3 + 2]);
    }
    this.geometry.instanceCount = this.count;
    this.positions.needsUpdate = true;
    this.colors.needsUpdate = true;
  }
}
