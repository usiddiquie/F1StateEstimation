import { angleDiff } from "./angles";
import { LAYOUT } from "./layout";
import { SegmentIndex, type Segment } from "./segmentIndex";
import { leftNormal, type Track } from "./track";
import type { TrackIndex } from "./trackIndex";

/**
 * One continuous run of barrier wall, described by the line along the middle of
 * the wall. The wall is LAYOUT.barrierThickness wide and stands LAYOUT.barrierHeight
 * above `ground`.
 */
export interface BarrierLine {
  side: "left" | "right";
  /** true when the wall runs all the way round the lap without a break */
  closed: boolean;
  x: number[];
  y: number[];
  /** ground height under each point (simulation z, metres above sea level) */
  ground: number[];
}

const SPACING = 1.0; // distance between points along a barrier [m]
const JOIN_TOLERANCE = 3.0; // kept points further apart than this start a new wall [m]
const MIN_LENGTH = 10; // walls shorter than this are dropped [m]
const SMOOTH_ITERATIONS = 12; // passes of smoothing to round off sharp joins
const SMOOTH_SLACK = 1.5; // smoothing may pull the wall this much closer to the road [m]
const MIN_RADIUS = 6; // no bend in a wall is tighter than this [m]

/**
 * Barriers on both sides of the road, LAYOUT.barrierGap beyond each edge.
 *
 * A wall is first placed at a fixed offset from the centreline. On the inside of
 * a corner tighter than that offset, the offset line folds back on itself (a small
 * loop), and where two parts of the track run close together a wall can land on
 * the other road. Both cases are found the same way: the point is closer to some
 * part of the centreline than the offset it was placed at. Those points are
 * removed, which leaves sharp corners where the loops were cut out, and those are
 * rounded off by smoothing. If removing points leaves a long jump, the wall is
 * split there (no room for a barrier).
 */
export function buildBarriers(
  track: Track,
  index: TrackIndex,
  groundHeight: (x: number, y: number) => number,
): BarrierLine[] {
  const lines: BarrierLine[] = [];
  for (const side of ["left", "right"] as const) {
    const sign = side === "left" ? 1 : -1;
    const offsetOf = (s: number) => {
      const p = track.at(s);
      return (side === "left" ? p.widthLeft : p.widthRight) + LAYOUT.barrierGap + LAYOUT.barrierThickness / 2;
    };

    // 1. offset points, keeping only those no closer to the track than intended
    const kept: { x: number; y: number }[] = [];
    for (const s of track.adaptiveStations((1 * Math.PI) / 180, SPACING)) {
      const p = track.at(s);
      const d = offsetOf(s);
      const [nx, ny] = leftNormal(p.heading);
      const x = p.x + sign * d * nx, y = p.y + sign * d * ny;
      if (index.project(x, y).distance >= d - 0.05) kept.push({ x, y });
    }

    // 2. split into separate walls wherever points were removed over a long stretch
    const runs = splitAtJumps(kept);

    for (const run of runs) {
      // 3. even spacing, then smoothing to round off the joins left in step 1
      let pts = resample(run.points, SPACING, run.closed);
      for (let it = 0; it < SMOOTH_ITERATIONS; it++) {
        pts = smoothOnce(pts, run.closed);
        // don't let smoothing pull the wall towards the road by more than the slack
        pts = pts.map((q) => pushOut(track, index, q, offsetOf, SMOOTH_SLACK));
      }
      pts = roundTightBends(pts, run.closed, (q) => pushOut(track, index, q, offsetOf, 0));
      if (polylineLength(pts, run.closed) < MIN_LENGTH) continue;
      lines.push({
        side,
        closed: run.closed,
        x: pts.map((q) => q.x),
        y: pts.map((q) => q.y),
        ground: pts.map((q) => groundHeight(q.x, q.y)),
      });
    }
  }
  return lines;
}

type Pt = { x: number; y: number };

function splitAtJumps(pts: Pt[]): { points: Pt[]; closed: boolean }[] {
  const n = pts.length;
  const jump = (i: number) => {
    const a = pts[i], b = pts[(i + 1) % n];
    return Math.hypot(b.x - a.x, b.y - a.y) > JOIN_TOLERANCE;
  };
  const breaks = [...Array(n).keys()].filter(jump);
  if (breaks.length === 0) return [{ points: pts, closed: true }];
  // start each run just after a break, ending at the next break
  return breaks.map((b, k) => {
    const end = breaks[(k + 1) % breaks.length];
    const run: Pt[] = [];
    for (let i = (b + 1) % n; ; i = (i + 1) % n) {
      run.push(pts[i]);
      if (i === end) break;
    }
    return { points: run, closed: false };
  });
}

/** Points at equal spacing along a polyline. */
function resample(pts: Pt[], spacing: number, closed: boolean): Pt[] {
  const src = closed ? [...pts, pts[0]] : pts;
  const cum = [0];
  for (let i = 1; i < src.length; i++) {
    cum.push(cum[i - 1] + Math.hypot(src[i].x - src[i - 1].x, src[i].y - src[i - 1].y));
  }
  const total = cum[cum.length - 1];
  const count = Math.max(2, Math.round(total / spacing));
  const step = total / (closed ? count : count - 1);
  const out: Pt[] = [];
  let j = 0;
  for (let k = 0; k < count; k++) {
    const d = k * step;
    while (j < src.length - 2 && cum[j + 1] < d) j++;
    const u = cum[j + 1] > cum[j] ? (d - cum[j]) / (cum[j + 1] - cum[j]) : 0;
    out.push({ x: src[j].x + (src[j + 1].x - src[j].x) * u, y: src[j].y + (src[j + 1].y - src[j].y) * u });
  }
  return out;
}

/**
 * Rounds off bends tighter than MIN_RADIUS. On the inside of a hairpin the wall,
 * offset 10 m from a centreline only a little more than 10 m in radius, wraps
 * round a radius of a metre or two: a visible kink. Points on such bends are
 * smoothed (which moves them away from the road there, into the infield) until no
 * bend is too tight; `keepOut` stops any point moving closer to the road than its
 * offset.
 */
function roundTightBends(pts: Pt[], closed: boolean, keepOut: (q: Pt) => Pt): Pt[] {
  for (let it = 0; it < 2000; it++) {
    if (it % 20 === 19) pts = resample(pts, SPACING, closed);
    const n = pts.length;
    let tight = false;
    const next = pts.slice();
    for (let i = 0; i < n; i++) {
      if (!closed && (i === 0 || i === n - 1)) continue;
      const a = pts[(i - 1 + n) % n], q = pts[i], b = pts[(i + 1) % n];
      const turn = Math.abs(angleDiff(Math.atan2(q.y - a.y, q.x - a.x), Math.atan2(b.y - q.y, b.x - q.x)));
      const length = 0.5 * (Math.hypot(q.x - a.x, q.y - a.y) + Math.hypot(b.x - q.x, b.y - q.y));
      if (turn <= length / MIN_RADIUS) continue;
      tight = true;
      next[i] = keepOut({ x: 0.5 * q.x + 0.25 * (a.x + b.x), y: 0.5 * q.y + 0.25 * (a.y + b.y) });
    }
    pts = next;
    if (!tight) break;
  }
  return pts;
}

/** Move each point halfway towards the average of its two neighbours. Open ends stay put. */
function smoothOnce(pts: Pt[], closed: boolean): Pt[] {
  const n = pts.length;
  return pts.map((q, i) => {
    if (!closed && (i === 0 || i === n - 1)) return q;
    const a = pts[(i - 1 + n) % n], b = pts[(i + 1) % n];
    return { x: 0.5 * q.x + 0.25 * (a.x + b.x), y: 0.5 * q.y + 0.25 * (a.y + b.y) };
  });
}

/** If q is closer to the track than its intended offset minus `slack`, move it straight out. */
function pushOut(track: Track, index: TrackIndex, q: Pt, offsetOf: (s: number) => number, slack: number): Pt {
  const pr = index.project(q.x, q.y);
  const min = offsetOf(pr.s) - slack;
  if (pr.distance >= min) return q;
  const p = track.at(pr.s);
  const [nx, ny] = leftNormal(p.heading);
  const side = pr.lateral >= 0 ? 1 : -1;
  return { x: p.x + side * min * nx, y: p.y + side * min * ny };
}

function polylineLength(pts: Pt[], closed: boolean): number {
  let len = 0;
  for (let i = 1; i < pts.length; i++) len += Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
  if (closed) len += Math.hypot(pts[0].x - pts[pts.length - 1].x, pts[0].y - pts[pts.length - 1].y);
  return len;
}

/** For each wall segment: the unit direction pointing from the wall towards the road. */
export interface WallTag {
  nx: number;
  ny: number;
}

/**
 * The road-facing surface of each wall: its middle line moved half a wall
 * thickness towards the road. Each point moves along the average of its two
 * segments' normals (as the wall mesh is built), so the surface has no gaps at
 * bends for a lidar beam to slip through.
 */
export function wallFaceLines(lines: BarrierLine[]): BarrierLine[] {
  const offset = LAYOUT.barrierThickness / 2;
  return lines.map((line) => {
    const n = line.x.length;
    // the road is right of a left wall and left of a right wall
    const towardsRoad = line.side === "left" ? -1 : 1;
    const x: number[] = [], y: number[] = [];
    for (let i = 0; i < n; i++) {
      const ip = line.closed ? (i - 1 + n) % n : Math.max(0, i - 1);
      const inx = line.closed ? (i + 1) % n : Math.min(n - 1, i + 1);
      const tx = line.x[inx] - line.x[ip], ty = line.y[inx] - line.y[ip];
      const len = Math.hypot(tx, ty);
      x.push(line.x[i] + (towardsRoad * offset * -ty) / len);
      y.push(line.y[i] + (towardsRoad * offset * tx) / len);
    }
    return { ...line, x, y };
  });
}

/** All barrier walls as straight segments, ready for nearest-wall queries. */
export function buildWallIndex(lines: BarrierLine[]): SegmentIndex<WallTag> {
  const segments: Segment<WallTag>[] = [];
  for (const line of lines) {
    const n = line.x.length;
    const count = line.closed ? n : n - 1;
    for (let i = 0; i < count; i++) {
      const j = (i + 1) % n;
      const ex = line.x[j] - line.x[i], ey = line.y[j] - line.y[i];
      const len = Math.hypot(ex, ey);
      // lines run in the driving direction; the road is right of a left wall and
      // left of a right wall
      const sign = line.side === "left" ? -1 : 1;
      segments.push({
        ax: line.x[i], ay: line.y[i], bx: line.x[j], by: line.y[j],
        tag: { nx: (sign * -ey) / len, ny: (sign * ex) / len },
      });
    }
  }
  return new SegmentIndex(segments);
}
