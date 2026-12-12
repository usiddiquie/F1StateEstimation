import type { LidarScan } from "../sim/sensors/lidar";

const HIT = "#e4572e";
const GRID = "rgba(0,0,0,0.12)";
const LABEL = "#7a7f85";
const CAR = "#2b2f33";

/**
 * The latest lidar scan as a 2D plot in the left column (see Dock), seen from
 * above in the car's frame: the car in the middle with its nose pointing up,
 * a dot where each beam hit, and optionally the beams themselves as faint lines.
 *
 * It shows the measured (noisy) ranges, so the dots are what the sensor
 * reports: scattered around the barrier faces by the range noise, with gaps
 * where beams dropped out. Rings mark distance from the lidar.
 */
export class LidarPlot {
  readonly element: HTMLElement;
  /** draw each beam as a line from the lidar to its hit */
  showBeams = false;
  /** the distance from the lidar to the plot's edge [m]; hits further out are left off */
  range = 40;
  private readonly canvas: HTMLCanvasElement;
  /** under the plot: the scan's time on one line, its beam counts on the next */
  private readonly time: HTMLElement;
  private readonly info: HTMLElement;
  /** the car's length and width, to draw it to scale [m] */
  private readonly car: { length: number; width: number; mountForward: number };
  private scan: LidarScan | null = null;
  private drawn: { t: number; range: number; beams: boolean; w: number } | null = null;

  constructor(container: HTMLElement, car: { length: number; width: number; mountForward: number }) {
    this.car = car;
    this.element = document.createElement("div");
    this.element.className = "chart lidar-plot";
    const head = document.createElement("div");
    head.className = "chart-head";
    head.innerHTML = `<span class="chart-title">lidar scan (car frame, nose up)</span>` +
      `<span class="chart-key"><i style="background:${HIT}"></i>hits</span>`;
    this.time = document.createElement("span");
    this.info = document.createElement("span");
    this.canvas = document.createElement("canvas");
    const foot = document.createElement("div");
    foot.className = "chart-head lidar-foot";
    foot.append(this.time, this.info);
    this.element.append(head, this.canvas, foot);
    container.appendChild(this.element);
  }

  get show(): boolean {
    return this.element.style.display !== "none";
  }
  set show(v: boolean) {
    this.element.style.display = v ? "" : "none";
  }

  /** Show `scan`, the lidar's latest; redraws only when something changed. */
  update(scan: LidarScan | null): void {
    this.scan = scan;
    if (!this.show) return;
    const w = this.canvas.clientWidth;
    const d = this.drawn;
    const t = scan ? scan.t : -1;
    if (d && d.t === t && d.range === this.range && d.beams === this.showBeams && d.w === w) return;
    this.drawn = { t, range: this.range, beams: this.showBeams, w };
    this.draw();
  }

  private draw(): void {
    const c = this.canvas, dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth, h = c.clientHeight;
    if (c.width !== w * dpr || c.height !== h * dpr) {
      c.width = w * dpr;
      c.height = h * dpr;
    }
    const g = c.getContext("2d")!;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);

    // the lidar at the centre; car x (forward) is up the plot, car y (left) is left
    const cx = w / 2, cy = h / 2;
    const scale = (Math.min(w, h) / 2 - 4) / this.range; // [px/m]
    const X = (left: number) => cx - left * scale;
    const Y = (forward: number) => cy - forward * scale;

    // range rings at a round spacing, labelled along the forward axis
    const ring = niceStep(this.range / 4);
    g.strokeStyle = GRID;
    g.lineWidth = 1;
    g.font = "10px ui-monospace, Menlo, monospace";
    g.fillStyle = LABEL;
    for (let r = ring; r <= this.range + 1e-9; r += ring) {
      g.beginPath();
      g.arc(cx, cy, r * scale, 0, 2 * Math.PI);
      g.stroke();
      g.fillText(`${r} m`, cx + 3, Y(r) + 11);
    }
    g.beginPath();
    g.moveTo(cx, 0);
    g.lineTo(cx, h);
    g.moveTo(0, cy);
    g.lineTo(w, cy);
    g.stroke();

    // the car, to scale, with the lidar mountForward ahead of its centre
    const { length, width, mountForward } = this.car;
    const carW = Math.max(width * scale, 3), carL = Math.max(length * scale, 5);
    const carCy = Y(-mountForward);
    g.fillStyle = CAR;
    g.fillRect(cx - carW / 2, carCy - carL / 2, carW, carL);
    // a notch at the nose, so which way it points reads even when it's tiny
    g.beginPath();
    g.moveTo(cx, carCy - carL / 2 - 5);
    g.lineTo(cx - 4, carCy - carL / 2);
    g.lineTo(cx + 4, carCy - carL / 2);
    g.closePath();
    g.fill();

    const scan = this.scan;
    if (!scan) {
      this.time.textContent = "no scan yet";
      this.info.textContent = "";
      return;
    }

    let returns = 0, shown = 0;
    const pts: number[] = [];
    for (let i = 0; i < scan.ranges.length; i++) {
      const r = scan.ranges[i];
      if (r === Infinity) continue;
      returns++;
      if (r > this.range) continue;
      const a = i * scan.angleStep; // anticlockwise from the nose
      pts.push(X(r * Math.sin(a)), Y(r * Math.cos(a)));
      shown++;
    }

    if (this.showBeams) {
      g.strokeStyle = HIT;
      g.globalAlpha = 0.18;
      g.beginPath();
      for (let k = 0; k < pts.length; k += 2) {
        g.moveTo(cx, cy);
        g.lineTo(pts[k], pts[k + 1]);
      }
      g.stroke();
      g.globalAlpha = 1;
    }
    g.fillStyle = HIT;
    for (let k = 0; k < pts.length; k += 2) {
      g.beginPath();
      g.arc(pts[k], pts[k + 1], 1.6, 0, 2 * Math.PI);
      g.fill();
    }

    const beams = scan.ranges.length;
    const beyond = returns - shown;
    this.time.textContent = `t ${scan.t.toFixed(1)} s`;
    this.info.textContent = `${returns}/${beams} beams returned` +
      (beyond ? ` · ${beyond} beyond ${this.range} m` : "");
  }
}

/** 1, 2 or 5 times a power of ten, at least `v` */
function niceStep(v: number): number {
  const p = 10 ** Math.floor(Math.log10(v));
  for (const m of [1, 2, 5, 10]) if (m * p >= v) return m * p;
  return 10 * p;
}
