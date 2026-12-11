export interface SeriesStyle {
  name: string;
  color: string;
  /** thin lines for noisy measurements, thicker for truth */
  width?: number;
  /**
   * a shaded band between two values (pushed with pushBand) instead of a line,
   * such as a filter's ±3σ; it gets no entry in the key
   */
  band?: boolean;
}

/**
 * A scrolling line chart of the last `window` seconds, drawn on a canvas.
 * Values are pushed with their (simulated) time; the y axis fits whatever is
 * on screen.
 */
export class StripChart {
  readonly element: HTMLElement;
  private readonly canvas: HTMLCanvasElement;
  private readonly series: SeriesStyle[];
  private readonly data: { t: number[]; v: number[]; v2: number[] }[];
  private readonly window: number;

  constructor(title: string, series: SeriesStyle[], window = 10) {
    this.series = series;
    this.window = window;
    this.data = series.map(() => ({ t: [], v: [], v2: [] }));

    this.element = document.createElement("div");
    this.element.className = "chart";
    const head = document.createElement("div");
    head.className = "chart-head";
    head.innerHTML = `<span class="chart-title">${title}</span>` +
      series.filter((s) => !s.band)
        .map((s) => `<span class="chart-key"><i style="background:${s.color}"></i>${s.name}</span>`).join("");
    this.canvas = document.createElement("canvas");
    this.element.append(head, this.canvas);
  }

  /** Add one value to series `k`. */
  push(k: number, t: number, v: number): void {
    const d = this.data[k];
    d.t.push(t);
    d.v.push(v);
  }

  /** Add one band, from `lo` to `hi`, to series `k`. */
  pushBand(k: number, t: number, lo: number, hi: number): void {
    const d = this.data[k];
    d.t.push(t);
    d.v.push(lo);
    d.v2.push(hi);
  }

  clear(): void {
    for (const d of this.data) d.t.length = d.v.length = d.v2.length = 0;
  }

  /** Redraw, with `now` at the right edge. */
  draw(now: number): void {
    const c = this.canvas, dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth, h = c.clientHeight;
    if (c.width !== w * dpr || c.height !== h * dpr) {
      c.width = w * dpr;
      c.height = h * dpr;
    }
    const g = c.getContext("2d")!;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);

    // drop what has scrolled off, then fit the y range to what's left
    const t0 = now - this.window;
    let lo = Infinity, hi = -Infinity;
    for (const d of this.data) {
      let cut = 0;
      while (cut < d.t.length && d.t[cut] < t0) cut++;
      if (cut > 0) {
        d.t.splice(0, cut);
        d.v.splice(0, cut);
        d.v2.splice(0, cut);
      }
      for (const v of d.v) {
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
      for (const v of d.v2) {
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
    }
    if (lo === Infinity) return;
    if (hi - lo < 1e-6) {
      lo -= 1;
      hi += 1;
    }
    const pad = (hi - lo) * 0.1;
    lo -= pad;
    hi += pad;
    const X = (t: number) => ((t - t0) / this.window) * w;
    const Y = (v: number) => h - ((v - lo) / (hi - lo)) * h;

    // zero line, and the range at the left
    g.font = "10px ui-monospace, Menlo, monospace";
    g.fillStyle = "#7a7f85";
    if (lo < 0 && hi > 0) {
      g.strokeStyle = "rgba(0,0,0,0.12)";
      g.lineWidth = 1;
      g.beginPath();
      g.moveTo(0, Y(0));
      g.lineTo(w, Y(0));
      g.stroke();
    }
    g.fillText(fmt(hi), 3, 10);
    g.fillText(fmt(lo), 3, h - 3);

    this.series.forEach((s, k) => {
      const d = this.data[k];
      if (d.t.length < 2) return;
      if (s.band) {
        g.fillStyle = s.color;
        g.globalAlpha = 0.15;
        g.beginPath();
        g.moveTo(X(d.t[0]), Y(d.v[0]));
        for (let i = 1; i < d.t.length; i++) g.lineTo(X(d.t[i]), Y(d.v[i]));
        for (let i = d.t.length - 1; i >= 0; i--) g.lineTo(X(d.t[i]), Y(d.v2[i]));
        g.closePath();
        g.fill();
        g.globalAlpha = 1;
        return;
      }
      g.strokeStyle = s.color;
      g.lineWidth = s.width ?? 1;
      g.beginPath();
      g.moveTo(X(d.t[0]), Y(d.v[0]));
      for (let i = 1; i < d.t.length; i++) g.lineTo(X(d.t[i]), Y(d.v[i]));
      g.stroke();
    });
  }
}

function fmt(v: number): string {
  return Math.abs(v) >= 100 ? v.toFixed(0) : Math.abs(v) >= 10 ? v.toFixed(1) : v.toFixed(2);
}
