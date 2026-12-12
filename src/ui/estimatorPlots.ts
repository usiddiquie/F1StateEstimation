import { ESTIMATOR_KINDS, type FilterBank } from "../estimation/filterBank";
import { isLidarMatching } from "../estimation/lidarUpdate";
import type { Simulation } from "../sim/simulation";
import { ParticleFilter } from "../estimation/particleFilter";
import type { PlotPanel } from "./plotPanel";
import { StripChart, type SeriesStyle } from "./stripChart";

const DEG = 180 / Math.PI;
const TRUTH = "#2b2f33";

/**
 * Adds the "estimation" plots to the panel: for every running filter, its
 * errors over the last 60 s, each inside a shaded band of ±3 standard
 * deviations of the filter's own uncertainty.
 *
 * A filter that is honest about its uncertainty keeps its error line inside its
 * band almost all the time. A line outside the band means the filter is sure of
 * something wrong (overconfident); a band far wider than the line ever goes
 * means it is needlessly unsure.
 *
 * - along / across: position error forward and sideways of the car's true
 *   direction [m];
 * - heading error [°];
 * - gyro bias: the filter's estimate (with its band) against the true bias, in
 *   black [°/s];
 * - speed scale: the same for the wheel speed scale, as % off 1;
 * - slide error: the same for how far off the motion model's sideways speed
 *   is: near zero on the straights, large at the tyres' limit.
 */
export function addEstimatorPlots(panel: PlotPanel, bank: FilterBank): void {
  // per filter kind: a band, then a line (only the running ones get data)
  const perKind = (extra: SeriesStyle[] = []) => [
    ...ESTIMATOR_KINDS.flatMap((k): SeriesStyle[] => [
      { name: `${k.name} ±3σ`, color: k.color, band: true },
      { name: k.name, color: k.color, width: 1.5 },
    ]),
    ...extra,
  ];
  const truth: SeriesStyle = { name: "true", color: TRUTH, width: 1.5 };
  const window = 60;
  const along = new StripChart("error along the car m", perKind(), window);
  const across = new StripChart("error across the car m", perKind(), window);
  const heading = new StripChart("heading error °", perKind(), window);
  const bias = new StripChart("gyro bias °/s", perKind([truth]), window);
  const scale = new StripChart("speed scale − 1 %", perKind([truth]), window);
  const slide = new StripChart("slide error m/s", perKind([truth]), window);
  const charts = [along, across, heading, bias, scale, slide];
  panel.addGroup("estimation", charts);
  const truthIndex = ESTIMATOR_KINDS.length * 2;

  bank.onSample((id, e) => {
    const k = ESTIMATOR_KINDS.findIndex((kind) => kind.id === id);
    const band = 2 * k, line = band + 1;
    const both = (c: StripChart, v: number, sigma: number) => {
      c.pushBand(band, e.t, v - 3 * sigma, v + 3 * sigma);
      c.push(line, e.t, v);
    };
    // errors: the band is centred on zero (the truth), so it shows the range the
    // filter thinks its error could be in
    along.pushBand(band, e.t, -3 * e.sigmaAlong, 3 * e.sigmaAlong);
    along.push(line, e.t, e.along);
    across.pushBand(band, e.t, -3 * e.sigmaAcross, 3 * e.sigmaAcross);
    across.push(line, e.t, e.across);
    heading.pushBand(band, e.t, -3 * e.sigmaHeading * DEG, 3 * e.sigmaHeading * DEG);
    heading.push(line, e.t, e.heading * DEG);
    // estimates: the band is centred on the estimate, the truth drawn separately
    both(bias, e.gyroBias.estimate * DEG, e.gyroBias.sigma * DEG);
    both(scale, (e.speedScale.estimate - 1) * 100, e.speedScale.sigma * 100);
    both(slide, e.slideError.estimate, e.slideError.sigma);
    if (k === 0) {
      bias.push(truthIndex, e.t, e.gyroBias.truth * DEG);
      scale.push(truthIndex, e.t, (e.speedScale.truth - 1) * 100);
      slide.push(truthIndex, e.t, e.slideError.truth);
    }
  });
  bank.onReset(() => {
    for (const c of charts) c.clear();
  });
}

/**
 * Adds a "<filter> lidar" group of plots for each filter that uses the lidar:
 * how each of its lidar updates went.
 *
 * - surprise: each scan's innovations (measured minus expected range) in the
 *   filter's own standard deviations, as their root mean square and their
 *   largest. If the filter is right about its uncertainty, the rms hovers
 *   around 1; well above means it is overconfident, well below that it trusts
 *   the lidar too little.
 * - beams: how many of the scan's chosen beams it used and how many it
 *   rejected as too surprising, and whether it had to widen its uncertainty
 *   (a spike: it had become overconfident).
 * - for the particle filter, particles: how many of its particles really
 *   count after a scan (the effective number, 1/Σw², of the 500), how many
 *   different ones survive resampling, and in how many stages it took the
 *   scan in (more when the scan surprised it).
 */
export function addLidarPlots(panel: PlotPanel, bank: FilterBank, sim: Simulation): void {
  for (const kind of ESTIMATOR_KINDS.filter((k) => k.lidar)) {
    const color = kind.color;
    const window = 30;
    const surprise = new StripChart(`${kind.name} lidar surprise σ`, [
      { name: "rms", color, width: 1.5 },
      { name: "largest", color: "#9aa3ab" },
    ], window);
    const beams = new StripChart(`${kind.name} lidar beams`, [
      { name: "used", color, width: 1.5 },
      { name: "rejected", color: "#d1495b", width: 1.5 },
      { name: "widened ×10", color: "#2b2f33" },
    ], window);
    const particles = kind.id === "pf" ? new StripChart(`${kind.name} particles`, [
      { name: "effective", color, width: 1.5 },
      { name: "unique", color: "#9aa3ab" },
      { name: "stages ×50", color: "#2b2f33" },
    ], window) : null;
    panel.addGroup(`${kind.name} lidar`, particles ? [surprise, beams, particles] : [surprise, beams]);

    // the bank subscribed to the sensors first, so the update has run by now
    sim.sensors.subscribe((e) => {
      if (e.kind !== "lidar") return;
      const f = bank.entries.get(kind.id)?.estimator;
      if (!f || !isLidarMatching(f) || !f.lastUpdate) return;
      const r = f.lastUpdate;
      if (r.used.length) {
        const z = r.used.map((u) => u.normalized);
        surprise.push(0, r.t, Math.sqrt(z.reduce((a, v) => a + v * v, 0) / z.length));
        surprise.push(1, r.t, Math.max(...z.map(Math.abs)));
      }
      beams.push(0, r.t, r.used.length);
      beams.push(1, r.t, r.rejected.length);
      beams.push(2, r.t, r.inflations * 10);
      if (particles && f instanceof ParticleFilter && f.lastResample) {
        particles.push(0, r.t, f.lastResample.effective);
        particles.push(1, r.t, f.lastResample.unique);
        particles.push(2, r.t, (r.stages ?? 0) * 50);
      }
    });
    bank.onReset(() => {
      surprise.clear();
      beams.clear();
      particles?.clear();
    });
  }
}
