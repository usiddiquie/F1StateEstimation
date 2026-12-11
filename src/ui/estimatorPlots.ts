import { ESTIMATOR_KINDS, type FilterBank } from "../estimation/filterBank";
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
 * - speed scale: the same for the wheel speed scale, as % off 1.
 */
export function addEstimatorPlots(panel: PlotPanel, bank: FilterBank): void {
  // per filter kind: a band, then a line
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
  const charts = [along, across, heading, bias, scale];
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
    if (k === 0) {
      bias.push(truthIndex, e.t, e.gyroBias.truth * DEG);
      scale.push(truthIndex, e.t, (e.speedScale.truth - 1) * 100);
    }
  });
  bank.onReset(() => {
    for (const c of charts) c.clear();
  });
}
