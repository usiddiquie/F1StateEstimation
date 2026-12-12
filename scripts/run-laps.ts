/**
 * Run the simulation without graphics, as fast as possible, and print lap results.
 *
 *   npm run laps -- --laps 3 --grip 1.0 --believed 1.0 --margin 0.9
 *
 * --grip      the road's real grip coefficient
 * --believed  the grip the controller plans its speeds for (default: same as --grip)
 * --margin    share of the believed grip the controller uses (default 0.9)
 * --laps      timed laps to run after a flying start (default 3)
 *
 * Every filter runs alongside, and its errors are printed after each lap: the
 * position and heading errors (root-mean-square and largest), and its mean NEES
 * (about 3 if it is honest about its uncertainty, far more if overconfident).
 * The filters start once, before the first lap, and are never corrected by
 * anything but their own measurements.
 */
import { parseArgs } from "node:util";
import { FilterBank } from "../src/estimation/filterBank";
import { ESTIMATOR_KINDS } from "../src/estimation/kinds";
import { loadTrackFromDisk } from "../src/sim/loadTrackFromDisk";
import { Simulation } from "../src/sim/simulation";
import { createWorld } from "../src/sim/world";

const { values } = parseArgs({
  options: {
    laps: { type: "string", default: "3" },
    grip: { type: "string", default: "1.0" },
    believed: { type: "string" },
    margin: { type: "string", default: "0.9" },
  },
});
const laps = Number(values.laps);
const grip = Number(values.grip);
const believed = values.believed === undefined ? grip : Number(values.believed);
const margin = Number(values.margin);

const world = createWorld(loadTrackFromDisk("spa").json);
const sim = new Simulation(world, { roadGrip: grip, believedGrip: believed, margin });
const bank = new FilterBank(sim, ESTIMATOR_KINDS.map((k) => k.id));
// flying start: begin 300 m before the line at the planned speed, so lap 1 is a full lap
sim.placeCar(world.racingLine.length - 300, sim.profile.speedAt(world.racingLine.length - 300));
bank.takeStats(); // the run-up to the line doesn't count towards lap 1

console.log(`road grip ${grip}, controller believes ${believed} (uses ${margin * 100}%), ` +
  `planned lap ${fmt(sim.profile.lapTime)}`);
console.log("lap   time       max err  rms err  wall steps  off road  recoveries");
const wall0 = performance.now();
const limit = (laps + 1) * 400; // give up if a lap takes over 400 s (car stuck)
while (sim.laps.length < laps && sim.time < limit) {
  sim.advance(1);
  if (sim.laps.length && sim.laps[sim.laps.length - 1].lap === sim.laps.length) {
    const l = sim.laps[sim.laps.length - 1];
    if (!(l as { printed?: boolean }).printed) {
      (l as { printed?: boolean }).printed = true;
      console.log(`${String(l.lap).padStart(3)}   ${fmt(l.time)}   ${l.maxLateralError.toFixed(2).padStart(6)} m ` +
        `${l.rmsLateralError.toFixed(2).padStart(6)} m  ${String(l.wallContactSteps).padStart(10)}  ` +
        `${(l.offRoadShare * 100).toFixed(1).padStart(6)} %  ${String(l.recoveries).padStart(10)}`);
      for (const [id, s] of bank.takeStats()) {
        const name = bank.entries.get(id)!.kind.name;
        console.log(`      ${name.padEnd(16)} position rms ${s.rmsPosition.toFixed(1).padStart(7)} m, ` +
          `max ${s.maxPosition.toFixed(1).padStart(7)} m   heading rms ${((s.rmsHeading * 180) / Math.PI).toFixed(2).padStart(6)}°   ` +
          `NEES ${s.meanNees.toFixed(1)}`);
      }
    }
  }
}
const wallSeconds = (performance.now() - wall0) / 1000;
if (sim.laps.length < laps) console.log(`stopped: car did not finish (at ${sim.time.toFixed(0)} s simulated)`);
console.log(`simulated ${sim.time.toFixed(0)} s in ${wallSeconds.toFixed(1)} s (${(sim.time / wallSeconds).toFixed(0)}× real time)`);

function fmt(t: number): string {
  const m = Math.floor(t / 60);
  return `${m}:${(t - 60 * m).toFixed(3).padStart(6, "0")}`;
}
